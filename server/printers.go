package main

import (
	"cmp"
	"context"
	"crypto/sha256"
	"crypto/tls"
	"crypto/x509"
	"encoding/hex"
	"encoding/json"
	"errors"
	"fmt"
	"io"
	"log"
	"maps"
	"math"
	"net"
	"net/http"
	"net/netip"
	"net/url"
	"os"
	"regexp"
	"slices"
	"strconv"
	"strings"
	"sync"
	"sync/atomic"
	"time"
	"unicode"
	"unicode/utf8"
)

type PrinterConfig struct {
	Printer        string
	Name           string
	Kind           string
	URL            string
	Host           string
	Serial         string
	Auth           string
	Username       string
	Storage        string
	Slug           string
	CredentialFile string
	TLS            string
	Fingerprint    string
	WebUI          string

	id          string
	fingerprint []byte
	bambuRoots  *x509.CertPool
	hosts       *hostPolicy
	model       string
	trusted     func(mode string, fp []byte) error
}

type ConnectionView struct {
	Printer     string `json:"printer"`
	ID          string `json:"id"`
	Name        string `json:"name"`
	Kind        string `json:"kind"`
	Host        string `json:"host,omitempty"`
	Serial      string `json:"serial,omitempty"`
	Model       string `json:"model,omitempty"`
	URL         string `json:"url,omitempty"`
	Auth        string `json:"auth,omitempty"`
	Username    string `json:"username,omitempty"`
	Slug        string `json:"slug,omitempty"`
	HasSecret   bool   `json:"has_secret"`
	Trust       string `json:"trust,omitempty"`
	Limited     bool   `json:"limited_controls,omitempty"`
	NoTelemetry bool   `json:"no_telemetry,omitempty"`
	WebUI       string `json:"web_ui,omitempty"`

	Cameras cameraList `json:"cameras,omitzero"`
}

func (p *PrinterConfig) view() ConnectionView {
	_, err := os.Stat(p.CredentialFile)
	caps := p.capabilities()
	return ConnectionView{Printer: p.Printer, ID: p.id, Name: p.Name, Kind: p.Kind, Host: p.Host, Serial: p.Serial, Model: p.model,
		URL: p.URL, Auth: p.Auth, Username: p.Username, Slug: p.Slug, HasSecret: p.CredentialFile != "" && err == nil, Trust: p.TLS,
		Limited: caps.limited != nil && caps.limited(p), NoTelemetry: caps.noTelemetry, WebUI: p.WebUI}
}

var bambuSerial = regexp.MustCompile(`^[A-Za-z0-9]{6,32}$`)

func (p *PrinterConfig) validate(resources string) error {
	if utf8.RuneCountInString(p.Name) > 200 || strings.IndexFunc(p.Name, unicode.IsControl) >= 0 {
		return errors.New("Printer name must be 200 characters or fewer (with no control characters).")
	}
	driver := p.driver()
	if driver == nil {
		return fmt.Errorf("unknown printer connection kind %q", p.Kind)
	}
	caps := driver.capabilities()
	if p.WebUI != "" {
		if caps.noWebUI {
			return errors.New("Bambu Lab printers don't have a device web interface.")
		}
		u, err := webUIURL(p.WebUI)
		if err != nil {
			return err
		}
		p.WebUI = u.String()
	}
	if err := driver.validate(p, resources); err != nil || caps.external {
		return err
	}
	switch p.TLS {
	case "", "system", "bambu-ca", "tofu":
		if p.Fingerprint != "" {
			return errors.New("fingerprint needs tls pin")
		}
	case "pin":
		fp, err := hex.DecodeString(strings.NewReplacer(":", "", " ", "").Replace(strings.TrimPrefix(strings.ToLower(p.Fingerprint), "sha256:")))
		if err != nil || len(fp) != sha256.Size {
			return errors.New("tls pin needs fingerprint: the certificate's SHA-256")
		}
		p.fingerprint = fp
	default:
		return errors.New("tls must be system, pin or bambu-ca")
	}
	if !caps.login && (p.Auth != "" || p.Username != "" || p.Storage != "") {
		return errors.New("Auth mode, username, and storage settings only apply to PrusaLink printers.")
	}
	return nil
}

func webUIURL(typed string) (*url.URL, error) {
	typed = strings.TrimSpace(typed)
	if !strings.Contains(typed, "://") {
		typed = "http://" + typed
	}
	u, err := url.Parse(typed)
	if err != nil || len(typed) > 2048 || (u.Scheme != "http" && u.Scheme != "https") || u.Hostname() == "" || u.User != nil || strings.IndexFunc(typed, unicode.IsControl) >= 0 {
		return nil, errors.New("Device UI must be an http:// or https:// address without login credentials.")
	}
	host := strings.ToLower(strings.TrimSuffix(u.Hostname(), "."))
	addr, _ := netip.ParseAddr(host)
	validHost := validHostName(host)
	if strings.HasPrefix(u.Host, "[") {
		validHost = addr.Is6() && addr.Zone() == ""
	}
	if !validHost {
		return nil, errors.New("Device UI must have a valid hostname or IP address.")
	}
	if port := u.Port(); port != "" {
		if n, err := strconv.ParseUint(port, 10, 16); err != nil || n == 0 {
			return nil, errors.New("Port number must be between 1 and 65535.")
		}
	}
	return u, nil
}

func readCredential(path string) (string, error) {
	b, err := os.ReadFile(path)
	if err != nil {
		return "", errors.New("unreadable")
	}
	value := strings.TrimRight(string(b), "\r\n")
	if value == "" || strings.IndexFunc(value, unicode.IsControl) >= 0 {
		return "", errors.New("must hold one nonempty line")
	}
	return value, nil
}

func (p *PrinterConfig) secret() (string, error) {
	if _, err := os.Stat(p.CredentialFile); errors.Is(err, os.ErrNotExist) && !p.capabilities().needsSecret {
		return "", nil
	}
	value, err := readCredential(p.CredentialFile)
	if err != nil {
		return "", errors.New("Oops! We couldn't read the saved access code or API key for this printer. Please re-enter it in Connection settings.")
	}
	return value, nil
}

func (p *PrinterConfig) resolvedHost(ctx context.Context, port string) (string, error) {
	target, err := p.hosts.resolve(ctx, &url.URL{Scheme: "tcp", Host: net.JoinHostPort(p.Host, port)})
	if err != nil {
		var refused *hostRefusal
		if errors.As(err, &refused) {
			audit(map[string]any{"event": "printer_host_refused", "printer": p.Printer, "reason": refused.reason})
		}
		return "", err
	}
	return target.Addr().String(), nil
}

func (p *PrinterConfig) tlsConfig(serverName string) *tls.Config {
	c := &tls.Config{ServerName: serverName, MinVersion: tls.VersionTLS12}
	switch p.TLS {
	case "pin":
		c.InsecureSkipVerify = true
		c.VerifyConnection = func(cs tls.ConnectionState) error {
			if len(cs.PeerCertificates) == 0 {
				return errors.New("The printer didn't present a TLS security certificate.")
			}
			sum := sha256.Sum256(cs.PeerCertificates[0].Raw)
			if string(sum[:]) != string(p.fingerprint) {
				return errPinMismatch
			}
			return nil
		}
	case "bambu-ca":
		c.InsecureSkipVerify = true
		c.VerifyConnection = func(cs tls.ConnectionState) error {
			leaf, err := p.bambuLeaf(cs)
			if err != nil {
				return &bambuCertificateError{cause: err}
			}
			if !strings.EqualFold(leaf.Subject.CommonName, p.Serial) {
				return &serialMismatch{leaf.Subject.CommonName}
			}
			return nil
		}
	case "tofu":
		c.InsecureSkipVerify = true
		c.VerifyConnection = func(cs tls.ConnectionState) error {
			if len(cs.PeerCertificates) == 0 {
				return errors.New("The printer didn't present a TLS security certificate.")
			}
			if leaf, err := p.bambuLeaf(cs); err == nil {
				if !strings.EqualFold(leaf.Subject.CommonName, p.Serial) {
					return &serialMismatch{leaf.Subject.CommonName}
				}
				return p.trust("bambu-ca", nil)
			}
			sum := sha256.Sum256(cs.PeerCertificates[0].Raw)
			return p.trust("pin", sum[:])
		}
	}
	return c
}

var errPinMismatch = errors.New("The printer's security certificate doesn't match the expected fingerprint.")

type bambuCertificateError struct{ cause error }

func (e *bambuCertificateError) Error() string {
	return "The printer's security certificate wasn't signed by the Bambu printer CA."
}

func (e *bambuCertificateError) Unwrap() error { return e.cause }

type serialMismatch struct{ actual string }

func (e *serialMismatch) Error() string { return "the printer at this address has serial " + e.actual }

func (p *PrinterConfig) bambuLeaf(cs tls.ConnectionState) (*x509.Certificate, error) {
	if len(cs.PeerCertificates) == 0 || p.bambuRoots == nil {
		return nil, errors.New("The printer didn't present a TLS security certificate.")
	}
	intermediates := x509.NewCertPool()
	for _, cert := range cs.PeerCertificates[1:] {
		intermediates.AddCert(cert)
	}
	leaf := cs.PeerCertificates[0]
	_, err := leaf.Verify(x509.VerifyOptions{Roots: p.bambuRoots, Intermediates: intermediates, KeyUsages: []x509.ExtKeyUsage{x509.ExtKeyUsageAny}})
	return leaf, err
}

func (p *PrinterConfig) trust(mode string, fp []byte) error {
	if p.trusted != nil {
		return p.trusted(mode, fp)
	}
	return nil
}

type Transfer struct {
	ID        string           `json:"id"`
	Job       string           `json:"job"`
	Printer   string           `json:"printer"`
	Name      string           `json:"name"`
	Kind      string           `json:"kind"`
	Start     bool             `json:"start"`
	Filename  string           `json:"filename"`
	State     TransferState    `json:"state"`
	Sent      int64            `json:"sent"`
	Total     int64            `json:"total"`
	Message   string           `json:"message,omitempty"`
	Error     string           `json:"error,omitempty"`
	Outcome   string           `json:"outcome,omitempty"`
	Reason    string           `json:"reason,omitempty"`
	Recovery  string           `json:"recovery,omitempty"`
	JobEnd    string           `json:"job_end,omitempty"`
	JobEndAt  *time.Time       `json:"job_end_at,omitempty"`
	Running   bool             `json:"running,omitempty"`
	JobErrors []PrinterMessage `json:"job_errors,omitempty"`
	Print     string           `json:"print,omitempty"`
	Layer     int              `json:"layer,omitempty" doc:"Last layer the printer reported for this print"`
	Project   string           `json:"project,omitempty"`
	Version   uint64           `json:"version,omitempty"`
	Started   time.Time        `json:"started"`
	Finished  *time.Time       `json:"finished,omitempty"`

	sent   *atomic.Int64
	cancel context.CancelCauseFunc
	queued string
}

type TransferState string

const (
	TransferUploading TransferState = "uploading"
	TransferStarting  TransferState = "starting"
	TransferDone      TransferState = "done"
	TransferFailed    TransferState = "failed"
	TransferCancelled TransferState = "cancelled"
)

var transferTransitions = map[TransferState]map[TransferState]bool{
	TransferUploading: {TransferStarting: true, TransferDone: true, TransferFailed: true, TransferCancelled: true},
	TransferStarting:  {TransferDone: true, TransferFailed: true, TransferCancelled: true},
	TransferDone:      {},
	TransferFailed:    {},
	TransferCancelled: {},
}

func (t *Transfer) to(next TransferState) bool {
	if !transferTransitions[t.State][next] {
		log.Printf("send %s: illegal transition %s -> %s", t.ID, t.State, next)
		return false
	}
	t.State = next
	return true
}

func (t *Transfer) active() bool { return t.State == TransferUploading || t.State == TransferStarting }

type SendManager struct {
	cfg     *Config
	store   *printerStore
	mu      sync.Mutex
	conns   []*PrinterConfig
	busy    map[string]bool
	live    map[string]*Job
	cards   map[string]string
	buckets map[string]tokenBucket
	cameras *cameraHub
	hub     *statusHub
	history *sendHistory
	queue   *printQueue
	archive *printArchive
	feeds   sync.Map
}

const sendBurst = 3
const sendRate = 0.1

const deviceBurst, deviceRate = 20, 2

func NewSendManager(store *printerStore) *SendManager {
	m := &SendManager{store: store, busy: map[string]bool{}, live: map[string]*Job{}, cards: map[string]string{}, buckets: map[string]tokenBucket{}}
	m.hub = newStatusHub(m)
	m.cameras = newCameraHub(m.hub)
	m.queue, m.archive = &printQueue{}, &printArchive{}
	if store != nil {
		if store.hosts != nil {
			m.conns = store.printers
		}
		for _, p := range store.printers {
			m.watchTrust(p)
		}
		m.history = loadSendHistory(store.dir)
		m.cards = m.history.cards()
		m.archive = newPrintArchive(store.dir, store.archiveQuota)
		m.queue = loadPrintQueue(store.dir, m.history)
	}
	return m
}

func (m *SendManager) hosts() *hostPolicy {
	m.mu.Lock()
	defer m.mu.Unlock()
	if m.store == nil {
		return nil
	}
	return m.store.hosts
}

func (m *SendManager) enabled() bool { return m.hosts() != nil }

func (m *SendManager) keeps(option func(*Config) bool) bool {
	return m.cfg != nil && option(m.cfg.live())
}

func (m *SendManager) retune(before, after *Config) {
	if before.printerNetwork() != after.printerNetwork() {
		if err := m.moveNetwork(after, m.cfg.Listen); err != nil {
			log.Printf("printer connections: %v", err)
		}
	}
	m.hub.changed()
}

func (m *SendManager) moveNetwork(cfg *Config, listen string) error {
	hosts, err := cfg.printerPolicy(listen)
	if err != nil {
		return err
	}
	m.mu.Lock()
	defer m.mu.Unlock()
	if m.store == nil {
		return errors.New("the saved connections couldn't be read, so restart to try again")
	}
	moved := make([]*PrinterConfig, len(m.store.printers))
	for i, p := range m.store.printers {
		next := *p
		next.hosts = hosts
		m.watchTrust(&next)
		moved[i] = &next
		m.cameras.disconnect(p.Printer)
	}
	m.store.hosts, m.store.printers, m.conns = hosts, moved, nil
	if hosts != nil {
		m.conns = moved
	}
	return nil
}

func (m *SendManager) printer(key string) *PrinterConfig {
	m.mu.Lock()
	defer m.mu.Unlock()
	return m.printerLocked(key)
}

func (m *SendManager) printerLocked(key string) *PrinterConfig {
	for _, p := range m.conns {
		if p.Printer == key && key != "" {
			return p
		}
	}
	return nil
}

func (m *SendManager) holds(p *PrinterConfig) bool { return slices.Contains(m.conns, p) }

func (m *SendManager) connections() []*PrinterConfig {
	m.mu.Lock()
	defer m.mu.Unlock()
	return m.conns
}

func (m *SendManager) allow(client string) (bool, int) {
	return m.allowBurst(client, sendBurst, sendRate)
}

func (m *SendManager) allowBurst(client string, burst, rate float64) (bool, int) {
	m.mu.Lock()
	defer m.mu.Unlock()
	now := time.Now()
	b, ok := m.buckets[client]
	if !ok {
		b = tokenBucket{burst, now}
	}
	b.tokens = math.Min(burst, b.tokens+now.Sub(b.at).Seconds()*rate)
	b.at = now
	if b.tokens < 1 {
		m.buckets[client] = b
		return false, int(math.Ceil((1 - b.tokens) / rate))
	}
	b.tokens--
	m.buckets[client] = b
	if len(m.buckets) > 4096 {
		for key, old := range m.buckets {
			if now.Sub(old.at) > time.Minute {
				delete(m.buckets, key)
			}
		}
	}
	return true, 0
}

func (j *Job) transferView() *Transfer {
	j.mu.Lock()
	defer j.mu.Unlock()
	if j.send == nil {
		return nil
	}
	view := *j.send
	view.Sent = j.send.sent.Load()
	return &view
}

func (s *Server) getSend(w http.ResponseWriter, r *http.Request) {
	j := s.job(w, r)
	if j == nil {
		return
	}
	t := s.latestTransfer(j)
	if t == nil {
		fail(w, 404, "job_hasnt_been_sent")
		return
	}
	if wait := waitPreference(r); wait > 0 && t.active() {
		t, _ = s.awaitTransfer(r.Context(), j, wait, func(t *Transfer) bool { return !t.active() })
	}
	writeJSON(w, 200, t)
}

func (s *Server) cancelSend(w http.ResponseWriter, r *http.Request) {
	j := s.job(w, r)
	if j == nil {
		return
	}
	j.mu.Lock()
	t := j.send
	if t == nil || !t.active() {
		j.mu.Unlock()
		fail(w, 409, "job_isnt_currently_uploading")
		return
	}
	cancel := t.cancel
	j.mu.Unlock()
	cancel(errSendCancelled)
	writeJSON(w, 202, j.transferView())
}

var errSendCancelled = errors.New("cancelled")

func sendRefusal(row sendSlot, printer string) failure {
	switch {
	case row.State == "unassigned":
		return newFailure("slot_unassigned", row.Filament, printer)
	case row.tray == nil:
		return newFailure("slot_tray_missing", row.Filament, row.Tray, printer)
	case row.tray.Type == "":
		return newFailure("slot_tray_empty", row.Filament, row.Tray, printer, row.Expected.Type)
	}
	return newFailure("slot_mismatch", row.Filament, row.Tray, row.tray.Type, printer, row.Expected.Type)
}

func (s *Server) getSendPlan(w http.ResponseWriter, r *http.Request) {
	j := s.job(w, r)
	if j == nil {
		return
	}
	p := s.sends.printer(r.URL.Query().Get("printer"))
	if p == nil {
		s.noPrinter(w, r.URL.Query().Get("printer"), "printer_isnt_connected_add")
		return
	}
	if !p.capabilities().ams {
		writeJSON(w, 200, sendPlan{Slots: []sendSlot{}})
		return
	}
	if j.AwaitFinished(r.Context()) != StateDone || j.Request.Output != "gcode.3mf" {
		fail(w, 409, "wait_slicing_finish_before")
		return
	}
	if s.refuseOtherModel(w, j, p) {
		return
	}
	sliced, err := readBambuJobMapping(j.OutputPath("gcode.3mf"))
	if err != nil {
		fail(w, 422, "couldnt_read_nozzle_assignment", err.Error())
		return
	}
	lib, err := s.libraryDocument()
	if err != nil {
		libraryFailure(w, 503, "library_unavailable", "Profiles could not be read.", "retry_storage", 0)
		return
	}
	var trays []AMSTray
	if status, ok := s.sends.hub.current(p.Printer); ok && status.Online {
		trays = status.Trays
	}
	writeJSON(w, 200, sendPlanOf(lib, j.Request.Library, sliced, p.Printer, trays, nil))
}

type sendBody struct {
	Printer        string         `json:"printer"`
	Start          *bool          `json:"start,omitempty"`
	Filename       string         `json:"filename,omitempty"`
	BedLeveling    *bool          `json:"bed_leveling,omitempty"`
	FlowCali       bool           `json:"flow_cali,omitempty"`
	Timelapse      bool           `json:"timelapse,omitempty"`
	VibrationCali  *bool          `json:"vibration_cali,omitempty"`
	Override       []string       `json:"override,omitempty"`
	Accept         []string       `json:"accept,omitempty" doc:"Pre-flight errors to send anyway, worded as in the refusal"`
	ExternalChange *bool          `json:"external_change,omitempty" doc:"Pause at each color change to swap the external spool. On by default when filaments share it and the printer can"`
	FlashforgeIFS  *bool          `json:"flashforge_ifs,omitempty"`
	IFSSlots       map[int]int    `json:"ifs_slots,omitempty"`
	QidiSlots      map[int]int    `json:"qidi_slots,omitempty"`
	Trays          map[int]string `json:"trays,omitempty" doc:"Filament number to tray, such as {\"1\": \"ams0.2\"}"`
	DryRun         bool           `json:"dry_run,omitempty" doc:"Check everything and return a preflight report without touching the printer"`
}

func (s *Server) sendJob(w http.ResponseWriter, r *http.Request) {
	j := s.job(w, r)
	if j == nil {
		return
	}
	if !s.sends.enabled() {
		fail(w, 403, "printer_network_connections_disabled")
		return
	}
	var body sendBody
	raw, err := io.ReadAll(http.MaxBytesReader(w, r.Body, 4<<10))
	if err != nil {
		fail(w, 413, "send_request_exceeds_kib")
		return
	}
	if json.Unmarshal(raw, &body) != nil || body.Printer == "" {
		fail(w, 400, "expected_printer_printer_setup")
		return
	}
	if body.DryRun {
		s.writePreflight(w, r, j, body)
		return
	}
	s.startSend(w, r, j, body, "")
}

type readySend struct {
	printer        *PrinterConfig
	filename       string
	start          bool
	externalChange bool
	amsMapping     []int
	amsMapping2    []bambuTrayAddress
	plan           *sendPlan
}

func (s *Server) prepareSend(w http.ResponseWriter, r *http.Request, j *Job, body sendBody) *readySend {
	p := s.sends.printer(body.Printer)
	if p == nil {
		s.noPrinter(w, body.Printer, "printer_isnt_connected_add")
		return nil
	}
	caps := p.capabilities()
	if caps.external {
		fail(w, 409, "bambu_connect_opens_files")
		return nil
	}
	start := body.Start == nil || *body.Start
	maps.DeleteFunc(body.IFSSlots, func(_, slot int) bool { return slot == 0 })
	if body.FlashforgeIFS != nil && *body.FlashforgeIFS || len(body.IFSSlots) > 0 || caps.ifs && body.BedLeveling != nil && *body.BedLeveling {
		secret, err := p.secret()
		if !caps.ifs || err != nil || !flashforgeAPI(p, secret) {
			fail(w, 400, "flashforge_lan_credentials")
			return nil
		}
		for tool, slot := range body.IFSSlots {
			if tool < 0 || slot < 0 || slot > 4 {
				fail(w, 400, "flashforge_ifs_slot")
				return nil
			}
		}
	}
	for tool, slot := range body.QidiSlots {
		if !caps.qidiBox || tool < 0 || tool >= qidiBoxes*4 || slot < 0 || slot > qidiBoxes*4 {
			fail(w, 400, "qidi_box_slot")
			return nil
		}
	}
	filename := j.DownloadName()
	if body.Filename != "" {
		if strings.ContainsAny(body.Filename, "/\\") || len(body.Filename) > 240 || strings.IndexFunc(body.Filename, unicode.IsControl) >= 0 || !strings.HasSuffix(strings.ToLower(body.Filename), "."+j.Request.Output) || strings.HasPrefix(body.Filename, ".") {
			fail(w, 400, "filename_must_basename_ending", j.Request.Output)
			return nil
		}
		filename = body.Filename
	}
	if j.AwaitFinished(r.Context()) != StateDone || j.Request.Orient || j.Request.Output == "3mf" {
		fail(w, 409, "wait_slicing_finish_before")
		return nil
	}
	if refusal := j.curveRefusal(); refusal != "" {
		writeJSON(w, 409, map[string]string{"error": refusal, "code": "could_not_curve"})
		return nil
	}
	if s.refuseOtherModel(w, j, p) {
		return nil
	}
	var fault string
	var broken bool
	if rec, err := s.printRecord(j); err == nil {
		fault, broken = rec.Fault, rec.Broken
	} else {
		var record sliceRecord
		if json.Unmarshal(j.Record(), &record) == nil {
			fault, broken = record.Preflight.fault()
		}
	}
	if fault != "" && (broken || !slices.Contains(body.Accept, fault)) {
		fail(w, 409, map[bool]string{true: "print_incompatible", false: "print_mismatch"}[broken], fault)
		return nil
	}
	if j.Request.Output != caps.output && !(j.Request.Output == "gcode" && !start) {
		fail(w, 400, "needs_export_job_produced", caps.label, caps.output, j.Request.Output)
		return nil
	}
	ready := &readySend{printer: p, filename: filename, start: start}
	if caps.ams && start {
		sliced, err := readBambuJobMapping(j.OutputPath("gcode.3mf"))
		if err != nil {
			fail(w, 422, "couldnt_read_nozzle_assignment", err.Error())
			return nil
		}
		status, ok := s.sends.hub.watched(r.Context(), p.Printer, 15*time.Second, func(st PrinterStatus) bool {
			return st.Online && st.Trays != nil || !st.Online && st.State != "connecting"
		})
		if !ok || !status.Online || status.Trays == nil {
			fail(w, 409, "topology_unknown", p.Name)
			return nil
		}
		lib, err := s.libraryDocument()
		if err != nil {
			libraryFailure(w, 503, "library_unavailable", "Profiles could not be read.", "retry_storage", 0)
			return nil
		}
		plan := sendPlanOf(lib, j.Request.Library, sliced, p.Printer, status.Trays, body.Trays)
		v0, v1, refused := plan.mapping(body.Override)
		if refused != nil {
			refusal := sendRefusal(*refused, p.Name)
			writeJSON(w, 409, map[string]any{"error": refusal.Error, "code": refusal.Code, "step": refusal.Step, "plan": plan})
			return nil
		}
		ids := make([]int, len(plan.Slots))
		for i, row := range plan.Slots {
			if ids[i] = -1; row.tray != nil {
				ids[i] = row.tray.ID
			}
		}
		if err := checkSendTopology(sliced, j.submittedFilamentMap(), status, ids, p.Name); err != nil {
			fail(w, 409, "topology_mismatch", err.Error())
			return nil
		}
		pauses := status.ExternalChange && plan.sharesExternal()
		if body.ExternalChange != nil && *body.ExternalChange && !pauses {
			fail(w, 409, "external_change_unavailable", p.Name)
			return nil
		}
		ready.externalChange = pauses && (body.ExternalChange == nil || *body.ExternalChange)
		plan.addressExternal(v1, status.Trays)
		ready.amsMapping, ready.amsMapping2, ready.plan = v0, v1, &plan
	}
	return ready
}

func (s *Server) startSend(w http.ResponseWriter, r *http.Request, j *Job, body sendBody, queued string) bool {
	ready := s.prepareSend(w, r, j, body)
	if ready == nil {
		return false
	}
	p, filename, start, caps := ready.printer, ready.filename, ready.start, ready.printer.capabilities()
	amsMapping, amsMapping2 := ready.amsMapping, ready.amsMapping2
	client := s.clientIP(r)
	if ok, retry := s.sends.allow(client); !ok {
		w.Header().Set("Retry-After", fmt.Sprint(min(retry, 86400)))
		fail(w, 429, "too_many_print_uploads")
		return false
	}
	f, err := openStored(j.OutputPath(j.Request.Output))
	if errors.Is(err, errPacked) {
		fail(w, 500, "couldnt_read_exported_print")
		return false
	}
	if err != nil {
		fail(w, 404, "download_link_has_expired")
		return false
	}
	record, err := s.archivePrint(j, filename)
	if err != nil {
		log.Printf("print archive: job %s was sent without a copy: %v", j.ID, err)
	}
	project, version := s.workspace.versionOfJob(j.ID)
	source := j.ID
	if record != nil {
		source = record.ID
		if project == "" {
			project, version = record.Project, record.Version
		}
	}
	m := s.sends
	m.mu.Lock()
	if !m.holds(p) {
		m.mu.Unlock()
		f.Close()
		fail(w, 409, "printers_connection_settings_were")
		return false
	}
	if m.busy[p.Printer] {
		m.mu.Unlock()
		f.Close()
		fail(w, 409, "busy_receiving_another_file", p.Name)
		return false
	}
	j.mu.Lock()
	if j.send != nil && j.send.active() {
		j.mu.Unlock()
		m.mu.Unlock()
		f.Close()
		fail(w, 409, "print_job_already_being")
		return false
	}
	card := p.Printer + "\x00" + filename
	resend := m.cards[card] == source
	delete(m.cards, card)
	base, stopTimeout := context.WithTimeoutCause(context.Background(), sendTimeout, errors.New("Oops! That upload ran past 30 minutes and gave up."))
	ctx, cancel := context.WithCancelCause(base)
	t := &Transfer{ID: newSendID(), Job: j.ID, Printer: p.Printer, Name: p.Name, Kind: p.Kind, Start: start, Filename: filename, State: TransferUploading,
		Total: f.Size(), Started: time.Now().UTC(), sent: &atomic.Int64{}, cancel: cancel}
	t.Project, t.Version, t.queued = project, version, queued
	if record != nil {
		t.Print = record.ID
	}
	j.send = t
	view := *t
	j.mu.Unlock()
	m.busy[p.Printer] = true
	m.live[p.Printer] = j
	m.mu.Unlock()
	m.history.record(view)
	m.queue.sending(queued, view.ID)
	m.hub.changed()
	audit(map[string]any{"event": "send_accepted", "job_id": j.ID, "printer": p.Printer, "kind": p.Kind, "client": client, "start_print": start, "bytes": f.Size()})
	options := bambuOptions{bedLeveling: body.BedLeveling == nil && caps.bedLeveling || body.BedLeveling != nil && *body.BedLeveling, flowCali: body.FlowCali, timelapse: body.Timelapse, vibrationCali: body.VibrationCali == nil || *body.VibrationCali, externalChange: ready.externalChange, amsMapping: amsMapping, amsMapping2: amsMapping2}
	options.flashforgeIFS = body.FlashforgeIFS
	options.ifsSlots, options.ifsOverride = body.IFSSlots, body.Override
	options.qidiSlots = body.QidiSlots
	for _, t := range amsMapping {
		options.useAMS = options.useAMS || t >= 0
	}
	go s.runSend(ctx, stopTimeout, j, t, p, f, client, options, resend)
	w.Header().Set("Location", apiLink(w, r, "jobs", j.ID, "send"))
	if wait := waitPreference(r); wait > 0 {
		_ = http.NewResponseController(w).SetReadDeadline(time.Time{})
		if done, _ := s.awaitTransfer(r.Context(), j, wait, func(t *Transfer) bool { return !t.active() }); done != nil && !done.active() {
			writeJSON(w, 200, done)
			return true
		}
	}
	writeJSON(w, 202, &view)
	return true
}

func audit(fields map[string]any) {
	fields["audit"] = "printer_send"
	b, _ := json.Marshal(fields)
	log.Writer().Write(append(b, '\n'))
}

const sendTimeout = 30 * time.Minute
const sendStall = 30 * time.Second

type upload struct {
	printer  *PrinterConfig
	secret   string
	filename string
	file     interface {
		io.ReadSeeker
		io.ReaderAt
	}
	size           int64
	start          bool
	progress       *atomic.Int64
	starting       func()
	stored         func()
	options        bambuOptions
	resend, onCard bool
	outcome        string
}

func (u *upload) placed() string {
	if u.onCard {
		return u.filename + " was already on " + u.printer.Name + "'s SD card"
	}
	return "Uploaded " + u.filename + " to " + u.printer.Name
}

var errUnanswered = errors.New("the printer didn't answer after the upload")

func (u *upload) unconfirmed() string {
	u.outcome = "unconfirmed"
	return u.placed() + ", though " + u.printer.Name + " hasn't said it started printing yet—check its screen before sending again."
}

func (u *upload) done() string {
	text := "Uploaded " + u.filename + " to " + u.printer.Name
	if u.start {
		text += " and started printing"
	}
	return text + "."
}

type bambuOptions struct {
	flashforgeIFS                                                           *bool
	ifsSlots, qidiSlots                                                     map[int]int
	ifsOverride                                                             []string
	bedLeveling, flowCali, timelapse, vibrationCali, useAMS, externalChange bool
	amsMapping                                                              []int
	amsMapping2                                                             []bambuTrayAddress
}

func (s *Server) runSend(ctx context.Context, stopTimeout context.CancelFunc, j *Job, t *Transfer, p *PrinterConfig, f storedFile, client string, options bambuOptions, resend bool) {
	defer f.Close()
	m := s.sends
	began := time.Now()
	defer stopTimeout()
	defer t.cancel(nil)
	stalled := watchProgress(ctx, t.cancel, t.sent, t.Total)
	u := &upload{printer: p, filename: t.Filename, file: f, size: t.Total, start: t.Start, progress: t.sent,
		starting: func() { j.mu.Lock(); t.to(TransferStarting); j.mu.Unlock(); m.hub.changed() },
		stored: func() {
			m.mu.Lock()
			m.cards[p.Printer+"\x00"+t.Filename] = cmp.Or(t.Print, j.ID)
			m.mu.Unlock()
		}, options: options, resend: resend}
	var message string
	secret, err := p.secret()
	u.secret = secret
	if err == nil {
		if status, ok := m.hub.current(p.Printer); t.Start && ok && status.Online && (status.State == "printing" || status.State == "paused" || status.State == "busy") {
			err = &connError{"busy", "the printer is " + status.State + "; wait for its current job to finish"}
		}
	}
	if err == nil {
		message, err = p.driver().send(ctx, u)
		if errors.Is(err, errUnanswered) {
			message, err = u.unconfirmed(), nil
		}
	}
	cancelled := false
	if err != nil {
		if cause := context.Cause(ctx); cause != nil && !errors.Is(cause, context.Canceled) {
			err = cause
		}
		if stalled.Load() {
			err = &connError{"timeout", "Oops! The printer stopped responding mid-upload (no reply for 30 seconds)."}
		}
		cancelled = errors.Is(context.Cause(ctx), errSendCancelled)
	}
	finished := time.Now().UTC()
	j.mu.Lock()
	t.Finished = &finished
	switch {
	case cancelled:
		t.Outcome = "failed"
		t.Error = map[bool]string{true: "Canceled after the file reached the printer—check the printer before starting it.", false: "Canceled before the file reached the printer."}[t.State == TransferStarting || t.sent.Load() >= t.Total]
		t.to(TransferCancelled)
	case err != nil:
		t.Error = redact(err.Error(), u.secret)
		t.Outcome = "failed"
		t.Reason, t.Recovery = sendFailure(err)
		t.to(TransferFailed)
	default:
		t.Message = redact(message, u.secret)
		t.Outcome = u.outcome
		if !t.Start {
			t.Outcome = "uploaded"
		} else if t.Outcome == "" {
			t.Outcome = "printing"
		}
		t.to(TransferDone)
	}
	view := *t
	view.Sent = t.sent.Load()
	j.mu.Unlock()
	m.mu.Lock()
	delete(m.busy, p.Printer)
	delete(m.live, p.Printer)
	m.mu.Unlock()
	m.history.record(view)
	m.queue.settle(view.queued, view)
	if current, ok := m.hub.current(p.Printer); ok {
		m.history.confirmStarted(current)
		m.history.recordEnd(current)
	}
	m.hub.changed()
	audit(map[string]any{"event": "send_" + string(view.State), "job_id": j.ID, "printer": p.Printer, "kind": p.Kind, "client": client, "start_print": t.Start, "bytes": view.Sent, "on_card": u.onCard, "duration_ms": time.Since(began).Milliseconds(), "error": view.Error})
}

func sendFailure(err error) (string, string) {
	reason := "connection"
	var conn *connError
	var ftp *ftpError
	switch {
	case errors.As(err, &conn):
		reason = map[string]string{"access_code": "credentials", "developer_mode": "developer_mode", "refused": "refused", "busy": "busy",
			"storage": "storage", "timeout": "timeout"}[conn.stage]
	case errors.As(err, &ftp) && (ftp.code == 452 || ftp.code == 552):
		reason = "storage"
	case errors.Is(err, context.DeadlineExceeded) || os.IsTimeout(err):
		reason = "timeout"
	}
	if reason == "" {
		reason = "connection"
	}
	return reason, failureTexts["send_"+reason].Step
}

func (m *SendManager) activeTransfers() []Transfer {
	m.mu.Lock()
	jobs := make([]*Job, 0, len(m.live))
	for _, j := range m.live {
		jobs = append(jobs, j)
	}
	m.mu.Unlock()
	out := []Transfer{}
	for _, j := range jobs {
		if t := j.transferView(); t != nil {
			out = append(out, *t)
		}
	}
	return out
}

func watchProgress(ctx context.Context, cancel context.CancelCauseFunc, sent *atomic.Int64, total int64) *atomic.Bool {
	stalled := &atomic.Bool{}
	go func() {
		last, at := sent.Load(), time.Now()
		ticker := time.NewTicker(time.Second)
		defer ticker.Stop()
		for {
			select {
			case <-ctx.Done():
				return
			case now := <-ticker.C:
				if n := sent.Load(); n != last {
					last, at = n, now
				} else if now.Sub(at) > sendStall && last < total {
					stalled.Store(true)
					cancel(errors.New("stalled"))
					return
				}
			}
		}
	}()
	return stalled
}

func redact(text, secret string) string {
	if secret == "" {
		return text
	}
	return strings.ReplaceAll(text, secret, "[redacted]")
}

type progressReader struct {
	r io.Reader
	n *atomic.Int64
}

func (p progressReader) Read(b []byte) (int, error) {
	n, err := p.r.Read(b)
	p.n.Add(int64(n))
	return n, err
}

func netError(err error, what string) error {
	var dns *net.DNSError
	var opErr *net.OpError
	var verify *tls.CertificateVerificationError
	var unknownAuthority x509.UnknownAuthorityError
	var invalid x509.CertificateInvalidError
	var hostname x509.HostnameError
	switch {
	case errors.Is(err, context.DeadlineExceeded) || os.IsTimeout(err):
		return &connError{"timeout", fmt.Sprintf("%s didn't respond in time—make sure the printer is powered on and reachable on your network.", what)}
	case errors.As(err, &dns):
		return fmt.Errorf("Couldn't find the network address for %s.", what)
	case errors.As(err, &verify) || errors.As(err, &unknownAuthority) || errors.As(err, &invalid) || errors.As(err, &hostname):
		return fmt.Errorf("%s's security certificate was rejected: %v", what, lastClause(err))
	case errors.As(err, &opErr) && opErr.Op == "dial":
		return fmt.Errorf("Couldn't connect to %s—make sure the printer is powered on and on the same network.", what)
	}
	return fmt.Errorf("Connection to %s failed: %v", what, lastClause(err))
}

func lastClause(err error) string {
	text := err.Error()
	if i := strings.LastIndex(text, ": "); i >= 0 {
		return text[i+2:]
	}
	return text
}
