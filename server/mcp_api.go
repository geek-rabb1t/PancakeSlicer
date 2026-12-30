package main

import (
	"bytes"
	"cmp"
	"context"
	"encoding/json"
	"errors"
	"fmt"
	"io"
	"maps"
	"net"
	"net/http"
	"net/url"
	"os"
	"path/filepath"
	"slices"
	"strings"
	"sync"
	"time"

	"github.com/OrcaSlicer/OrcaSlicer/server/cli"
)

type mcpProblem struct {
	Message     string          `json:"error"`
	Code        string          `json:"code,omitempty"`
	Status      int             `json:"status,omitempty"`
	Recovery    string          `json:"recovery,omitempty"`
	Suggestions []string        `json:"suggestions,omitempty"`
	Known       []string        `json:"known,omitempty"`
	Match       json.RawMessage `json:"match,omitempty"`
	Next        string          `json:"next,omitempty"`
}

func (p *mcpProblem) Error() string { return p.Message }

func mcpProblemOf(err error) *mcpProblem {
	var problem *mcpProblem
	if errors.As(err, &problem) {
		return problem
	}
	if errors.Is(err, context.DeadlineExceeded) {
		return &mcpProblem{Message: "the service took too long to answer", Code: "timeout", Next: "try again, or use wait_seconds=0 and poll get_job"}
	}
	return &mcpProblem{Message: err.Error()}
}

func mcpBad(code, next, format string, args ...any) *mcpProblem {
	return &mcpProblem{Message: fmt.Sprintf(format, args...), Code: code, Next: next}
}

func mcpNear(err error, code, next string) *mcpProblem {
	return &mcpProblem{Message: err.Error(), Code: code, Suggestions: suggestionsIn(err), Next: next}
}

func mcpMissing(code, next, query, message string, known []string) *mcpProblem {
	near := cli.Closest(query, known, 5)
	problem := &mcpProblem{Message: message + cli.DidYouMean(near), Code: code, Suggestions: near, Next: next}
	if len(near) == 0 {
		problem.Known = known[:min(len(known), 30)]
	}
	return problem
}

type mcpAPI struct {
	ctx         context.Context
	base, token string
	headers     map[string]string
	transport   http.RoundTripper
	files       bool
	bridged     bool
	host        *mcpHost
	names       *mcpNames
}

type mcpNames struct {
	mu     sync.Mutex
	at     time.Time
	list   []ConnectionView
	labels map[string]string
	own    map[string]string
	read   time.Time
	option map[string]mcpOption
}

type mcpOption struct {
	Type       string   `json:"type"`
	Label      string   `json:"label"`
	Category   string   `json:"category"`
	Default    any      `json:"default"`
	EnumValues []string `json:"enum_values"`
	EnumLabels []string `json:"enum_labels"`
}

func (a *mcpAPI) options() (map[string]mcpOption, error) {
	n := a.names
	n.mu.Lock()
	defer n.mu.Unlock()
	if n.option != nil && time.Since(n.read) < 10*time.Minute {
		return n.option, nil
	}
	var wire struct {
		Options map[string]mcpOption `json:"options"`
	}
	if err := a.get("/api/v1/options", &wire); err != nil {
		return nil, err
	}
	n.option, n.read = wire.Options, time.Now()
	return n.option, nil
}

type mcpUpload struct {
	io.Reader
	contentType string
}

func (m *mcpServer) api(ctx context.Context) *mcpAPI {
	m.mu.Lock()
	defer m.mu.Unlock()
	to := m.endpoint()
	if m.pooled == nil || m.pooled.base != to.url || m.pooled.token != to.token {
		transport := http.DefaultTransport.(*http.Transport).Clone()
		transport.DialContext = (&net.Dialer{Timeout: 10 * time.Second, KeepAlive: 30 * time.Second}).DialContext
		transport.TLSHandshakeTimeout, transport.MaxIdleConnsPerHost = 10*time.Second, mcpParallelCalls
		m.pooled = &mcpAPI{base: to.url, token: to.token, transport: transport, files: true, names: &mcpNames{}}
		m.alone = time.Time{}
	}
	a := *m.pooled
	a.ctx, a.headers = ctx, to.headers
	return &a
}

func (a *mcpAPI) request(method, path string, body any, headers map[string]string) (*http.Request, error) {
	var reader io.Reader
	contentType := ""
	switch b := body.(type) {
	case nil:
	case mcpUpload:
		reader, contentType = b.Reader, b.contentType
	case io.Reader:
		reader, contentType = b, "application/octet-stream"
	default:
		raw, err := json.Marshal(b)
		if err != nil {
			return nil, err
		}
		reader, contentType = bytes.NewReader(raw), "application/json"
	}
	req, err := http.NewRequestWithContext(a.ctx, method, a.base+path, reader)
	if err != nil {
		return nil, mcpBad("path_invalid", "api path=/api/v1/openapi.json", "%q isn't a usable path", path)
	}
	if contentType != "" {
		req.Header.Set("Content-Type", contentType)
	}
	if a.token != "" {
		req.Header.Set("Authorization", "Bearer "+a.token)
	}
	for _, set := range []map[string]string{a.headers, headers} {
		for k, v := range set {
			req.Header.Set(k, v)
		}
	}
	return req, nil
}

func (a *mcpAPI) open(method, path string, body any, headers map[string]string) (*http.Response, error) {
	req, err := a.request(method, path, body, headers)
	if err != nil {
		return nil, err
	}
	resp, err := a.transport.RoundTrip(req)
	if err != nil {
		if errors.Is(err, context.DeadlineExceeded) || errors.Is(err, context.Canceled) {
			return nil, context.DeadlineExceeded
		}
		return nil, mcpBad("unreachable", "start PancakeSlicer, run pancakeslicer connect URL, or set PANCAKE_URL", "couldn't reach %s: %v", a.base, err)
	}
	if resp.StatusCode < 400 {
		return resp, nil
	}
	defer resp.Body.Close()
	raw, _ := io.ReadAll(io.LimitReader(resp.Body, 1<<20))
	var p struct {
		Detail, Error, Code, Recovery, Step, Reason string
		Match                                       json.RawMessage
		Suggestions                                 []string
		Known                                       []string `json:"known_printers"`
	}
	_ = json.Unmarshal(raw, &p)
	problem := &mcpProblem{Message: cmp.Or(p.Detail, p.Error), Code: p.Code, Status: resp.StatusCode, Recovery: cmp.Or(p.Step, p.Recovery), Suggestions: p.Suggestions, Known: p.Known, Match: p.Match}
	if p.Reason != "" && (p.Code == "" || p.Code == "invalid_request") {
		problem.Code = p.Reason
	}
	if problem.Message == "" {
		problem.Message = cmp.Or(strings.TrimSpace(string(raw[:min(len(raw), 300)])), http.StatusText(resp.StatusCode))
	}
	return nil, problem
}

func (a *mcpAPI) do(method, path string, body any, headers map[string]string, out any) error {
	resp, err := a.open(method, path, body, headers)
	if err != nil {
		return err
	}
	defer resp.Body.Close()
	switch o := out.(type) {
	case nil:
		_, err = io.Copy(io.Discard, io.LimitReader(resp.Body, 1<<20))
	case io.Writer:
		_, err = io.Copy(o, resp.Body)
	case *json.RawMessage:
		*o, err = io.ReadAll(resp.Body)
	default:
		err = json.NewDecoder(resp.Body).Decode(out)
	}
	if err == nil || errors.Is(err, io.EOF) {
		return nil
	}
	if a.ctx.Err() != nil {
		return context.DeadlineExceeded
	}
	return fmt.Errorf("couldn't read the service's answer: %w", err)
}

func (a *mcpAPI) get(path string, out any) error { return a.do("GET", path, nil, nil, out) }

func (a *mcpAPI) pass(method, path string, body any) (any, error) {
	var raw json.RawMessage
	if err := a.do(method, path, body, nil, &raw); err != nil {
		return nil, err
	}
	if len(bytes.TrimSpace(raw)) == 0 {
		return nil, nil
	}
	return raw, nil
}

func (a *mcpAPI) offers() bool { return a.files || a.bridged }

func (a *mcpAPI) contents(in mcpArgs) (io.ReadCloser, string, error) {
	path, name := in.text("file_path"), in.text("filename")
	if path == "" {
		sum := strings.ToLower(in.text("sha256"))
		if a.host == nil {
			return nil, "", mcpBad("server_too_old", "pass file_path", "this server can't read an uploaded file here")
		}
		if !blobDigest.MatchString(sum) || !a.host.server.blobs.has(sum) {
			return nil, "", mcpBad("file_missing", mcpAdvice["file_missing"], "the server doesn't have that file")
		}
		path = a.host.server.blobs.path(sum)
	} else {
		name = cmp.Or(name, filepath.Base(path))
	}
	f, err := os.Open(path)
	if err != nil {
		return nil, "", mcpBad("file_unreadable", "check file_path", "%v", err)
	}
	return f, filepath.Base(name), nil
}

func (a *mcpAPI) upload(path string) (SpecFile, error) {
	f, err := os.Open(path)
	if err != nil {
		return SpecFile{}, mcpBad("file_unreadable", "check file_path; it is read on the machine running this MCP server", "%v", err)
	}
	defer f.Close()
	out := SpecFile{Name: filepath.Base(path)}
	return out, a.do("POST", "/api/v1/files", io.Reader(f), nil, &out)
}

func (a *mcpAPI) connections() ([]ConnectionView, error) {
	n := a.names
	n.mu.Lock()
	defer n.mu.Unlock()
	if n.list != nil && time.Since(n.at) < 15*time.Second {
		return slices.Clone(n.list), nil
	}
	var reply struct {
		Connections []ConnectionView `json:"connections"`
	}
	var lib *mcpLibrary
	if err := mcpTogether(func() error { return a.get("/api/v1/printer-connections", &reply) }, func() error { lib, _ = a.library(); return nil }); err != nil {
		return nil, err
	}
	n.labels = map[string]string{}
	for _, p := range lib.Printers {
		n.labels[p.ID] = p.Name
	}
	n.at, n.list = time.Now(), n.label(reply.Connections)
	return slices.Clone(n.list), nil
}

func (n *mcpNames) label(list []ConnectionView) []ConnectionView {
	out := append([]ConnectionView{}, list...)
	n.own = map[string]string{}
	for i := range out {
		if out[i].Printer != "" {
			n.own[out[i].Printer] = out[i].Name
		}
		out[i].Name = cmp.Or(n.labels[out[i].Printer], out[i].Name, out[i].Printer)
	}
	return out
}

func (a *mcpAPI) label(printer, fallback string) string {
	a.names.mu.Lock()
	defer a.names.mu.Unlock()
	return cmp.Or(a.names.labels[printer], fallback, printer)
}

func (a *mcpAPI) forget() {
	a.names.mu.Lock()
	a.names.list = nil
	a.names.mu.Unlock()
}

type mcpLibrary struct {
	Revision uint64 `json:"revision"`
	Printers []struct {
		ID       string          `json:"id"`
		Name     string          `json:"name"`
		Model    string          `json:"model"`
		Process  string          `json:"process"`
		Archived json.RawMessage `json:"archived"`
		Slots    []struct {
			ID, Filament, Colour, Tray string
		} `json:"slots"`
	} `json:"printers"`
	Filaments []mcpRecord `json:"filaments"`
	Processes []mcpRecord `json:"processes"`
}

type mcpRecord struct {
	ID       string          `json:"id"`
	Name     string          `json:"name"`
	Product  string          `json:"product,omitempty"`
	Archived json.RawMessage `json:"archived,omitempty"`
}

func (a *mcpAPI) library() (*mcpLibrary, error) {
	var reply struct {
		Document mcpLibrary `json:"document"`
	}
	return &reply.Document, a.get("/api/v1/library", &reply)
}

func (a *mcpAPI) connection(name string) (*ConnectionView, error) {
	for attempt := 0; ; attempt++ {
		list, err := a.connections()
		if err != nil {
			return nil, err
		}
		conn, err := a.match(name, list)
		if err == nil && conn != nil || err != nil {
			return conn, err
		}
		if attempt > 0 {
			break
		}
		a.forget()
	}
	list, _ := a.connections()
	known := make([]string, 0, len(list))
	for _, c := range list {
		known = append(known, cmp.Or(c.Name, c.Printer))
	}
	next := "list_printers"
	if len(list) == 0 {
		next = "printer_manage action=discover, then action=save"
	}
	return nil, mcpMissing("printer_unknown", next, name, fmt.Sprintf("no connected printer matches %q", name), known)
}

func (a *mcpAPI) match(name string, list []ConnectionView) (*ConnectionView, error) {
	ids, names := make([]string, 0, len(list)), map[string]string{}
	a.names.mu.Lock()
	own := a.names.own
	a.names.mu.Unlock()
	for i, c := range list {
		if name != "" && (c.ID == name || c.Printer == name || strings.EqualFold(own[c.Printer], name)) {
			return &list[i], nil
		}
		if c.Printer != "" {
			ids = append(ids, c.Printer)
			names[c.Printer] = c.Name
		}
	}
	id, err := matchName("printer", name, ids, names, true)
	if err != nil {
		return nil, mcpNear(err, "printer_ambiguous", "use the printer id from list_printers")
	}
	at := slices.IndexFunc(list, func(c ConnectionView) bool { return c.Printer == id })
	if id == "" || at < 0 {
		return nil, nil
	}
	return &list[at], nil
}

func (a *mcpAPI) printer(name string) (string, error) {
	conn, err := a.connection(name)
	if err != nil {
		return "", err
	}
	if conn.Printer == "" {
		return "", mcpBad("printer_unassigned", "printer_manage action=adopt", "%s isn't assigned to a printer in the library yet", cmp.Or(conn.Name, conn.ID))
	}
	return conn.Printer, nil
}

func (a *mcpAPI) onPrinter(name, action string) (string, error) {
	id, err := a.printer(name)
	return "/api/v1/printer-connections/" + url.PathEscape(id) + action, err
}

var mcpAdvice = map[string]string{
	"unauthorized":                  "set PANCAKE_TOKEN, pass --token, or send Authorization: Bearer <token>",
	"scope_required":                "use a token with that scope; an admin can make one with tokens action=create",
	"printer_unknown":               "list_printers",
	"printer_isnt_connected_add":    "list_printers, or printer_manage action=save",
	"printer_network_off":           "settings action=update values={\"printer_network\":\"lan\"}",
	"job_unknown":                   "list_jobs",
	"expired":                       "slice_model again",
	"job_output_expired":            "slice_model again",
	"stress_file_missing":           "stress_inspect with the .frd file again",
	"stress_file_reference":         "stress_inspect gives the settings to slice with",
	"stress_file_unreadable":        "send a CalculiX .frd file with stress results",
	"profile_unresolved":            "list_profiles with a query to find the exact name",
	"slot_unpicked":                 "printer_ams action=slots, then pass slot",
	"method_unavailable":            "list_profiles kind=methods with this printer",
	"could_not_curve":               "slice_model with method=off, or another method from list_profiles kind=methods",
	"collision_refused":             "slice_model with a lower angle limit, or method=off",
	"file_missing":                  "send the model again",
	"control_unconfirmed":           "printer_status before sending it again",
	"tray_unconfirmed":              "printer_ams before sending it again",
	"macro_unknown":                 "printer_macro without name lists the macros",
	"printer_has_no_macros":         "printer_macro with gcode, or printer_credentials to talk to it directly",
	"printer_cant_skip_objects":     "printer_credentials to talk to it directly",
	"skip_object_unknown":           "printer_skip_objects without objects lists them",
	"skip_every_object":             "printer_control action=cancel",
	"hang_second_waiting_live":      "printer_status, then retry in a few seconds",
	"bed_not_cleared":               "camera_snapshot to check the plate, then pass bed_cleared=true",
	"library_invalid":               "library action=record shows the profile it names",
	"last_admin":                    "revoke the other tokens first",
	"print_mismatch":                "ask the user, then pass the problem text in accept, or in options.accept for send_job",
	"print_incompatible":            "slice_model for this printer",
	"printer_not_ready":             "printer_status",
	"revision_conflict":             "read it again and retry",
	"lease_held":                    "the project is open elsewhere; pass take_over=true after asking the user",
	"slot_mismatch":                 "printer_preflight, then pass options.trays or options.override",
	"slot_unassigned":               "printer_preflight, then pass options.trays",
	"slot_tray_empty":               "ask the user to load filament, or pass options.trays",
	"send_busy":                     "printer_status, or print_queue action=add",
	"send_credentials":              "printer_manage action=save with the new access code or key",
	"printer_discovery_off":         "settings action=update values={\"printer_discovery\":true}",
	"slow_down_too_many":            "wait a few seconds, then retry",
	"multi_plate_project_pick":      "slice_model again with plate_index",
	"bambu_controls_unprocessable":  "printer_status shows what this printer supports; otherwise printer_credentials",
	"bambu_controls_upstream":       "printer_credentials to talk to it directly",
	"setting_unknown":               "settings action=get lists the settings",
	"toolpath_preview_data_isnt":    "get_job, or slice_model again",
	"couldnt_find_slice_job":        "list_jobs",
	"first_token_local":             "create the first token on the server with pancakeslicer token create",
	"printer_doesnt_have_active":    "printer_credentials to talk to it directly",
	"printer_doesnt_have_network_2": "printer_credentials to talk to it directly",
}

func mcpAdvise(tool string, args mcpArgs, err error) error {
	p := *mcpProblemOf(err)
	if p.Next != "" {
		return &p
	}
	switch {
	case p.Code == "profile_unresolved" && len(p.Suggestions) > 0:
		p.Next = "call again with a name from suggestions"
	case p.Status == 401:
		p.Next = mcpAdvice["unauthorized"]
	case p.Status == 403 && strings.Contains(p.Message, "scope"):
		p.Next = mcpAdvice["scope_required"]
	case p.Status == 404 && p.Code == "not_found" && args.has("job_id"):
		p.Next = mcpAdvice["job_unknown"]
	case p.Status == 429:
		p.Next = mcpAdvice["slow_down_too_many"]
	case p.Status == 403 && strings.Contains(p.Message, "connections are disabled"):
		p.Next = mcpAdvice["printer_network_off"]
	default:
		p.Next = mcpAdvice[p.Code]
	}
	if p.Next == "" && p.Status >= 500 && !args.has("printer") {
		p.Next = "settings action=logs, or try again"
	}
	if p.Next == "" && args.has("printer") && (strings.HasPrefix(tool, "printer_") || strings.HasPrefix(tool, "camera_")) && tool != "printer_status" {
		p.Next = "printer_status, or printer_credentials to talk to it directly"
	}
	return &p
}

func mcpQuery(pairs ...string) string {
	q := url.Values{}
	for i := 0; i+1 < len(pairs); i += 2 {
		if pairs[i+1] != "" {
			q.Set(pairs[i], pairs[i+1])
		}
	}
	if len(q) == 0 {
		return ""
	}
	return "?" + q.Encode()
}

func mcpTogether(jobs ...func() error) error {
	errs := make([]error, len(jobs))
	var wg sync.WaitGroup
	for i, job := range jobs {
		wg.Add(1)
		go func() {
			defer wg.Done()
			errs[i] = job()
		}()
	}
	wg.Wait()
	return errors.Join(errs...)
}

type mcpHost struct {
	server  *Server
	handler http.Handler
	from    *http.Request
	token   *Token
}

var mcpCarried = []string{"Authorization", "Cookie", "X-Forwarded-For", "X-Forwarded-Proto", "X-Real-Ip", "Forwarded"}

type mcpStreamKey struct{}

func (h *mcpHost) RoundTrip(req *http.Request) (*http.Response, error) {
	ctx, cancel := context.WithCancel(req.Context())
	inner := req.WithContext(ctx)
	inner.RequestURI, inner.RemoteAddr, inner.Host, inner.TLS = req.URL.RequestURI(), h.from.RemoteAddr, h.from.Host, h.from.TLS
	inner.URL.Scheme, inner.URL.Host = "", ""
	if inner.Body == nil {
		inner.Body = http.NoBody
	}
	inner.Header = maps.Clone(req.Header)
	for _, name := range mcpCarried {
		inner.Header.Del(name)
		if v := h.from.Header.Values(name); len(v) > 0 {
			inner.Header[name] = v
		}
	}
	w := &mcpWriter{header: http.Header{}, ready: make(chan struct{})}
	reply := func(body io.ReadCloser) *http.Response {
		return &http.Response{StatusCode: cmp.Or(w.status, 200), Header: w.header, Body: body, Request: req, ContentLength: -1}
	}
	if req.Context().Value(mcpStreamKey{}) == nil {
		defer cancel()
		if err := h.serve(w, inner); err != nil {
			return nil, err
		}
		if err := req.Context().Err(); err != nil && w.buffer.Len() == 0 {
			return nil, err
		}
		return reply(io.NopCloser(&w.buffer)), nil
	}
	reader, writer := io.Pipe()
	w.pipe = writer
	go func() {
		err := h.serve(w, inner)
		w.begin(200)
		writer.CloseWithError(err)
	}()
	select {
	case <-w.ready:
	case <-ctx.Done():
		reader.Close()
		cancel()
		return nil, ctx.Err()
	}
	return reply(&mcpBody{reader, cancel}), nil
}

func (h *mcpHost) serve(w http.ResponseWriter, r *http.Request) (err error) {
	defer func() {
		if v := recover(); v != nil {
			err = fmt.Errorf("the service stopped answering: %v", v)
		}
	}()
	h.handler.ServeHTTP(w, r)
	return nil
}

type mcpBody struct {
	*io.PipeReader
	cancel context.CancelFunc
}

func (b *mcpBody) Close() error {
	b.cancel()
	return b.PipeReader.Close()
}

type mcpWriter struct {
	header http.Header
	status int
	buffer bytes.Buffer
	pipe   *io.PipeWriter
	ready  chan struct{}
	once   sync.Once
}

func (w *mcpWriter) begin(status int) {
	w.once.Do(func() {
		w.status = status
		close(w.ready)
	})
}

func (w *mcpWriter) Header() http.Header { return w.header }
func (w *mcpWriter) WriteHeader(status int) {
	if status >= 200 {
		w.begin(status)
	}
}
func (w *mcpWriter) Write(b []byte) (int, error) {
	w.begin(200)
	if w.pipe != nil {
		return w.pipe.Write(b)
	}
	return w.buffer.Write(b)
}
func (w *mcpWriter) Flush()                           {}
func (w *mcpWriter) SetReadDeadline(time.Time) error  { return nil }
func (w *mcpWriter) SetWriteDeadline(time.Time) error { return nil }

func (a *mcpAPI) stream(path string) (*http.Response, context.CancelFunc, error) {
	return a.streamed("GET", path, nil, nil)
}

func (a *mcpAPI) streamed(method, path string, body any, headers map[string]string) (*http.Response, context.CancelFunc, error) {
	ctx, cancel := context.WithCancel(context.WithValue(a.ctx, mcpStreamKey{}, true))
	b := *a
	b.ctx = ctx
	resp, err := b.open(method, path, body, headers)
	if err != nil {
		cancel()
		return nil, nil, err
	}
	return resp, func() {
		cancel()
		resp.Body.Close()
	}, nil
}
