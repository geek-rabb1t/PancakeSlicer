package main

import (
	"cmp"
	"context"
	"encoding/json"
	"fmt"
	"math"
	"net/http"
	"slices"
	"strconv"
	"strings"
	"sync"
	"time"

	"github.com/OrcaSlicer/OrcaSlicer/server/resolve"
)

type printProblem struct {
	Code  string `json:"code"`
	Text  string `json:"text"`
	Block bool   `json:"block,omitempty"`
}

type feedSlot struct {
	Key   string `json:"key"`
	Label string `json:"label"`
	Type  string `json:"type"`
	Color string `json:"color"`
}

type matchedSlot struct {
	Filament int       `json:"filament"`
	Type     string    `json:"type"`
	Color    string    `json:"color,omitempty"`
	Tray     *feedSlot `json:"tray,omitempty"`
	Matched  bool      `json:"matched"`
	Slot     string    `json:"slot,omitempty"`
}

type printMatch struct {
	Printer    string         `json:"printer"`
	Name       string         `json:"name"`
	State      string         `json:"state"`
	Idle       bool           `json:"idle"`
	Compatible bool           `json:"compatible"`
	Problems   []printProblem `json:"problems"`
	Slots      []matchedSlot  `json:"slots"`
	Trays      []feedSlot     `json:"trays"`
	Reports    bool           `json:"reports_filament"`
	Fixed      bool           `json:"fixed_slots,omitempty"`
	Remaining  *int           `json:"remaining_s,omitempty"`
}

type printMatches struct {
	Printers []printMatch `json:"printers"`
}

func (m *printMatch) problem(code string, block bool, format string, args ...any) {
	m.Problems = append(m.Problems, printProblem{code, fmt.Sprintf(format, args...), block})
}

func (m *printMatch) has(code string) bool {
	return slices.ContainsFunc(m.Problems, func(p printProblem) bool { return p.Code == code })
}

type printTarget struct {
	cfg       *PrinterConfig
	name      string
	model     string
	nozzles   []printNozzle
	bed       []float64
	status    PrinterStatus
	state     string
	idle      bool
	slots     []feedSlot
	reports   bool
	remaining *int
}

type feedRead struct {
	mu      sync.Mutex
	at      time.Time
	slots   []feedSlot
	reports bool
}

const feedReadAge = 30 * time.Second

func (s *Server) readFeed(ctx context.Context, p *PrinterConfig, status PrinterStatus) ([]feedSlot, bool) {
	caps := p.capabilities()
	if caps.ams {
		units := map[int]bool{}
		for _, t := range status.Trays {
			if t.Kind != "external" && t.Kind != "ams-ht" {
				units[t.AMS] = true
			}
		}
		slots := []feedSlot{}
		for _, t := range status.Trays {
			slots = append(slots, feedSlot{slotID(t), slotLabel(t, len(units)), t.Type, t.Color})
		}
		return slots, status.Trays != nil
	}
	if !status.Online || !(caps.cfs && status.CFSSlots > 0 || caps.ifs) {
		return nil, false
	}
	secret := ""
	if caps.ifs {
		var err error
		if secret, err = p.secret(); err != nil || !flashforgeAPI(p, secret) {
			return nil, false
		}
	}
	entry, _ := s.sends.feeds.LoadOrStore(p, &feedRead{})
	read := entry.(*feedRead)
	read.mu.Lock()
	defer read.mu.Unlock()
	if time.Since(read.at) < feedReadAge {
		return read.slots, read.reports
	}
	ctx, cancel := context.WithTimeout(ctx, 5*time.Second)
	defer cancel()
	slots := []feedSlot{}
	if caps.cfs {
		loaded, err := readCrealityCFS(ctx, p)
		if err != nil {
			slots = nil
		}
		for _, t := range loaded {
			slots = append(slots, feedSlot{strconv.Itoa((t.Box-1)*4 + t.Slot), fmt.Sprintf("CFS %d%c", t.Box, 'A'+t.Slot-1), t.Type, t.Colour})
		}
	} else {
		loaded, err := readFlashforgeSlots(ctx, p, secret)
		if err != nil || len(loaded) == 0 {
			slots = nil
		}
		for _, t := range loaded {
			slot := feedSlot{Key: strconv.Itoa(t.id), Label: fmt.Sprintf("Slot %d", t.id)}
			if t.loaded {
				slot.Type, slot.Color = strings.TrimSpace(t.material), t.color
			}
			slots = append(slots, slot)
		}
	}
	read.at, read.slots, read.reports = time.Now(), slots, slots != nil
	return read.slots, read.reports
}

func readFlashforgeSlots(ctx context.Context, p *PrinterConfig, secret string) ([]flashforgeSlot, error) {
	client, base, err := flashforgeClient(ctx, p)
	if err != nil {
		return nil, err
	}
	detail, _ := json.Marshal(map[string]string{"serialNumber": p.Serial, "checkCode": secret})
	req, err := http.NewRequestWithContext(ctx, "POST", base+"/detail", strings.NewReader(string(detail)))
	if err != nil {
		return nil, err
	}
	req.Header.Set("Content-Type", "application/json")
	resp, err := client.Do(req)
	if err != nil {
		return nil, netError(err, "the printer")
	}
	defer resp.Body.Close()
	raw, err := flashforgeBody(resp)
	return flashforgeSlots(raw), err
}

func (m *SendManager) readiness(p *PrinterConfig, st PrinterStatus, known bool) (string, bool) {
	m.mu.Lock()
	sending := m.busy[p.Printer]
	m.mu.Unlock()
	switch {
	case sending:
		return "sending", false
	case !known:
		return "connecting", false
	case !st.Online:
		return cmpOr(map[string]string{"connecting": "connecting"}[st.State], "offline"), false
	case slices.Contains([]string{"idle", "finished", "failed", "unknown"}, st.State):
		if m.history.starting(p.Printer) {
			return "starting", false
		}
		return st.State, true
	}
	return st.State, false
}

func (s *Server) printTarget(ctx context.Context, p *PrinterConfig, lib *resolve.Library, recs ...*printRecord) printTarget {
	status, known := s.sends.hub.current(p.Printer)
	t := printTarget{cfg: p, name: p.Name, status: status, remaining: status.Remaining}
	t.state, t.idle = s.sends.readiness(p, status, known)
	if record := lib.Printers[p.Printer]; record != nil {
		t.name, t.model = record.Name, record.Model
		for i, n := range record.Nozzles {
			t.nozzles = append(t.nozzles, printNozzle{i, n.Diameter})
		}
		if values, err := s.catalog.Profile(lib, record.ID, resolve.Ask{Type: "machine", ID: record.ID}); err == nil {
			t.bed = areaSize(resolve.ConfigList(values.Values["printable_area"]))
		}
	}
	if status.Online && len(status.Nozzles) > 0 {
		t.nozzles = nil
		for _, n := range status.Nozzles {
			if !n.Abnormal && !n.Rack {
				t.nozzles = append(t.nozzles, printNozzle{n.Extruder, n.Diameter})
			}
		}
	}
	if slices.ContainsFunc(recs, t.fits) {
		t.slots, t.reports = s.readFeed(ctx, p, status)
	}
	return t
}

func samePrinterModel(sliced, target string) bool {
	return sliced == "" || target == "" || strings.EqualFold(sliced, target)
}

func (s *Server) slicedModel(j *Job, lib *resolve.Library) string {
	if j.print != nil && j.print.Model != "" {
		return j.print.Model
	}
	if req := j.Request.Library; req != nil && lib != nil && lib.Printers[req.Printer] != nil && lib.Printers[req.Printer].Model != "" {
		return lib.Printers[req.Printer].Model
	}
	if sliced, _ := variantOf(s.catalog, j.Request.Printer); sliced != nil {
		return sliced.ID
	}
	return ""
}

func (s *Server) refuseOtherModel(w http.ResponseWriter, j *Job, p *PrinterConfig) bool {
	lib, err := s.libraryDocument()
	if err != nil {
		libraryFailure(w, 503, "library_unavailable", "Profiles could not be read.", "retry_storage", 0)
		return true
	}
	sliced := s.slicedModel(j, lib)
	target := lib.Printers[p.Printer]
	if target == nil || samePrinterModel(sliced, target.Model) {
		return false
	}
	fail(w, 409, "sliced_for_other_printer", sliced, cmpOr(p.Name, target.Name), target.Model)
	return true
}

func (t printTarget) fits(rec *printRecord) bool {
	return rec.Output == t.cfg.capabilities().output && samePrinterModel(rec.Model, t.model)
}

func (s *Server) printTargets(ctx context.Context, lib *resolve.Library, recs ...*printRecord) []printTarget {
	conns := []*PrinterConfig{}
	for _, p := range s.sends.connections() {
		if p.Printer != "" && !p.capabilities().external {
			conns = append(conns, p)
		}
	}
	out := make([]printTarget, len(conns))
	var wg sync.WaitGroup
	for i, p := range conns {
		wg.Add(1)
		go func() {
			defer wg.Done()
			out[i] = s.printTarget(ctx, p, lib, recs...)
		}()
	}
	wg.Wait()
	return out
}

func trimNumber(v float64) string {
	return strconv.FormatFloat(math.Round(v*100)/100, 'f', -1, 64)
}

func uniqueTypes(list []string) string {
	out := []string{}
	for _, kind := range list {
		kind = strings.TrimSpace(kind)
		if kind != "" && !slices.ContainsFunc(out, func(x string) bool { return strings.EqualFold(x, kind) }) {
			out = append(out, kind)
		}
	}
	return strings.Join(out, ", ")
}

func (t printTarget) match(lib *resolve.Library, rec *printRecord, picks map[int]string) printMatch {
	caps := t.cfg.capabilities()
	m := printMatch{Printer: t.cfg.Printer, Name: t.name, State: t.state, Idle: t.idle, Problems: []printProblem{}, Slots: []matchedSlot{}, Trays: t.slots, Reports: t.reports, Fixed: caps.cfs, Remaining: t.remaining}
	if m.Trays == nil {
		m.Trays = []feedSlot{}
	}
	if rec.Fault != "" {
		m.problem("gcode", rec.Broken, "%s", rec.Fault)
	}
	if !samePrinterModel(rec.Model, t.model) {
		m.problem("printer", true, "Printer mismatch: sliced for %s, this is %s", rec.Model, t.model)
		return m
	}
	if rec.Output != caps.output {
		m.problem("file", true, "File mismatch: %s takes .%s files, this is .%s", t.name, caps.output, rec.Output)
		return m
	}
	if rec.Model == "" {
		m.problem("printer", false, "This file doesn't say which printer it was sliced for")
	}
	for _, want := range rec.Nozzles {
		installed := []string{}
		fits := false
		for _, n := range t.nozzles {
			if n.Extruder == want.Extruder {
				fits = fits || math.Abs(n.Diameter-want.Diameter) < 1e-3
				if text := trimNumber(n.Diameter); !slices.Contains(installed, text) {
					installed = append(installed, text)
				}
			}
		}
		if len(installed) > 0 && !fits && !m.has("nozzle") {
			m.problem("nozzle", caps.ams, "Nozzle mismatch: sliced for %s mm, printer has %s mm", trimNumber(want.Diameter), strings.Join(installed, " and "))
		}
	}
	if len(rec.Bed) == 2 && len(t.bed) == 2 && (t.bed[0] < rec.Bed[0]-0.5 || t.bed[1] < rec.Bed[1]-0.5) {
		m.problem("bed", true, "Bed mismatch: sliced for %s × %s mm, printer has %s × %s mm", trimNumber(rec.Bed[0]), trimNumber(rec.Bed[1]), trimNumber(t.bed[0]), trimNumber(t.bed[1]))
	}
	t.matchFilament(&m, lib, rec, picks)
	m.Compatible = !slices.ContainsFunc(m.Problems, func(p printProblem) bool { return p.Code != "gcode" })
	return m
}

func (t printTarget) matchFilament(m *printMatch, lib *resolve.Library, rec *printRecord, picks map[int]string) {
	caps := t.cfg.capabilities()
	for _, f := range rec.Materials {
		m.Slots = append(m.Slots, matchedSlot{Filament: f.Filament, Type: f.Type, Color: f.Color})
	}
	if !t.reports {
		return
	}
	find := func(key string) *feedSlot {
		if i := slices.IndexFunc(t.slots, func(s feedSlot) bool { return s.Key == key }); i >= 0 {
			return &t.slots[i]
		}
		return nil
	}
	var plan sendPlan
	switch {
	case caps.ams:
		if rec.Mapping == nil {
			return
		}
		plan = sendPlanOf(lib, rec.Library, rec.Mapping, t.cfg.Printer, t.status.Trays, picks)
	default:
		plan = feedPlan(rec, t.slots, picks, caps.cfs)
	}
	missing, loaded, moved, wanted, empty := []string{}, []string{}, "", map[string]int{}, false
	for i := range m.Slots {
		slot := &m.Slots[i]
		wanted[strings.ToUpper(slot.Type)]++
		at := slices.IndexFunc(plan.Slots, func(row sendSlot) bool { return row.Filament == slot.Filament })
		if at < 0 {
			continue
		}
		row := plan.Slots[at]
		slot.Slot, slot.Matched = row.Slot, row.State == "confirmed"
		if row.tray != nil {
			slot.Tray = find(row.Tray)
		}
		if slot.Matched {
			continue
		}
		missing = append(missing, slot.Type)
		if slot.Tray != nil && slot.Tray.Type != "" {
			loaded = append(loaded, slot.Tray.Type)
		} else {
			empty = true
		}
		if caps.cfs && moved == "" {
			if near := nearestSlot(t.slots, slot.Type, slot.Color); near != nil {
				box, letter := (slot.Filament-1)/4+1, 'A'+(slot.Filament-1)%4
				moved = fmt.Sprintf("Slot mismatch: filament %d prints from CFS %d%c, %s is in %s", slot.Filament, box, letter, slot.Type, near.Label)
			}
		}
	}
	if len(missing) > 0 {
		have, all := map[string]int{}, []string{}
		for _, tray := range t.slots {
			have[strings.ToUpper(tray.Type)]++
			all = append(all, tray.Type)
		}
		kind, block := strings.ToUpper(missing[0]), empty && caps.ams
		switch {
		case moved != "":
			m.problem("material", false, "%s", moved)
		case have[kind] > 0 && wanted[kind] > have[kind]:
			m.problem("material", block, "Material mismatch: %d %s spools sliced, %d loaded", wanted[kind], missing[0], have[kind])
		case have[kind] > 0:
			m.problem("material", block, "Slot mismatch: no free %s slot feeds the nozzle this was sliced for", missing[0])
		default:
			m.problem("material", block, "Material mismatch: %s sliced, %s loaded", cmp.Or(uniqueTypes(missing), "unknown material"), cmp.Or(uniqueTypes(loaded), uniqueTypes(all), "nothing"))
		}
	}
	if caps.ams && !m.has("nozzle") && !m.has("material") {
		ids := make([]int, len(plan.Slots))
		for i, row := range plan.Slots {
			if ids[i] = -1; row.tray != nil {
				ids[i] = row.tray.ID
			}
		}
		if err := checkSendTopology(rec.Mapping, nil, t.status, ids, t.name); err != nil {
			m.problem("topology", true, "%s", err.Error())
		}
	}
}

func nearestSlot(slots []feedSlot, kind, color string) *feedSlot {
	var best *feedSlot
	for i := range slots {
		if sameMaterial(slots[i].Type, kind) && (best == nil || colorDistance(slots[i].Color, color) < colorDistance(best.Color, color)) {
			best = &slots[i]
		}
	}
	return best
}

func feedPlan(rec *printRecord, slots []feedSlot, picks map[int]string, fixed bool) sendPlan {
	trays := []AMSTray{}
	for _, s := range slots {
		id, _ := strconv.Atoi(s.Key)
		trays = append(trays, AMSTray{ID: id, AMS: 0, Slot: id, Type: s.Type, Color: s.Color})
	}
	plan := sendPlan{}
	for _, f := range rec.Materials {
		row := sendSlot{Filament: f.Filament, Slot: strconv.Itoa(f.Filament), Used: true, State: "unassigned", Expected: sendMaterial{f.Type, f.Color}, nozzle: -1, auto: true}
		want := picks[f.Filament]
		if fixed {
			want = strconv.Itoa(f.Filament)
		}
		for k := range trays {
			if want != "" && strconv.Itoa(trays[k].ID) == want {
				row.use(&trays[k])
				row.auto = false
			}
		}
		row.auto = row.auto && !fixed
		plan.Slots = append(plan.Slots, row)
	}
	plan.match(trays)
	for i := range plan.Slots {
		if t := plan.Slots[i].tray; t != nil {
			plan.Slots[i].Tray = strconv.Itoa(t.ID)
		}
	}
	return plan
}

func (s *Server) matchPrinters(ctx context.Context, rec *printRecord, picked string, picks map[int]string) ([]printMatch, error) {
	lib, err := s.libraryDocument()
	if err != nil {
		return nil, err
	}
	out := []printMatch{}
	for _, t := range s.printTargets(ctx, lib, rec) {
		mine := picks
		if t.cfg.Printer != picked {
			mine = nil
		}
		out = append(out, t.match(lib, rec, mine))
	}
	sortMatches(out)
	return out, nil
}

func (m printMatch) blocked() bool {
	return slices.ContainsFunc(m.Problems, func(p printProblem) bool { return p.Block })
}

func sortMatches(list []printMatch) {
	rank := func(m printMatch) int {
		switch {
		case m.Compatible && m.Idle:
			return 0
		case m.blocked():
			return 5
		case m.State == "offline" || m.State == "connecting":
			return 4
		case m.Compatible:
			return 1
		case m.Idle:
			return 2
		}
		return 3
	}
	slices.SortStableFunc(list, func(a, b printMatch) int {
		left := func(m printMatch) int {
			if m.Remaining == nil {
				return 0
			}
			return *m.Remaining
		}
		return cmp.Or(cmp.Compare(rank(a), rank(b)), cmp.Compare(left(a), left(b)), strings.Compare(strings.ToLower(a.Name), strings.ToLower(b.Name)))
	})
}

func trayPicks(text string) map[int]string {
	picks := map[int]string{}
	for _, pick := range strings.Split(text, ",") {
		filament, tray, _ := strings.Cut(pick, ":")
		if n, err := strconv.Atoi(filament); err == nil && tray != "" {
			picks[n] = tray
		}
	}
	return picks
}

func (s *Server) writeMatches(w http.ResponseWriter, r *http.Request, rec *printRecord) {
	defer s.sends.hub.subscribe()()
	picks := trayPicks(r.URL.Query().Get("trays"))
	matches, err := s.matchPrinters(r.Context(), rec, r.URL.Query().Get("printer"), picks)
	if err != nil {
		libraryFailure(w, 503, "library_unavailable", "Profiles could not be read.", "retry_storage", 0)
		return
	}
	writeJSON(w, 200, printMatches{matches})
}

func (s *Server) jobPrinters(w http.ResponseWriter, r *http.Request) {
	j := s.job(w, r)
	if j == nil {
		return
	}
	if !s.printableJob(w, r, j) {
		return
	}
	rec, err := s.printRecord(j)
	if err != nil {
		fail(w, 422, "print_unreadable", err.Error())
		return
	}
	s.writeMatches(w, r, rec)
}

func (s *Server) printableJob(w http.ResponseWriter, r *http.Request, j *Job) bool {
	if j.AwaitFinished(r.Context()) != StateDone || j.Request.Orient || j.Request.Output != "gcode" && j.Request.Output != "gcode.3mf" {
		fail(w, 409, "wait_slicing_finish_before")
		return false
	}
	if refusal := j.curveRefusal(); refusal != "" {
		writeJSON(w, 409, map[string]string{"error": refusal, "code": "could_not_curve"})
		return false
	}
	return true
}

func (s *Server) printPrinters(w http.ResponseWriter, r *http.Request) {
	rec := s.sends.archive.get(r.PathValue("id"))
	if rec == nil {
		fail(w, 404, "print_not_archived")
		return
	}
	s.writeMatches(w, r, rec)
}
