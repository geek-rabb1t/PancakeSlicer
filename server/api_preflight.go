package main

import (
	"bytes"
	"encoding/json"
	"fmt"
	"net/http"
	"slices"
	"strings"
	"time"
)

type captured struct {
	header http.Header
	status int
	body   bytes.Buffer
}

func (c *captured) Header() http.Header { return c.header }
func (c *captured) WriteHeader(status int) {
	if c.status == 0 {
		c.status = status
	}
}
func (c *captured) Write(b []byte) (int, error) {
	c.WriteHeader(200)
	return c.body.Write(b)
}

func (c *captured) failure() failure {
	var out failure
	_ = json.Unmarshal(c.body.Bytes(), &out)
	return out
}

type preflightCheck struct {
	ID      string `json:"id" doc:"slice, printer, idle, bed, model, nozzle, bed_size, filament, gcode, file, clearance, hotspots or warnings"`
	Status  string `json:"status" doc:"pass, warn, fail or unknown"`
	Message string `json:"message"`
	Code    string `json:"code,omitempty"`
	Step    string `json:"step,omitempty"`
}

type preflightReport struct {
	DryRun    bool             `json:"dry_run"`
	Job       string           `json:"job"`
	Printer   string           `json:"printer"`
	Name      string           `json:"name"`
	Start     bool             `json:"start" doc:"Whether the real send would also start the print"`
	Verdict   string           `json:"verdict" doc:"ready, review (it would go through, but read the warnings) or blocked"`
	Ready     bool             `json:"ready" doc:"The real send would be accepted now"`
	Checks    []preflightCheck `json:"checks"`
	State     string           `json:"printer_state"`
	Attention []PrinterMessage `json:"attention"`
	Match     *printMatch      `json:"match,omitempty" doc:"Nozzle, bed and filament comparison, with the tray chosen for each filament"`
	Plan      *sendPlan        `json:"plan,omitempty" doc:"AMS tray assignment the real send would use"`
	Filename  string           `json:"filename,omitempty"`
	Bytes     int64            `json:"bytes,omitempty"`
	TimeS     float64          `json:"time_s,omitempty"`
	Grams     float64          `json:"filament_g,omitempty"`
	Layers    int              `json:"layers,omitempty"`
	Queued    int              `json:"queued" doc:"Prints already waiting for this printer"`
	Send      sendBody         `json:"send" doc:"Body for POST /slices/{id}/send that does what this report describes"`
}

func (p *preflightReport) add(id, status, message string) *preflightCheck {
	p.Checks = append(p.Checks, preflightCheck{ID: id, Status: status, Message: message})
	return &p.Checks[len(p.Checks)-1]
}

func (s *Server) preflight(w http.ResponseWriter, r *http.Request, j *Job, body sendBody) *preflightReport {
	p := s.sends.printer(body.Printer)
	if p == nil {
		s.noPrinter(w, body.Printer, "printer_isnt_connected_add")
		return nil
	}
	start := body.Start == nil || *body.Start
	body.DryRun = false
	out := &preflightReport{DryRun: true, Job: j.ID, Printer: p.Printer, Name: p.Name, Start: start, Checks: []preflightCheck{}, Attention: []PrinterMessage{}, Send: body}
	defer s.sends.hub.subscribe()()
	caps := p.capabilities()
	status, known := PrinterStatus{}, false
	if !caps.external {
		status, known = s.sends.hub.watched(r.Context(), p.Printer, 10*time.Second, func(st PrinterStatus) bool {
			return st.Online && (!caps.ams || st.Trays != nil) || !st.Online && st.State != "connecting"
		})
	}
	state, idle := s.sends.readiness(p, status, known)
	out.State = state
	out.Attention = append(out.Attention, status.Messages...)

	shadow := &captured{header: http.Header{}}
	finished := j.State() == StateDone
	var ready *readySend
	if finished {
		ready = s.prepareSend(shadow, r, j, body)
		out.add("slice", "pass", "The slice is finished.")
	} else {
		out.add("slice", "fail", "The slice isn't finished ("+string(j.State())+").")
	}
	switch {
	case caps.external:
		out.add("printer", "fail", p.capabilities().label+" isn't a network connection.")
	case status.Online:
		out.add("printer", "pass", p.Name+" is online.")
	case start || caps.ams:
		out.add("printer", "fail", p.Name+" is "+state+". "+status.Detail)
	default:
		out.add("printer", "warn", p.Name+" is "+state+". "+status.Detail)
	}
	if status.Online {
		switch {
		case !start && state != "sending":
			out.add("idle", "pass", "Uploading only, so the printer can be busy.")
		case !idle:
			out.add("idle", "fail", p.Name+" is "+state+".")
		case status.ErrorCode != 0:
			out.add("idle", "warn", p.Name+" is idle but shows an error.")
		default:
			out.add("idle", "pass", p.Name+" is idle.")
		}
		if start && (status.State == "finished" || status.State == "failed") {
			out.add("bed", "warn", "The last print may still be on the bed. Check a camera or ask someone before starting.")
		}
	}
	if finished {
		s.preflightMatch(r, out, j, p, body)
		s.preflightSlice(out, j)
	}
	if finished && ready == nil {
		refusal := shadow.failure()
		at := slices.IndexFunc(out.Checks, func(c preflightCheck) bool { return c.ID == "gcode" && c.Message == refusal.Error })
		if at < 0 {
			out.add("file", "fail", refusal.Error)
			at = len(out.Checks) - 1
		}
		out.Checks[at].Code, out.Checks[at].Step = refusal.Code, refusal.Step
		var detail struct {
			Plan *sendPlan `json:"plan"`
		}
		if json.Unmarshal(shadow.body.Bytes(), &detail) == nil {
			out.Plan = detail.Plan
		}
	} else if finished {
		out.Filename, out.Plan = ready.filename, ready.plan
		if size, err := storedSize(j.OutputPath(j.Request.Output)); err != nil {
			out.add("file", "fail", "The sliced file has expired. Slice again.")
		} else {
			out.Bytes = size
			out.add("file", "pass", fmt.Sprintf("%s is ready to send (%.1f MB).", ready.filename, float64(size)/(1<<20)))
		}
	}
	for _, item := range s.sends.queue.list() {
		if item.Printer == p.Printer {
			out.Queued++
		}
	}
	out.Verdict = "ready"
	for _, check := range out.Checks {
		if check.Status == "fail" {
			out.Verdict = "blocked"
			break
		}
		if check.Status != "pass" {
			out.Verdict = "review"
		}
	}
	out.Ready = out.Verdict != "blocked"
	return out
}

func (s *Server) preflightMatch(r *http.Request, out *preflightReport, j *Job, p *PrinterConfig, body sendBody) {
	rec, err := s.printRecord(j)
	lib, lerr := s.libraryDocument()
	if err != nil || lerr != nil {
		out.add("model", "unknown", "Couldn't read what this file was sliced for.")
		return
	}
	match := s.printTarget(r.Context(), p, lib, rec).match(lib, rec, body.Trays)
	out.Match, out.TimeS, out.Grams = &match, rec.TimeS, rec.Grams
	found := map[string]printProblem{}
	for _, problem := range match.Problems {
		id := map[string]string{"printer": "model", "bed": "bed_size", "material": "filament", "topology": "filament"}[problem.Code]
		found[cmpOr(id, problem.Code)] = problem
	}
	if rec.Fault != "" {
		out.add("gcode", map[bool]string{true: "warn", false: "fail"}[rec.sendable(body.Accept)], rec.Fault)
	}
	blocked := found["model"].Block || found["file"].Block
	passed := []struct{ id, message string }{{"model", "Sliced for " + cmpOr(rec.Model, "an unnamed printer") + "."}, {"nozzle", "The nozzle size matches."}, {"bed_size", "The bed is big enough."}}
	for _, check := range passed {
		if problem, bad := found[check.id]; bad {
			out.add(check.id, map[bool]string{true: "fail", false: "warn"}[problem.Block], problem.Text)
		} else if !blocked {
			out.add(check.id, "pass", check.message)
		}
	}
	if blocked {
		return
	}
	switch problem, bad := found["filament"]; {
	case bad:
		out.add("filament", map[bool]string{true: "fail", false: "warn"}[problem.Block], problem.Text)
	case match.Reports:
		loaded := []string{}
		for _, slot := range match.Slots {
			if slot.Tray != nil {
				loaded = append(loaded, fmt.Sprintf("filament %d (%s) from %s", slot.Filament, slot.Type, slot.Tray.Label))
			}
		}
		out.add("filament", "pass", "Filament matches: "+strings.Join(loaded, ", ")+".")
	default:
		types := []string{}
		for _, m := range rec.Materials {
			types = append(types, m.Type)
		}
		out.add("filament", "unknown", "This printer doesn't report what's loaded. The file needs "+cmpOr(uniqueTypes(types), "an unnamed filament")+".")
	}
}

func (s *Server) preflightSlice(out *preflightReport, j *Job) {
	report, err := s.inspectJob(j)
	if err != nil {
		out.add("hotspots", "unknown", "There's no toolpath data to check for overhangs or loose islands.")
		return
	}
	out.Layers = report.Summary.Layers
	if report.Nonplanar.Hits > 0 {
		out.add("clearance", "warn", fmt.Sprintf("The nozzle or head touches the print in %d moves.", report.Nonplanar.Hits))
	}
	for _, check := range report.Checks {
		if check.Status != "pass" {
			out.add("hotspots", "warn", check.Message).Code = check.ID
		}
	}
	for _, warning := range report.Warnings {
		out.add("warnings", "warn", warning)
	}
}

func (s *Server) writePreflight(w http.ResponseWriter, r *http.Request, j *Job, body sendBody) {
	if out := s.preflight(w, r, j, body); out != nil {
		w.Header().Set("Cache-Control", "no-store")
		writeJSON(w, 200, out)
	}
}

func (s *Server) getPreflight(w http.ResponseWriter, r *http.Request) {
	j := s.job(w, r)
	if j == nil {
		return
	}
	if !s.sends.enabled() {
		fail(w, 403, "printer_network_connections_disabled")
		return
	}
	q := r.URL.Query()
	if q.Get("printer") == "" {
		fail(w, 400, "preflight_printer")
		return
	}
	body := sendBody{Printer: q.Get("printer"), Trays: trayPicks(q.Get("trays"))}
	if q.Get("start") == "0" || q.Get("start") == "false" {
		body.Start = ptr(false)
	}
	s.writePreflight(w, r, j, body)
}
