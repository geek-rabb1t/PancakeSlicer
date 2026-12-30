package cli

import (
	"bufio"
	"cmp"
	"encoding/json"
	"errors"
	"fmt"
	"io"
	"net/url"
	"os"
	"path/filepath"
	"regexp"
	"slices"
	"strconv"
	"strings"
	"sync"
	"time"
)

type sliceView struct {
	ID        string   `json:"id"`
	State     string   `json:"state"`
	Stage     string   `json:"stage"`
	Progress  *float64 `json:"progress"`
	Error     string   `json:"error"`
	ErrorCode string   `json:"error_code"`
	Filename  string   `json:"filename"`
}

type transfer struct {
	ID       string `json:"id"`
	Job      string `json:"job"`
	State    string `json:"state"`
	Filename string `json:"filename"`
	Message  string `json:"message"`
	Error    string `json:"error"`
}

var (
	jobID      = regexp.MustCompile(`^[0-9a-f]{32}$`)
	fileDigest = regexp.MustCompile(`^[0-9a-f]{64}$`)
)

func finished(state string) bool {
	return slices.Contains([]string{"done", "failed", "cancelled", "interrupted", "stale"}, state)
}

func (c *call) profile(name, path string) (any, error) {
	if path == "" {
		if name == "" {
			return nil, nil
		}
		return name, nil
	}
	if name != "" {
		return nil, usage("pick either a named profile or a profile file, not both")
	}
	raw, err := os.ReadFile(path)
	if err != nil {
		return nil, err
	}
	var inline map[string]json.RawMessage
	if json.Unmarshal(raw, &inline) != nil || inline == nil {
		return nil, usage("%s doesn't look like a profile JSON object", path)
	}
	return inline, nil
}

func (c *call) spec() (map[string]any, error) {
	spec := map[string]any{}
	raw, err := c.readData(c.str("spec"))
	if err != nil {
		return nil, err
	}
	if raw != nil && (json.Unmarshal(raw, &spec) != nil || spec == nil) {
		return nil, usage("--spec needs a JSON object")
	}
	for _, kind := range []string{"printer", "process"} {
		ref, err := c.profile(c.str(kind), c.str(kind+"-profile"))
		if err != nil {
			return nil, err
		}
		if ref != nil {
			spec[kind] = ref
		}
	}
	names, files := c.list("filament"), c.list("filament-profile")
	if len(names) > 0 && len(files) > 0 {
		return nil, usage("use --filament or --filament-profile, not both")
	}
	filaments := []any{}
	for _, name := range names {
		filaments = append(filaments, name)
	}
	for _, path := range files {
		ref, err := c.profile("", path)
		if err != nil {
			return nil, err
		}
		filaments = append(filaments, ref)
	}
	if len(filaments) == 1 && filaments[0] == "loaded" {
		spec["filaments"] = "loaded"
	} else if len(filaments) > 0 {
		spec["filaments"] = filaments
	}
	for flag, key := range map[string]string{"method": "method", "output": "output", "name": "filename", "priority": "priority"} {
		if v := c.str(flag); v != "" {
			spec[key] = v
		}
	}
	for flag, key := range map[string]string{"arrange": "arrange", "orient": "orient", "low-memory": "low_memory", "stiffness": "stiffness", "flat": "force_planar", "mixed-temperatures": "allow_mixed_temperatures"} {
		if c.on(flag) {
			spec[key] = true
		}
	}
	if v := c.list("slot"); len(v) > 0 {
		spec["slots"] = v
	}
	if v := c.list("event"); len(v) > 0 {
		spec["events"] = v
	}
	if c.has("plate-index") {
		spec["plate_index"] = c.num("plate-index")
	}
	if set := c.list("set"); len(set) > 0 {
		settings, _ := spec["settings"].(map[string]any)
		if settings == nil {
			settings = map[string]any{}
		}
		for _, value := range set {
			key, text, ok := strings.Cut(value, "=")
			if !ok || key == "" {
				return nil, usage("--set takes key=value")
			}
			settings[key] = text
		}
		spec["settings"] = settings
	}
	return spec, nil
}

func (c *call) attach(spec map[string]any) error {
	files, _ := spec["files"].([]any)
	for _, path := range c.args {
		if u, err := url.Parse(path); err == nil && (u.Scheme == "http" || u.Scheme == "https") {
			files = append(files, map[string]string{"url": path})
			continue
		}
		if c.dry {
			if _, err := os.Stat(path); err != nil {
				return err
			}
			files = append(files, map[string]string{"name": filepath.Base(path)})
			continue
		}
		file, err := c.Upload(path)
		if err != nil {
			return err
		}
		files = append(files, file)
	}
	if len(files) > 0 {
		spec["files"] = files
	}
	return nil
}

func (c *call) submit(path string, spec map[string]any) (sliceView, json.RawMessage, error) {
	var view sliceView
	var raw json.RawMessage
	_, err := c.Do("POST", path+"?request=0", spec, map[string]string{"Idempotency-Key": "cli-" + randomID(), "Prefer": "wait=1"}, &raw)
	if err == nil {
		err = json.Unmarshal(raw, &view)
	}
	return view, raw, err
}

func (c *call) await(view sliceView, raw json.RawMessage) (sliceView, json.RawMessage, error) {
	last, misses := "", 0
	for !finished(view.State) {
		now := cmp.Or(view.Stage, view.State)
		if view.Progress != nil {
			now += fmt.Sprintf(" %.0f%%", *view.Progress)
		}
		if now != last {
			c.note("%s", now)
			last = now
		}
		var next json.RawMessage
		_, err := c.Do("GET", "/api/v1/slices/"+view.ID+"?request=0", nil, map[string]string{"Prefer": "wait=20"}, &next)
		var e *Error
		if errors.As(err, &e) && e.Exit == ExitUnreachable && e.Status == 0 && misses < 5 {
			misses++
			select {
			case <-c.Ctx.Done():
			case <-time.After(2 * time.Second):
			}
			continue
		}
		if err != nil {
			return view, raw, err
		}
		misses, raw, view = 0, next, sliceView{}
		if err := json.Unmarshal(raw, &view); err != nil {
			return view, raw, err
		}
	}
	if view.State == "done" {
		return view, raw, nil
	}
	exit := ExitFailed
	if view.ErrorCode == "could_not_curve" || view.ErrorCode == "collision_refused" {
		exit = ExitRefused
	}
	return view, raw, &Error{Exit: exit, Code: cmp.Or(view.ErrorCode, view.State), Message: fmt.Sprintf("slice %s %s: %s", view.ID, view.State, view.Error), Problem: raw}
}

func (c *call) waits() bool { return !c.on("no-wait") && (!c.has("wait") || c.on("wait")) }

func (c *call) slice() error {
	spec, err := c.spec()
	if err != nil {
		return err
	}
	printing := c.cmd.name == "print"
	saved := ""
	if printing {
		if c.str("printer") == "" {
			return usage("print needs --printer with a saved printer")
		}
		conn, err := c.printer(c.str("printer"))
		if err != nil {
			return err
		}
		if saved = conn.Printer; c.str("printer-profile") == "" {
			spec["printer"] = saved
		}
		if spec["output"] == nil && conn.Kind == "bambu-lan" {
			spec["output"] = "gcode.3mf"
		}
	}
	if len(c.args) == 0 && c.str("spec") == "" {
		return usage("%s needs a model file or --spec", c.cmd.name)
	}
	if spec["printer"] == nil && spec["library"] == nil && spec["operation"] == nil {
		return usage("pick a printer with --printer or --printer-profile")
	}
	if c.on("local") {
		if c.host.Local == nil {
			return usage("--local needs the full pancakeslicer server program; this one only talks to a server")
		}
		if printing {
			return usage("--local only works with slice")
		}
		endpoint, stop, err := c.host.Local(LocalOptions{Data: c.str("data-dir"), Tool: c.str("tool"), Resources: c.str("resources"), LowMemory: c.on("low-memory")})
		if err != nil {
			return err
		}
		defer stop()
		c.Endpoint = endpoint
	}
	if c.dry && !printing {
		if err := c.attach(spec); err != nil {
			return err
		}
		return c.plan("POST", "/api/v1/slices", spec)
	}
	dry := c.dry
	c.dry, c.DryRun = false, nil
	if err := c.attach(spec); err != nil {
		return err
	}
	view, raw, err := c.submit("/api/v1/slices", spec)
	if err != nil {
		return err
	}
	if !printing && !c.waits() {
		c.view(raw, "")
		return nil
	}
	if view, raw, err = c.await(view, raw); err != nil {
		return err
	}
	if printing {
		if dry {
			return c.preflight(view.ID, saved)
		}
		return c.send(view.ID, saved, true)
	}
	name := c.str("o")
	if name == "" && !c.quiet {
		if name, err = safeName(view.Filename); err != nil {
			return err
		}
	}
	if name != "" {
		if err := c.save("GET", "/api/v1/slices/"+view.ID+"/gcode", nil, name); err != nil {
			return err
		}
		c.note("done %s", name)
	}
	if name != "-" && (c.quiet || c.json) {
		c.view(raw, "")
	}
	return nil
}

func (c *call) mesh() error {
	raw, err := c.readData(c.str("data"))
	if err != nil {
		return err
	}
	spec := map[string]any{}
	if raw != nil && (json.Unmarshal(raw, &spec) != nil || spec == nil) {
		return usage("--data needs a JSON object of slice spec fields")
	}
	spec["operation"] = c.args[0]
	c.args = c.args[1:]
	for _, kind := range []string{"printer", "process"} {
		if v := c.str(kind); v != "" {
			spec[kind] = v
		}
	}
	if spec["printer"] == nil {
		spec["printer"] = "Bambu Lab A1 mini 0.4 nozzle"
	}
	if err := c.attach(spec); err != nil {
		return err
	}
	if c.dry {
		return c.plan("POST", "/api/v1/slices", spec)
	}
	view, raw, err := c.submit("/api/v1/slices", spec)
	if err != nil {
		return err
	}
	if view, raw, err = c.await(view, raw); err != nil {
		return err
	}
	name := c.str("o")
	if name == "" {
		c.view(raw, "")
		return nil
	}
	path := "/api/v1/slices/" + view.ID + "/gcode"
	if piece := c.str("piece"); piece != "" {
		path += "?piece=" + url.QueryEscape(piece)
	}
	if err := c.save("GET", path, nil, name); err != nil {
		return err
	}
	c.saved(name, map[string]any{"id": view.ID})
	return nil
}

func (c *call) options() (map[string]any, error) {
	out := map[string]any{}
	if v := c.str("name"); v != "" && c.cmd.name != "print" {
		out["filename"] = v
	}
	for flag, key := range map[string]string{"bed-leveling": "bed_leveling", "flow-cali": "flow_cali", "timelapse": "timelapse", "vibration-cali": "vibration_cali", "ifs": "flashforge_ifs"} {
		if c.has(flag) {
			out[key] = c.on(flag)
		}
	}
	if v := c.list("override"); len(v) > 0 {
		out["override"] = v
	}
	if v := c.list("accept"); len(v) > 0 {
		out["accept"] = v
	}
	trays, err := c.trays("tray")
	if err != nil {
		return nil, err
	}
	if len(trays) > 0 {
		out["trays"] = trays
	}
	picks, err := c.trays("ifs-slot")
	if err != nil {
		return nil, err
	}
	slots := map[string]int{}
	for filament, slot := range picks {
		if slots[filament], err = strconv.Atoi(slot); err != nil {
			return nil, usage("--ifs-slot takes TOOL=SLOT, such as 0=2")
		}
	}
	if len(slots) > 0 {
		out["ifs_slots"] = slots
	}
	return out, nil
}

func (c *call) trays(flag string) (map[string]string, error) {
	out := map[string]string{}
	for _, value := range c.list(flag) {
		filament, tray, ok := strings.Cut(value, "=")
		if _, err := strconv.Atoi(filament); !ok || err != nil || tray == "" {
			return nil, usage("--%s takes a filament number and a tray, such as 1=ams0.2", flag)
		}
		out[filament] = tray
	}
	return out, nil
}

func (c *call) send(id, printer string, start bool) error {
	body, err := c.options()
	if err != nil {
		return err
	}
	body["printer"], body["start"] = printer, start
	return c.transfer("/api/v1/slices/"+esc(id)+"/send", body)
}

func (c *call) sendAny() error {
	if c.str("printer") == "" {
		return usage("send needs --printer with a saved printer")
	}
	conn, err := c.printer(c.str("printer"))
	if err != nil {
		return err
	}
	if jobID.MatchString(c.args[0]) {
		if c.dry {
			return c.preflight(c.args[0], conn.Printer)
		}
		return c.send(c.args[0], conn.Printer, !c.on("no-start"))
	}
	f, err := os.Open(c.args[0])
	if err != nil {
		return err
	}
	defer f.Close()
	if c.dry {
		return c.preflight("", conn.Printer)
	}
	query := url.Values{"name": {cmp.Or(c.str("name"), filepath.Base(c.args[0]))}, "start": {strconv.FormatBool(c.on("start") && !c.on("no-start"))}}
	return c.transfer("/api/v1/printer-connections/"+esc(conn.Printer)+"/files?"+query.Encode(), f)
}

func (c *call) preflight(id, printer string) error {
	c.dry, c.DryRun = false, nil
	if id != "" {
		var report json.RawMessage
		_, err := c.Do("GET", "/api/v1/slices/"+esc(id)+"/preflight?printer="+url.QueryEscape(printer), nil, nil, &report)
		if err == nil {
			var verdict struct {
				Ready  bool `json:"ready"`
				Checks []struct{ Status, Message string }
			}
			if err := json.Unmarshal(report, &verdict); err != nil {
				return err
			}
			c.view(report, "|job")
			if verdict.Ready {
				return nil
			}
			reasons := []string{}
			for _, check := range verdict.Checks {
				if check.Status == "fail" {
					reasons = append(reasons, check.Message)
				}
			}
			return &Error{Exit: ExitRefused, Code: "not_ready", Message: "not ready to print: " + strings.Join(reasons, " ")}
		}
		if e, ok := c.missing(err, "").(*Error); !ok || e.Code != "server_too_old" {
			return err
		}
	}
	var status, matches json.RawMessage
	var statusErr, matchErr error
	var wg sync.WaitGroup
	wg.Add(1)
	go func() {
		defer wg.Done()
		_, statusErr = c.Do("GET", "/api/v1/printers/"+esc(printer)+"/status", nil, nil, &status)
	}()
	if id != "" {
		_, matchErr = c.Do("GET", "/api/v1/slices/"+esc(id)+"/printers?printer="+url.QueryEscape(printer), nil, nil, &matches)
	}
	wg.Wait()
	if err := cmp.Or(statusErr, matchErr); err != nil {
		return err
	}
	var live struct {
		Online bool   `json:"online"`
		State  string `json:"state"`
	}
	json.Unmarshal(status, &live)
	var found struct {
		Printers []json.RawMessage `json:"printers"`
	}
	out := map[string]any{"printer": printer, "status": status}
	problems := []string{}
	if !live.Online {
		problems = append(problems, "the printer isn't online")
	} else if slices.Contains([]string{"printing", "paused", "busy"}, live.State) {
		problems = append(problems, "the printer is "+live.State)
	}
	if id != "" {
		out["slice"] = id
		json.Unmarshal(matches, &found)
		if len(found.Printers) > 0 {
			var match struct {
				Problems []struct {
					Text string `json:"text"`
				} `json:"problems"`
			}
			json.Unmarshal(found.Printers[0], &match)
			for _, p := range match.Problems {
				problems = append(problems, p.Text)
			}
			out["match"] = found.Printers[0]
		}
	}
	out["ready"], out["problems"] = len(problems) == 0, problems
	raw, err := json.Marshal(out)
	if err != nil {
		return err
	}
	c.view(raw, "|slice")
	if len(problems) > 0 {
		return &Error{Exit: ExitRefused, Code: "not_ready", Message: "not ready to print: " + strings.Join(problems, "; ")}
	}
	return nil
}

func (c *call) transfer(path string, body any) error {
	var raw json.RawMessage
	var t transfer
	if _, err := c.Do("POST", path, body, nil, &raw); err != nil {
		return err
	}
	if err := json.Unmarshal(raw, &t); err != nil {
		return err
	}
	if !c.waits() {
		c.view(raw, "|job")
		return nil
	}
	tick := time.NewTicker(time.Second)
	defer tick.Stop()
	for last := ""; ; {
		if t.State != last {
			c.note("%s %s", t.State, t.Filename)
			last = t.State
		}
		switch t.State {
		case "failed", "cancelled":
			return &Error{Exit: ExitFailed, Code: "transfer_" + t.State, Message: cmp.Or(t.Error, t.Message, t.State), Problem: raw}
		case "done":
			c.view(raw, "|job")
			return nil
		}
		select {
		case <-c.Ctx.Done():
			return &Error{Exit: ExitTimeout, Code: "timeout", Message: "the transfer to the printer took too long"}
		case <-tick.C:
		}
		if _, err := c.Do("GET", "/api/v1/slices/"+esc(t.Job)+"/send", nil, nil, &raw); err != nil {
			return err
		}
		if err := json.Unmarshal(raw, &t); err != nil {
			return err
		}
	}
}

func (c *call) job() error {
	id := c.args[0]
	var raw json.RawMessage
	path := "/api/v1/slices/" + esc(id) + map[bool]string{true: "?full=1", false: "?request=0"}[c.on("full")]
	if _, err := c.Do("GET", path, nil, nil, &raw); err != nil {
		return err
	}
	if c.cmd.name == "jobs wait" || c.on("wait") {
		var view sliceView
		if err := json.Unmarshal(raw, &view); err != nil {
			return err
		}
		var err error
		if _, raw, err = c.await(view, raw); err != nil {
			return err
		}
	}
	c.view(raw, "")
	return nil
}

func (c *call) jobs() error {
	if c.on("full") {
		return c.get("/slices?full=1")
	}
	var list []map[string]json.RawMessage
	if _, err := c.Do("GET", "/api/v1/slices", nil, nil, &list); err != nil {
		return err
	}
	for _, row := range list {
		for _, key := range []string{"request", "record", "links", "events_url", "download_url", "lifecycle_state"} {
			delete(row, key)
		}
	}
	raw, err := json.Marshal(list)
	if err == nil {
		c.view(raw, c.cmd.view)
	}
	return err
}

func (c *call) waitFor() error {
	for {
		var raw json.RawMessage
		var state struct {
			Done     bool     `json:"done"`
			Transfer transfer `json:"transfer"`
		}
		body := map[string]any{"for": c.str("for"), "timeout_s": 60}
		if _, err := c.Do("POST", "/api/v1/slices/"+esc(c.args[0])+"/wait", body, nil, &raw); err != nil {
			return c.missing(err, "waiting for a print")
		}
		if err := json.Unmarshal(raw, &state); err != nil {
			return err
		}
		if state.Done {
			c.view(raw, "")
			if state.Transfer.State == "failed" || state.Transfer.State == "cancelled" {
				return &Error{Exit: ExitFailed, Code: "transfer_" + state.Transfer.State, Message: cmp.Or(state.Transfer.Error, state.Transfer.State)}
			}
			return nil
		}
	}
}

func (c *call) uploads() error {
	files := []any{}
	for _, path := range c.args {
		file, err := c.Upload(path)
		if err != nil {
			return err
		}
		files = append(files, file)
	}
	raw, err := json.Marshal(map[string]any{"files": files})
	if err == nil {
		c.view(raw, c.cmd.view)
	}
	return err
}

func (c *call) download() error {
	var view sliceView
	if _, err := c.Do("GET", "/api/v1/slices/"+esc(c.args[0]), nil, nil, &view); err != nil {
		return err
	}
	if view.State != "done" {
		return &Error{Exit: ExitFailed, Code: "not_done", Message: "slice " + view.ID + " is " + cmp.Or(view.State, "unknown") + "; run jobs wait " + view.ID}
	}
	name := c.str("o")
	if name == "" {
		var err error
		if name, err = safeName(view.Filename); err != nil {
			return err
		}
	}
	path := "/slices/" + esc(view.ID) + "/gcode"
	if piece := c.str("piece"); piece != "" {
		path += "?piece=" + url.QueryEscape(piece)
	}
	return c.file(path, name)
}

func (c *call) stream(path string) error {
	resp, err := c.Open("GET", path, nil, map[string]string{"Accept": "text/event-stream"})
	if err != nil {
		return err
	}
	defer resp.Body.Close()
	lines := bufio.NewReader(resp.Body)
	event := "message"
	for {
		line, err := lines.ReadString('\n')
		if err != nil {
			if c.Ctx.Err() != nil {
				return &Error{Exit: ExitTimeout, Code: "timeout", Message: "stopped listening after --timeout"}
			}
			if errors.Is(err, io.EOF) {
				return nil
			}
			return err
		}
		key, value, _ := strings.Cut(strings.TrimRight(line, "\r\n"), ":")
		value = strings.TrimPrefix(value, " ")
		switch key {
		case "":
			event = "message"
		case "event":
			event = value
		case "data":
			if event == "ping" {
				continue
			}
			data := json.RawMessage(value)
			if !json.Valid(data) {
				data, _ = json.Marshal(value)
			}
			raw, _ := json.Marshal(map[string]any{"event": event, "data": data})
			fmt.Fprintln(c.out, string(raw))
		}
	}
}

func (c *call) render() error {
	q := url.Values{}
	for flag, key := range map[string]string{"mode": "mode", "layer": "layer", "z": "z", "bbox": "bbox", "zoom": "zoom", "color-by": "color_by", "compare-to": "compare_to"} {
		if v := c.str(flag); v != "" {
			q.Set(key, v)
		}
	}
	if c.on("show-travels") {
		q.Set("show_travels", "1")
	}
	return c.file("/slices/"+esc(c.args[0])+"/render?"+q.Encode(), cmp.Or(c.str("o"), c.args[0]+".png"))
}

func (c *call) topSurfaces() error {
	if c.on("plan") || c.str("head") == "" && (c.has("printer") || c.has("printer-profile")) {
		spec, err := c.spec()
		if err != nil {
			return err
		}
		if err := c.attach(spec); err != nil {
			return err
		}
		if c.dry {
			return c.plan("POST", "/api/v1/top-surfaces/plan", spec)
		}
		view, raw, err := c.submit("/api/v1/top-surfaces/plan", spec)
		if err != nil {
			return err
		}
		if _, raw, err = c.await(view, raw); err != nil {
			return err
		}
		c.view(raw, "")
		return nil
	}
	if c.str("head") == "" {
		return usage("top-surfaces needs --printer, or --head with a print head ID")
	}
	meshes := []map[string]any{}
	for _, path := range c.args {
		file, err := c.Upload(path)
		if err != nil {
			return err
		}
		meshes = append(meshes, map[string]any{"sha256": file.SHA256, "rot_z": c.float("rotate")})
	}
	body := map[string]any{"head": c.str("head"), "meshes": meshes, "mode": cmp.Or(c.str("mode"), "nonplanar_top"), "max_angle": 30, "ignore_duct": c.on("ignore-duct")}
	for flag, key := range map[string]string{"max-angle": "max_angle", "min-area": "min_area"} {
		if c.has(flag) {
			body[key] = c.float(flag)
		}
	}
	return c.show("POST", "/api/v1/top-surfaces", body)
}

func (c *call) stress() error {
	sum := strings.ToLower(strings.TrimPrefix(c.args[0], "sha256:"))
	if !fileDigest.MatchString(sum) {
		file, err := c.Upload(c.args[0])
		if err != nil {
			return err
		}
		sum = file.SHA256
	}
	body, settings := map[string]any{"sha256": sum}, map[string]any{"nonplanar_mode": "stress", "nonplanar_stress_file": "sha256:" + sum}
	for flag, key := range map[string]string{"threshold": "threshold", "tension-ratio": "tension_ratio"} {
		if c.has(flag) {
			body[key], settings["nonplanar_stress_"+key] = c.float(flag), c.float(flag)
		}
	}
	report := map[string]any{}
	if _, err := c.Do("POST", "/api/v1/stress/inspect", body, nil, &report); err != nil {
		return err
	}
	if !c.on("vectors") {
		delete(report, "vectors")
	}
	report["settings"] = settings
	raw, err := json.Marshal(report)
	if err == nil {
		c.view(raw, "")
	}
	return err
}

func (c *call) startPrint(path string) error {
	conn, err := c.printer(c.str("printer"))
	if err != nil {
		return err
	}
	trays, err := c.trays("tray")
	if err != nil {
		return err
	}
	if c.dry {
		c.dry, c.DryRun = false, nil
		id := c.args[0]
		if c.cmd.name == "queue start" {
			var queue struct {
				Items []struct{ ID, Print string } `json:"items"`
			}
			if _, err := c.Do("GET", "/api/v1/print-queue", nil, nil, &queue); err != nil {
				return err
			}
			for _, item := range queue.Items {
				if item.ID == id {
					id = item.Print
				}
			}
		}
		return c.get("/prints/" + esc(id) + "/printers?printer=" + url.QueryEscape(conn.Printer))
	}
	if !c.on("bed-cleared") {
		return &Error{Exit: ExitRefused, Code: "bed_not_cleared", Message: "check that " + cmp.Or(conn.Name, conn.Printer) + "'s bed is empty, then pass --bed-cleared"}
	}
	body := map[string]any{"printer": conn.Printer, "bed_cleared": true}
	if len(trays) > 0 {
		body["trays"] = trays
	}
	if v := c.list("accept"); len(v) > 0 {
		body["accept"] = v
	}
	return c.transfer(path, body)
}

func (c *call) reprints() error {
	q := url.Values{}
	if v := c.str("printer"); v != "" {
		conn, err := c.printer(v)
		if err != nil {
			return err
		}
		q.Set("printer", conn.Printer)
	}
	var archive json.RawMessage
	q.Set("reprintable", "1")
	if _, err := c.Do("GET", "/api/v1/prints?"+q.Encode(), nil, nil, &archive); err == nil {
		c.view(archive, "prints|id|id filename model created")
		return nil
	} else if e, ok := c.missing(err, "").(*Error); !ok || e.Code != "server_too_old" {
		return err
	}
	q.Del("reprintable")
	var list struct {
		Sends []json.RawMessage `json:"sends"`
	}
	if _, err := c.Do("GET", "/api/v1/printer-sends?"+q.Encode(), nil, nil, &list); err != nil {
		return err
	}
	seen, prints := map[string]bool{}, []any{}
	for _, raw := range list.Sends {
		var send struct {
			Printer string          `json:"printer"`
			Name    string          `json:"name"`
			Started time.Time       `json:"started"`
			Outcome string          `json:"outcome"`
			Summary json.RawMessage `json:"summary"`
		}
		var summary map[string]any
		if json.Unmarshal(raw, &send) != nil || json.Unmarshal(send.Summary, &summary) != nil || summary["reprintable"] != true || seen[fmt.Sprint(summary["id"])] {
			continue
		}
		seen[fmt.Sprint(summary["id"])] = true
		summary["printer"], summary["printer_name"], summary["last_sent"], summary["outcome"] = send.Printer, send.Name, send.Started, send.Outcome
		prints = append(prints, summary)
	}
	raw, err := json.Marshal(map[string]any{"prints": prints})
	if err == nil {
		c.view(raw, c.cmd.view)
	}
	return err
}
