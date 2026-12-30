package main

import (
	"bufio"
	"bytes"
	"cmp"
	"context"
	"encoding/json"
	"errors"
	"fmt"
	"image"
	"image/color"
	"image/jpeg"
	"io"
	"math"
	"mime"
	"mime/multipart"
	"net/url"
	"os/exec"
	"slices"
	"strconv"
	"strings"
	"time"
)

type mcpPrinterRow struct {
	ID        string             `json:"id"`
	Name      string             `json:"name"`
	Kind      string             `json:"kind"`
	Model     string             `json:"model,omitempty"`
	State     string             `json:"state"`
	Ready     bool               `json:"ready"`
	Detail    string             `json:"detail,omitempty"`
	File      string             `json:"file,omitempty"`
	Job       string             `json:"job_id,omitempty"`
	Progress  *float64           `json:"progress,omitempty"`
	Remaining *int               `json:"remaining_s,omitempty"`
	Layer     string             `json:"layer,omitempty"`
	Nozzle    []float64          `json:"nozzle_c,omitempty"`
	Nozzles   map[string]any     `json:"nozzles_c,omitempty"`
	Bed       []float64          `json:"bed_c,omitempty"`
	Chamber   []float64          `json:"chamber_c,omitempty"`
	Trays     []string           `json:"trays,omitempty"`
	Alerts    []string           `json:"alerts,omitempty"`
	Sending   string             `json:"sending,omitempty"`
	Queued    int                `json:"queued,omitempty"`
	NextUp    string             `json:"next_queue_id,omitempty"`
	Installed []string           `json:"installed_nozzles,omitempty"`
	Units     []AMSUnit          `json:"ams_units,omitempty"`
	AMS       *AMSSettings       `json:"ams_settings,omitempty"`
	Speed     *int               `json:"speed_percent,omitempty"`
	SpeedMode *int               `json:"speed_mode,omitempty"`
	Flow      *int               `json:"flow_percent,omitempty"`
	ZOffset   *int               `json:"z_offset_um,omitempty"`
	Fans      map[string]float64 `json:"fans,omitempty"`
	Light     *bool              `json:"light,omitempty"`
	Options   map[string]bool    `json:"options,omitempty"`
	Macros    []string           `json:"macros,omitempty"`
	Objects   int                `json:"skippable_objects,omitempty"`
	Skipped   []string           `json:"skipped_objects,omitempty"`
	Cameras   int                `json:"cameras,omitempty"`
}

func (t *Temp) pair() []float64 {
	if t == nil {
		return nil
	}
	return []float64{math.Round(t.Actual*10) / 10, t.Target}
}

func mcpTray(t AMSTray) string {
	text := slotID(t)
	if t.Type == "" {
		return text + " empty"
	}
	text += " " + t.Type
	if c := strings.TrimPrefix(t.Color, "#"); c != "" {
		text += " #" + strings.ToUpper(c[:min(len(c), 6)])
	}
	if t.Name != "" && !strings.EqualFold(t.Name, t.Type) {
		text += " " + t.Name
	}
	if t.Remaining != nil && *t.Remaining >= 0 {
		text += fmt.Sprintf(" %d%%", *t.Remaining)
	}
	if t.GramsLeft != nil {
		text += fmt.Sprintf(" %d g left", *t.GramsLeft)
	}
	if t.Active {
		text += " in use"
	}
	return text
}

func mcpRow(c ConnectionView, st *PrinterStatus, transfers []Transfer, full bool) mcpPrinterRow {
	row := mcpPrinterRow{ID: cmp.Or(c.Printer, "unassigned:"+c.ID), Name: c.Name, Kind: c.Kind, Model: c.Model, State: "unknown"}
	switch {
	case c.Printer == "":
		row.State, row.Detail = "unassigned", "printer_manage action=adopt assigns it to a library printer"
	case c.NoTelemetry && st == nil:
		row.Detail = "this connection doesn't report status"
	}
	for _, t := range transfers {
		if t.Printer == c.Printer && t.active() {
			row.Sending = fmt.Sprintf("%s %d%%", t.Filename, t.Sent*100/max(t.Total, 1))
		}
	}
	if st == nil {
		return row
	}
	row.State, row.Detail, row.File, row.Progress, row.Remaining = st.State, st.Detail, st.File, st.Progress, st.Remaining
	row.Ready = st.Online && row.Sending == "" && slices.Contains([]string{"idle", "finished", "failed", "unknown"}, st.State)
	if st.Job != nil {
		row.Job = st.Job.ID
	}
	if st.Layer != nil && *st.Layer > 0 {
		row.Layer = strconv.Itoa(*st.Layer)
		if st.Layers != nil {
			row.Layer += "/" + strconv.Itoa(*st.Layers)
		}
	}
	row.Nozzle, row.Bed, row.Chamber = st.Nozzle.pair(), st.Bed.pair(), st.Chamber.pair()
	if len(st.NozzleTemps) > 1 {
		row.Nozzle, row.Nozzles = nil, map[string]any{}
		for _, n := range st.NozzleTemps {
			row.Nozzles[strconv.Itoa(n.ID)] = (&Temp{n.Actual, n.Target}).pair()
		}
	}
	for _, t := range st.Trays {
		row.Trays = append(row.Trays, mcpTray(t))
	}
	for _, msg := range st.Messages {
		row.Alerts = append(row.Alerts, strings.TrimSpace(msg.Code+" "+msg.Message))
	}
	if st.ErrorCode != 0 && len(row.Alerts) == 0 {
		row.Alerts = []string{fmt.Sprintf("error %08X", st.ErrorCode)}
	}
	if !full {
		return row
	}
	for _, n := range st.Nozzles {
		row.Installed = append(row.Installed, strings.TrimSpace(fmt.Sprintf("extruder %d: %s mm %s %s", n.Extruder, trimNumber(n.Diameter), n.Type, n.Flow)))
	}
	row.Units, row.AMS, row.Speed, row.SpeedMode, row.Flow, row.ZOffset = st.AMS, st.AMSSettings, st.SpeedPercent, st.SpeedMode, st.FlowPercent, st.ZOffset
	row.Fans, row.Light, row.Options, row.Macros, row.Objects, row.Skipped, row.Cameras = st.Fans, st.Light, st.Options, st.Macros, len(st.Objects), st.SkippedObjects, len(c.Cameras)
	return row
}

func (a *mcpAPI) snapshot(wait time.Duration, settled func(*statusSnapshot) bool) (*statusSnapshot, error) {
	if _, err := a.connections(); err != nil {
		return nil, err
	}
	resp, stop, err := a.stream("/api/v1/events")
	if err != nil {
		return nil, err
	}
	defer stop()
	timer := time.AfterFunc(wait, stop)
	defer timer.Stop()
	var snap *statusSnapshot
	scanner := bufio.NewScanner(resp.Body)
	scanner.Buffer(make([]byte, 64<<10), 32<<20)
	event := ""
	for scanner.Scan() {
		line := scanner.Bytes()
		if name, ok := bytes.CutPrefix(line, []byte("event: ")); ok {
			event = string(name)
			continue
		}
		data, ok := bytes.CutPrefix(line, []byte("data: "))
		if !ok || event != "connections" {
			continue
		}
		next := &statusSnapshot{}
		if err := json.Unmarshal(data, next); err != nil {
			return nil, err
		}
		a.names.mu.Lock()
		next.Connections = a.names.label(next.Connections)
		a.names.mu.Unlock()
		if snap = next; settled(snap) {
			break
		}
	}
	if snap == nil {
		return nil, mcpBad("timeout", "try again", "the service didn't report its printers in time")
	}
	return snap, nil
}

func (snap *statusSnapshot) of(printer string) *PrinterStatus {
	at := slices.IndexFunc(snap.Status, func(st PrinterStatus) bool { return st.Printer == printer })
	if at < 0 {
		return nil
	}
	return &snap.Status[at]
}

func mcpSettled(st PrinterStatus) bool { return st.State != "connecting" }

func mcpFleet(a *mcpAPI, in mcpArgs) (any, error) {
	var snap *statusSnapshot
	var queue printQueueView
	if err := mcpTogether(func() (err error) {
		snap, err = a.snapshot(4*time.Second, func(s *statusSnapshot) bool {
			return !slices.ContainsFunc(s.Status, func(st PrinterStatus) bool { return !mcpSettled(st) })
		})
		return err
	}, func() error { return a.get("/api/v1/print-queue", &queue) }); err != nil {
		return nil, err
	}
	if in.on("verbose") {
		return snap, nil
	}
	rows, ready, busy := []mcpPrinterRow{}, 0, 0
	for _, c := range snap.Connections {
		row := mcpRow(c, snap.of(c.Printer), snap.Transfers, false)
		for _, item := range queue.Items {
			if item.Printer == c.Printer && c.Printer != "" {
				row.Queued++
			}
		}
		row.NextUp = queue.Next[c.Printer]
		ready += boolInt(row.Ready)
		busy += boolInt(row.State == "printing" || row.State == "paused")
		rows = append(rows, row)
	}
	out := map[string]any{"printers": rows, "ready": ready, "printing": busy, "queue": len(queue.Items)}
	switch {
	case !snap.Enabled:
		out["next"] = mcpAdvice["printer_network_off"]
	case len(rows) == 0:
		out["next"] = "printer_manage action=discover"
	}
	return out, nil
}

func (a *mcpAPI) live(name string) (*statusSnapshot, *ConnectionView, *PrinterStatus, error) {
	var conn *ConnectionView
	var failed error
	snap, err := a.snapshot(10*time.Second, func(s *statusSnapshot) bool {
		if conn == nil {
			if conn, failed = a.match(name, s.Connections); conn == nil || failed != nil {
				return true
			}
		}
		st := s.of(conn.Printer)
		return st == nil || mcpSettled(*st)
	})
	if err != nil {
		return nil, nil, nil, err
	}
	if failed != nil {
		return nil, nil, nil, failed
	}
	if conn == nil {
		_, err := a.connection(name)
		return nil, nil, nil, cmpErr(err, mcpBad("printer_unknown", "list_printers", "no connected printer matches %q", name))
	}
	return snap, conn, snap.of(conn.Printer), nil
}

func cmpErr(errs ...error) error {
	for _, err := range errs {
		if err != nil {
			return err
		}
	}
	return nil
}

func mcpPrinterStatus(a *mcpAPI, in mcpArgs) (any, error) {
	snap, conn, st, err := a.live(in.text("printer"))
	if err != nil {
		return nil, err
	}
	if in.on("verbose") && st != nil {
		return st, nil
	}
	return mcpRow(*conn, st, snap.Transfers, true), nil
}

func mcpListPrinters(a *mcpAPI, in mcpArgs) (any, error) {
	var conns []ConnectionView
	var lib *mcpLibrary
	if err := mcpTogether(func() (err error) { conns, err = a.connections(); return }, func() (err error) { lib, err = a.library(); return }); err != nil {
		return nil, err
	}
	names := map[string]string{}
	for _, f := range lib.Filaments {
		names[f.ID] = f.Name
	}
	for _, p := range lib.Processes {
		names[p.ID] = p.Name
	}
	type row struct {
		ID         string   `json:"id"`
		Name       string   `json:"name"`
		Model      string   `json:"model,omitempty"`
		Connection string   `json:"connection,omitempty"`
		Address    string   `json:"address,omitempty"`
		Process    string   `json:"process,omitempty"`
		Slots      []string `json:"slots,omitempty"`
	}
	rows := []row{}
	for _, p := range lib.Printers {
		if len(p.Archived) > 0 && string(p.Archived) != "null" {
			continue
		}
		r := row{ID: p.ID, Name: p.Name, Model: p.Model, Process: cmp.Or(names[p.Process], p.Process)}
		for i, s := range p.Slots {
			r.Slots = append(r.Slots, strings.TrimSpace(strings.Join(strings.Fields(cmp.Or(s.Tray, strconv.Itoa(i+1))+" "+cmp.Or(names[s.Filament], s.Filament)+" "+s.Colour), " ")))
		}
		for _, c := range conns {
			if c.Printer == p.ID {
				r.Connection, r.Address = c.Kind, cmp.Or(c.URL, c.Host)
			}
		}
		rows = append(rows, r)
	}
	out := map[string]any{"printers": rows}
	loose := []string{}
	for _, c := range conns {
		if !slices.ContainsFunc(rows, func(r row) bool { return r.ID == c.Printer }) {
			loose = append(loose, fmt.Sprintf("%s (%s, %s)", cmp.Or(c.Name, c.ID), cmp.Or(c.Printer, "unassigned:"+c.ID), c.Kind))
		}
	}
	if len(loose) > 0 {
		out["connections_without_library_printer"] = loose
	}
	if len(rows) == 0 {
		out["next"] = "list_profiles kind=printers query=<model> finds bundled printers you can slice for right away"
	}
	return out, nil
}

func mcpPreflight(a *mcpAPI, in mcpArgs, camera bool) (any, error) {
	conn, err := a.connection(in.text("printer"))
	if err != nil {
		return nil, err
	}
	job := url.PathEscape(in.text("job_id"))
	var snap *statusSnapshot
	var st *PrinterStatus
	var matches printMatches
	var picture []byte
	picks := []string{}
	var options sendBody
	_ = json.Unmarshal(in["options"], &options)
	for n, tray := range options.Trays {
		picks = append(picks, fmt.Sprintf("%d:%s", n, tray))
	}
	if err := mcpTogether(func() (err error) {
		snap, _, st, err = a.live(conn.Printer)
		return err
	}, func() error {
		return a.get("/api/v1/slices/"+job+"/printers"+mcpQuery("printer", conn.Printer, "trays", strings.Join(picks, ",")), &matches)
	}, func() error {
		if camera {
			picture, _, _ = a.frame(conn.Printer, "", 1024)
		}
		return nil
	}); err != nil {
		return nil, err
	}
	out := map[string]any{"printer": mcpRow(*conn, st, snap.Transfers, false)}
	at := slices.IndexFunc(matches.Printers, func(m printMatch) bool { return m.Printer == conn.Printer })
	verdict := "blocked"
	if at < 0 {
		out["problems"] = []string{"this connection can't be checked before sending"}
		verdict = "check"
	} else {
		m := matches.Printers[at]
		problems, filaments := []string{}, []string{}
		for _, p := range m.Problems {
			problems = append(problems, p.Text)
		}
		for _, s := range m.Slots {
			text := fmt.Sprintf("%d %s %s -> ", s.Filament, s.Type, s.Color)
			if s.Tray != nil {
				text += fmt.Sprintf("%s %s %s", s.Tray.Key, s.Tray.Type, s.Tray.Color)
				if !s.Matched {
					text += " MISMATCH"
				}
			} else {
				text += "not loaded"
			}
			filaments = append(filaments, text)
		}
		switch {
		case !m.Idle:
			problems = append(problems, "the printer is "+m.State)
		case len(m.Problems) == 0:
			verdict = "ready"
		case !m.blocked():
			verdict = "check"
		}
		if len(problems) > 0 {
			out["problems"] = problems
		}
		out["filaments"] = filaments
	}
	out["verdict"] = verdict
	out["next"] = map[string]string{"ready": "send_job confirm=true once the user agrees and the plate is clear", "check": "show the problems to the user before send_job",
		"blocked": "fix the problems, or print_queue action=add"}[verdict]
	result := mcpText(out)
	if len(picture) > 0 {
		result.Content = append(result.Content, mcpImage(picture, "image/jpeg"))
	}
	return result, nil
}

func (a *mcpAPI) frame(printer, camera string, size int) ([]byte, map[string]any, error) {
	base := "/api/v1/printer-connections/" + url.PathEscape(printer) + "/camera"
	var list struct {
		Cameras []cameraSource `json:"cameras"`
	}
	if err := a.get(base, &list); err != nil {
		return nil, nil, err
	}
	if len(list.Cameras) == 0 {
		return nil, nil, mcpBad("camera_missing", "printer_status still shows the live state", "this printer has no camera")
	}
	known := []string{}
	pick := &list.Cameras[0]
	found := camera == ""
	for i, c := range list.Cameras {
		known = append(known, c.ID+" "+c.Name)
		if c.ID == camera || strings.EqualFold(c.Name, camera) {
			pick, found = &list.Cameras[i], true
		}
	}
	if !found {
		return nil, nil, &mcpProblem{Message: fmt.Sprintf("there is no camera %q", camera), Code: "camera_unknown", Known: known, Next: "call again with a known camera id"}
	}
	resp, stop, err := a.stream(base + "/" + url.PathEscape(pick.ID))
	if err != nil {
		return nil, nil, err
	}
	defer stop()
	timer := time.AfterFunc(40*time.Second, stop)
	defer timer.Stop()
	var raw []byte
	if media, params, _ := mime.ParseMediaType(resp.Header.Get("Content-Type")); strings.HasPrefix(media, "multipart/") {
		var part *multipart.Part
		if part, err = multipart.NewReader(resp.Body, params["boundary"]).NextPart(); err == nil {
			raw, err = io.ReadAll(io.LimitReader(part, 32<<20))
		}
	} else {
		raw, err = mcpVideoFrame(a.ctx, resp.Body)
	}
	if err != nil || len(raw) == 0 {
		return nil, nil, mcpBad("camera_silent", "try again in a few seconds; printer_status still works", "the camera didn't send a picture")
	}
	raw, width, height := mcpShrink(raw, size)
	return raw, map[string]any{"printer": printer, "camera": pick.Name, "at": time.Now().UTC().Format(time.RFC3339), "width": width, "height": height}, nil
}

func mcpVideoFrame(ctx context.Context, video io.Reader) ([]byte, error) {
	ffmpeg, err := exec.LookPath("ffmpeg")
	if err != nil {
		return nil, errors.New("this camera needs ffmpeg")
	}
	ctx, cancel := context.WithCancel(ctx)
	defer cancel()
	cmd := exec.CommandContext(ctx, ffmpeg, "-hide_banner", "-loglevel", "error", "-probesize", "32768", "-analyzeduration", "0", "-f", "mp4", "-i", "pipe:0",
		"-frames:v", "1", "-f", "image2pipe", "-c:v", "mjpeg", "-q:v", "3", "-flush_packets", "1", "pipe:1")
	cmd.WaitDelay = time.Second
	in, err := cmd.StdinPipe()
	if err != nil {
		return nil, err
	}
	out, err := cmd.StdoutPipe()
	if err != nil {
		return nil, err
	}
	if err := cmd.Start(); err != nil {
		return nil, err
	}
	go func() {
		io.Copy(in, video)
		in.Close()
	}()
	var picture []byte
	chunk := make([]byte, 64<<10)
	for {
		n, err := out.Read(chunk)
		if picture = append(picture, chunk[:n]...); bytes.HasSuffix(picture, []byte{0xff, 0xd9}) {
			cancel()
			cmd.Wait()
			return picture, nil
		}
		if err != nil {
			return nil, cmpErr(cmd.Wait(), errors.New("the video holds no picture"))
		}
	}
}

func mcpShrink(raw []byte, size int) ([]byte, int, int) {
	config, _, err := image.DecodeConfig(bytes.NewReader(raw))
	if err != nil {
		return raw, 0, 0
	}
	long := max(config.Width, config.Height)
	if size <= 0 || long <= size || config.Width*config.Height > 64<<20 {
		return raw, config.Width, config.Height
	}
	src, err := jpeg.Decode(bytes.NewReader(raw))
	if err != nil {
		return raw, config.Width, config.Height
	}
	w, h := max(config.Width*size/long, 1), max(config.Height*size/long, 1)
	dst := image.NewRGBA(image.Rect(0, 0, w, h))
	from := src.Bounds()
	for y := range h {
		y0, y1 := from.Min.Y+y*config.Height/h, from.Min.Y+max((y+1)*config.Height/h, y*config.Height/h+1)
		for x := range w {
			x0, x1 := from.Min.X+x*config.Width/w, from.Min.X+max((x+1)*config.Width/w, x*config.Width/w+1)
			var r, g, b, n uint32
			for sy := y0; sy < y1; sy++ {
				for sx := x0; sx < x1; sx++ {
					cr, cg, cb, _ := src.At(sx, sy).RGBA()
					r, g, b, n = r+cr>>8, g+cg>>8, b+cb>>8, n+1
				}
			}
			dst.SetRGBA(x, y, color.RGBA{uint8(r / n), uint8(g / n), uint8(b / n), 255})
		}
	}
	var out bytes.Buffer
	if jpeg.Encode(&out, dst, &jpeg.Options{Quality: 82}) != nil {
		return raw, config.Width, config.Height
	}
	return out.Bytes(), w, h
}

func (a *mcpAPI) keepPicture(in mcpArgs, info map[string]any, raw []byte, kind string) (any, error) {
	if path := in.text("output_path"); path != "" {
		if err := mcpSave(path, bytes.NewReader(raw)); err != nil {
			return nil, err
		}
		info["path"] = path
		return info, nil
	}
	text := mcpText(info)
	text.Content = append(text.Content, mcpImage(raw, kind))
	return text, nil
}

func mcpCamera(a *mcpAPI, in mcpArgs) (any, error) {
	id, err := a.printer(in.text("printer"))
	if err != nil {
		return nil, err
	}
	shot, info, err := a.frame(id, in.text("camera"), in.whole("max_px", 1024))
	if err != nil {
		return nil, err
	}
	return a.keepPicture(in, info, shot, "image/jpeg")
}

func mcpJobThumbnail(a *mcpAPI, in mcpArgs) (any, error) {
	_, conn, st, err := a.live(in.text("printer"))
	if err != nil {
		return nil, err
	}
	if st == nil || st.Job == nil || st.Job.Thumbnail == "" {
		out := map[string]any{"printer": conn.Printer, "picture": false, "next": "camera_snapshot shows the plate"}
		if st != nil {
			out["state"] = st.State
			if st.File != "" {
				out["file"] = st.File
			}
		}
		return out, nil
	}
	var raw bytes.Buffer
	if err := a.get(st.Job.Thumbnail, &raw); err != nil {
		return nil, err
	}
	return a.keepPicture(in, map[string]any{"printer": conn.Printer, "file": st.File, "job_id": st.Job.ID, "plate": st.Job.Plate}, raw.Bytes(), "image/png")
}

func mcpControl(a *mcpAPI, in mcpArgs) (any, error) {
	action := in.text("action")
	if err := in.confirmed(action); err != nil {
		return nil, err
	}
	if action == "home" {
		return a.gcode(in.text("printer"), cmp.Or(in.text("axes"), "G28"), false, 60)
	}
	if action == "cancel" {
		action = "stop"
	}
	path, err := a.onPrinter(in.text("printer"), "/control")
	if err != nil {
		return nil, err
	}
	return a.pass("POST", path, map[string]string{"action": action})
}

func (a *mcpAPI) gcode(printer, script string, force bool, wait int) (any, error) {
	path, err := a.onPrinter(printer, "/gcode")
	if err != nil {
		return nil, err
	}
	out, err := a.pass("POST", path, map[string]any{"gcode": script, "force": force, "wait_s": wait})
	if mcpNoRoute(err) {
		return nil, mcpBad("gcode_unavailable", "printer_credentials to talk to it directly", "this server can't pass raw G-code to a printer")
	}
	return out, err
}

func mcpNoRoute(err error) bool {
	var problem *mcpProblem
	return errors.As(err, &problem) && (problem.Status == 405 || problem.Status == 404 && strings.HasPrefix(problem.Message, "Unknown API endpoint"))
}

func mcpMacro(a *mcpAPI, in mcpArgs) (any, error) {
	name, script := in.text("name"), in.text("gcode")
	if name == "" && script == "" {
		_, conn, st, err := a.live(in.text("printer"))
		if err != nil {
			return nil, err
		}
		macros := []string{}
		if st != nil {
			macros = append(macros, st.Macros...)
		}
		return map[string]any{"printer": conn.Printer, "macros": macros, "next": "call again with name or gcode"}, nil
	}
	if err := in.confirmed("running commands on the printer"); err != nil {
		return nil, err
	}
	if script != "" {
		return a.gcode(in.text("printer"), script, in.on("while_printing"), min(in.whole("wait_seconds", 10), 60))
	}
	path, err := a.onPrinter(in.text("printer"), "/macro")
	if err != nil {
		return nil, err
	}
	return a.pass("POST", path, map[string]string{"name": name})
}

func mcpDevice(a *mcpAPI, in mcpArgs) (any, error) {
	value, ok := mcpDeviceValue(in["value"])
	if !ok {
		return nil, mcpBad("argument_invalid", "call again with a whole number, on or off", "value must be a whole number, on or off")
	}
	if target := in.text("target"); target != "light" && target != "option" && !strings.HasPrefix(target, "ams_") {
		if err := in.confirmed("changing the " + strings.ReplaceAll(target, "_", " ")); err != nil {
			return nil, err
		}
	}
	path, err := a.onPrinter(in.text("printer"), "/device")
	if err != nil {
		return nil, err
	}
	body := in.pick("fan", "option", "extruder")
	body["control"], body["value"] = in.text("target"), value
	return a.pass("POST", path, body)
}

func mcpDeviceValue(raw json.RawMessage) (int, bool) {
	var v any
	if json.Unmarshal(raw, &v) != nil {
		return 0, false
	}
	switch x := v.(type) {
	case float64:
		return int(x), x == math.Trunc(x) && math.Abs(x) < 1e9
	case bool:
		return boolInt(x), true
	case string:
		switch strings.ToLower(strings.TrimSpace(x)) {
		case "on", "true":
			return 1, true
		case "off", "false":
			return 0, true
		}
		n, err := strconv.Atoi(strings.TrimSpace(x))
		return n, err == nil
	}
	return 0, false
}

func mcpAMS(a *mcpAPI, in mcpArgs) (any, error) {
	action := in.or("action", "list")
	conn, err := a.connection(in.text("printer"))
	if err != nil {
		return nil, err
	}
	id := url.PathEscape(conn.Printer)
	path, slots := "/api/v1/printer-connections/"+id, "/api/v1/printer-slots/"+id
	switch action {
	case "list":
		out := map[string]any{"printer": conn.Printer}
		if conn.Kind == "creality" {
			var cfs struct {
				Slots []map[string]any `json:"slots"`
			}
			if err := a.get(path+"/cfs", &cfs); err != nil {
				return nil, err
			}
			out["cfs"] = cfs.Slots
			return out, nil
		}
		var report printerSlots
		var st *PrinterStatus
		var lib *mcpLibrary
		if err := mcpTogether(func() error { return a.get(slots, &report) }, func() (err error) { _, _, st, err = a.live(conn.Printer); return },
			func() (err error) { lib, err = a.library(); return }); err != nil {
			return nil, err
		}
		if in.on("verbose") {
			out["slots"], out["status"] = report, st
			return out, nil
		}
		chosen := map[string]string{}
		for _, p := range lib.Printers {
			if p.ID != conn.Printer {
				continue
			}
			for _, s := range p.Slots {
				for _, f := range lib.Filaments {
					if f.ID == s.Filament && s.Tray != "" {
						chosen[s.Tray] = f.Name
					}
				}
			}
		}
		trays := []string{}
		for _, r := range report.Slots {
			text := strings.Join(strings.Fields(fmt.Sprintf("%s %s %s %s", r.Slot, cmp.Or(r.Tray.Type, "empty"), r.Tray.Colour, r.Tray.Name)), " ")
			if r.Remaining != nil {
				text += fmt.Sprintf(" %d%%", *r.Remaining)
			}
			if name := chosen[r.Slot]; name != "" {
				text += " (slices with " + name + ")"
			}
			trays = append(trays, text)
		}
		out["trays"], out["live"] = trays, report.Online
		if len(trays) == 0 && conn.Kind == "flashforge" {
			out["next"] = "printer_preflight shows what its slots hold"
		}
		if !report.Online && !report.Updated.IsZero() {
			out["last_seen"] = report.Updated
		}
		if st != nil {
			if len(st.AMS) > 0 {
				out["units"] = st.AMS
			}
			if st.AMSSettings != nil {
				out["settings"] = st.AMSSettings
			}
		}
		return out, nil
	case "refresh":
		return a.pass("POST", path+"/ams", nil)
	case "assign", "unassign":
		if err := in.need("slot"); err != nil {
			return nil, err
		}
		target := slots + "/" + url.PathEscape(in.text("slot"))
		if action == "unassign" {
			return a.pass("DELETE", target, nil)
		}
		filament, err := a.filament(in.text("filament"))
		if err != nil {
			return nil, err
		}
		return a.pass("PUT", target, map[string]string{"filament": filament})
	case "set_tray":
		if err := in.need("slot", "colour"); err != nil {
			return nil, err
		}
		body := in.pick("slot", "colour", "type")
		if in.has("filament") {
			filament, err := a.filament(in.text("filament"))
			if err != nil {
				return nil, err
			}
			body["filament"] = filament
		}
		return a.pass("POST", path+"/tray", body)
	}
	if err := in.confirmed(strings.ReplaceAll(action, "_", " ")); err != nil {
		return nil, err
	}
	switch action {
	case "read_tag":
		if err := in.need("slot"); err != nil {
			return nil, err
		}
		return a.pass("POST", path+"/tag", in.pick("slot"))
	case "load":
		if err := in.need("slot"); err != nil {
			return nil, err
		}
		return a.pass("POST", path+"/load", in.pick("slot"))
	case "unload":
		return a.pass("POST", path+"/unload", map[string]any{})
	}
	body := map[string]any{"unit": in.whole("unit", 0), "temp": in.whole("temp", 0), "hours": in.whole("hours", 0)}
	return a.pass("POST", path+"/dry", body)
}

func (a *mcpAPI) filament(name string) (string, error) {
	lib, err := a.library()
	if err != nil {
		return "", err
	}
	return mcpRecordID("filament", name, lib.Filaments)
}

func mcpRecordID(kind, name string, records []mcpRecord) (string, error) {
	ids, names := []string{}, map[string]string{}
	for _, r := range records {
		if len(r.Archived) == 0 || string(r.Archived) == "null" {
			ids = append(ids, r.ID)
			names[r.ID] = r.Name
		}
	}
	id, err := matchName(kind, name, ids, names, true)
	if err != nil {
		return "", mcpNear(err, "name_ambiguous", "use the full name or the id")
	}
	if id == "" {
		known := []string{}
		for _, id := range ids {
			known = append(known, names[id])
		}
		return "", mcpMissing(kind+"_unknown", "list_profiles kind="+mcpKinds[kind], name, fmt.Sprintf("the library has no %s called %q", kind, name), known)
	}
	return id, nil
}

func mcpSkip(a *mcpAPI, in mcpArgs) (any, error) {
	if !in.has("objects") {
		_, conn, st, err := a.live(in.text("printer"))
		if err != nil {
			return nil, err
		}
		out := map[string]any{"printer": conn.Printer, "objects": []PrintObject{}}
		if st != nil {
			out["state"] = st.State
			if st.Objects != nil {
				out["objects"], out["skipped"], out["printing_now"] = st.Objects, st.SkippedObjects, st.CurrentObject
			}
		}
		return out, nil
	}
	if err := in.confirmed("skipping objects"); err != nil {
		return nil, err
	}
	path, err := a.onPrinter(in.text("printer"), "/skip")
	if err != nil {
		return nil, err
	}
	return a.pass("POST", path, in.pick("objects"))
}

var mcpConnectionFields = []string{"kind", "name", "host", "serial", "access_code", "model", "url", "auth", "username", "slug", "key", "clear_key", "web_ui"}

func mcpManage(a *mcpAPI, in mcpArgs) (any, error) {
	action := in.or("action", "list")
	switch action {
	case "list":
		return a.pass("GET", "/api/v1/printer-connections", nil)
	case "discover":
		return a.pass("POST", "/api/v1/printer-connections/discover", map[string]any{})
	}
	if err := in.need("printer"); err != nil {
		return nil, err
	}
	name := in.text("printer")
	list, err := a.connections()
	if err != nil {
		return nil, err
	}
	conn, err := a.match(name, list)
	if err != nil {
		return nil, err
	}
	defer a.forget()
	path := func(id string) string { return "/api/v1/printer-connections/" + url.PathEscape(id) }
	switch action {
	case "delete":
		if err := in.confirmed("deleting a printer connection"); err != nil {
			return nil, err
		}
		if conn == nil {
			_, err := a.connection(name)
			return nil, err
		}
		return a.pass("DELETE", path(cmp.Or(conn.Printer, "unassigned:"+conn.ID)), nil)
	case "adopt":
		if err := in.need("id"); err != nil {
			return nil, err
		}
		lib, err := a.library()
		if err != nil {
			return nil, err
		}
		id, err := mcpRecordID("printer", name, lib.printers())
		if err != nil {
			return nil, err
		}
		return a.pass("POST", path(id)+"/adopt", map[string]string{"id": strings.TrimPrefix(in.text("id"), "unassigned:"), "name": in.or("name", name)})
	}
	body := map[string]any{}
	id := ""
	if conn != nil && conn.Printer != "" {
		id = conn.Printer
		for k, v := range map[string]string{"kind": conn.Kind, "name": conn.Name, "host": conn.Host, "serial": conn.Serial, "model": conn.Model, "url": conn.URL, "auth": conn.Auth, "username": conn.Username, "slug": conn.Slug} {
			if v != "" {
				body[k] = v
			}
		}
	} else {
		lib, err := a.library()
		if err != nil {
			return nil, err
		}
		if id, err = mcpRecordID("printer", name, lib.printers()); err != nil {
			if action != "test" {
				problem := *mcpProblemOf(err)
				problem.Next = "library action=add_printer first, then save the connection"
				return nil, &problem
			}
			id = name
		}
	}
	for k, v := range in.pick(mcpConnectionFields...) {
		body[k] = v
	}
	if body["kind"] == nil {
		return nil, mcpBad("argument_missing", "call again with kind", "a new connection needs kind")
	}
	if body["name"] == nil {
		body["name"] = name
	}
	body["printer"] = id
	if action == "test" {
		return a.pass("POST", "/api/v1/printer-connections/test", body)
	}
	return a.pass("PUT", path(id), body)
}

func (l *mcpLibrary) printers() []mcpRecord {
	out := make([]mcpRecord, len(l.Printers))
	for i, p := range l.Printers {
		out[i] = mcpRecord{ID: p.ID, Name: p.Name, Archived: p.Archived}
	}
	return out
}

func mcpCredentials(a *mcpAPI, in mcpArgs) (any, error) {
	path, err := a.onPrinter(in.text("printer"), "")
	if err != nil {
		return nil, err
	}
	out, err := a.pass("GET", path+"/credentials", nil)
	if mcpNoRoute(err) {
		return nil, mcpBad("credentials_unavailable", "update the PancakeSlicer server", "this server is too old to hand out printer credentials")
	}
	return out, err
}

func mcpPrinterTools() []mcpTool {
	printer := arg("printer", "string", "Printer name or id", "required")
	confirm := arg("confirm", "boolean", "User agreed")
	verbose := arg("verbose", "boolean", "Full answer")
	return []mcpTool{
		{"fleet_overview", "Live state of every connected printer in one call: progress, temperatures, loaded trays, alerts, readiness and queue. Start here.", "read", []mcpArg{verbose}, mcpFleet},
		{"list_printers", "Printers set up in the library, with their slots, filaments and connection.", "read", nil, mcpListPrinters},
		{"printer_status", "Detailed live state of one printer: temperatures, trays, fans, speed, options, macros, alerts.", "read", []mcpArg{printer, verbose}, mcpPrinterStatus},
		{"printer_preflight", "Check a finished slice against a printer before sending: model, nozzle, bed, filament in each tray, readiness, plus a photo of the plate.", "read", []mcpArg{
			arg("job_id", "string", "Slice id", "required"), printer, arg("include_camera", "boolean", "Default true")},
			func(a *mcpAPI, in mcpArgs) (any, error) {
				return mcpPreflight(a, in, !in.has("include_camera") || in.on("include_camera"))
			}},
		{"printer_control", "Pause, resume or cancel a print, home the axes, clear an error or restart Klipper.", "danger", []mcpArg{
			printer, arg("action", "string", "What to do", "required", "pause", "resume", "cancel", "stop", "home", "clear_error", "restart_firmware"), confirm}, mcpControl},
		{"printer_device", "Set a temperature, fan, speed, flow, light or option on a printer.", "danger", []mcpArg{
			printer, arg("target", "string", "speed is 1-4 on Bambu, z_offset is in micrometres", "required", "nozzle", "bed", "chamber", "fan", "speed", "speed_percent", "flow_percent", "z_offset", "light", "option", "ams_auto_refill", "ams_read_insert", "ams_read_startup", "ams_remaining"),
			arg("value", "string", "Whole number, on or off", "required"), arg("fan", "string", "Fan name from printer_status"), arg("option", "string", "Option name from printer_status"), arg("extruder", "integer", "For printers with several nozzles"), arg("confirm", "boolean", "User agreed; needed for heat, fans, speed, flow and Z")}, mcpDevice},
		{"printer_ams", "Filament trays (AMS, CFS): list them, set what is in one, choose its library filament, load, unload, read a spool tag or dry.", "danger", []mcpArg{
			printer, arg("action", "string", "Default list. assign picks the library filament for slicing. dry with hours=0 stops", "list", "refresh", "set_tray", "assign", "unassign", "load", "unload", "read_tag", "dry"),
			arg("slot", "string", "Like ams0.2 or ext"), arg("filament", "string", "Library filament"), arg("colour", "string", "#RRGGBB"), arg("type", "string", "Like PLA"), arg("unit", "integer", "AMS unit to dry"), arg("temp", "integer", "Drying °C"), arg("hours", "integer", "Drying time"), arg("confirm", "boolean", "Needed to load, unload, read_tag and dry"), verbose}, mcpAMS},
		{"printer_macro", "Run a Klipper macro or raw G-code. Without name or gcode it lists the macros.", "danger", []mcpArg{
			printer, arg("name", "string", "Macro"), arg("gcode", "string", "One or more lines"), arg("while_printing", "boolean", "Send gcode during a print"), arg("wait_seconds", "integer", "Default 10"), confirm}, mcpMacro},
		{"printer_skip_objects", "Skip failed objects of a running print. Without objects it lists them.", "danger", []mcpArg{printer, arg("objects", "strings", "Object ids"), confirm}, mcpSkip},
		{"printer_manage", "Find printers on the network and add, change, test or delete their connections.", "danger", []mcpArg{
			arg("action", "string", "Default list. save adds or changes; fields you leave out keep their value", "list", "discover", "test", "save", "adopt", "delete"),
			arg("printer", "string", "Library printer"), arg("kind", "string", "Connection type", sortedKeys(printerDrivers)...),
			arg("name", "string", "Own name"), arg("host", "string", "IP, for Bambu, Creality and Flashforge"), arg("url", "string", "For HTTP printers"), arg("serial", "string", "Bambu, Flashforge"), arg("access_code", "string", "Bambu, Flashforge"), arg("key", "string", "API key or password"),
			arg("auth", "string", "PrusaLink", "apikey", "digest"), arg("username", "string", "PrusaLink"), arg("slug", "string", "Repetier"), arg("model", "string", "Printer model"), arg("web_ui", "string", "Address of its web page"), arg("clear_key", "boolean", "Forget the saved key"), arg("id", "string", "Unassigned connection to adopt"), confirm}, mcpManage},
		{"printer_credentials", "Stored address, serial, access code, API key or password of a printer, with MQTT, FTPS, Moonraker or OctoPrint connection details, so you can talk to it directly when no other tool fits. Needs an admin token.", "read", []mcpArg{printer}, mcpCredentials},
		{"camera_snapshot", "Photo of the build plate from the printer's camera.", "read", []mcpArg{printer, arg("camera", "string", "Id or name"), arg("max_px", "integer", "Longest side, default 1024, 0 for full size"), arg("output_path", "string", "Save the JPEG here instead", "files")}, mcpCamera},
		{"printer_job_thumbnail", "Picture of the model a printer is working on.", "read", []mcpArg{printer, arg("output_path", "string", "Save the PNG here instead", "files")}, mcpJobThumbnail},
	}
}
