package main

import (
	"bufio"
	"bytes"
	"cmp"
	"context"
	"encoding/base64"
	"encoding/binary"
	"encoding/json"
	"errors"
	"fmt"
	"io"
	"math"
	"net/url"
	"os"
	"path/filepath"
	"regexp"
	"slices"
	"strconv"
	"strings"
	"time"
)

func mcpSave(path string, from io.Reader) error {
	if err := os.MkdirAll(filepath.Dir(path), 0o755); err != nil {
		return err
	}
	tmp, err := os.CreateTemp(filepath.Dir(path), ".pancake-mcp-*")
	if err != nil {
		return err
	}
	defer os.Remove(tmp.Name())
	_, err = io.Copy(tmp, from)
	if err = errors.Join(err, tmp.Chmod(0o644), tmp.Close()); err != nil {
		return err
	}
	return os.Rename(tmp.Name(), path)
}

var mcpModelArgs = []mcpArg{
	arg("file_path", "string", "Local STL, OBJ, 3MF, STEP or DRC", "files"),
	arg("url", "string", "Direct link or a Printables or GitHub page"),
	arg("sha256", "string", "File already sent to /api/v1/files"),
	arg("content_base64", "string", "Small file inline"),
	arg("filename", "string", "Needed with sha256 and content_base64"),
}

func (a *mcpAPI) model(in mcpArgs) (SpecFile, error) {
	given := []string{}
	for _, name := range []string{"file_path", "url", "sha256", "content_base64"} {
		if in.text(name) != "" {
			given = append(given, name)
		}
	}
	name := filepath.Base(in.or("filename", "model.stl"))
	next := "pass file_path"
	if !a.offers() {
		next = mcpRemoteFiles
	}
	if len(given) == 0 {
		return SpecFile{}, mcpBad("model_missing", next, "there is no model yet")
	}
	if len(given) > 1 {
		return SpecFile{}, mcpBad("model_missing", next, "give the model one way, not as %s", strings.Join(given, " and "))
	}
	if given[0] != "file_path" && given[0] != "url" && in.text("filename") == "" {
		return SpecFile{}, mcpBad("argument_missing", "call again with filename", "filename tells the format, like part.stl")
	}
	switch given[0] {
	case "file_path":
		return a.upload(in.text("file_path"))
	case "sha256":
		return SpecFile{Name: name, SHA256: strings.ToLower(in.text("sha256"))}, nil
	case "content_base64":
		raw, err := base64.StdEncoding.DecodeString(in.text("content_base64"))
		if err != nil {
			return SpecFile{}, mcpBad("argument_invalid", "send standard base64", "content_base64 can't be decoded")
		}
		out := SpecFile{Name: name}
		return out, a.do("POST", "/api/v1/files", io.Reader(bytes.NewReader(raw)), nil, &out)
	}
	files, err := a.importURL(in)
	if err != nil {
		return SpecFile{}, err
	}
	if len(files) != 1 || files[0].SHA256 == "" {
		known := []string{}
		for _, f := range files {
			known = append(known, f.Name+" "+f.URL)
		}
		return SpecFile{}, &mcpProblem{Message: "that page has several files", Code: "url_ambiguous", Known: known, Next: "call again with the url of one file"}
	}
	return SpecFile{Name: files[0].Name, SHA256: files[0].SHA256}, nil
}

func (a *mcpAPI) importURL(in mcpArgs) ([]urlImportFile, error) {
	var reply urlImportResult
	body := map[string]string{"url": in.text("url"), "name": in.text("filename")}
	return reply.Files, a.fetchImport(body, &reply)
}

func (a *mcpAPI) fetchImport(body map[string]string, reply *urlImportResult) error {
	return a.do("POST", "/api/v1/imports/url", body, nil, reply)
}

func (a *mcpAPI) solid(in mcpArgs) (SpecFile, error) {
	path := in.text("file_path")
	if path == "" || !a.files {
		file, err := a.model(in)
		if err != nil || a.host == nil || !a.host.server.blobs.has(file.SHA256) {
			return file, err
		}
		in, path = mcpArgs{"filename": must(json.Marshal(file.Name)), "sha256": must(json.Marshal(file.SHA256))}, a.host.server.blobs.path(file.SHA256)
	}
	name := cmp.Or(in.text("filename"), filepath.Base(path))
	raw, err := mcpBinarySTL(a.ctx, path, name)
	if err != nil {
		return SpecFile{}, err
	}
	if raw == nil {
		return a.model(in)
	}
	out := SpecFile{Name: strings.TrimSuffix(name, filepath.Ext(name)) + ".stl"}
	return out, a.do("POST", "/api/v1/files", io.Reader(bytes.NewReader(raw)), nil, &out)
}

func mcpBinarySTL(ctx context.Context, path, name string) ([]byte, error) {
	obj := strings.EqualFold(filepath.Ext(name), ".obj")
	if !obj && !strings.EqualFold(filepath.Ext(name), ".stl") {
		return nil, mcpBad("format_unsupported", "export the model as STL or OBJ", "top_surfaces reads STL and OBJ, not %s", filepath.Ext(name))
	}
	if !obj {
		if _, err := readBinarySTL(path); err == nil {
			return nil, nil
		}
	}
	f, err := os.Open(path)
	if err != nil {
		return nil, mcpBad("file_unreadable", "check file_path", "%v", err)
	}
	defer f.Close()
	points, corners := [][3]float32{}, []int{}
	scanner := bufio.NewScanner(f)
	scanner.Buffer(make([]byte, 64<<10), 16<<20)
	for n := 0; scanner.Scan(); n++ {
		if n%4096 == 0 && ctx.Err() != nil {
			return nil, ctx.Err()
		}
		words := strings.Fields(scanner.Text())
		if len(words) < 4 {
			continue
		}
		switch words[0] {
		case "v", "vertex":
			var p [3]float32
			for i := range p {
				v, _ := strconv.ParseFloat(words[i+1], 32)
				p[i] = float32(v)
			}
			if points = append(points, p); !obj {
				corners = append(corners, len(points)-1)
			}
		case "f":
			face := []int{}
			for _, word := range words[1:] {
				at, _ := strconv.Atoi(strings.SplitN(word, "/", 2)[0])
				if at < 0 {
					at += len(points) + 1
				}
				face = append(face, at-1)
			}
			for i := 2; obj && i < len(face); i++ {
				corners = append(corners, face[0], face[i-1], face[i])
			}
		}
	}
	corners = corners[:len(corners)/3*3]
	if scanner.Err() != nil || len(corners) == 0 || slices.ContainsFunc(corners, func(at int) bool { return at < 0 || at >= len(points) }) {
		return nil, mcpBad("model_unreadable", "export it as binary STL", "%s has no triangles that can be read", name)
	}
	var out bytes.Buffer
	out.Write(make([]byte, 80))
	binary.Write(&out, binary.LittleEndian, uint32(len(corners)/3))
	for i := 0; i < len(corners); i += 3 {
		binary.Write(&out, binary.LittleEndian, [4][3]float32{{}, points[corners[i]], points[corners[i+1]], points[corners[i+2]]})
		out.Write([]byte{0, 0})
	}
	return out.Bytes(), nil
}

type mcpSliceRow struct {
	ID       string          `json:"id"`
	State    JobState        `json:"state"`
	Model    string          `json:"model,omitempty"`
	Printer  string          `json:"printer,omitempty"`
	Method   string          `json:"method,omitempty"`
	Created  string          `json:"created,omitempty"`
	Stage    string          `json:"stage,omitempty"`
	Progress *float64        `json:"progress,omitempty"`
	Queue    int             `json:"queue_position,omitempty"`
	ETA      *float64        `json:"eta_s,omitempty"`
	Error    string          `json:"error,omitempty"`
	Code     string          `json:"error_code,omitempty"`
	File     string          `json:"file,omitempty"`
	Bytes    int64           `json:"bytes,omitempty"`
	TimeS    float64         `json:"time_s,omitempty"`
	Grams    float64         `json:"filament_g,omitempty"`
	Filament []sliceFilament `json:"filament,omitempty"`
	Stiff    []partStiffness `json:"stiffness,omitempty"`
	Clear    string          `json:"head_clearance,omitempty"`
	Warnings []string        `json:"warnings,omitempty"`
	Ignored  []string        `json:"ignored_settings,omitempty"`
	Next     string          `json:"next,omitempty"`
}

type mcpSliceWire struct {
	ID       string    `json:"id"`
	State    JobState  `json:"lifecycle_state"`
	Created  time.Time `json:"created"`
	Stage    string    `json:"stage"`
	Progress *float64  `json:"progress"`
	Queue    int       `json:"queue_position"`
	ETA      *float64  `json:"eta_seconds"`
	Error    string    `json:"error"`
	Code     string    `json:"error_code"`
	Request  struct {
		Files      []string `json:"files"`
		Ignored    []string `json:"ignored_settings"`
		Stiffness  bool     `json:"stiffness"`
		Submission struct {
			Printer string `json:"printer"`
		} `json:"submission"`
	} `json:"request"`
	Result *SliceResult    `json:"result"`
	Record json.RawMessage `json:"record"`
}

func (a *mcpAPI) slice(method, path string, body any, headers map[string]string) (view mcpSliceWire, raw json.RawMessage, err error) {
	if err = a.do(method, path, body, headers, &raw); err == nil {
		err = json.Unmarshal(raw, &view)
	}
	return view, raw, err
}

func mcpSliceView(view mcpSliceWire, listed bool) mcpSliceRow {
	row := mcpSliceRow{ID: view.ID, State: view.State, Error: view.Error, Code: view.Code, Ignored: view.Request.Ignored, Printer: view.Request.Submission.Printer}
	if len(view.Request.Files) > 0 {
		row.Model = view.Request.Files[0]
	}
	if !view.State.Finished() {
		row.Stage, row.Progress, row.Queue, row.ETA = view.Stage, view.Progress, view.Queue, view.ETA
	}
	if r := view.Result; r != nil {
		row.Method, row.File, row.Bytes, row.TimeS, row.Clear, row.Warnings, row.Stiff = r.Method, r.File, r.Bytes, r.TimeS, r.Clearance.Verdict, r.Warnings, r.Stiffness
		for _, f := range r.Filament {
			row.Grams += f.G
		}
		row.Grams = math.Round(row.Grams*100) / 100
		if len(r.Filament) > 1 {
			row.Filament = r.Filament
		}
		for i := range row.Filament {
			row.Filament[i].G, row.Filament[i].MM = math.Round(row.Filament[i].G*100)/100, math.Round(row.Filament[i].MM)
		}
		for i := range row.Stiff {
			row.Stiff[i].Share = r2(row.Stiff[i].Share)
		}
		if view.Request.Stiffness && len(row.Stiff) == 0 {
			row.Warnings = append(row.Warnings, "the stiffness of this slice isn't known")
		}
	}
	if listed {
		row.Created, row.Filament, row.Stiff, row.Ignored = view.Created.UTC().Format(time.RFC3339), nil, nil, nil
		if len(row.Warnings) > 1 {
			row.Warnings = append(row.Warnings[:1:1], fmt.Sprintf("and %d more", len(row.Warnings)-1))
		}
		return row
	}
	switch {
	case !view.State.Finished():
		row.Next = "get_job with wait_seconds"
	case row.Code != "":
		row.Next = mcpAdvice[row.Code]
	}
	return row
}

func mcpWait(in mcpArgs, fallback int) map[string]string {
	if wait := max(0, min(in.whole("wait_seconds", fallback), 55)); wait > 0 {
		return map[string]string{"Prefer": "wait=" + strconv.Itoa(wait)}
	}
	return map[string]string{}
}

func (a *mcpAPI) submit(spec any, wait map[string]string) (mcpSliceWire, json.RawMessage, error) {
	wait["Idempotency-Key"] = "mcp-" + randomText(12)
	return a.slice("POST", "/api/v1/slices", spec, wait)
}

func mcpSlice(a *mcpAPI, in mcpArgs) (any, error) {
	file, err := a.model(in)
	if err != nil {
		return nil, err
	}
	spec := SliceSpec{Files: []SpecFile{file}, Printer: &ProfileRef{Name: in.text("printer")}, Slot: in.text("slot"), Slots: in.list("slots"), Method: in.text("method"), Output: in.text("output"),
		Orient: in.on("orient"), LowMemory: in.on("low_memory"), Stiffness: in.on("stiffness"), Events: in.list("events")}
	_ = json.Unmarshal(in["settings"], &spec.Settings)
	for key, value := range spec.Settings {
		var plain any
		if json.Unmarshal(value, &plain) == nil {
			if on, ok := plain.(bool); ok {
				spec.Settings[key], _ = json.Marshal(strconv.Itoa(boolInt(on)))
			}
		}
	}
	if in.has("plate_index") {
		spec.PlateIndex = ptr(in.whole("plate_index", 1))
	}
	if name := in.text("process"); name != "" {
		spec.Process = &ProfileRef{Name: name}
	}
	if names := in.list("filaments"); len(names) > 0 {
		spec.Filaments = &FilamentRefs{}
		for _, name := range names {
			spec.Filaments.List = append(spec.Filaments.List, ProfileRef{Name: name})
		}
	}
	placed := in.has("copies") || in.has("scale") || in.has("rotate")
	if placed {
		if spec.Plate, err = a.arranged(spec, in); err != nil {
			return nil, err
		}
	}
	view, raw, err := a.submit(spec, mcpWait(in, 25))
	if err != nil {
		return nil, err
	}
	if in.on("verbose") {
		return raw, nil
	}
	return mcpSliceView(view, false), nil
}

func mcpPlace(rotate []float64, scale float64) map[string]any {
	turn := [3]float64{}
	for i := range min(len(rotate), 3) {
		turn[i] = rotate[i] * math.Pi / 180
	}
	return map[string]any{"rotation": turn, "scale": [3]float64{scale, scale, scale}}
}

func (a *mcpAPI) arranged(spec SliceSpec, in mcpArgs) (json.RawMessage, error) {
	name := spec.Files[0].Name
	if strings.EqualFold(filepath.Ext(name), ".3mf") {
		return nil, mcpBad("transform_unsupported", "slice_model without copies, scale and rotate", "a 3MF project keeps its own placement")
	}
	copies, scale, rotate := in.whole("copies", 1), in.number("scale", 1), []float64{}
	_ = json.Unmarshal(in["rotate"], &rotate)
	if copies < 1 || copies > 200 || scale <= 0 || scale > 100 || in.has("rotate") && len(rotate) != 3 {
		return nil, mcpBad("argument_invalid", "copies 1 to 200, scale above 0, rotate [x,y,z] in degrees", "copies, scale or rotate is out of range")
	}
	places := make([]map[string]any, copies)
	for i := range places {
		places[i] = map[string]any{"transform": mcpPlace(rotate, scale), "z": 0}
	}
	entry := map[string]any{"file": name, "name": strings.TrimSuffix(name, filepath.Ext(name)), "extruder": 1, "instances": places}
	plate := map[string]any{"objects": []any{entry}}
	layout := spec
	layout.Operation, layout.Method, layout.Output, layout.ArrangeRotation = "arrange", "", "", ptr(!in.has("rotate"))
	layout.Plate, _ = json.Marshal(plate)
	placements, err := a.placements(layout)
	if err != nil {
		return nil, err
	}
	for i, at := range placements[0].Instances {
		if i >= len(places) {
			break
		}
		if at.Plate == nil || *at.Plate != 1 {
			return nil, mcpBad("plate_full", "call again with fewer copies or a smaller scale", "only %d of %d copies fit on the plate", mcpFitting(placements), copies)
		}
		turn := append([]float64{}, rotate...)
		for len(turn) < 3 {
			turn = append(turn, 0)
		}
		turn[2] += at.Rot
		places[i] = map[string]any{"transform": mcpPlace(turn, scale), "x": at.X, "y": at.Y, "z": 0}
	}
	entry["instances"] = places
	return json.Marshal(plate)
}

type mcpPlacement struct {
	Instances []struct {
		Plate     *int `json:"plate"`
		X, Y, Rot float64
	} `json:"instances"`
}

func mcpFitting(list []mcpPlacement) int {
	n := 0
	for _, o := range list {
		for _, at := range o.Instances {
			n += boolInt(at.Plate != nil && *at.Plate == 1)
		}
	}
	return n
}

func (a *mcpAPI) placements(spec SliceSpec) ([]mcpPlacement, error) {
	view, _, err := a.submit(spec, map[string]string{"Prefer": "wait=55"})
	if err != nil {
		return nil, err
	}
	if view, _, err = a.slice("GET", "/api/v1/slices/"+view.ID+"?full=1", nil, map[string]string{"Prefer": "wait=30"}); err != nil {
		return nil, err
	}
	var out struct {
		Objects []mcpPlacement `json:"objects"`
	}
	if view.State != StateDone || json.Unmarshal(view.Record, &out) != nil || len(out.Objects) == 0 {
		return nil, mcpBad("arrange_failed", "check the model and the printer", "couldn't place the model on the plate: %s", cmp.Or(view.Error, string(view.State)))
	}
	return out.Objects, nil
}

func mcpJobPath(in mcpArgs, tail string) string {
	return "/api/v1/slices/" + url.PathEscape(in.text("job_id")) + tail
}

func mcpGetJob(a *mcpAPI, in mcpArgs) (any, error) {
	query := map[bool]string{true: "?full=1"}[in.on("verbose")]
	view, raw, err := a.slice("GET", mcpJobPath(in, query), nil, mcpWait(in, 0))
	if err != nil {
		return nil, err
	}
	if in.on("verbose") {
		return raw, nil
	}
	return mcpSliceView(view, false), nil
}

func mcpListJobs(a *mcpAPI, in mcpArgs) (any, error) {
	var views []mcpSliceWire
	if err := a.get("/api/v1/slices", &views); err != nil {
		return nil, err
	}
	rows, state, limit := []mcpSliceRow{}, in.text("state"), max(1, in.whole("limit", 10))
	total := 0
	for _, view := range views {
		active := !view.State.Finished()
		if state != "" && !(state == "active" && active) && string(view.State) != state {
			continue
		}
		if total++; len(rows) < limit {
			rows = append(rows, mcpSliceView(view, true))
		}
	}
	return map[string]any{"jobs": rows, "total": total}, nil
}

func mcpCancelJob(a *mcpAPI, in mcpArgs) (any, error) {
	if in.on("delete") {
		if err := in.confirmed("deleting a slice"); err != nil {
			return nil, err
		}
		return a.pass("DELETE", mcpJobPath(in, ""), nil)
	}
	view, _, err := a.slice("POST", mcpJobPath(in, "/cancel"), nil, nil)
	if err != nil {
		return nil, err
	}
	return mcpSliceView(view, false), nil
}

func mcpDownload(a *mcpAPI, in mcpArgs) (any, error) {
	path := mcpJobPath(in, "/gcode"+mcpQuery("format", in.text("format")))
	target := in.text("output_path")
	if target == "" {
		if err := a.do("GET", mcpJobPath(in, ""), nil, nil, nil); err != nil {
			return nil, err
		}
		if a.files {
			return nil, in.need("output_path")
		}
		return map[string]any{"download": path, "how": "GET this path on the same server with the same Authorization header", "next": "slice_inspect search=... reads single lines"}, nil
	}
	resp, stop, err := a.stream(path)
	if err != nil {
		return nil, err
	}
	defer stop()
	if err := mcpSave(target, resp.Body); err != nil {
		return nil, err
	}
	info, err := os.Stat(target)
	if err != nil {
		return nil, err
	}
	return map[string]any{"path": target, "bytes": info.Size()}, nil
}

func mcpInspect(a *mcpAPI, in mcpArgs) (any, error) {
	search := in.text("search")
	if search == "" {
		return a.pass("GET", mcpJobPath(in, "/inspect"), nil)
	}
	pattern, err := regexp.Compile("(?i)" + search)
	if err != nil {
		pattern = regexp.MustCompile("(?i)" + regexp.QuoteMeta(search))
	}
	resp, stop, err := a.stream(mcpJobPath(in, "/gcode?format=gcode"))
	if err != nil {
		return nil, err
	}
	defer stop()
	type hit struct {
		Line  int    `json:"line"`
		Layer int    `json:"layer,omitempty"`
		Text  string `json:"text"`
	}
	hits, total, number, layer, limit := []hit{}, 0, 0, 0, max(1, min(in.whole("limit", 20), 200))
	reader := bufio.NewReaderSize(resp.Body, 256<<10)
	for {
		line, err := reader.ReadSlice('\n')
		for errors.Is(err, bufio.ErrBufferFull) {
			_, err = reader.ReadSlice('\n')
		}
		if len(line) > 0 {
			number++
			if bytes.HasPrefix(line, []byte(";LAYER_CHANGE")) || bytes.HasPrefix(line, []byte("; CHANGE_LAYER")) {
				layer++
			}
			text := line
			if key, _, found := bytes.Cut(line, []byte(" = ")); found && line[0] == ';' {
				text = key
			}
			if pattern.Match(text) {
				if total++; len(hits) < limit {
					text := strings.TrimRight(string(line), "\r\n")
					hits = append(hits, hit{number, layer, text[:min(len(text), 200)]})
				}
			}
		}
		if errors.Is(err, io.EOF) {
			return map[string]any{"matches": total, "lines": number, "hits": hits}, nil
		}
		if err != nil {
			return nil, err
		}
	}
}

func mcpCompare(a *mcpAPI, in mcpArgs) (any, error) {
	var out SliceCompare
	if err := a.get(mcpJobPath(in, "/compare"+mcpQuery("to", in.text("compare_to"))), &out); err != nil {
		return nil, err
	}
	if in.on("verbose") {
		return out, nil
	}
	changed, same := map[string][]*float64{}, []string{}
	for name, d := range out.Deltas {
		if d.Delta != nil && *d.Delta == 0 || d.A == nil && d.B == nil {
			same = append(same, name)
			continue
		}
		changed[name] = []*float64{d.A, d.B, d.Delta}
	}
	slices.Sort(same)
	return map[string]any{"a": out.A, "b": out.B, "changed": changed, "columns": "a, b, b-a", "same": same}, nil
}

func mcpRender(a *mcpAPI, in mcpArgs) (any, error) {
	number := func(name string) string {
		if !in.has(name) {
			return ""
		}
		return strconv.FormatFloat(in.number(name, 0), 'f', -1, 64)
	}
	travels := ""
	if in.on("show_travels") {
		travels = "1"
	}
	var raw bytes.Buffer
	if err := a.get(mcpJobPath(in, "/render"+mcpQuery("mode", in.text("mode"), "layer", number("layer"), "z", number("z"), "bbox", in.text("bbox"), "zoom", in.text("zoom"),
		"color_by", in.text("color_by"), "show_travels", travels, "compare_to", in.text("compare_to"))), &raw); err != nil {
		return nil, err
	}
	if in.has("output_path") {
		return a.keepPicture(in, map[string]any{}, raw.Bytes(), "image/png")
	}
	return mcpCallResult{Content: []mcpContent{mcpImage(raw.Bytes(), "image/png")}}, nil
}

func (a *mcpAPI) head(in mcpArgs) (string, error) {
	if head := in.text("head"); head != "" {
		return head, nil
	}
	if err := in.need("printer"); err != nil {
		return "", err
	}
	reply, err := a.resolve(in, map[string]any{"nonplanar_mode": "nonplanar_top"})
	if err != nil {
		return "", err
	}
	var head string
	for _, raw := range []json.RawMessage{reply.Print.Values["nonplanar_head"], reply.Printer.Values["nonplanar_head"]} {
		if head = firstText(raw); head != "" {
			return head, nil
		}
	}
	return "generic-conservative", nil
}

func mcpTopSurfaces(a *mcpAPI, in mcpArgs) (any, error) {
	head, err := a.head(in)
	if err != nil {
		return nil, err
	}
	file, err := a.solid(in)
	if err != nil {
		return nil, err
	}
	body := in.pick("max_angle", "ignore_duct")
	body["mode"] = "nonplanar_top"
	if body["max_angle"] == nil {
		body["max_angle"] = 45
	}
	body["head"], body["meshes"] = head, []map[string]any{{"sha256": file.SHA256, "rot_z": in.number("rot_z", 0)}}
	var reply struct {
		Objects []struct {
			Error   string `json:"error"`
			Regions []struct {
				Kind   string  `json:"kind"`
				Area   float64 `json:"area"`
				Span   float64 `json:"span"`
				Slope  float64 `json:"slope_max"`
				Status string  `json:"status"`
				Reason string  `json:"reason"`
				Limit  float64 `json:"limit_deg"`
			} `json:"regions"`
		} `json:"objects"`
	}
	if err := a.do("POST", "/api/v1/top-surfaces", body, nil, &reply); err != nil {
		return nil, err
	}
	if len(reply.Objects) == 0 || reply.Objects[0].Error != "" {
		message := "the model has no surfaces to check"
		if len(reply.Objects) > 0 {
			message = reply.Objects[0].Error
		}
		return nil, mcpBad("surfaces_failed", "send a watertight STL, OBJ or 3MF", "%s", message)
	}
	regions := reply.Objects[0].Regions
	slices.SortStableFunc(regions, func(a, b struct {
		Kind   string  `json:"kind"`
		Area   float64 `json:"area"`
		Span   float64 `json:"span"`
		Slope  float64 `json:"slope_max"`
		Status string  `json:"status"`
		Reason string  `json:"reason"`
		Limit  float64 `json:"limit_deg"`
	}) int {
		return cmp.Compare(b.Area, a.Area)
	})
	areas, rows, limit := map[string]float64{}, []map[string]any{}, 12
	if in.on("verbose") {
		limit = len(regions)
	}
	for i, r := range regions {
		areas[r.Status] = math.Round((areas[r.Status]+r.Area)*10) / 10
		if i < limit {
			row := map[string]any{"kind": r.Kind, "status": r.Status, "area_mm2": r2(r.Area), "height_mm": r2(r.Span), "steepest_deg": r2(r.Slope)}
			if r.Reason != "" {
				row["reason"] = r.Reason
			}
			if r.Limit != 0 {
				row["limit_deg"] = r2(r.Limit)
			}
			rows = append(rows, row)
		}
	}
	return map[string]any{"file": file, "head": head, "area_mm2_by_status": areas, "regions": rows, "region_count": len(regions)}, nil
}

func mcpStress(a *mcpAPI, in mcpArgs) (any, error) {
	sum := strings.ToLower(in.text("sha256"))
	if sum == "" {
		if in.text("file_path") == "" && in.text("content_base64") == "" {
			next := "call again with sha256 or content_base64"
			if a.offers() {
				next = "call again with file_path"
			}
			return nil, mcpBad("argument_missing", next, "there is no stress file yet")
		}
		if !in.has("filename") {
			in["filename"] = json.RawMessage(`"stress.frd"`)
		}
		file, err := a.model(in)
		if err != nil {
			return nil, err
		}
		sum = file.SHA256
	}
	body := in.pick("threshold", "tension_ratio")
	body["sha256"] = sum
	var report stressReport
	if err := a.do("POST", "/api/v1/stress/inspect", body, nil, &report); err != nil {
		return nil, err
	}
	settings := map[string]any{"nonplanar_mode": "stress", stressFileKey: "sha256:" + sum}
	for name, key := range map[string]string{"threshold": "nonplanar_stress_threshold", "tension_ratio": "nonplanar_stress_tension_ratio"} {
		if in.has(name) {
			settings[key] = in.number(name, 0)
		}
	}
	out := map[string]any{"sha256": sum, "summary": report.Summary, "bbox": report.Box, "settings": settings, "next": "slice_model with these settings"}
	if in.on("verbose") {
		out["vectors"] = report.Vectors
	}
	return out, nil
}

func (a *mcpAPI) follow(t Transfer, seconds int) (any, error) {
	until := time.Now().Add(time.Duration(max(0, min(seconds, 55))) * time.Second)
	for t.active() && time.Now().Before(until) {
		select {
		case <-a.ctx.Done():
			return nil, context.DeadlineExceeded
		case <-time.After(400 * time.Millisecond):
		}
		next := t
		if err := a.get("/api/v1/slices/"+url.PathEscape(t.Job)+"/send", &next); err != nil {
			break
		}
		t = next
	}
	out := map[string]any{"transfer": t.ID, "job_id": t.Job, "printer": t.Printer, "file": t.Filename, "state": t.State, "start": t.Start}
	if t.active() {
		out["sent_percent"], out["next"] = t.Sent*100/max(t.Total, 1), "printer_status shows the rest"
	}
	if t.Layer > 0 {
		out["layer"] = t.Layer
	}
	for key, text := range map[string]string{"message": t.Message, "error": t.Error, "outcome": t.Outcome, "recovery": t.Recovery, "print_id": t.Print} {
		if text != "" {
			out[key] = text
		}
	}
	result := mcpText(out)
	result.IsError = t.State == TransferFailed
	return result, nil
}

func mcpSend(a *mcpAPI, in mcpArgs) (any, error) {
	job := in.text("job_id")
	if (job == "") == (in.text("file_path") == "" && in.text("sha256") == "") {
		return nil, mcpBad("argument_missing", "slice_model gives a job_id", "send one thing: job_id, or a G-code file")
	}
	if in.on("dry_run") {
		if job == "" {
			return nil, mcpBad("argument_missing", "slice_model gives a job_id", "dry_run needs job_id")
		}
		return mcpPreflight(a, in, false)
	}
	if err := in.confirmed("sending to a printer"); err != nil {
		return nil, err
	}
	id, err := a.printer(in.text("printer"))
	if err != nil {
		return nil, err
	}
	start := job != ""
	if in.has("start") {
		start = in.on("start")
	}
	var transfer Transfer
	if job == "" {
		f, name, err := a.contents(in)
		if err != nil {
			return nil, err
		}
		defer f.Close()
		err = a.do("POST", "/api/v1/printer-connections/"+url.PathEscape(id)+"/files"+mcpQuery("name", name, "start", strconv.FormatBool(start)), io.Reader(f), nil, &transfer)
		if err != nil {
			return nil, err
		}
		return a.follow(transfer, in.whole("wait_seconds", 20))
	}
	body := map[string]any{}
	_ = json.Unmarshal(in["options"], &body)
	body["printer"], body["start"] = id, start
	if err := a.do("POST", mcpJobPath(in, "/send"), body, nil, &transfer); err != nil {
		return nil, err
	}
	return a.follow(transfer, in.whole("wait_seconds", 20))
}

const mcpSendOptions = "filename, bed_leveling, flow_cali, timelapse, vibration_cali, trays {\"1\":\"ams0.2\"}, override [slot], accept [pre-flight error]"

func mcpSliceTools() []mcpTool {
	job := arg("job_id", "string", "Slice id", "required")
	verbose := arg("verbose", "boolean", "Full answer")
	return []mcpTool{
		{"slice_model", "Slice a model for a printer and return time, filament, warnings and head clearance. The printer's own profiles apply unless you name others. For huge models pass low_memory=true.", "write", append(slices.Clone(mcpModelArgs),
			arg("printer", "string", "Library printer or bundled printer name", "required"),
			arg("process", "string", "Process profile"), arg("filaments", "strings", "One per slot"),
			arg("slot", "string", "Printer slot to use, like 2 or ams0.1"), arg("slots", "strings", "Slots in extruder order"),
			arg("method", "string", "off, nonplanar_top for curved tops, or another id from list_profiles kind=methods"),
			arg("settings", "object", "Overrides by setting key; list_profiles kind=settings finds keys"),
			arg("copies", "integer", "Arranged on the plate"), arg("scale", "number", "1 is original size"), arg("rotate", "numbers", "[x,y,z] degrees"), arg("orient", "boolean", "Pick the best side down"),
			arg("plate_index", "integer", "Plate of a 3MF"), arg("events", "strings", "Like 5.2:pause or 10:change:2"), arg("output", "string", "File type", "gcode", "gcode.3mf"), arg("low_memory", "boolean", "Slower, for huge models"), arg("stiffness", "boolean", "Also report how stiff each part is next to a solid one"),
			arg("wait_seconds", "integer", "0-55, default 25"), verbose), mcpSlice},
		{"get_job", "State and result of a slice, waiting for it if asked.", "read", []mcpArg{job, arg("wait_seconds", "integer", "0-55, default 0"), verbose}, mcpGetJob},
		{"list_jobs", "Recent slices, newest first.", "read", []mcpArg{arg("state", "string", "Only these", "active", "done", "failed", "cancelled"), arg("limit", "integer", "Default 10")}, mcpListJobs},
		{"cancel_job", "Cancel a slice, or delete a finished one.", "danger", []mcpArg{job, arg("delete", "boolean", "Delete it"), arg("confirm", "boolean", "Needed to delete")}, mcpCancelJob},
		{"slice_inspect", "Check a finished slice: temperatures, flow, layer times, adhesion, risky spots, curved area. With search it finds G-code lines.", "read", []mcpArg{job, arg("search", "string", "Text or regular expression"), arg("limit", "integer", "Lines, default 20")}, mcpInspect},
		{"slice_compare", "What changed between two slices.", "read", []mcpArg{job, arg("compare_to", "string", "Second job id", "required"), verbose}, mcpCompare},
		{"slice_render", "Picture of the toolpaths: four views, or one layer.", "read", []mcpArg{job, arg("mode", "string", "Default sheet", "sheet", "layer"), arg("layer", "integer", "Layer number"), arg("z", "number", "mm"), arg("bbox", "string", "x0,y0,x1,y1 in mm"), arg("zoom", "string", "Like hotspot:0 from slice_inspect"),
			arg("color_by", "string", "Colours", "feature", "speed", "flow", "extruder", "z_delta"), arg("show_travels", "boolean", "Draw travel moves"), arg("compare_to", "string", "Second job id"), arg("output_path", "string", "Save the PNG here instead", "files")}, mcpRender},
		{"top_surfaces", "Which top surfaces of a model a printer can print curved, and why others stay flat.", "read", append(slices.Clone(mcpModelArgs),
			arg("printer", "string", "Library printer"), arg("head", "string", "Print head profile instead of printer"), arg("max_angle", "number", "Default 45"), arg("ignore_duct", "boolean", "Leave the fan duct out of the check"), arg("rot_z", "number", "Degrees"), verbose), mcpTopSurfaces},
		{"stress_inspect", "Read an FEA stress result (.frd) and give the settings that slice a part along its stress.", "read", []mcpArg{
			arg("file_path", "string", "Local CalculiX .frd", "files"), arg("sha256", "string", "File already sent to /api/v1/files"), arg("content_base64", "string", "Small file inline"), arg("filename", "string", "Optional"),
			arg("threshold", "number", "0.05 to 0.95, default 0.3"), arg("tension_ratio", "number", "0 to 5, default 0.5"), arg("verbose", "boolean", "Also the stress vectors")}, mcpStress},
		{"download_job", "Save the G-code or .gcode.3mf of a finished slice.", "read", []mcpArg{job, arg("output_path", "string", "Where to save it", "required", "files"), arg("format", "string", "File type", "gcode", "gcode.3mf")}, mcpDownload},
		{"send_job", "Send a slice to a printer and start it. dry_run=true only checks. Waits for the upload.", "danger", []mcpArg{
			arg("job_id", "string", "Slice id"), arg("file_path", "string", "A .gcode or .gcode.3mf instead of job_id", "files"), arg("sha256", "string", "Or one already sent to /api/v1/files"), arg("filename", "string", "Needed with sha256"), arg("printer", "string", "Connected printer", "required"), arg("start", "boolean", "Default true for job_id, false for a file"),
			arg("options", "object", mcpSendOptions), arg("dry_run", "boolean", "Only check"), arg("wait_seconds", "integer", "Default 20"), arg("confirm", "boolean", "User agreed")}, mcpSend},
	}
}
