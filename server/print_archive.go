package main

import (
	"archive/zip"
	"cmp"
	"encoding/json"
	"errors"
	"fmt"
	"image"
	"image/color"
	"image/png"
	"io"
	"log"
	"math"
	"net/http"
	"os"
	"path/filepath"
	"slices"
	"strconv"
	"strings"
	"sync"
	"time"

	"github.com/OrcaSlicer/OrcaSlicer/server/resolve"
)

type printMaterial struct {
	Filament int     `json:"filament"`
	Type     string  `json:"type"`
	Color    string  `json:"color,omitempty"`
	G        float64 `json:"g,omitempty"`
}

type printNozzle struct {
	Extruder int     `json:"extruder"`
	Diameter float64 `json:"diameter"`
}

type printRecord struct {
	ID          string           `json:"id"`
	Filename    string           `json:"filename"`
	Output      string           `json:"output"`
	Plate       int              `json:"plate"`
	Created     time.Time        `json:"created"`
	Bytes       int64            `json:"bytes"`
	TimeS       float64          `json:"time_s,omitempty"`
	Grams       float64          `json:"grams,omitempty"`
	Model       string           `json:"model,omitempty"`
	Nozzles     []printNozzle    `json:"nozzles,omitempty"`
	Bed         []float64        `json:"bed,omitempty"`
	Materials   []printMaterial  `json:"materials"`
	Library     *resolve.Request `json:"library,omitempty"`
	FilamentMap string           `json:"filament_map,omitempty"`
	Mapping     *BambuJobMapping `json:"mapping,omitempty"`
	Project     string           `json:"project,omitempty"`
	Version     uint64           `json:"version,omitempty"`
	Fault       string           `json:"fault,omitempty"`
	Broken      bool             `json:"broken,omitempty"`
}

type printSummary struct {
	ID          string          `json:"id"`
	Filename    string          `json:"filename"`
	Plate       int             `json:"plate"`
	TimeS       float64         `json:"time_s,omitempty"`
	Grams       float64         `json:"grams,omitempty"`
	Model       string          `json:"model,omitempty"`
	Materials   []printMaterial `json:"materials"`
	Thumbnail   string          `json:"thumbnail,omitempty"`
	Reprintable bool            `json:"reprintable"`
}

type printArchive struct {
	dir     string
	quota   int64
	mu      sync.Mutex
	records map[string]*printRecord
}

const (
	printThumbnail     = "thumbnail.png"
	printArchiveSettle = time.Hour
)

func newPrintArchive(dir string, quota int64) *printArchive {
	return &printArchive{dir: filepath.Join(dir, "prints"), quota: quota, records: map[string]*printRecord{}}
}

func (a *printArchive) path(id string, name string) string { return filepath.Join(a.dir, id, name) }

func (a *printArchive) file(rec *printRecord) string { return a.path(rec.ID, "print."+rec.Output) }

func (a *printArchive) get(id string) *printRecord {
	if a == nil || !jobIDPattern.MatchString(id) {
		return nil
	}
	a.mu.Lock()
	defer a.mu.Unlock()
	if rec := a.records[id]; rec != nil {
		return rec
	}
	b, err := os.ReadFile(a.path(id, "print.json"))
	if err != nil {
		return nil
	}
	rec := &printRecord{}
	if err := json.Unmarshal(b, rec); err != nil || rec.ID != id {
		log.Printf("print archive %s: unreadable record: %v", id, err)
		return nil
	}
	a.records[id] = rec
	return rec
}

func (a *printArchive) summary(id string) *printSummary {
	rec := a.get(id)
	if rec == nil {
		return nil
	}
	sum := &printSummary{ID: rec.ID, Filename: rec.Filename, Plate: rec.Plate, TimeS: rec.TimeS, Grams: rec.Grams, Model: rec.Model, Materials: rec.Materials}
	if _, err := os.Stat(a.path(id, printThumbnail)); err == nil {
		sum.Thumbnail = "/api/prints/" + id + "/thumbnail"
	}
	_, err := storedSize(a.file(rec))
	sum.Reprintable = err == nil
	return sum
}

func copyStored(src, dst string) error {
	err := linkOrCopy(src, dst)
	if errors.Is(err, os.ErrNotExist) {
		err = linkOrCopy(src+packSuffix, dst+packSuffix)
	}
	return err
}

func (a *printArchive) touch(id string) error {
	a.mu.Lock()
	defer a.mu.Unlock()
	now := time.Now()
	return os.Chtimes(filepath.Join(a.dir, id), now, now)
}

func (a *printArchive) store(rec *printRecord, source string) error {
	if a.get(rec.ID) != nil {
		if _, err := storedSize(a.file(rec)); err == nil {
			return a.touch(rec.ID)
		}
	}
	if err := os.MkdirAll(a.dir, 0o700); err != nil {
		return err
	}
	tmp, err := os.MkdirTemp(a.dir, ".new-")
	if err != nil {
		return err
	}
	defer os.RemoveAll(tmp)
	if err := copyStored(source, filepath.Join(tmp, "print."+rec.Output)); err != nil {
		return err
	}
	b, err := json.Marshal(rec)
	if err != nil {
		return err
	}
	if err := durableWrite(filepath.Join(tmp, "print.json"), b); err != nil {
		return err
	}
	a.mu.Lock()
	defer a.mu.Unlock()
	final := filepath.Join(a.dir, rec.ID)
	if _, err := storedSize(a.file(rec)); err == nil {
		return nil
	}
	if thumb := filepath.Join(final, printThumbnail); os.Link(thumb, filepath.Join(tmp, printThumbnail)) == nil {
		os.Remove(thumb)
	}
	if err := os.RemoveAll(final); err != nil {
		return err
	}
	if err := os.Rename(tmp, final); err != nil {
		return err
	}
	a.records[rec.ID] = rec
	return syncWorkspaceDirectory(a.dir)
}

func (a *printArchive) prune(history, queued map[string]bool) {
	a.mu.Lock()
	defer a.mu.Unlock()
	entries, err := os.ReadDir(a.dir)
	if err != nil {
		return
	}
	type kept struct {
		file string
		size int64
		at   time.Time
	}
	files, total := []kept{}, int64(0)
	for _, entry := range entries {
		info, err := entry.Info()
		if err != nil || !entry.IsDir() {
			continue
		}
		id, dir := entry.Name(), filepath.Join(a.dir, entry.Name())
		settled := time.Since(info.ModTime()) > printArchiveSettle
		if !history[id] && !queued[id] {
			if settled {
				if err := os.RemoveAll(dir); err != nil {
					log.Printf("print archive: remove %s: %v", id, err)
				}
				delete(a.records, id)
			}
			continue
		}
		matches, _ := filepath.Glob(filepath.Join(dir, "print.gcode*"))
		for _, file := range matches {
			st, err := os.Stat(file)
			if err != nil {
				continue
			}
			total += st.Size()
			if !queued[id] && settled {
				files = append(files, kept{file, st.Size(), info.ModTime()})
			}
		}
	}
	if a.quota <= 0 {
		return
	}
	slices.SortFunc(files, func(x, y kept) int { return x.at.Compare(y.at) })
	for _, f := range files {
		if total <= a.quota {
			return
		}
		if err := os.Remove(f.file); err != nil {
			log.Printf("print archive: remove %s: %v", f.file, err)
			continue
		}
		total -= f.size
	}
}

func (a *printArchive) reset() {
	a.mu.Lock()
	defer a.mu.Unlock()
	a.records = map[string]*printRecord{}
}

func splitConfig(value string) []string {
	if value == "" {
		return nil
	}
	parts := strings.FieldsFunc(value, func(r rune) bool { return r == ';' || r == ',' })
	for i := range parts {
		parts[i] = strings.Trim(strings.TrimSpace(parts[i]), `"`)
	}
	return parts
}

func areaSize(points []string) []float64 {
	b := meshBounds{}
	for _, point := range points {
		x, y, ok := strings.Cut(strings.TrimSpace(point), "x")
		fx, ex := strconv.ParseFloat(x, 64)
		fy, ey := strconv.ParseFloat(y, 64)
		if !ok || ex != nil || ey != nil || b.add(meshPoint{fx, fy, 0}) != nil {
			return nil
		}
	}
	if len(points) < 3 {
		return nil
	}
	return []float64{b.max[0] - b.min[0], b.max[1] - b.min[1]}
}

func (s *Server) printRecord(j *Job) (*printRecord, error) {
	j.printMu.Lock()
	defer j.printMu.Unlock()
	if j.print != nil {
		return j.print, nil
	}
	size, err := storedSize(j.OutputPath(j.Request.Output))
	if err != nil {
		return nil, err
	}
	rec := &printRecord{ID: j.ID, Filename: j.DownloadName(), Output: j.Request.Output, Plate: max(1, j.Request.PlateIndex), Created: j.Created, Bytes: size, Materials: []printMaterial{}}
	rec.Project, rec.Version = s.workspace.versionOfJob(j.ID)
	for _, kv := range j.Request.Overrides {
		if kv[0] == "filament_map" {
			rec.FilamentMap = kv[1]
		}
	}
	config := gcodeConfig(j.OutputPath("gcode"))
	rec.Model, rec.Bed = config["printer_model"], areaSize(splitConfig(config["printable_area"]))
	if req := j.Request.Library; req != nil {
		rec.Library = &resolve.Request{Printer: req.Printer, Filaments: req.Filaments, Slots: req.Slots}
		if lib, err := s.libraryDocument(); err == nil && lib.Printers[req.Printer] != nil {
			rec.Model = cmp.Or(lib.Printers[req.Printer].Model, rec.Model)
		}
	}
	grams := map[int]float64{}
	var record sliceRecord
	if json.Unmarshal(j.Record(), &record) == nil && record.Statistics != nil {
		rec.Grams = record.Statistics.Grams
		rec.TimeS, _ = strconv.ParseFloat(record.Text["estimated_time_s"], 64)
		for _, extruder := range record.Statistics.Extruders {
			if extruder.G > 0 || extruder.MM > 0 {
				grams[extruder.ID] = extruder.G
			}
		}
	}
	rec.Fault, rec.Broken = record.Preflight.fault()
	if rec.Output == "gcode.3mf" {
		if rec.Mapping, err = readBambuJobMapping(j.OutputPath("gcode.3mf")); err != nil {
			return nil, err
		}
		for _, m := range rec.Mapping.Materials {
			if !m.Object && !m.Support {
				continue
			}
			rec.Materials = append(rec.Materials, printMaterial{Filament: m.Slot, Type: m.Type, Color: m.Color, G: grams[m.Slot-1]})
			if m.Slot >= 1 && m.Slot <= len(rec.Mapping.Filaments) && m.Diameter > 0 {
				rec.addNozzle(rec.Mapping.Filaments[m.Slot-1]-1, m.Diameter)
			}
		}
		j.print = rec
		return rec, nil
	}
	types, colors := splitConfig(config["filament_type"]), splitConfig(config["filament_colour"])
	if len(grams) == 0 {
		for i, text := range strings.Split(config["filament used [mm]"], ",") {
			if mm, err := strconv.ParseFloat(strings.TrimSpace(text), 64); err == nil && mm > 0 {
				grams[i] = 0
			}
		}
	}
	for i, kind := range types {
		g, used := grams[i]
		if !used && len(grams) > 0 {
			continue
		}
		m := printMaterial{Filament: i + 1, Type: kind, G: g}
		if i < len(colors) {
			m.Color = colors[i]
		}
		rec.Materials = append(rec.Materials, m)
	}
	diameters := splitConfig(config["nozzle_diameter"])
	for i, text := range diameters {
		d, err := strconv.ParseFloat(text, 64)
		if err != nil || d <= 0 || len(diameters) > 1 && len(diameters) == len(types) && !slices.ContainsFunc(rec.Materials, func(m printMaterial) bool { return m.Filament == i+1 }) {
			continue
		}
		rec.addNozzle(i, d)
	}
	j.print = rec
	return rec, nil
}

func (rec *printRecord) sendable(accept []string) bool {
	return rec.Fault == "" || !rec.Broken && slices.Contains(accept, rec.Fault)
}

func (rec *printRecord) addNozzle(extruder int, diameter float64) {
	n := printNozzle{max(0, extruder), diameter}
	if !slices.Contains(rec.Nozzles, n) {
		rec.Nozzles = append(rec.Nozzles, n)
	}
}

func (s *Server) archivePrint(j *Job, filename string) (*printRecord, error) {
	rec, err := s.printRecord(j)
	if err != nil {
		return nil, err
	}
	a := s.sends.archive
	if a.dir == "" {
		return nil, errors.New("printer connections are off")
	}
	if a.get(rec.ID) == nil && filename != "" {
		named := *rec
		named.Filename = filename
		rec = &named
	}
	if err := a.store(rec, j.OutputPath(rec.Output)); err != nil {
		return nil, err
	}
	if _, err := os.Stat(a.path(rec.ID, printThumbnail)); err != nil {
		moves := movesFile(j)
		if err := a.packagedThumbnail(rec); err != nil {
			go s.renderPrintThumbnail(rec, moves)
		}
	}
	history, queued := s.sends.history.prints(), s.sends.queue.prints()
	history[rec.ID] = true
	go a.prune(history, queued)
	return rec, nil
}

func (a *printArchive) packagedThumbnail(rec *printRecord) error {
	if rec.Output != "gcode.3mf" {
		return errors.New("no package")
	}
	z, err := zip.OpenReader(a.file(rec))
	if err != nil {
		return err
	}
	defer z.Close()
	want := fmt.Sprintf("Metadata/plate_%d.png", rec.Plate)
	for _, file := range z.File {
		if file.Name != want || file.UncompressedSize64 == 0 || file.UncompressedSize64 > 4<<20 {
			continue
		}
		r, err := file.Open()
		if err != nil {
			return err
		}
		defer r.Close()
		b, err := io.ReadAll(io.LimitReader(r, 4<<20))
		if err != nil || !strings.HasPrefix(http.DetectContentType(b), "image/png") {
			return cmp.Or(err, errors.New("not a PNG"))
		}
		return writeFileAtomic(a.path(rec.ID, printThumbnail), b)
	}
	return errors.New("no plate image")
}

func (s *Server) renderPrintThumbnail(rec *printRecord, moves string) {
	renderSem <- struct{}{}
	defer func() { <-renderSem }()
	st, err := readMoveStream(moves)
	if err != nil {
		return
	}
	img := drawPrint(st, rec.Materials)
	if img == nil {
		return
	}
	var b strings.Builder
	if png.Encode(&b, img) != nil {
		return
	}
	if err := writeFileAtomic(s.sends.archive.path(rec.ID, printThumbnail), []byte(b.String())); err != nil {
		log.Printf("print archive: thumbnail of %s: %v", rec.ID, err)
		return
	}
	s.sends.queue.touch()
	s.sends.hub.bump()
}

func drawPrint(st *moveStream, materials []printMaterial) image.Image {
	const width, height, scale = 240, 180, 2
	sc := &scene{st: st}
	b := newBox()
	for li := range st.layers {
		if lb := sc.rawBox(li, false); lb.valid() {
			b.add(lb.x0, lb.y0, lb.z0)
			b.add(lb.x1, lb.y1, lb.z1)
		}
	}
	if !b.valid() {
		return nil
	}
	b.z0 = 0
	ca, sa, ce, se := math.Cos(math.Pi/5), math.Sin(math.Pi/5), math.Cos(math.Pi/6), math.Sin(math.Pi/6)
	proj := func(x, y, z float64) (float64, float64) { return x*ca - y*sa, -(z*ce + (x*sa+y*ca)*se) }
	img := image.NewRGBA(image.Rect(0, 0, width*scale, height*scale))
	c := &canvas{img: img, clip: img.Bounds()}
	v := fit(img.Bounds().Inset(8), proj, corners(b))
	colors := map[uint8]color.RGBA{}
	for _, m := range materials {
		r, g, b := 170, 170, 170
		if m.Color != "" {
			r, g, b = flashforgeRGB(m.Color)
		}
		colors[uint8(m.Filament-1)] = color.RGBA{uint8(r), uint8(g), uint8(b), 255}
	}
	edge := color.RGBA{128, 128, 128, 0}
	if len(materials) == 1 {
		edge = colors[uint8(materials[0].Filament-1)]
		edge.A = 0
	}
	c.fill(img.Bounds(), edge)
	for _, l := range st.layers {
		for i := max(l.first, 1); i < l.end; i++ {
			m, p := st.moves[i], st.moves[i-1]
			if m.typ != mvExtrude || !isPart(m.role) && !isSupport(m.role) {
				continue
			}
			base, ok := colors[uint8(m.ext)]
			if !ok {
				base = color.RGBA{170, 170, 170, 255}
			}
			dx, dy := float64(m.x-p.x), float64(m.y-p.y)
			shade := 0.92
			if n := math.Hypot(dx, dy); n > 0 {
				shade = 0.62 + 0.38*math.Abs(dx*0.94+dy*0.34)/n
			}
			lift := func(v uint8) uint8 { return uint8((26 + float64(v)*0.88) * shade) }
			x0, y0 := v.proj(float64(p.x), float64(p.y), float64(p.z))
			x1, y1 := v.proj(float64(m.x), float64(m.y), float64(m.z))
			c.line(x0, y0, x1, y1, math.Max(float64(m.width)*v.scale, 1.4), color.RGBA{lift(base.R), lift(base.G), lift(base.B), 255})
		}
	}
	for i := 0; i < len(img.Pix); i += 4 {
		if img.Pix[i+3] == 0 {
			clear(img.Pix[i : i+4])
		}
	}
	return img
}

func (s *Server) restorePrint(rec *printRecord, client, owner string) (*Job, error) {
	j, err := s.jobs.NewJob(client, false)
	if err != nil {
		return nil, err
	}
	j.Owner, j.print = owner, rec
	j.Request = JobRequest{Output: rec.Output, Filename: rec.Filename, PlateIndex: rec.Plate, Library: rec.Library}
	if rec.FilamentMap != "" {
		j.Request.Overrides = [][2]string{{"filament_map", rec.FilamentMap}}
	}
	if err := copyStored(s.sends.archive.file(rec), j.OutputPath(rec.Output)); err != nil {
		s.dropFinished(j)
		return nil, err
	}
	s.jobs.addFinished(j)
	return j, nil
}

func (s *Server) dropFinished(j *Job) {
	s.jobs.releaseUpload(j)
	s.jobs.Remove(j)
}

func (m *JobManager) addFinished(j *Job) {
	j.mu.Lock()
	j.setStateLocked(StateQueued, "")
	j.setStateLocked(StatePreparing, "")
	j.setStateLocked(StateDone, "")
	j.resultReady = true
	j.mu.Unlock()
	m.mu.Lock()
	delete(m.uploads, j.ID)
	m.jobs[j.ID] = j
	m.mu.Unlock()
}

func (s *Server) printThumbnail(w http.ResponseWriter, r *http.Request) {
	rec := s.sends.archive.get(r.PathValue("id"))
	if rec == nil {
		fail(w, 404, "print_not_archived")
		return
	}
	w.Header().Set("Cache-Control", "private, max-age=86400")
	f, err := os.Open(s.sends.archive.path(rec.ID, printThumbnail))
	if err != nil {
		w.Header().Set("Cache-Control", "no-store")
		fail(w, 404, "no_thumbnail_available_job")
		return
	}
	defer f.Close()
	w.Header().Set("Content-Type", "image/png")
	w.Header().Set("X-Content-Type-Options", "nosniff")
	http.ServeContent(w, r, "", rec.Created, f)
}
