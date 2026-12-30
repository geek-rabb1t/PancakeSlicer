package main

import (
	"context"
	"encoding/json"
	"fmt"
	"math"
	"net/http"
	"net/url"
	"sort"
	"strconv"
	"strings"
	"sync"
	"time"
)

type moonrakerStatus struct {
	PrintStats struct {
		State         string  `json:"state"`
		Filename      string  `json:"filename"`
		PrintDuration float64 `json:"print_duration"`
		TotalDuration float64 `json:"total_duration"`
		Message       string  `json:"message"`
		Info          struct {
			Current *int `json:"current_layer"`
			Total   *int `json:"total_layer"`
		} `json:"info"`
	} `json:"print_stats"`
	SD struct {
		Progress     *float64 `json:"progress"`
		FilePosition *float64 `json:"file_position"`
	} `json:"virtual_sdcard"`
	Display struct {
		Progress *float64 `json:"progress"`
	} `json:"display_status"`
	Extruder *moonrakerHeater           `json:"extruder"`
	Bed      *moonrakerHeater           `json:"heater_bed"`
	Objects  map[string]json.RawMessage `json:"-"`
}

func (s *moonrakerStatus) UnmarshalJSON(raw []byte) error {
	type plain moonrakerStatus
	if err := decodeLoose(raw, (*plain)(s)); err != nil {
		return err
	}
	return json.Unmarshal(raw, &s.Objects)
}

type moonrakerHeater struct {
	Temperature *float64 `json:"temperature"`
	Target      float64  `json:"target"`
}

type moonrakerMetadata struct {
	EstimatedTime *float64 `json:"estimated_time"`
	StartByte     *float64 `json:"gcode_start_byte"`
	EndByte       *float64 `json:"gcode_end_byte"`
	LayerCount    *int     `json:"layer_count"`
}

func statusMoonraker(ctx context.Context, h *hostSession, base *url.URL) (PrinterStatus, error) {
	st := PrinterStatus{Online: true}
	var q struct {
		Result struct {
			Status moonrakerStatus `json:"status"`
		} `json:"result"`
	}
	layout := moonrakerLayoutOf(ctx, h, base)
	st.QidiPrinter, st.QidiBox = layout.qidi, layout.qidiBox
	objects := append([]string{"print_stats", "virtual_sdcard", "display_status", "extruder", "heater_bed"}, layout.extra()...)
	if layout.exclude {
		objects = append(objects, "exclude_object")
	}
	if layout.move {
		objects = append(objects, "gcode_move")
	}
	for i, name := range objects {
		objects[i] = strings.ReplaceAll(url.QueryEscape(name), "+", "%20")
	}
	code, err := h.call(ctx, "GET", base.JoinPath("/printer/objects/query").String()+"?"+strings.Join(objects, "&"), nil, &q)
	if err != nil {
		if code == http.StatusServiceUnavailable || code == http.StatusBadRequest {
			st.State, st.Detail = "error", err.Error()
			return st, nil
		}
		return st, err
	}
	s := q.Result.Status
	var metadata moonrakerMetadata
	if s.PrintStats.Filename != "" && (s.PrintStats.State == "printing" || s.PrintStats.State == "paused") {
		var response struct {
			Result moonrakerMetadata `json:"result"`
		}
		target := base.JoinPath("/server/files/metadata")
		query := target.Query()
		query.Set("filename", s.PrintStats.Filename)
		target.RawQuery = query.Encode()
		code, err := h.call(ctx, "GET", target.String(), nil, &response)
		if err == nil {
			metadata = response.Result
		} else if code != http.StatusNotFound {
			st.Messages = append(st.Messages, PrinterMessage{Code: "moonraker_metadata", Message: "Oops! Couldn't read print file metadata: " + err.Error()})
		}
	}
	applyMoonrakerJob(&st, s, metadata)
	st.applyMoonrakerObjects(s.Objects["exclude_object"])
	if s.Extruder != nil && s.Extruder.Temperature != nil {
		st.Nozzle = &Temp{Actual: *s.Extruder.Temperature, Target: s.Extruder.Target}
	}
	if s.Bed != nil && s.Bed.Temperature != nil {
		st.Bed = &Temp{Actual: *s.Bed.Temperature, Target: s.Bed.Target}
	}
	layout.apply(&st, s.Objects)
	return st, nil
}

type moonrakerLayout struct {
	chamber    string
	chamberMax int
	m141       bool
	exclude    bool
	move       bool
	macros     []string
	qidi       bool
	qidiBox    bool
	box        []string
	fans       []string
	at         time.Time
}

var moonrakerLayouts sync.Map

const moonrakerLayoutTTL = time.Minute

func moonrakerLayoutOf(ctx context.Context, h *hostSession, base *url.URL) *moonrakerLayout {
	key := base.String()
	if cached, ok := moonrakerLayouts.Load(key); ok && time.Since(cached.(*moonrakerLayout).at) < moonrakerLayoutTTL {
		return cached.(*moonrakerLayout)
	}
	layout := &moonrakerLayout{at: time.Now()}
	var list struct {
		Result struct {
			Objects []string `json:"objects"`
		} `json:"result"`
	}
	if _, err := h.call(ctx, "GET", base.JoinPath("/printer/objects/list").String(), nil, &list); err != nil {
		return layout
	}
	var heater, sensor string
	for _, name := range list.Result.Objects {
		kind, id, _ := strings.Cut(name, " ")
		chamber := strings.Contains(strings.ToLower(id), "chamber")
		switch {
		case name == "fan" || kind == "fan_generic":
			layout.fans = append(layout.fans, name)
		case kind == "heater_generic" && chamber && (heater == "" || strings.EqualFold(id, "chamber")):
			heater = name
		case kind == "temperature_sensor" && chamber && (sensor == "" || strings.EqualFold(id, "chamber")):
			sensor = name
		case kind == "box_stepper" || name == "save_variables" || name == "multi_color_controller":
			layout.box = append(layout.box, name)
			layout.qidiBox = layout.qidiBox || kind == "box_stepper"
			layout.qidi = layout.qidi || name != "save_variables"
		case name == "exclude_object":
			layout.exclude = true
		case name == "gcode_move":
			layout.move = true
		case strings.EqualFold(name, "gcode_macro M141"):
			layout.m141 = true
		case kind == "gcode_macro" && shownMacro(id):
			layout.macros = append(layout.macros, id)
		}
	}
	sort.Strings(layout.fans)
	sort.Strings(layout.macros)
	layout.chamber = sensor
	if heater != "" {
		layout.chamber = heater
		var config struct {
			Result struct {
				Status struct {
					Configfile struct {
						Settings map[string]struct {
							MaxTemp *float64 `json:"max_temp"`
						} `json:"settings"`
					} `json:"configfile"`
				} `json:"status"`
			} `json:"result"`
		}
		if _, err := h.call(ctx, "GET", base.JoinPath("/printer/objects/query").String()+"?configfile=settings", nil, &config); err == nil {
			if max := config.Result.Status.Configfile.Settings[strings.ToLower(heater)].MaxTemp; max != nil && *max > 0 {
				layout.chamberMax = int(math.Floor(*max))
			}
		}
	}
	moonrakerLayouts.Store(key, layout)
	return layout
}

func (l *moonrakerLayout) extra() []string {
	if l.chamber == "" {
		return l.fans
	}
	return append([]string{l.chamber}, l.fans...)
}

func (l *moonrakerLayout) apply(st *PrinterStatus, objects map[string]json.RawMessage) {
	controls := &BambuControls{Fans: map[string]BambuControl{}}
	if raw, ok := objects[l.chamber]; ok && l.chamber != "" {
		var reading struct {
			Temperature *float64 `json:"temperature"`
			Target      float64  `json:"target"`
		}
		if decodeLoose(raw, &reading) == nil && reading.Temperature != nil {
			st.Chamber = &Temp{Actual: *reading.Temperature, Target: reading.Target}
			if strings.HasPrefix(l.chamber, "heater_generic ") && l.chamberMax > 0 {
				heater := strings.TrimPrefix(l.chamber, "heater_generic ")
				script := func(v int) string { return fmt.Sprintf("SET_HEATER_TEMPERATURE HEATER=%s TARGET=%d", heater, v) }
				if l.m141 {
					script = func(v int) string { return fmt.Sprintf("M141 S%d", v) }
				}
				controls.Chamber = &BambuControl{Max: l.chamberMax, script: script}
			}
		}
	}
	for _, object := range l.fans {
		var reading struct {
			Speed *float64 `json:"speed"`
		}
		if raw, ok := objects[object]; !ok || decodeLoose(raw, &reading) != nil || reading.Speed == nil {
			continue
		}
		name, script := "part", func(v int) string { return fmt.Sprintf("M106 S%d", int(math.Round(float64(v)*255/100))) }
		if object != "fan" {
			fan := strings.TrimPrefix(object, "fan_generic ")
			name = fan
			script = func(v int) string {
				return "SET_FAN_SPEED FAN=" + fan + " SPEED=" + strconv.FormatFloat(float64(v)/100, 'f', -1, 64)
			}
		}
		if st.Fans == nil {
			st.Fans = map[string]float64{}
		}
		st.Fans[name] = math.Round(math.Max(0, math.Min(1, *reading.Speed)) * 100)
		controls.Fans[name] = BambuControl{Max: 100, Modern: true, script: script}
	}
	applyMoonrakerMove(st, controls, objects["gcode_move"])
	st.Macros = l.macros
	if controls.Chamber != nil || controls.Speed != nil || controls.Flow != nil || len(controls.Fans) > 0 {
		st.Controls = controls
	}
}

func moonrakerControlScript(st PrinterStatus, in bambuControlRequest) (string, error) {
	if st.Controls == nil || in.Value == nil {
		return "", fmt.Errorf("No controllable %s on this printer.", in.Control)
	}
	value := *in.Value
	switch in.Control {
	case "chamber":
		c := st.Controls.Chamber
		if c == nil || c.script == nil {
			return "", fmt.Errorf("No controllable chamber heater on this printer.")
		}
		if value < c.Min || value > c.Max {
			return "", fmt.Errorf("%d °C is outside the chamber range (%d–%d °C).", value, c.Min, c.Max)
		}
		return c.script(value), nil
	case "fan":
		c, ok := st.Controls.Fans[in.Fan]
		if !ok || c.script == nil {
			return "", fmt.Errorf("No controllable fan named %q.", in.Fan)
		}
		if value < c.Min || value > c.Max {
			return "", fmt.Errorf("Fan speed must be between %d%% and %d%%.", c.Min, c.Max)
		}
		return c.script(value), nil
	}
	return "", fmt.Errorf("Unknown printer control.")
}

func applyMoonrakerJob(st *PrinterStatus, s moonrakerStatus, metadata moonrakerMetadata) {
	stats := s.PrintStats
	st.Detail, st.File = stats.State, stats.Filename
	st.State = map[string]string{"standby": "idle", "printing": "printing", "paused": "paused", "complete": "finished", "cancelled": "idle", "error": "failed"}[stats.State]
	if st.State == "" {
		st.State = "busy"
	}
	if stats.State == "error" && stats.Message != "" {
		st.Detail = stats.Message
	}
	st.Layer, st.Layers = stats.Info.Current, stats.Info.Total
	if st.State != "printing" && st.State != "paused" {
		return
	}
	if st.Layers == nil {
		st.Layers = metadata.LayerCount
	}
	progress := s.SD.Progress
	if position, start, end := s.SD.FilePosition, metadata.StartByte, metadata.EndByte; position != nil && start != nil && end != nil && *end > *start {
		progress = ptr((*position - *start) / (*end - *start))
	}
	if progress != nil {
		progress = ptr(math.Max(0, math.Min(1, *progress)))
	}
	fileProgress := progress
	if progress == nil {
		progress = s.Display.Progress
	}
	if progress != nil {
		st.Progress = ptr(math.Max(0, math.Min(1, *progress)))
	}
	duration := stats.PrintDuration
	st.Elapsed = ptr(int(math.Max(0, math.Floor(duration))))
	if fileProgress != nil && *fileProgress >= 0.01 && duration > 0 {
		total := duration / *fileProgress
		st.FileEstimate = ptr(int(math.Floor(total)))
		st.Remaining = ptr(int(math.Max(0, math.Floor(total-duration))))
	}
	if metadata.EstimatedTime != nil && *metadata.EstimatedTime > 0 {
		st.SlicerEstimate = ptr(int(math.Floor(*metadata.EstimatedTime)))
		st.Remaining = ptr(int(math.Max(0, math.Floor(*metadata.EstimatedTime-duration))))
	}
	if stats.TotalDuration > 0 {
		started := time.Now().Add(-time.Duration(stats.TotalDuration * float64(time.Second))).UTC()
		st.StartedAt = &started
	}
}
