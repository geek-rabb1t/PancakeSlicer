package main

import (
	"cmp"
	"context"
	"encoding/hex"
	"encoding/json"
	"errors"
	"fmt"
	"io"
	"net/http"
	"net/url"
	"os"
	"slices"
	"strconv"
	"strings"
	"time"
)

const qidiBoxes = 4

type qidiFilamentList struct {
	filaments map[int]map[string]string
	colours   map[int]string
	vendors   map[int]string
}

func parseQidiFilamentList(raw string) qidiFilamentList {
	list := qidiFilamentList{filaments: map[int]map[string]string{}, colours: map[int]string{}, vendors: map[int]string{0: "Generic", 1: "QIDI"}}
	section := ""
	for _, line := range strings.Split(raw, "\n") {
		line = strings.TrimSpace(line)
		if strings.HasPrefix(line, "[") && strings.HasSuffix(line, "]") {
			section = strings.TrimSpace(line[1 : len(line)-1])
			continue
		}
		key, value, ok := strings.Cut(line, "=")
		if !ok || strings.HasPrefix(line, "#") {
			continue
		}
		key, value = strings.TrimSpace(key), strings.TrimSpace(value)
		if id, err := strconv.Atoi(strings.TrimPrefix(section, "fila")); err == nil && strings.HasPrefix(section, "fila") {
			if list.filaments[id] == nil {
				list.filaments[id] = map[string]string{}
			}
			list.filaments[id][key] = value
			continue
		}
		id, err := strconv.Atoi(key)
		if err != nil {
			continue
		}
		switch section {
		case "colordict":
			list.colours[id] = value
		case "vendor_list":
			list.vendors[id] = value
		}
	}
	return list
}

func hexColour(text string) string {
	text = strings.TrimPrefix(strings.TrimSpace(text), "#")
	if _, err := hex.DecodeString(text); err != nil || len(text) != 6 {
		return ""
	}
	return "#" + strings.ToUpper(text)
}

func qidiText(object map[string]any, key string) string {
	text, _ := scalarText(object[key])
	return strings.TrimSpace(text)
}

func qidiLoadedSlots(status map[string]map[string]any, readList func() (qidiFilamentList, error)) ([]spoolSlot, error) {
	variables, ok := status["save_variables"]["variables"].(map[string]any)
	if !ok {
		return nil, errors.New("The printer returned an unexpected response format.")
	}
	details, _ := status["multi_color_controller"]["box"].(map[string]any)
	boxes, err := strconv.Atoi(qidiText(variables, "box_count"))
	if err != nil {
		boxes = 1
	}
	var list *qidiFilamentList
	slots := []spoolSlot{}
	for i := 0; i < min(boxes, qidiBoxes)*4; i++ {
		id := strconv.Itoa(i)
		if qidiText(status["box_stepper slot"+id], "runout_button") != "0" {
			continue
		}
		slot := spoolSlot{Box: i/4 + 1, Slot: i%4 + 1}
		filament, filamentErr := strconv.Atoi(qidiText(variables, "filament_slot"+id))
		colour, colourErr := strconv.Atoi(qidiText(variables, "color_slot"+id))
		if list == nil && (filamentErr == nil || colourErr == nil) {
			read, err := readList()
			if err != nil {
				return nil, err
			}
			list = &read
		}
		if filamentErr == nil {
			entry := list.filaments[filament]
			slot.Name, slot.Type = entry["filament"], entry["type"]
			if slot.Type == "" {
				slot.Type, _, _ = strings.Cut(slot.Name, " ")
			}
			vendor, _ := strconv.Atoi(qidiText(variables, "vendor_slot"+id))
			slot.Vendor = list.vendors[vendor]
		} else {
			prefix := fmt.Sprintf("box%d_filament_info_%d_", i/4, i%4)
			slot.Vendor, slot.Name, slot.Type = qidiText(details, prefix+"vendor_str"), qidiText(details, prefix+"filament_str"), qidiText(details, prefix+"filament_type")
		}
		if colourErr == nil {
			slot.Colour = hexColour(list.colours[colour])
		} else if colours, ok := variables["color_slot"+id].([]any); ok && len(colours) > 0 {
			text, _ := scalarText(colours[0])
			slot.Colour = hexColour(text)
		}
		slots = append(slots, slot)
	}
	return slots, nil
}

func readQidiFilamentList(ctx context.Context, h *hostSession, base *url.URL) (qidiFilamentList, error) {
	req, err := http.NewRequestWithContext(ctx, "GET", base.JoinPath("/server/files/config/officiall_filas_list.cfg").String(), nil)
	if err != nil {
		return qidiFilamentList{}, err
	}
	resp, err := h.do(req)
	if err != nil {
		return qidiFilamentList{}, err
	}
	defer resp.Body.Close()
	if resp.StatusCode != 200 {
		return qidiFilamentList{}, fmt.Errorf("Couldn't read the QIDI filament list: the printer returned HTTP %d.", resp.StatusCode)
	}
	raw, err := io.ReadAll(io.LimitReader(resp.Body, 1<<20))
	return parseQidiFilamentList(string(raw)), err
}

type qidiBoxState struct {
	Slots     []spoolSlot       `json:"slots"`
	External  *spoolSlot        `json:"external,omitempty"`
	Connected bool              `json:"connected"`
	Loaded    *bool             `json:"loaded,omitempty"`
	Filaments []qidiJobFilament `json:"filaments,omitempty"`
}

func qidiExternalSpool(status map[string]map[string]any, boxes int) *spoolSlot {
	extra, _ := status["multi_color_controller"]["extra"].(map[string]any)
	info, _ := extra["filament_info"].(map[string]any)
	slot := spoolSlot{Box: boxes + 1, Slot: 1, Vendor: qidiText(info, "vendor_str"), Name: qidiText(info, "filament_str"), Type: qidiText(info, "filament_type")}
	if slot.Type == "" {
		return nil
	}
	if colours, ok := info["color_rgb_str"].([]any); ok && len(colours) > 0 {
		text, _ := scalarText(colours[0])
		slot.Colour = hexColour(text)
	}
	return &slot
}

func readQidiBox(ctx context.Context, h *hostSession, base *url.URL) (qidiBoxState, error) {
	var objects []string
	for _, name := range moonrakerLayoutOf(ctx, h, base).box {
		field := cmp.Or(map[string]string{"save_variables": "variables", "multi_color_controller": "box,extra,extruder_limit_state"}[name], "runout_button")
		objects = append(objects, url.PathEscape(name)+"="+field)
	}
	if len(objects) == 0 {
		return qidiBoxState{}, errors.New("The printer didn't list a QIDI Box.")
	}
	var reply struct {
		Result struct {
			Status map[string]map[string]any `json:"status"`
		} `json:"result"`
	}
	if _, err := h.call(ctx, "GET", base.JoinPath("/printer/objects/query").String()+"?"+strings.Join(objects, "&"), nil, &reply); err != nil {
		return qidiBoxState{}, err
	}
	status := reply.Result.Status
	slots, err := qidiLoadedSlots(status, func() (qidiFilamentList, error) { return readQidiFilamentList(ctx, h, base) })
	state := qidiBoxState{Slots: slots}
	boxes := 0
	for i := 0; i < qidiBoxes*4; i++ {
		if qidiText(status["box_stepper slot"+strconv.Itoa(i)], "runout_button") != "" {
			state.Connected, boxes = true, i/4+1
		}
	}
	state.External = qidiExternalSpool(status, boxes)
	if loaded, ok := status["multi_color_controller"]["extruder_limit_state"].(bool); ok {
		state.Loaded = &loaded
	}
	return state, err
}

func qidiToolSlotScript(filaments []gcodeFilament, picks map[int]int) string {
	enable, lines := "1", ""
	for _, f := range filaments {
		if slot := picks[f.tool]; slot > 0 {
			lines += fmt.Sprintf("\nSAVE_VARIABLE VARIABLE=value_t%d VALUE=\"'slot%d'\"", f.tool, slot-1)
		} else {
			enable = "0"
		}
	}
	return "SAVE_VARIABLE VARIABLE=enable_box VALUE=" + enable + lines
}

func checkQidiPicks(filaments []gcodeFilament, slots []spoolSlot, picks map[int]int) error {
	external := 0
	for _, f := range filaments {
		slot, ok := picks[f.tool]
		if !ok {
			return fmt.Errorf("Choose a QIDI Box slot for filament %d.", f.tool+1)
		}
		if slot == 0 {
			external++
			continue
		}
		if !slices.ContainsFunc(slots, func(s spoolSlot) bool { return (s.Box-1)*4+s.Slot == slot }) {
			return fmt.Errorf("QIDI Box slot %d is empty. Load it or choose another slot for filament %d.", slot, f.tool+1)
		}
	}
	if external > 0 && external < len(filaments) {
		return errors.New("The external spool can't be combined with QIDI Box slots.")
	}
	return nil
}

func prepareQidiPrint(ctx context.Context, h *hostSession, base *url.URL, u *upload) (string, error) {
	filaments, err := gcodeFilaments(io.NewSectionReader(u.file, 0, u.size))
	if err != nil || len(filaments) == 0 {
		return "", errors.New("Couldn't read the print's filaments. Slice again to choose QIDI Box slots.")
	}
	box, err := readQidiBox(ctx, h, base)
	if err != nil {
		return "", err
	}
	if err := checkQidiPicks(filaments, box.Slots, u.options.qidiSlots); err != nil {
		return "", err
	}
	return qidiToolSlotScript(filaments, u.options.qidiSlots), nil
}

func saveQidiToolSlots(ctx context.Context, h *hostSession, base *url.URL, script string) error {
	ctx, cancel := context.WithTimeout(ctx, 30*time.Second)
	defer cancel()
	type reply struct {
		Result struct {
			Status struct {
				Stats struct {
					State string `json:"state"`
				} `json:"print_stats"`
				Saved struct {
					Variables map[string]any `json:"variables"`
				} `json:"save_variables"`
			} `json:"status"`
		} `json:"result"`
	}
	query := base.JoinPath("/printer/objects/query").String()
	var before, after reply
	if _, err := h.call(ctx, "GET", query+"?print_stats=state", nil, &before); err != nil {
		return err
	}
	if state := before.Result.Status.Stats.State; state == "printing" || state == "paused" {
		return &connError{"busy", "the printer is " + state + "; wait for its current job to finish"}
	}
	body, _ := json.Marshal(map[string]string{"script": script})
	if _, err := h.call(ctx, "POST", base.JoinPath("/printer/gcode/script").String(), body, nil); err != nil {
		return err
	}
	if _, err := h.call(ctx, "GET", query+"?save_variables=variables", nil, &after); err != nil {
		return err
	}
	for _, line := range strings.Split(script, "\n") {
		name, value, _ := strings.Cut(strings.TrimPrefix(line, "SAVE_VARIABLE VARIABLE="), " VALUE=")
		if qidiText(after.Result.Status.Saved.Variables, name) != strings.Trim(value, `"'`) {
			return fmt.Errorf("the printer didn't keep %s", name)
		}
	}
	return nil
}

func startQidiPrint(ctx context.Context, h *hostSession, base *url.URL, u *upload, script string) (string, error) {
	if err := saveQidiToolSlots(ctx, h, base, script); err != nil {
		return "", fmt.Errorf("%s, but couldn't set its QIDI Box, so the print wasn't started: %w", u.placed(), err)
	}
	u.starting()
	startCtx, cancel := context.WithTimeout(ctx, time.Minute)
	defer cancel()
	body, _ := json.Marshal(map[string]string{"filename": u.filename})
	if code, err := h.call(startCtx, "POST", base.JoinPath("/printer/print/start").String(), body, nil); err != nil {
		if ctx.Err() != nil {
			return "", err
		}
		if code != 0 {
			return "", fmt.Errorf("%s, but it didn't start printing: %w", u.placed(), err)
		}
		u.outcome = "unconfirmed"
		return u.placed() + ", though " + u.printer.Name + " hasn't said it started printing yet—check its screen before sending again.", nil
	}
	return u.done(), nil
}

func (s *Server) jobFilaments(r *http.Request, id string) ([]qidiJobFilament, error) {
	j := s.jobs.Get(id)
	if j == nil || !s.ownsJob(r, j) || j.Request.Output != "gcode" {
		return nil, errors.New("Couldn't read the print's filaments. Slice again to choose QIDI Box slots.")
	}
	f, err := openStored(j.OutputPath("gcode"))
	if err != nil {
		return nil, err
	}
	defer f.Close()
	filaments, err := gcodeFilaments(f)
	out := []qidiJobFilament{}
	for _, f := range filaments {
		out = append(out, qidiJobFilament{f.tool, f.material, hexColour(f.color)})
	}
	return out, err
}

type qidiJobFilament struct {
	Tool   int    `json:"tool"`
	Type   string `json:"type"`
	Colour string `json:"colour"`
}

func (s *Server) qidiFilaments(w http.ResponseWriter, r *http.Request) {
	p := s.sends.printer(r.PathValue("printer"))
	if p == nil || !p.capabilities().qidiBox {
		s.noPrinter(w, r.PathValue("printer"), "printer_doesnt_have_network")
		return
	}
	if ok, retry := s.sends.allowBurst("qidi-box "+s.clientIP(r), 10, sendRate); !ok {
		w.Header().Set("Retry-After", fmt.Sprint(min(retry, 86400)))
		fail(w, 429, "checking_qidi_box_too_frequently")
		return
	}
	ctx, cancel := context.WithTimeout(r.Context(), 10*time.Second)
	defer cancel()
	secret, err := p.secret()
	if err != nil {
		fail(w, 502, "printer_store_upstream", err.Error())
		return
	}
	h, base, err := httpSession(ctx, p, secret)
	if err != nil {
		fail(w, 502, "printer_store_upstream", err.Error())
		return
	}
	box, err := readQidiBox(ctx, h, base)
	if err != nil {
		if ctx.Err() != nil || os.IsTimeout(err) {
			err = errors.New("Timed out waiting for QIDI Box slots.")
		}
		fail(w, 502, "printer_store_upstream", err.Error())
		return
	}
	if job := r.URL.Query().Get("job"); job != "" {
		if box.Filaments, err = s.jobFilaments(r, job); err != nil {
			fail(w, 409, "printer_store_upstream", err.Error())
			return
		}
	}
	writeJSON(w, 200, box)
}
