package main

import (
	"context"
	"encoding/hex"
	"errors"
	"fmt"
	"io"
	"net/http"
	"net/url"
	"os"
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

func readQidiBox(ctx context.Context, p *PrinterConfig) ([]spoolSlot, error) {
	secret, err := p.secret()
	if err != nil {
		return nil, err
	}
	h, base, err := httpSession(ctx, p, secret)
	if err != nil {
		return nil, err
	}
	objects := []string{"save_variables=variables", "multi_color_controller=box"}
	for i := 0; i < qidiBoxes*4; i++ {
		objects = append(objects, fmt.Sprintf("box_stepper%%20slot%d=runout_button", i))
	}
	var reply struct {
		Result struct {
			Status map[string]map[string]any `json:"status"`
		} `json:"result"`
	}
	if _, err = h.call(ctx, "GET", base.JoinPath("/printer/objects/query").String()+"?"+strings.Join(objects, "&"), nil, &reply); err != nil {
		return nil, err
	}
	return qidiLoadedSlots(reply.Result.Status, func() (qidiFilamentList, error) { return readQidiFilamentList(ctx, h, base) })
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
	slots, err := readQidiBox(ctx, p)
	if err != nil {
		if ctx.Err() != nil || os.IsTimeout(err) {
			err = errors.New("Timed out waiting for QIDI Box slots.")
		}
		fail(w, 502, "printer_store_upstream", err.Error())
		return
	}
	writeJSON(w, 200, map[string]any{"slots": slots})
}
