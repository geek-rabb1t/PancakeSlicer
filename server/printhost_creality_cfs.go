package main

import (
	"context"
	"errors"
	"fmt"
	"net/http"
	"os"
	"slices"
	"strings"
	"time"
)

const (
	crealityMaxCFSBoxes = 4
	crealitySlotsPerBox = 4
)

type crealityCFSBox struct {
	ID        int `json:"id"`
	State     int `json:"state"`
	Type      int `json:"type"`
	Materials []struct {
		ID     *int   `json:"id"`
		State  int    `json:"state"`
		Vendor string `json:"vendor"`
		Name   string `json:"name"`
		Type   string `json:"type"`
		Color  string `json:"color"`
	} `json:"materials"`
}

type crealityCFS struct {
	Boxes []crealityCFSBox `json:"materialBoxs"`
}

func (b crealityCFSBox) connected() bool {
	return b.Type == 0 && b.State == 1 && b.ID >= 1 && b.ID <= crealityMaxCFSBoxes
}

func (c crealityCFS) slotCapacity() int {
	slots := 0
	for _, box := range c.Boxes {
		if box.connected() {
			slots = max(slots, box.ID*crealitySlotsPerBox)
		}
	}
	return slots
}

func (w *crealityWS) requestCFS() error {
	return w.sendJSON(map[string]any{"method": "get", "params": map[string]int{"boxsInfo": 1}})
}

type spoolSlot struct {
	Box    int    `json:"box"`
	Slot   int    `json:"slot"`
	Vendor string `json:"vendor"`
	Name   string `json:"name"`
	Type   string `json:"type"`
	Colour string `json:"colour"`
}

func (c crealityCFS) loadedSlots() []spoolSlot {
	slots := []spoolSlot{}
	for _, box := range c.Boxes {
		if !box.connected() {
			continue
		}
		for _, material := range box.Materials {
			if material.State <= 0 || material.ID == nil || *material.ID < 0 || *material.ID >= crealitySlotsPerBox {
				continue
			}
			colour := strings.TrimPrefix(strings.TrimSpace(material.Color), "#")
			if len(colour) == 7 {
				colour = colour[1:]
			}
			slots = append(slots, spoolSlot{box.ID, *material.ID + 1, strings.TrimSpace(material.Vendor),
				strings.TrimSpace(material.Name), strings.TrimSpace(material.Type), hexColour(colour)})
		}
	}
	slices.SortStableFunc(slots, func(a, b spoolSlot) int { return (a.Box-b.Box)*crealitySlotsPerBox + a.Slot - b.Slot })
	return slots
}

func readCrealityCFS(ctx context.Context, p *PrinterConfig) ([]spoolSlot, error) {
	failed := func(err error) ([]spoolSlot, error) {
		if ctx.Err() != nil || os.IsTimeout(err) {
			return nil, errors.New("Timed out waiting for CFS slots.")
		}
		return nil, netError(err, "the printer")
	}
	ws, err := dialCrealityWS(ctx, p)
	if err != nil {
		if ctx.Err() != nil {
			return failed(err)
		}
		return nil, err
	}
	defer ws.close()
	if err := ws.requestCFS(); err != nil {
		return failed(err)
	}
	for {
		raw, err := ws.readMessage()
		if err != nil {
			return failed(err)
		}
		var report struct {
			CFS *crealityCFS `json:"boxsInfo"`
		}
		if decodeLoose(raw, &report) == nil && report.CFS != nil && report.CFS.Boxes != nil {
			return report.CFS.loadedSlots(), nil
		}
	}
}

func (s *Server) crealityFilaments(w http.ResponseWriter, r *http.Request) {
	p := s.sends.printer(r.PathValue("printer"))
	if p == nil || !p.capabilities().cfs {
		s.noPrinter(w, r.PathValue("printer"), "printer_doesnt_have_network")
		return
	}
	if ok, retry := s.sends.allowBurst("cfs "+s.clientIP(r), 10, sendRate); !ok {
		w.Header().Set("Retry-After", fmt.Sprint(min(retry, 86400)))
		fail(w, 429, "checking_cfs_too_frequently")
		return
	}
	ctx, cancel := context.WithTimeout(r.Context(), 10*time.Second)
	defer cancel()
	slots, err := readCrealityCFS(ctx, p)
	if err != nil {
		fail(w, 502, "printer_store_upstream", err.Error())
		return
	}
	writeJSON(w, 200, map[string]any{"slots": slots})
}
