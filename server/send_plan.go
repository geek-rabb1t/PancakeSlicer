package main

import (
	"cmp"
	"fmt"
	"slices"
	"strings"

	"github.com/OrcaSlicer/OrcaSlicer/server/resolve"
)

type sendMaterial struct {
	Type  string `json:"type,omitempty"`
	Color string `json:"color,omitempty"`
}

type sendSlot struct {
	Filament int           `json:"filament"`
	Slot     string        `json:"slot"`
	Tray     string        `json:"tray,omitempty"`
	Used     bool          `json:"used"`
	State    string        `json:"state,omitempty"`
	Expected sendMaterial  `json:"expected"`
	Reported *sendMaterial `json:"reported,omitempty"`
	tray     *AMSTray
	material string
	nozzle   int
	auto     bool
}

type sendPlan struct {
	Slots []sendSlot `json:"slots"`
}

func sendPlanOf(lib *resolve.Library, req *resolve.Request, sliced *BambuJobMapping, target string, trays []AMSTray, picks map[int]string) sendPlan {
	var source *resolve.Printer
	rows := len(sliced.Filaments)
	if req != nil {
		source = lib.Printers[req.Printer]
		rows = max(rows, len(req.Slots))
	}
	plan := sendPlan{Slots: []sendSlot{}}
	for i := range rows {
		row := sendSlot{Filament: i + 1, Slot: fmt.Sprintf("filament%d", i+1), nozzle: -1}
		if i < len(sliced.Filaments) {
			row.nozzle = sliced.Filaments[i] - 1
		}
		if req != nil && i < len(req.Slots) {
			row.Slot = req.Slots[i]
			if source != nil && req.Printer == target {
				at := source.SlotIndex(row.Slot)
				if m := source.MixByID(row.Slot); at < 0 && m != nil && len(m.Components) > 0 {
					at = source.SlotIndex(m.Components[0])
				}
				if at >= 0 {
					row.Tray = source.Slots[at].Tray
				}
			}
		}
		for _, m := range sliced.Materials {
			if m.Slot == i+1 {
				row.Used = m.Object || m.Support
				row.Expected, row.material = sendMaterial{m.Type, m.Color}, m.ID
			}
		}
		if row.Used {
			picked := picks[i+1]
			if picked != "" {
				row.Tray = picked
			}
			row.State = "assigned"
			ref, ok := resolve.ParseTray(row.Tray)
			switch {
			case !ok:
				row.State = "unassigned"
			case trays != nil:
				row.State = "mismatch"
				for k := range trays {
					if slotID(trays[k]) == ref.String() {
						row.use(&trays[k])
					}
				}
			}
			row.auto = picked == "" && (row.State != "confirmed" || !row.reaches(*row.tray))
		}
		plan.Slots = append(plan.Slots, row)
	}
	if trays != nil {
		plan.match(trays)
	}
	return plan
}

func (row *sendSlot) reaches(t AMSTray) bool {
	return t.Extruder == nil || row.nozzle < 0 || *t.Extruder == row.nozzle
}

func (row *sendSlot) use(t *AMSTray) {
	row.tray, row.Tray, row.State = t, slotID(*t), "mismatch"
	row.Reported = &sendMaterial{t.Type, t.Color}
	if sameMaterial(t.Type, row.Expected.Type) {
		row.State = "confirmed"
	}
}

func sameMaterial(a, b string) bool {
	return strings.TrimSpace(a) != "" && strings.EqualFold(strings.TrimSpace(a), strings.TrimSpace(b))
}

func colorDistance(a, b string) int {
	ar, ag, ab := flashforgeRGB(a)
	br, bg, bb := flashforgeRGB(b)
	return (ar-br)*(ar-br) + (ag-bg)*(ag-bg) + (ab-bb)*(ab-bb)
}

func (plan sendPlan) match(trays []AMSTray) {
	used, taken := 0, map[string]bool{}
	for _, row := range plan.Slots {
		if row.Used {
			used++
		}
		if row.Used && !row.auto && row.tray != nil {
			taken[slotID(*row.tray)] = true
		}
	}
	type pair struct {
		row, tray, distance int
		other               bool
	}
	pairs := func(sameType bool) []pair {
		out := []pair{}
		for i, row := range plan.Slots {
			if !row.Used || !row.auto || !sameType && row.tray != nil && row.tray.Type != "" {
				continue
			}
			for k, t := range trays {
				if t.Type == "" || sameType && !sameMaterial(t.Type, row.Expected.Type) ||
					!row.reaches(t) || t.Kind == "external" && t.Extruder == nil && used > 1 {
					continue
				}
				out = append(out, pair{i, k, colorDistance(t.Color, row.Expected.Color), t.FilamentID != row.material})
			}
		}
		slices.SortStableFunc(out, func(a, b pair) int {
			return cmp.Or(cmp.Compare(a.distance, b.distance), cmp.Compare(boolInt(a.other), boolInt(b.other)), cmp.Compare(boolInt(trays[a.tray].Kind == "external"), boolInt(trays[b.tray].Kind == "external")))
		})
		return out
	}
	for _, sameType := range []bool{true, false} {
		for _, p := range pairs(sameType) {
			if id := slotID(trays[p.tray]); plan.Slots[p.row].auto && !taken[id] {
				taken[id] = true
				plan.Slots[p.row].use(&trays[p.tray])
				plan.Slots[p.row].auto = false
			}
		}
	}
}

func (plan sendPlan) mapping(override []string) ([]int, []bambuTrayAddress, *sendSlot) {
	v0, v1 := make([]int, len(plan.Slots)), make([]bambuTrayAddress, len(plan.Slots))
	for i, row := range plan.Slots {
		if !row.Used {
			v0[i], v1[i] = -1, bambuTrayAddress{255, 255}
			continue
		}
		overridden := row.State == "mismatch" && row.tray != nil && row.tray.Type != "" && containsString(override, row.Slot)
		if row.tray == nil || row.State != "confirmed" && !overridden {
			return nil, nil, &plan.Slots[i]
		}
		t := row.tray
		switch {
		case t.Kind == "external":
			v0[i], v1[i] = -1, bambuTrayAddress{t.ID, 0}
		case t.AMS >= 128:
			v0[i], v1[i] = t.ID, bambuTrayAddress{t.AMS, 0}
		default:
			v0[i], v1[i] = t.ID, bambuTrayAddress{t.AMS, t.Slot}
		}
	}
	return v0, v1, nil
}

func (plan sendPlan) sharesExternal() bool {
	used := map[int]int{}
	for _, row := range plan.Slots {
		if row.Used && row.tray != nil && row.tray.Kind == "external" {
			if used[row.tray.ID]++; used[row.tray.ID] > 1 {
				return true
			}
		}
	}
	return false
}

func (plan sendPlan) addressExternal(addresses []bambuTrayAddress, trays []AMSTray) {
	externals := 0
	for _, t := range trays {
		if t.Kind == "external" {
			externals++
		}
	}
	for i, row := range plan.Slots {
		if externals == 1 && row.Used && row.tray != nil && row.tray.Kind == "external" {
			addresses[i] = bambuTrayAddress{255, 0}
		}
	}
}

func containsString(list []string, s string) bool {
	for _, x := range list {
		if x == s {
			return true
		}
	}
	return false
}
