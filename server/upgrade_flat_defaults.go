package main

import (
	_ "embed"
	"encoding/json"
	"fmt"
	"reflect"
	"regexp"
	"slices"

	"github.com/OrcaSlicer/OrcaSlicer/server/resolve"
)

//go:embed curved_starters.json
var curvedStartersJSON []byte

var flatPrints = map[string]string{
	"0.10mm Smoothest tops":   "0.10mm Standard",
	"0.12mm Smoothest tops":   "0.20mm Standard",
	"0.20mm Smoothest tops":   "0.20mm Standard",
	"0.30mm Smoothest tops":   "0.30mm Standard",
	"0.40mm Smoothest tops":   "0.40mm Standard",
	"0.20mm Full orientation": "0.20mm Standard",
}

var curvedByDefault = []string{
	"Bambu Lab A1", "Bambu Lab A1 mini", "Bambu Lab P1S", "Prusa MINI", "Prusa MINI IS",
	"Fairino FR3 cell", "Hybrid XYA+C 5-axis", "Prodcan3 5-axis BC table", "Tripod 5-axis CoreXY", "Wrist 5-axis AB head",
}

var nameNumber = regexp.MustCompile(` \d+$`)

func upgradeFlatDefaults(c *upgradeContext, doc map[string]json.RawMessage) ([]string, error) {
	var processes []map[string]json.RawMessage
	if raw, ok := doc["processes"]; ok {
		if err := json.Unmarshal(raw, &processes); err != nil {
			return nil, fmt.Errorf("processes: %w", err)
		}
	}
	var starters []map[string]any
	if err := json.Unmarshal(curvedStartersJSON, &starters); err != nil {
		return nil, err
	}
	names := map[string]bool{}
	for _, p := range processes {
		names[stringValue(p["name"])] = true
	}
	var lines []string
	for _, p := range processes {
		stock, ok := neverEdited(p)
		if !ok {
			continue
		}
		id, name, product := stringValue(p["id"]), stringValue(p["name"]), stringValue(p["product"])
		switch flat := flatPrints[product]; {
		case slices.ContainsFunc(starters, func(s map[string]any) bool { return reflect.DeepEqual(s, stock) }):
			var values map[string]json.RawMessage
			if err := json.Unmarshal(p["values"], &values); err != nil {
				return nil, fmt.Errorf("%s: %w", name, err)
			}
			values["nonplanar_mode"] = json.RawMessage(`"off"`)
			p["values"] = must(json.Marshal(values))
			lines = append(lines, fmt.Sprintf("processes %s (%s): unedited starter, curved tops off", name, id))
		case flat != "" && reflect.DeepEqual(stock, map[string]any{"id": id, "name": product, "product": product}) && c.wasDefault(product, doc["printers"]):
			to := flat
			for n := 2; names[to]; n++ {
				to = fmt.Sprintf("%s %d", flat, n)
			}
			names[to] = true
			p["name"], p["product"] = must(json.Marshal(to)), must(json.Marshal(flat))
			lines = append(lines, fmt.Sprintf("processes %s (%s): unedited stock default, now %s", name, id, to))
		}
	}
	if len(lines) > 0 {
		c.report["curved_defaults_flattened"] = len(lines)
		doc["processes"] = must(json.Marshal(processes))
	}
	return lines, nil
}

func neverEdited(p map[string]json.RawMessage) (map[string]any, bool) {
	record := map[string]any{}
	if json.Unmarshal(must(json.Marshal(p)), &record) != nil {
		return nil, false
	}
	saves, _ := record["revision"].(float64)
	if record["archived"] != nil {
		saves--
	}
	if saves > 1 || saves == 1 && record["edited"] != nil {
		return nil, false
	}
	for _, k := range []string{"revision", "edited", "archived"} {
		delete(record, k)
	}
	name, _ := record["name"].(string)
	record["name"] = nameNumber.ReplaceAllString(name, "")
	return record, true
}

func (c *upgradeContext) wasDefault(product string, raw json.RawMessage) bool {
	var printers []struct {
		Model    string          `json:"model"`
		Archived json.RawMessage `json:"archived"`
		Nozzles  []struct {
			Variant string `json:"variant"`
		} `json:"nozzles"`
	}
	stock := c.store.catalog.Prints[product]
	if json.Unmarshal(raw, &printers) != nil || stock == nil {
		return false
	}
	found := false
	for _, p := range printers {
		if len(p.Archived) > 0 && string(p.Archived) != "null" {
			continue
		}
		for _, n := range p.Nozzles {
			if !slices.ContainsFunc(stock.Tunings, func(t resolve.Tuning) bool { return slices.Contains(t.Fits, n.Variant) }) {
				continue
			}
			if !slices.Contains(curvedByDefault, p.Model) {
				return false
			}
			found = true
		}
	}
	return found
}
