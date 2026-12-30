package main

import (
	"bytes"
	"encoding/json"
	"maps"
	"os"
	"path/filepath"
	"reflect"
	"testing"

	"github.com/OrcaSlicer/OrcaSlicer/server/resolve"
)

func TestUpgradeFlattensOnlyUneditedStockPrints(t *testing.T) {
	if err := configureResolve([]byte(`{"layer_height":{"type":"Float","profile":"process","default":"0.2"}}`)); err != nil {
		t.Fatal(err)
	}
	const mini, voron, curved = "Bambu Lab A1 mini", "Voron 2.4 350", "0.20mm Smoothest tops"
	catalog := &resolve.Catalog{Prints: map[string]*resolve.Product{curved: {ID: curved, Tunings: []resolve.Tuning{{Fits: []string{mini + " 0.4 nozzle"}}, {Fits: []string{voron + " 0.4 nozzle"}}}}}}
	var starters []map[string]any
	if err := json.Unmarshal(curvedStartersJSON, &starters); err != nil {
		t.Fatal(err)
	}
	starter := func(i int, change map[string]any) map[string]any {
		p := maps.Clone(starters[i])
		p["revision"], p["edited"] = 0, "2026-12-01T10:00:00Z"
		maps.Copy(p, change)
		return p
	}
	values := func(i int, change map[string]any) map[string]any {
		v := maps.Clone(starters[i]["values"].(map[string]any))
		maps.Copy(v, change)
		return map[string]any{"values": v}
	}
	stock := func(change map[string]any) map[string]any {
		p := map[string]any{"id": "profile:import", "name": curved, "product": curved, "revision": 0, "edited": "2026-12-01T10:00:00Z"}
		maps.Copy(p, change)
		return p
	}
	read := func(t *testing.T, schema int, processes []any, models []string) (*libraryStore, []json.RawMessage, []json.RawMessage) {
		t.Helper()
		store := &libraryStore{dir: t.TempDir(), catalog: catalog}
		printers := []any{}
		for _, m := range models {
			printers = append(printers, map[string]any{"id": "profile:" + m, "name": m, "revision": 0, "vendor": "x", "model": m, "nozzles": []any{map[string]any{"variant": m + " 0.4 nozzle", "diameter": 0.4}}, "slots": []any{map[string]any{"id": "slot:" + m}}})
		}
		doc := emptyLibrary("flat")
		doc["schema"], doc["printers"], doc["processes"] = must(json.Marshal(schema)), must(json.Marshal(printers)), must(json.Marshal(processes))
		if err := os.WriteFile(filepath.Join(store.dir, libraryFile), must(json.Marshal(libraryEnvelope{Document: doc, Operations: map[string]libraryReceipt{}})), 0600); err != nil {
			t.Fatal(err)
		}
		e, err := store.read()
		if err != nil {
			t.Fatal(err)
		}
		var before, after []json.RawMessage
		if json.Unmarshal(doc["processes"], &before) != nil || json.Unmarshal(e.Document["processes"], &after) != nil || len(before) != len(after) {
			t.Fatalf("processes: %s", e.Document["processes"])
		}
		return store, before, after
	}

	off := map[string]any{"nonplanar_mode": "off"}
	flat := map[string]struct {
		profile map[string]any
		want    map[string]any
	}{
		"everyday added from the menu":       {starter(0, nil), values(0, off)},
		"strong seeded by 0.4":               {starter(1, map[string]any{"revision": 1, "edited": nil}), values(1, off)},
		"fine detail added from the menu":    {starter(2, nil), values(2, off)},
		"fine detail seeded by 0.3":          {starter(5, map[string]any{"revision": 1, "edited": nil}), values(5, off)},
		"numbered because the name was used": {starter(0, map[string]any{"name": "Everyday 2"}), values(0, off)},
		"removed without an edit":            {starter(0, map[string]any{"revision": 1, "archived": map[string]any{"at": 1796205600000}}), values(0, off)},
		"stock default of the printer":       {stock(nil), map[string]any{"name": "0.20mm Standard", "product": "0.20mm Standard"}},
	}
	for name, c := range flat {
		t.Run("flat/"+name, func(t *testing.T) {
			_, before, after := read(t, 15, []any{c.profile}, []string{mini})
			var got, want map[string]any
			json.Unmarshal(after[0], &got)
			json.Unmarshal(before[0], &want)
			maps.Copy(want, c.want)
			if !reflect.DeepEqual(got, want) {
				t.Fatalf("got  %s\nwant %s", after[0], must(json.Marshal(want)))
			}
		})
	}

	kept := map[string]struct {
		profile map[string]any
		models  []string
	}{
		"one more wall":                          {starter(0, values(0, map[string]any{"wall_loops": "3"})), []string{mini}},
		"an extra setting":                       {starter(1, values(1, map[string]any{"ironing_type": "top"})), []string{mini}},
		"another layer height":                   {starter(2, map[string]any{"preferredHeight": 0.16}), []string{mini}},
		"renamed":                                {starter(0, map[string]any{"name": "My profile"}), []string{mini}},
		"limited to one printer":                 {starter(0, map[string]any{"printers": []any{"profile:" + mini}}), []string{mini}},
		"curved turned on by hand":               {starter(0, map[string]any{"revision": 1}), []string{mini}},
		"turned off and on again":                {starter(0, map[string]any{"revision": 2}), []string{mini}},
		"a copy":                                 {starter(0, map[string]any{"id": "profile:copy"}), []string{mini}},
		"another curved mode":                    {starter(0, values(0, map[string]any{"nonplanar_mode": "auto"})), []string{mini}},
		"already flat":                           {starter(0, values(0, off)), []string{mini}},
		"stock print with a setting":             {stock(map[string]any{"values": map[string]any{"wall_loops": "4"}}), []string{mini}},
		"stock print with another name":          {stock(map[string]any{"name": "Tops"}), []string{mini}},
		"stock print edited and undone":          {stock(map[string]any{"revision": 2}), []string{mini}},
		"stock print picked for another printer": {stock(nil), []string{voron}},
		"stock print shared with one":            {stock(nil), []string{mini, voron}},
	}
	for name, c := range kept {
		t.Run("kept/"+name, func(t *testing.T) {
			_, before, after := read(t, 15, []any{c.profile}, c.models)
			if !bytes.Equal(before[0], after[0]) {
				t.Fatalf("changed\n%s\nto\n%s", before[0], after[0])
			}
		})
	}

	t.Run("next to an edited profile", func(t *testing.T) {
		_, before, after := read(t, 15, []any{starter(0, nil), starter(1, values(1, map[string]any{"wall_loops": "6"}))}, []string{mini})
		var edited, still map[string]any
		json.Unmarshal(before[1], &edited)
		json.Unmarshal(after[1], &still)
		if bytes.Equal(before[0], after[0]) || !reflect.DeepEqual(edited, still) {
			t.Fatalf("got %s", after)
		}
	})
	t.Run("only once", func(t *testing.T) {
		store, before, after := read(t, librarySchema, []any{starter(0, nil)}, []string{mini})
		if e, err := store.read(); err != nil || !bytes.Equal(before[0], after[0]) || len(e.Migrations) != 0 {
			t.Fatalf("a curved profile saved by this version changed: %s, %v", after[0], err)
		}
	})
}
