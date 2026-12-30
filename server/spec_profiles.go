package main

import (
	"bytes"
	"cmp"
	"encoding/json"
	"errors"
	"fmt"
	"maps"
	"regexp"
	"slices"
	"sort"
	"strconv"
	"strings"

	"github.com/OrcaSlicer/OrcaSlicer/server/cli"
	"github.com/OrcaSlicer/OrcaSlicer/server/resolve"
)

type ProfileRef struct {
	Name   string
	Inline map[string]json.RawMessage
}

func (p *ProfileRef) UnmarshalJSON(b []byte) error {
	b = bytes.TrimSpace(b)
	if len(b) > 0 && b[0] == '{' {
		return json.Unmarshal(b, &p.Inline)
	}
	if err := json.Unmarshal(b, &p.Name); err != nil || p.Name == "" {
		return errors.New("give a profile name or an inline profile object")
	}
	return nil
}

func (p ProfileRef) MarshalJSON() ([]byte, error) {
	if p.Inline != nil {
		return json.Marshal(p.Inline)
	}
	return json.Marshal(p.Name)
}

func (p *ProfileRef) label() string {
	if p.Inline != nil {
		if name := stringValue(p.Inline["name"]); name != "" {
			return name
		}
		return "inline profile"
	}
	return p.Name
}

type FilamentRefs struct {
	Loaded bool
	List   []ProfileRef
}

func (f *FilamentRefs) UnmarshalJSON(b []byte) error {
	var word string
	if json.Unmarshal(b, &word) == nil {
		if word != "loaded" {
			return errors.New(`filaments should be "loaded" or a list`)
		}
		f.Loaded = true
		return nil
	}
	return json.Unmarshal(b, &f.List)
}

func (f FilamentRefs) MarshalJSON() ([]byte, error) {
	if f.Loaded {
		return []byte(`"loaded"`), nil
	}
	return json.Marshal(f.List)
}

func (s *Server) specProfiles(req *JobRequest, spec *SliceSpec) error {
	settings := maps.Clone(spec.Settings)
	if settings == nil {
		settings = map[string]json.RawMessage{}
	}
	if err := checkSettings(settings); err != nil {
		return err
	}
	slotNames := slices.DeleteFunc(append([]string{spec.Slot}, spec.Slots...), func(v string) bool { return strings.TrimSpace(v) == "" })
	if spec.Method != "" && spec.Method != "auto" {
		found := false
		for _, method := range methodTable.Methods {
			if spec.Method == method.ID {
				key := "nonplanar_mode"
				if method.Target == "wave" {
					key = "nonplanar_wave"
				}
				settings[key], _ = json.Marshal(spec.Method)
				found = true
				break
			}
		}
		if !found {
			ids := []string{}
			for _, method := range methodTable.Methods {
				ids = append(ids, method.ID)
			}
			return missed(fmt.Sprintf("unknown method %q", spec.Method), spec.Method, ids)
		}
	}
	in := spec.Library
	var lib *resolve.Library
	if in != nil && (spec.Printer != nil || spec.Process != nil || spec.Filaments != nil) {
		return errors.New("pass either library, or printer, process, and filaments")
	}
	if in == nil && spec.Printer != nil && spec.Printer.Inline == nil &&
		(spec.Process == nil || spec.Process.Inline == nil) &&
		(spec.Filaments == nil || !slices.ContainsFunc(spec.Filaments.List, func(f ProfileRef) bool { return f.Inline != nil })) {
		var err error
		lib, err = s.libraryDocument()
		if err != nil {
			return err
		}
		id, err := pickName("printer", spec.Printer.Name, lib.Printers, false)
		if id == "" && err == nil && s.inlineVariant(spec.Printer) == "" {
			id, err = pickName("printer", spec.Printer.Name, lib.Printers, true)
		}
		if err != nil {
			return err
		}
		if p := lib.Printers[id]; p != nil {
			in = &resolve.Request{Printer: id, Print: p.Process}
			if spec.Process != nil {
				in.Print, err = pickName("process", spec.Process.Name, lib.Processes, true)
				if err != nil {
					return err
				}
				if in.Print == "" {
					return missed(fmt.Sprintf("couldn't find process %q", spec.Process.Name), spec.Process.Name, liveNames(lib.Processes))
				}
			}
			if in.Print == "" {
				for _, key := range sortedProfileIDs(lib.Processes) {
					if lib.Processes[key].Live() {
						in.Print = key
						break
					}
				}
			}
			var selection []resolve.Slot
			switch {
			case len(slotNames) > 0:
				if selection, err = pickSlots(p, slotNames); err != nil {
					return err
				}
				if spec.Filaments != nil && !spec.Filaments.Loaded {
					if len(spec.Filaments.List) != len(selection) {
						return fmt.Errorf("pass one filament per slot: %d slots, %d filaments", len(selection), len(spec.Filaments.List))
					}
					for i, ref := range spec.Filaments.List {
						filament, err := pickName("filament", ref.Name, lib.Filaments, true)
						if err != nil {
							return err
						}
						if filament == "" {
							return missed(fmt.Sprintf("couldn't find filament %q", ref.Name), ref.Name, liveNames(lib.Filaments))
						}
						selection[i].Filament = filament
					}
				}
				for _, slot := range selection {
					if slot.Filament == "" {
						return fmt.Errorf("slot %s has no filament assigned—pass a filament for it", cmp.Or(slot.Tray, slot.ID))
					}
				}
			case spec.Filaments == nil || spec.Filaments.Loaded:
				for _, slot := range p.Slots {
					in.Filaments = append(in.Filaments, slot.Filament)
					in.Slots = append(in.Slots, slot.ID)
				}
			default:
				if selection, err = selectFilamentSlots(lib, p, spec.Filaments.List); err != nil {
					return err
				}
			}
			if selection != nil {
				libCopy, printerCopy := *lib, *p
				libCopy.Printers = maps.Clone(lib.Printers)
				printerCopy.Slots = slices.Clone(p.Slots)
				libCopy.Printers[id] = &printerCopy
				lib = &libCopy
				for _, slot := range selection {
					in.Filaments = append(in.Filaments, slot.Filament)
					in.Slots = append(in.Slots, slot.ID)
					printerCopy.Slots[p.SlotIndex(slot.ID)] = slot
				}
			}
		}
	}
	if len(slotNames) > 0 && (in == nil || spec.Library != nil) {
		return s.slotsNeedLibrary(lib, spec.Printer)
	}
	if in == nil {
		return s.directProfiles(req, spec, settings, lib)
	}
	if lib == nil {
		var err error
		lib, err = s.libraryDocument()
		if err != nil {
			return err
		}
	}
	input := *in
	input.UsedSlots = nil
	var err error
	input.UsedSlots, err = jobUsedSlots(spec, len(input.Filaments), in.UsedSlots)
	if err != nil {
		return err
	}
	input.Saving = spec.Output == "3mf" && spec.Operation == ""
	input.PlateNonplanar = resolve.PlateNonplanar(s.jobPlateSettings(spec))
	if len(settings) > 0 {
		input.Project.Process = maps.Clone(input.Project.Process)
		if input.Project.Process == nil {
			input.Project.Process = map[string]json.RawMessage{}
		}
		maps.Copy(input.Project.Process, settings)
	}
	var resolved *resolve.SliceConfig
	if len(in.Filaments) == 0 && spec.Output == "3mf" && len(spec.Plate) == 0 && spec.Operation == "" {
		resolved, err = s.catalog.Meshing(lib, input)
	} else {
		resolved, err = s.catalog.Job(lib, input)
	}
	if err != nil {
		return err
	}
	req.Printer, req.Process, req.Filaments = resolved.Engine.Printer, resolved.Engine.Process, resolved.Engine.Filaments
	req.Library = &input
	encoded, err := json.Marshal(resolved.EngineValues())
	if err != nil {
		return err
	}
	req.Overrides, err = overrides(string(encoded))
	return err
}

var startCodeTag = regexp.MustCompile(`(?m)^;=+\s*machine:\s*(.+?)(?:-\d\.\d+)?\s*=*\s*$`)

func startCodeMachine(gcode string) string {
	if m := startCodeTag.FindStringSubmatch(strings.ReplaceAll(gcode, `\n`, "\n")); m != nil {
		return strings.ToLower(m[1])
	}
	return ""
}

func (s *Server) foreignStartCode(req *JobRequest) (own, other string) {
	tag := ""
	for _, setting := range req.Overrides {
		if setting[0] == "machine_start_gcode" {
			tag = startCodeMachine(setting[1])
		}
	}
	model, _ := variantOf(s.catalog, req.Printer)
	if tag == "" || model == nil {
		return "", ""
	}
	frame := func(machine *resolve.Preset) string {
		return strings.Join(resolve.ConfigList(machine.Config["printable_area"]), ",") + firstText(machine.Config["printer_structure"])
	}
	machine := s.catalog.Machine(req.Printer)
	if startCodeMachine(firstText(machine.Config["machine_start_gcode"])) == tag {
		return "", ""
	}
	for _, id := range s.catalog.Order("printers") {
		for _, variant := range s.catalog.Printers[id].Variants {
			donor := s.catalog.Machine(variant.ID)
			if startCodeMachine(firstText(donor.Config["machine_start_gcode"])) != tag {
				continue
			}
			if frame(donor) == frame(machine) {
				return "", ""
			}
			other = id
		}
	}
	return model.ID, other
}

func (s *Server) inlineVariant(ref *ProfileRef) string {
	if ref == nil {
		return ""
	}
	for _, name := range []string{ref.Name, firstText(ref.Inline["inherits"]), firstText(ref.Inline["name"])} {
		if s.catalog.VariantByID(name) != nil {
			return name
		}
		for _, id := range s.catalog.Order("printers") {
			for _, variant := range s.catalog.Printers[id].Variants {
				if name != "" && variant.Source.Name == name {
					return variant.ID
				}
			}
		}
	}
	nozzle, _ := strconv.ParseFloat(firstText(ref.Inline["nozzle_diameter"]), 64)
	return s.catalog.Variant(firstText(ref.Inline["printer_model"]), nozzle)
}

func (s *Server) profileProduct(kind string, ref *ProfileRef) string {
	if ref == nil {
		return ""
	}
	for _, name := range []string{ref.Name, firstText(ref.Inline["inherits"]), firstText(ref.Inline["name"])} {
		id := productID(name)
		if productOf(s.catalog, kind, id) != nil {
			return id
		}
		if kind == "filaments" {
			if into := s.catalog.FoldedInto(id); into != "" {
				return into
			}
		}
	}
	return ""
}

func inlineValues(raw map[string]json.RawMessage, ignored map[string]bool) map[string]json.RawMessage {
	values := map[string]json.RawMessage{}
	for key, value := range raw {
		canonical := resolve.CanonicalKey(key)
		if resolve.OptionKind(canonical) == "" || resolve.HiddenSetting(canonical) {
			if !orcaMeta.MatchString(key) {
				ignored[key] = true
			}
			continue
		}
		if _, exists := raw[canonical]; canonical != key && exists {
			continue
		}
		values[canonical] = resolve.CanonicalValue(canonical, value)
	}
	return values
}

func (s *Server) directProfiles(req *JobRequest, spec *SliceSpec, settings map[string]json.RawMessage, lib *resolve.Library) error {
	req.Printer = s.inlineVariant(spec.Printer)
	if req.Printer == "" {
		name := ""
		if spec.Printer != nil && spec.Printer.Inline == nil {
			name = spec.Printer.Name
		}
		return s.printerMissing(lib, name)
	}
	ignored := map[string]bool{}
	values := inlineValues(spec.Printer.Inline, ignored)
	req.Process = s.profileProduct("prints", spec.Process)
	if req.Process == "" {
		if spec.Process != nil && (spec.Process.Inline == nil || firstText(spec.Process.Inline["inherits"]) != "") {
			return missed(fmt.Sprintf("couldn't find process %q", spec.Process.label()), spec.Process.label(), s.catalog.Order("prints"))
		}
		if process := defaultPrintOn(s.catalog, req.Printer); process != nil {
			req.Process = process.Product
		}
	}
	if req.Process == "" {
		return errors.New("that printer doesn't have a default process—pick one explicitly")
	}
	if spec.Process != nil {
		maps.Copy(values, inlineValues(spec.Process.Inline, ignored))
	}
	if spec.Filaments != nil && spec.Filaments.Loaded {
		return errors.New("loaded filaments only work with a library printer")
	}
	var refs []ProfileRef
	if spec.Filaments != nil {
		refs = spec.Filaments.List
	}
	if len(refs) == 0 {
		refs = []ProfileRef{{Inline: map[string]json.RawMessage{"filament_type": json.RawMessage(`"PLA"`)}}}
	}
	if len(refs) > 16 {
		return errors.New("you can use up to 16 filaments")
	}
	var configs []map[string]json.RawMessage
	hasInline := false
	for _, ref := range refs {
		id := s.profileProduct("filaments", &ref)
		if id == "" && ref.Inline != nil {
			material := firstText(ref.Inline["filament_type"])
			for _, key := range s.catalog.Order("filaments") {
				p := s.catalog.Filaments[key]
				if strings.EqualFold(p.Type, material) && (id == "" || strings.HasPrefix(key, "Generic ") && !strings.HasPrefix(id, "Generic ")) {
					id = key
				}
			}
		}
		if id == "" {
			return missed(fmt.Sprintf("couldn't find filament %q", ref.label()), ref.label(), s.catalog.Order("filaments"))
		}
		req.Filaments = append(req.Filaments, id)
		config := maps.Clone(s.catalog.Resolve("filaments", id, req.Printer).Config)
		if len(ref.Inline) > 0 {
			overrides := inlineValues(ref.Inline, ignored)
			maps.Copy(config, overrides)
			hasInline = hasInline || len(overrides) > 0
		}
		configs = append(configs, config)
	}
	if hasInline && !spec.embeddedProfiles {
		if s.cfg.Options == nil {
			return errors.New("filament option metadata isn't available right now")
		}
		assembled, err := resolve.AssembleFilamentConfig(configs, s.cfg.Options.plain)
		if err != nil {
			return err
		}
		maps.Copy(values, inlineValues(assembled, ignored))
	}
	if spec.embeddedProfiles {
		clear(values)
	} else if len(req.Filaments) == 1 {
		values["flush_volumes_matrix"] = resolve.SingleFlush(max(1, len(resolve.ConfigList(s.catalog.Machine(req.Printer).Config["nozzle_diameter"]))))
	}
	maps.Copy(values, settings)
	raw, err := json.Marshal(values)
	if err != nil {
		return err
	}
	req.Overrides, err = overrides(string(raw))
	for key := range ignored {
		req.IgnoredSettings = append(req.IgnoredSettings, key)
	}
	sort.Strings(req.IgnoredSettings)
	return err
}

func sortedProfileIDs[T any](records map[string]T) []string {
	ids := make([]string, 0, len(records))
	for id := range records {
		ids = append(ids, id)
	}
	sort.Strings(ids)
	return ids
}

func selectFilamentSlots(lib *resolve.Library, printer *resolve.Printer, refs []ProfileRef) ([]resolve.Slot, error) {
	if len(refs) == 0 || len(refs) > len(printer.Slots) {
		return nil, fmt.Errorf("pass 1 to %d filament profiles", len(printer.Slots))
	}
	slots := make([]resolve.Slot, len(refs))
	used := map[string]bool{}
	for i, ref := range refs {
		id, err := pickName("filament", ref.Name, lib.Filaments, true)
		if err != nil {
			return nil, err
		}
		if slots[i].Filament = id; id == "" {
			return nil, missed(fmt.Sprintf("couldn't find filament %q", ref.Name), ref.Name, liveNames(lib.Filaments))
		}
		for _, slot := range printer.Slots {
			if !used[slot.ID] && lib.Filament(slot.Filament) == lib.Filament(slots[i].Filament) {
				slots[i], used[slot.ID] = slot, true
				break
			}
		}
	}
	for i := range slots {
		if slots[i].ID != "" {
			continue
		}
		for _, slot := range printer.Slots {
			if !used[slot.ID] {
				slot.Filament = slots[i].Filament
				slots[i], used[slot.ID] = slot, true
				break
			}
		}
	}
	return slots, nil
}

type namedRecord interface {
	comparable
	Live() bool
}

func recordName(record any) string {
	switch r := record.(type) {
	case *resolve.Printer:
		return r.Name
	case *resolve.Process:
		return r.Name
	case *resolve.Filament:
		return r.Name
	}
	return ""
}

func pickName[T namedRecord](kind, query string, records map[string]T, fuzzy bool) (string, error) {
	ids := sortedProfileIDs(records)
	names := make(map[string]string, len(ids))
	for _, id := range ids {
		var zero T
		if records[id] != zero && records[id].Live() {
			names[id] = recordName(records[id])
		}
	}
	return matchName(kind, query, ids, names, fuzzy)
}

type severalNames nameMiss

func (e *severalNames) Error() string { return e.message }

type nameMiss struct {
	message     string
	suggestions []string
}

func (e *nameMiss) Error() string { return e.message + cli.DidYouMean(e.suggestions) }

func suggestionsIn(err error) []string {
	var miss *nameMiss
	var several *severalNames
	switch {
	case errors.As(err, &miss):
		return miss.suggestions
	case errors.As(err, &several):
		return several.suggestions
	}
	return nil
}

func liveNames[T namedRecord](records map[string]T) []string {
	var zero T
	names := []string{}
	for _, id := range sortedProfileIDs(records) {
		if records[id] != zero && records[id].Live() {
			names = append(names, recordName(records[id]))
		}
	}
	return names
}

func missed(message, query string, names ...[]string) error {
	return &nameMiss{message, cli.Closest(query, slices.Concat(names...), 5)}
}

func (s *Server) printerMissing(lib *resolve.Library, query string) error {
	if query == "" {
		return errors.New("pick a library printer or a bundled printer variant")
	}
	own, bundled := []string{}, []string{}
	if lib != nil {
		own = liveNames(lib.Printers)
	}
	for _, id := range s.catalog.Order("printers") {
		for _, variant := range s.catalog.Printers[id].Variants {
			bundled = append(bundled, variant.ID)
		}
	}
	near := cli.Closest(query, own, 5)
	near = append(near, cli.Closest(query, bundled, 5-len(near))...)
	message := fmt.Sprintf("couldn't find printer %q", query)
	if len(near) == 0 && len(own) > 0 {
		message += "; your library has " + strings.Join(own[:min(5, len(own))], ", ")
	}
	return &nameMiss{message, near}
}

func (s *Server) slotsNeedLibrary(lib *resolve.Library, printer *ProfileRef) error {
	message := "slots only work with a printer from your library"
	if lib == nil {
		return errors.New(message)
	}
	variant, same := s.inlineVariant(printer), []string{}
	for _, id := range sortedProfileIDs(lib.Printers) {
		p := lib.Printers[id]
		if p != nil && p.Live() && slices.ContainsFunc(p.Nozzles, func(n resolve.Nozzle) bool { return n.Variant == variant && variant != "" }) {
			same = append(same, p.Name)
		}
	}
	if len(same) == 0 {
		same = liveNames(lib.Printers)
	}
	return &nameMiss{message, same[:min(5, len(same))]}
}

func matchName(kind, query string, ids []string, names map[string]string, fuzzy bool) (string, error) {
	query = strings.TrimSpace(query)
	if query == "" {
		return "", nil
	}
	if _, ok := names[query]; ok {
		return query, nil
	}
	words := strings.Fields(strings.ToLower(query))
	var partial []string
	for _, id := range ids {
		name, ok := names[id]
		if !ok {
			continue
		}
		if strings.EqualFold(name, query) {
			return id, nil
		}
		hay := strings.ToLower(name + " " + id)
		if fuzzy && !slices.ContainsFunc(words, func(w string) bool { return !strings.Contains(hay, w) }) {
			partial = append(partial, id)
		}
	}
	switch len(partial) {
	case 0:
		return "", nil
	case 1:
		return partial[0], nil
	}
	labels := make([]string, len(partial))
	for i, id := range partial {
		labels[i] = cmp.Or(names[id], id)
	}
	shown := labels
	if near := cli.Closest(query, labels, 5); len(near) > 0 {
		shown = near
	}
	text := strings.Join(shown[:min(5, len(shown))], ", ")
	if more := len(labels) - min(5, len(shown)); more > 0 {
		text += fmt.Sprintf(" and %d more", more)
	}
	return "", &severalNames{fmt.Sprintf("%q matches more than one %s: %s", query, kind, text), shown[:min(5, len(shown))]}
}

func pickSlots(p *resolve.Printer, want []string) ([]resolve.Slot, error) {
	picked := make([]resolve.Slot, 0, len(want))
	for _, w := range want {
		w = strings.TrimSpace(w)
		i := slices.IndexFunc(p.Slots, func(s resolve.Slot) bool { return s.ID == w || s.Tray != "" && strings.EqualFold(s.Tray, w) })
		if n, err := strconv.Atoi(w); i < 0 && err == nil && n >= 1 && n <= len(p.Slots) {
			i = n - 1
		}
		if i < 0 {
			choices := make([]string, len(p.Slots))
			for j, s := range p.Slots {
				choices[j] = strconv.Itoa(j + 1)
				if s.Tray != "" {
					choices[j] += " (" + s.Tray + ")"
				}
			}
			return nil, fmt.Errorf("%s has no slot %q; pick one of %s", cmp.Or(p.Name, p.ID), w, strings.Join(choices, ", "))
		}
		if slices.ContainsFunc(picked, func(s resolve.Slot) bool { return s.ID == p.Slots[i].ID }) {
			return nil, fmt.Errorf("slot %q is picked twice", w)
		}
		picked = append(picked, p.Slots[i])
	}
	return picked, nil
}

func checkSettings(settings map[string]json.RawMessage) error {
	for _, key := range sortedProfileIDs(settings) {
		if resolve.OptionKind(key) == "" || resolve.HiddenSetting(key) {
			msg := fmt.Sprintf("unknown or unavailable setting %q", key)
			if near := closestKeys(key, resolve.OptionKeys(), 5); len(near) > 0 {
				msg += "; did you mean " + strings.Join(near, ", ") + "?"
			}
			return errors.New(msg)
		}
		values := resolve.OptionEnum(key)
		var text string
		if len(values) > 0 && json.Unmarshal(settings[key], &text) == nil && !slices.Contains(values, resolve.CanonicalText(key, text)) {
			return fmt.Errorf("%s can't be %q; pick one of %s", key, text, strings.Join(values, ", "))
		}
	}
	return nil
}

func closestKeys(key string, keys []string, limit int) []string {
	key = strings.ToLower(key)
	type scored struct {
		key   string
		score int
	}
	var near []scored
	for _, k := range keys {
		d := cli.Distance(key, k)
		if strings.Contains(k, key) || strings.Contains(key, k) {
			d = min(d, 1+max(len(k)-len(key), len(key)-len(k))/4)
		}
		if d <= max(2, len(key)/3) {
			near = append(near, scored{k, d})
		}
	}
	sort.SliceStable(near, func(i, j int) bool { return near[i].score < near[j].score })
	out := make([]string, 0, limit)
	for _, n := range near[:min(limit, len(near))] {
		out = append(out, n.key)
	}
	return out
}
