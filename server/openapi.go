package main

import (
	"encoding/json"
	"maps"
	"net/http"
	"reflect"
	"sort"
	"strings"
	"time"

	"github.com/OrcaSlicer/OrcaSlicer/server/resolve"
)

type apiOperation struct {
	method, path, id string
	input, output    any
	content          string
}

type revisionBody struct {
	Revision uint64 `json:"revision"`
}

type object map[string]any

func apiOperations() []apiOperation {
	return []apiOperation{
		{"get", "/healthz", "health", nil, healthView{}, ""},
		{"get", "/about", "about", nil, About{}, ""},
		{"get", "/settings", "getSettings", nil, settingsView{}, ""},
		{"patch", "/settings", "changeSettings", settingsChange{}, settingsView{}, ""},
		{"get", "/storage", "getStorage", nil, storageView{}, ""},
		{"delete", "/storage/caches", "clearCaches", nil, storageView{}, ""},
		{"delete", "/storage/jobs", "clearFinishedJobs", nil, storageView{}, ""},
		{"get", "/logs", "getLogs", nil, nil, "text/plain"},
		{"get", "/backup", "exportBackup", nil, nil, "application/zip"},
		{"post", "/backup", "importBackup", nil, backupReport{}, "application/zip"},
		{"get", "/diagnostics", "getDiagnostics", nil, diagnostics{}, ""},
		{"get", "/update", "getUpdate", nil, updateView{}, ""},
		{"get", "/source", "downloadSource", nil, nil, "application/gzip"},
		{"get", "/openapi.json", "openAPI", nil, openAPIDocument{}, ""},
		{"get", "/api-catalog", "apiCatalog", nil, object{}, "application/linkset+json"},
		{"get", "/llms.txt", "llmsText", nil, nil, "text/plain"},
		{"post", mcpPath, "mcp", mcpRequest{}, mcpResponse{}, ""},
		{"post", "/files", "uploadFile", nil, map[string]string{}, "application/octet-stream"},
		{"put", "/files/{sha256}", "uploadDigest", nil, map[string]string{}, "application/octet-stream"},
		{"post", "/files/missing", "missingFiles", struct {
			SHA256 []string `json:"sha256"`
		}{}, struct {
			Missing []string `json:"missing"`
		}{}, ""},
		{"post", "/imports/url", "importURL", struct {
			URL     string `json:"url"`
			FileURL string `json:"fileUrl,omitempty"`
			Name    string `json:"name,omitempty"`
		}{}, urlImportResult{}, ""},
		{"get", "/slices", "listSlices", nil, []SliceView{}, ""},
		{"post", "/slices", "createSlice", SliceSpec{}, SliceView{}, ""},
		{"get", "/slices/{id}", "getSlice", nil, SliceView{}, ""},
		{"delete", "/slices/{id}", "deleteSlice", nil, nil, ""},
		{"get", "/slices/{id}/events", "followSlice", nil, nil, "text/event-stream"},
		{"post", "/slices/{id}/cancel", "cancelSlice", nil, SliceView{}, ""},
		{"post", "/slices/{id}/retry", "retrySlice", nil, SliceView{}, ""},
		{"get", "/slices/{id}/gcode", "downloadSlice", nil, nil, "application/octet-stream"},
		{"get", "/slices/{id}/moves", "getSliceMoves", nil, nil, "application/octet-stream"},
		{"get", "/slices/{id}/wait", "waitForSlice", nil, jobWait{}, ""},
		{"post", "/slices/{id}/wait", "waitForJob", waitRequest{}, jobWait{}, ""},
		{"post", "/slices/{id}/claim", "claimSlice", nil, nil, ""},
		{"get", "/slices/{id}/inspect", "inspectSlice", nil, SliceInspect{}, ""},
		{"get", "/slices/{id}/compare", "compareSlices", nil, SliceCompare{}, ""},
		{"get", "/slices/{id}/render", "renderSlice", nil, nil, "image/png"},
		{"get", "/slices/{id}/gcode-lines", "getGcodeLines", nil, gcodeBlock{}, ""},
		{"get", "/slices/{id}/surface-grid", "getSurfaceGrid", nil, surfaceGridView{}, ""},
		{"get", "/slices/{id}/bambu-mapping", "getBambuMapping", nil, BambuJobMapping{}, ""},
		{"get", "/slices/{id}/exploded/{name}", "getExplodedPart", nil, nil, "application/octet-stream"},
		{"get", "/slices/{id}/preflight", "preflightSlice", nil, preflightReport{}, ""},
		{"post", "/slices/{id}/send", "sendSlice", sendBody{}, Transfer{}, ""},
		{"get", "/slices/{id}/send", "sliceTransfer", nil, Transfer{}, ""},
		{"get", "/slices/{id}/send/plan", "sendPlan", nil, sendPlan{}, ""},
		{"get", "/slices/{id}/printers", "matchSlicePrinters", nil, printMatches{}, ""},
		{"post", "/slices/{id}/send/cancel", "cancelSend", nil, Transfer{}, ""},
		{"post", "/patch-preview", "patchPreview", SliceSpec{}, SliceView{}, ""},
		{"post", "/top-surfaces", "topSurfaces", surfaceCheck{}, surfaceReport{}, ""},
		{"post", "/top-surfaces/plan", "planTopSurfaces", SliceSpec{}, SliceView{}, ""},
		{"post", "/stress/inspect", "inspectStress", stressQuery{}, stressReport{}, ""},
		{"post", "/stress/preview", "previewStress", SliceSpec{}, SliceView{}, ""},
		{"post", "/stress/orient", "orientForStrength", SliceSpec{}, SliceView{}, ""},
		{"post", "/resolve", "resolveProfiles", resolve.Query{}, resolve.Answer{}, ""},
		{"get", "/emboss-fonts", "listFonts", nil, fontList{}, ""},
		{"get", "/handy-models/{name}", "downloadSampleModel", nil, nil, "application/octet-stream"},
		{"get", "/options", "listOptions", nil, optionTable{}, ""},
		{"get", "/options/tooltips", "optionTooltips", nil, map[string]string{}, ""},
		{"get", "/methods", "listMethods", nil, []methodDecision{}, ""},
		{"get", "/fleet/summary", "fleetSummary", nil, fleetSummary{}, ""},
		{"get", "/printers", "listPrinters", nil, printerChoices{}, ""},
		{"get", "/printers/{id}/status", "printerStatus", nil, PrinterStatus{}, ""},
		{"get", "/filaments", "listFilaments", nil, filamentChoices{}, ""},
		{"get", "/processes", "listProcesses", nil, processChoices{}, ""},
		{"get", "/printer-connections", "listConnections", nil, connectionList{}, ""},
		{"get", "/printer-connections/{printer}", "getConnection", nil, connectionDetail{}, ""},
		{"get", "/printer-connections/{printer}/credentials", "getPrinterCredentials", nil, printerCredentials{}, ""},
		{"post", "/printer-connections/{printer}/gcode", "sendRawGcode", gcodeRequest{}, gcodeReply{}, ""},
		{"post", "/printer-connections/discover", "discoverPrinters", nil, discoveryView{}, ""},
		{"post", "/printer-connections/test", "testConnection", connectionSave{}, PrinterTest{}, ""},
		{"put", "/printer-connections/{printer}", "saveConnection", connectionSave{}, ConnectionView{}, ""},
		{"delete", "/printer-connections/{printer}", "deleteConnection", nil, nil, ""},
		{"post", "/printer-connections/{printer}/adopt", "adoptConnection", struct {
			ID   string `json:"id"`
			Name string `json:"name"`
		}{}, ConnectionView{}, ""},
		{"post", "/printer-connections/{printer}/legacy", "importLegacyConnection", legacyConnection{}, ConnectionView{}, ""},
		{"post", "/printer-connections/{printer}/control", "controlPrinter", struct {
			Action string `json:"action" doc:"pause, resume, stop, clear_error (Bambu) or restart_firmware (Klipper)"`
		}{}, commandResult{}, ""},
		{"post", "/printer-connections/{printer}/device", "deviceControl", struct {
			Control  string `json:"control" doc:"nozzle, bed, chamber, fan, speed (1-4), speed_percent, flow_percent, z_offset (micrometres), light (0/1), ams_auto_refill, ams_read_insert, ams_read_startup or ams_remaining (0/1), or option (0/1)"`
			Fan      string `json:"fan,omitempty"`
			Option   string `json:"option,omitempty" doc:"Name from options in the printer status"`
			Extruder *int   `json:"extruder,omitempty"`
			Value    *int   `json:"value"`
		}{}, commandResult{}, ""},
		{"post", "/printer-connections/{printer}/macro", "runMacro", struct {
			Name string `json:"name" doc:"Name from macros in the printer status"`
		}{}, macroResult{}, ""},
		{"post", "/printer-connections/{printer}/skip", "skipObjects", struct {
			Objects []string `json:"objects" doc:"IDs from the objects list in the printer status"`
		}{}, commandResult{}, ""},
		{"get", "/printer-connections/{printer}/camera", "listCameras", nil, cameraView{}, ""},
		{"get", "/printer-connections/{printer}/cfs", "readCFSFilaments", nil, cfsView{}, ""},
		{"get", "/printer-connections/{printer}/qidi-box", "readQidiBoxFilaments", nil, qidiBoxView{}, ""},
		{"get", "/printer-connections/{printer}/camera/{camera}", "cameraStream", nil, nil, "multipart/x-mixed-replace"},
		{"post", "/printer-connections/{printer}/camera/{camera}", "negotiateCamera", cameraSDP{}, cameraSDP{}, ""},
		{"get", "/printer-connections/{printer}/job-thumbnail", "jobThumbnail", nil, nil, "image/png"},
		{"post", "/printer-connections/{printer}/ams", "refreshAMS", nil, trayView{}, ""},
		{"post", "/printer-connections/{printer}/files", "sendFile", nil, Transfer{}, "application/octet-stream"},
		{"post", "/printer-connections/{printer}/tray", "setTray", struct {
			Slot          string `json:"slot"`
			Colour        string `json:"colour" doc:"Hex colour as #RRGGBB"`
			Filament      string `json:"filament,omitempty"`
			Type          string `json:"type,omitempty"`
			TrayInfoIdx   string `json:"tray_info_idx,omitempty"`
			NozzleTempMin *int   `json:"nozzle_temp_min,omitempty"`
			NozzleTempMax *int   `json:"nozzle_temp_max,omitempty"`
		}{}, commandResult{}, ""},
		{"post", "/printer-connections/{printer}/unload", "unloadFilament", nil, commandResult{}, ""},
		{"post", "/printer-connections/{printer}/load", "loadFilament", struct {
			Slot string `json:"slot" doc:"Tray from the fleet summary, such as ams0.2 or ext"`
		}{}, commandResult{}, ""},
		{"post", "/printer-connections/{printer}/tag", "readSpoolTag", struct {
			Slot string `json:"slot"`
		}{}, commandResult{}, ""},
		{"post", "/printer-connections/{printer}/dry", "dryFilament", struct {
			Unit  int `json:"unit" doc:"AMS ID from ams_units in the printer status"`
			Temp  int `json:"temp"`
			Hours int `json:"hours" doc:"1-24, or 0 to stop"`
		}{}, commandResult{}, ""},
		{"get", "/printer-slots", "listPrinterSlots", nil, slotList{}, ""},
		{"get", "/printer-slots/{printer}", "printerSlots", nil, printerSlots{}, ""},
		{"put", "/printer-slots/{printer}/{slot}", "chooseSlotFilament", struct {
			Filament string `json:"filament"`
		}{}, printerSlots{}, ""},
		{"delete", "/printer-slots/{printer}/{slot}", "clearSlotFilament", nil, printerSlots{}, ""},
		{"post", "/slot-offer", "slotOffer", resolve.SlotOfferRequest{}, resolve.SlotOffer{}, ""},
		{"get", "/printer-sends", "listSends", nil, struct {
			Sends []sendView `json:"sends"`
			Total int        `json:"total"`
		}{}, ""},
		{"get", "/print-queue", "listPrintQueue", nil, printQueueView{}, ""},
		{"post", "/print-queue", "queuePrint", queueRequest{}, queuedPrint{}, ""},
		{"get", "/print-queue/{id}", "getQueuedPrint", nil, queuedView{}, ""},
		{"patch", "/print-queue/{id}", "editQueuedPrint", queueEdit{}, queuedPrint{}, ""},
		{"delete", "/print-queue/{id}", "removeQueuedPrint", nil, nil, ""},
		{"post", "/print-queue/{id}/start", "startQueuedPrint", startRequest{}, Transfer{}, ""},
		{"get", "/prints", "listPrints", nil, archivedPrints{}, ""},
		{"get", "/prints/{id}", "getPrint", nil, archivedPrint{}, ""},
		{"delete", "/prints/{id}", "forgetPrint", nil, nil, ""},
		{"get", "/prints/{id}/gcode", "downloadPrint", nil, nil, "application/octet-stream"},
		{"get", "/prints/{id}/printers", "matchPrinters", nil, printMatches{}, ""},
		{"get", "/prints/{id}/thumbnail", "printThumbnail", nil, nil, "image/png"},
		{"post", "/prints/{id}/start", "reprint", startRequest{}, Transfer{}, ""},
		{"get", "/events", "liveEvents", nil, nil, "text/event-stream"},
		{"get", "/projects", "listProjects", nil, []projectListing{}, ""},
		{"get", "/projects/references", "projectReferences", nil, projectReferences{}, ""},
		{"get", "/projects/{id}", "getProject", nil, projectFile{}, ""},
		{"put", "/projects/{id}", "saveProject", projectSave{}, projectSaved{}, ""},
		{"post", "/projects/{id}/rename", "renameProject", projectRename{}, writeReceipt{}, ""},
		{"post", "/projects/{id}/duplicate", "duplicateProject", projectCopy{}, projectListing{}, ""},
		{"post", "/projects/{id}/archive", "archiveProject", writeRequest{}, writeReceipt{}, ""},
		{"post", "/projects/{id}/restore", "restoreProject", writeRequest{}, writeReceipt{}, ""},
		{"get", "/project-thumbnails/{id}", "projectThumbnail", nil, nil, "image/png"},
		{"get", "/drafts", "listDrafts", nil, []workspaceDraft{}, ""},
		{"get", "/drafts/{id}", "getDraft", nil, workspaceDraft{}, ""},
		{"put", "/drafts/{id}", "saveDraft", draftSave{}, draftReceipt{}, ""},
		{"delete", "/drafts/{id}", "deleteDraft", nil, nil, ""},
		{"post", "/assets/missing", "missingAssets", digestList{}, missingList{}, ""},
		{"put", "/assets/{key}", "uploadAsset", nil, assetReceipt{}, "application/octet-stream"},
		{"get", "/assets/{key}", "downloadAsset", nil, nil, "application/octet-stream"},
		{"get", "/session", "getSessionValue", nil, workspaceValue{}, ""},
		{"patch", "/session", "saveSessionValue", valueSave{}, writeReceipt{}, ""},
		{"get", "/preferences", "getPreferences", nil, workspaceValue{}, ""},
		{"put", "/preferences", "savePreferences", valueSave{}, writeReceipt{}, ""},
		{"get", "/boot", "getBoot", nil, bootShape{}, ""},
		{"get", "/workspace", "getWorkspace", nil, workspaceView{}, ""},
		{"patch", "/workspace", "saveWorkspaceView", workspaceViewSave{}, nil, ""},
		{"get", "/project-leases/{id}", "getProjectLease", nil, leaseView{}, ""},
		{"post", "/project-leases/{id}", "claimProjectLease", struct {
			Session string `json:"session"`
			Label   string `json:"label,omitempty"`
			Take    bool   `json:"take,omitempty"`
		}{}, leaseView{}, ""},
		{"post", "/project-leases/{id}/release", "releaseProjectLease", struct {
			Session string `json:"session"`
		}{}, nil, ""},
		{"get", "/versions/{id}", "listVersions", nil, versionList{}, ""},
		{"get", "/versions/{id}/{v}", "getVersion", nil, versionRecord{}, ""},
		{"get", "/versions/{id}/{v}/summary", "versionSummary", nil, versionSummary{}, ""},
		{"get", "/versions/{id}/{v}/layers", "versionLayers", nil, versionLayers{}, ""},
		{"post", "/versions/{id}/seal", "sealVersion", revisionBody{}, projectVersion{}, ""},
		{"post", "/versions/{id}/{v}/slice", "attachVersionSlice", struct {
			Revision uint64 `json:"revision"`
			Job      string `json:"jobId"`
		}{}, projectVersion{}, ""},
		{"post", "/versions/{id}/{v}/open-slice", "openVersionSlice", nil, JobView{}, ""},
		{"get", "/folders", "listFolders", nil, folderList{}, ""},
		{"post", "/folders", "createFolder", folderCreate{}, writeReceipt{}, ""},
		{"patch", "/folders/{id}", "updateFolder", folderUpdate{}, writeReceipt{}, ""},
		{"post", "/folders/{id}/delete", "deleteFolder", writeRequest{}, writeReceipt{}, ""},
		{"post", "/folders/move", "moveToFolder", folderMove{}, writeReceipt{}, ""},
		{"get", "/library", "getLibrary", nil, libraryView{}, ""},
		{"put", "/library", "saveLibrary", librarySave{}, libraryView{}, ""},
		{"get", "/library/{kind}", "listLibraryItems", nil, libraryItems{}, ""},
		{"post", "/library/{kind}", "addLibraryItem", libraryFields{}, libraryItem{}, ""},
		{"get", "/library/{kind}/{id}", "getLibraryItem", nil, libraryItem{}, ""},
		{"patch", "/library/{kind}/{id}", "changeLibraryItem", libraryChange{}, libraryItem{}, ""},
		{"delete", "/library/{kind}/{id}", "deleteLibraryItem", nil, nil, ""},
		{"post", "/library/import", "previewLibraryImport", nil, importPreview{}, "multipart/form-data"},
		{"post", "/library/import/resolve", "resolveLibraryImport", []importRecord{}, importResolved{}, ""},
		{"post", "/library/export", "exportLibrary", libraryExport{}, nil, "application/octet-stream"},
		{"get", "/print-catalog", "printCatalog", nil, []object{}, ""},
		{"get", "/catalog/{kind}", "listCatalog", nil, catalogList{}, ""},
		{"get", "/catalog/covers/{vendor}/{model}", "printerCover", nil, nil, "image/png"},
		{"get", "/catalog/{kind}/{id}", "getCatalogEntry", nil, catalogRecord{}, ""},
		{"get", "/user-heads", "listUserHeads", nil, []headEnvelope{}, ""},
		{"post", "/user-heads", "saveUserHead", headEnvelope{}, headEnvelope{}, ""},
		{"get", "/sessions", "whoAmI", nil, accessView{}, ""},
		{"post", "/sessions", "signIn", struct {
			Token string `json:"token"`
		}{}, nil, ""},
		{"delete", "/sessions", "signOut", nil, nil, ""},
		{"post", "/tickets", "issueTicket", nil, struct {
			Ticket    string `json:"ticket"`
			ExpiresIn int    `json:"expires_in"`
		}{}, ""},
		{"get", "/tokens", "listTokens", nil, struct {
			Tokens []Token `json:"tokens"`
		}{}, ""},
		{"post", "/tokens", "createToken", tokenRequest{}, createdToken{}, ""},
		{"delete", "/tokens/{id}", "revokeToken", nil, nil, ""},
		{"post", "/dev/reset", "devReset", struct {
			OperationID string `json:"operationId,omitempty"`
		}{}, object{}, ""},
	}
}

const mcpPath = "/mcp"

func (op apiOperation) scope() string {
	if op.path == mcpPath {
		return "read"
	}
	path, _ := apiPath("/api/v1" + op.path)
	r, _ := http.NewRequest(strings.ToUpper(op.method), path, nil)
	return routeScope(r)
}

type schemaGen struct {
	defs  map[string]any
	names map[string]reflect.Type
}

var (
	rawMessageType = reflect.TypeOf(json.RawMessage{})
	timeType       = reflect.TypeOf(time.Time{})
	customSchemas  = map[reflect.Type]map[string]any{
		reflect.TypeOf(ProfileRef{}): {"description": "A library ID or name, a bundled preset name, or an inline Orca profile",
			"oneOf": []any{map[string]string{"type": "string"}, map[string]string{"type": "object"}}},
		reflect.TypeOf(json.Number("")):  {"type": "number"},
		reflect.TypeOf(settingsChange{}): settingsSchema(),
		reflect.TypeOf(FilamentRefs{}): {"oneOf": []any{map[string]any{"const": "loaded"},
			map[string]any{"type": "array", "items": map[string]any{"oneOf": []any{map[string]string{"type": "string"}, map[string]string{"type": "object"}}}}}},
	}
)

func (g *schemaGen) schema(t reflect.Type) map[string]any {
	for t.Kind() == reflect.Pointer {
		t = t.Elem()
	}
	if s, ok := customSchemas[t]; ok {
		return s
	}
	switch {
	case t == rawMessageType || t.Kind() == reflect.Interface:
		return map[string]any{}
	case t == timeType:
		return map[string]any{"type": "string", "format": "date-time"}
	}
	switch t.Kind() {
	case reflect.Bool:
		return map[string]any{"type": "boolean"}
	case reflect.Int, reflect.Int8, reflect.Int16, reflect.Int32, reflect.Int64, reflect.Uint, reflect.Uint8, reflect.Uint16, reflect.Uint32, reflect.Uint64:
		return map[string]any{"type": "integer"}
	case reflect.Float32, reflect.Float64:
		return map[string]any{"type": "number"}
	case reflect.String:
		return map[string]any{"type": "string"}
	case reflect.Slice, reflect.Array:
		return map[string]any{"type": "array", "items": g.schema(t.Elem())}
	case reflect.Map:
		return map[string]any{"type": "object", "additionalProperties": g.schema(t.Elem())}
	case reflect.Struct:
		name := t.Name()
		if name == "" {
			return g.object(t)
		}
		if had := g.names[name]; had != nil && had != t {
			name = "Resolve" + name
		}
		g.names[name] = t
		ref := map[string]any{"$ref": "#/components/schemas/" + name}
		if _, done := g.defs[name]; !done {
			g.defs[name] = map[string]any{}
			g.defs[name] = g.object(t)
		}
		return ref
	}
	return map[string]any{}
}

var mayBeNull = map[reflect.Type]bool{reflect.TypeOf(JobRequest{}): true, reflect.TypeOf(submittedConfig{}): true, reflect.TypeOf(submittedConfig{}.Profiles): true, reflect.TypeOf(resolve.Preset{}): true}

func orNull(s map[string]any) map[string]any {
	kind, simple := s["type"].(string)
	if !simple {
		if len(s) == 0 {
			return s
		}
		return map[string]any{"anyOf": []any{s, map[string]any{"type": "null"}}}
	}
	out := maps.Clone(s)
	out["type"] = []string{kind, "null"}
	return out
}

func (g *schemaGen) object(t reflect.Type) map[string]any {
	props, required := map[string]any{}, []string{}
	var walk func(reflect.Type)
	walk = func(t reflect.Type) {
		for i := 0; i < t.NumField(); i++ {
			f := t.Field(i)
			tag := f.Tag.Get("json")
			if t == reflect.TypeOf(Token{}) && f.Name == "Hash" {
				continue
			}
			if tag == "-" {
				continue
			}
			if f.Anonymous && tag == "" {
				ft := f.Type
				if ft.Kind() == reflect.Pointer {
					ft = ft.Elem()
				}
				if ft.Kind() == reflect.Struct {
					walk(ft)
					continue
				}
			}
			if !f.IsExported() {
				continue
			}
			name, opts, _ := strings.Cut(tag, ",")
			if name == "" {
				name = f.Name
			}
			s := g.schema(f.Type)
			optional := strings.Contains(opts, "omitempty") || strings.Contains(opts, "omitzero")
			if !optional && (f.Type.Kind() == reflect.Pointer || f.Type.Kind() == reflect.Slice && f.Type != rawMessageType && mayBeNull[t]) {
				s = orNull(s)
			}
			if d := f.Tag.Get("doc"); d != "" {
				if _, ref := s["$ref"]; ref {
					s = map[string]any{"allOf": []any{s}, "description": d}
				} else {
					c := map[string]any{"description": d}
					for k, v := range s {
						c[k] = v
					}
					s = c
				}
			}
			props[name] = s
			if !optional && f.Type.Kind() != reflect.Pointer {
				required = append(required, name)
			}
		}
	}
	walk(t)
	out := map[string]any{"type": "object", "properties": props}
	if len(required) > 0 {
		sort.Strings(required)
		out["required"] = required
	}
	return out
}
