package main

import (
	"encoding/json"
	"fmt"
	"net/http"
	"reflect"
	"slices"
	"strings"
)

type apiGroup struct {
	title string
	ops   [][2]string
}

var apiGroups = []apiGroup{
	{"Start here", [][2]string{
		{"fleetSummary", "Every printer's state, temperatures, progress, ETA, loaded filament and queue in one call"},
		{"getDiagnostics", "Server health in one call: version, engine, jobs, storage, printer links and current problems"},
		{"health", "Quick health check"},
		{"about", "Version, revision and license"},
		{"whoAmI", "Which scopes this request has"},
		{"mcp", "MCP server for AI agents, as JSON-RPC over Streamable HTTP. Each tool checks its own scope"},
		{"openAPI", "This API as OpenAPI 3.1"},
		{"llmsText", "This API as plain text"},
		{"apiCatalog", "RFC 9727 catalog of every endpoint, also at /.well-known/api-catalog"},
	}},
	{"Models and files", [][2]string{
		{"uploadFile", "Upload a model and get its SHA-256 back"},
		{"uploadDigest", "Upload a model under a SHA-256 you already know"},
		{"missingFiles", "Ask which SHA-256 files still need uploading"},
		{"importURL", "Fetch a model from a link, such as Printables or MakerWorld"},
		{"listFonts", "Fonts for embossed text"},
		{"downloadSampleModel", "Download a built-in sample model such as 3DBenchy.drc"},
	}},
	{"Slicing", [][2]string{
		{"createSlice", "Slice models, or arrange, orient, cut, simplify or convert them"},
		{"listSlices", "List slices, newest first"},
		{"getSlice", "Read one slice's state and results"},
		{"waitForSlice", "Wait until a slice finishes, or until its upload or print ends"},
		{"waitForJob", "Same as the GET, with a JSON body"},
		{"followSlice", "Stream progress as server-sent events"},
		{"cancelSlice", "Stop a slice"},
		{"retrySlice", "Slice again with the same settings"},
		{"claimSlice", "Keep a background slice that was made ahead of time"},
		{"deleteSlice", "Delete a finished slice, or cancel a running one"},
		{"patchPreview", "Preview curved-top patches without slicing"},
		{"topSurfaces", "Find the top surfaces a print head can reach"},
		{"planTopSurfaces", "Plan curved tops for a plate"},
		{"inspectStress", "Read an FEA stress result file and summarize it before slicing"},
		{"previewStress", "Work out the stress, where infill gets denser and where walls are added, without slicing"},
		{"orientForStrength", "Work out which side down makes each part strongest, without slicing"},
	}},
	{"Reading a slice", [][2]string{
		{"inspectSlice", "Bounding box, layers, filament, cost, time, speeds, temperatures, feature breakdown, printability checks and G-code search"},
		{"compareSlices", "Differences between two slices: time, filament, layers, settings, warnings and checks"},
		{"renderSlice", "Picture of the toolpaths, as a contact sheet or one layer"},
		{"downloadSlice", "Download the G-code, 3MF or mesh"},
		{"getGcodeLines", "Read G-code in blocks of 1024 lines"},
		{"getSliceMoves", "Binary toolpath stream for previews"},
		{"getSurfaceGrid", "Height map of the top surface"},
		{"getBambuMapping", "Nozzle and filament assignment in a Bambu file"},
		{"getExplodedPart", "One model extracted from an imported 3MF"},
	}},
	{"Printing", [][2]string{
		{"preflightSlice", "Check a slice against a printer without sending it: nozzle, bed, filament and tray plan, printer state and slice warnings"},
		{"sendSlice", "Upload a slice to a printer and start it. dry_run returns the preflight report instead"},
		{"sliceTransfer", "Progress and outcome of the last send"},
		{"cancelSend", "Stop an upload"},
		{"sendPlan", "AMS tray assignment for a Bambu slice. Empty for printers without an AMS"},
		{"matchSlicePrinters", "Rank every printer for this slice"},
		{"sendFile", "Send your own .gcode or .gcode.3mf file"},
		{"listSends", "History of files sent to printers"},
		{"listPrintQueue", "Prints waiting for a printer, with matching printers"},
		{"getQueuedPrint", "One queued print"},
		{"queuePrint", "Add a slice or an archived print to the queue"},
		{"editQueuedPrint", "Assign a queued print to a printer or reorder it"},
		{"removeQueuedPrint", "Remove a print from the queue"},
		{"startQueuedPrint", "Start a queued print. bed_cleared must be true"},
		{"listPrints", "Archived prints that can be printed again"},
		{"getPrint", "One archived print and every time it was sent"},
		{"downloadPrint", "Download an archived print's file"},
		{"forgetPrint", "Delete an archived print's file. Its history stays"},
		{"matchPrinters", "Rank every printer for an archived print"},
		{"printThumbnail", "Picture of an archived print"},
		{"reprint", "Print an archived file again. bed_cleared must be true"},
	}},
	{"Printers", [][2]string{
		{"listConnections", "Saved printer connections, without secrets"},
		{"getConnection", "One connection with its live status"},
		{"printerStatus", "Live status of one printer"},
		{"getPrinterCredentials", "Address, access code, API key or password, and protocol details, for talking to a printer directly. Admin only"},
		{"sendRawGcode", "Send raw G-code or Klipper commands. Refused while printing unless force is true"},
		{"controlPrinter", "Pause, resume or stop a print, clear an error or restart firmware"},
		{"deviceControl", "Set temperatures, fans, speed, flow, Z offset, light or printer options"},
		{"runMacro", "Run a Klipper macro"},
		{"skipObjects", "Skip objects in the running print"},
		{"loadFilament", "Load filament from an AMS tray"},
		{"unloadFilament", "Unload filament"},
		{"setTray", "Tell the printer what's in a tray"},
		{"readSpoolTag", "Read a spool's RFID tag"},
		{"dryFilament", "Start or stop AMS drying"},
		{"refreshAMS", "Read AMS trays now"},
		{"readCFSFilaments", "Filament loaded in a Creality CFS"},
		{"readQidiBoxFilaments", "Filament loaded in a QIDI Box"},
		{"listCameras", "Cameras on a printer"},
		{"cameraStream", "Live camera video"},
		{"negotiateCamera", "Start video from a camera that streams over WebRTC"},
		{"jobThumbnail", "Picture of the print that's running"},
		{"discoverPrinters", "Search the network for printers"},
		{"testConnection", "Try a connection before saving it"},
		{"saveConnection", "Add or change a printer connection. Leave the secret empty to keep the saved one"},
		{"deleteConnection", "Remove a printer connection"},
		{"adoptConnection", "Attach an unassigned connection to a printer"},
		{"importLegacyConnection", "Create a connection from an imported printer profile"},
		{"listPrinterSlots", "Filament slots on every printer, with library matches"},
		{"printerSlots", "Filament slots on one printer"},
		{"chooseSlotFilament", "Say which library filament is on a spool"},
		{"clearSlotFilament", "Forget the filament chosen for a spool"},
		{"liveEvents", "Stream printer and queue changes, and project edits made by agents and scripts, as server-sent events"},
	}},
	{"Profiles and settings", [][2]string{
		{"listPrinters", "Library printers and the bundled catalog"},
		{"listFilaments", "Library filaments and the bundled catalog"},
		{"listProcesses", "Library processes and the bundled catalog"},
		{"listMethods", "Slicing methods and which ones a printer supports"},
		{"listOptions", "Every slicer setting with its type, default and limits"},
		{"optionTooltips", "Help text for slicer settings"},
		{"resolveProfiles", "Work out the final settings for a printer, process and filaments"},
		{"getLibrary", "The whole profile library"},
		{"saveLibrary", "Replace the whole profile library"},
		{"listLibraryItems", "Library printers, filaments, processes or calibrations"},
		{"getLibraryItem", "One library item by ID or name"},
		{"addLibraryItem", "Add a library item. The ID and revision are filled in"},
		{"changeLibraryItem", "Change fields of a library item with a JSON merge patch. null removes a field"},
		{"deleteLibraryItem", "Delete a library item that nothing uses"},
		{"previewLibraryImport", "Read profile files or a 3MF and show what would be imported"},
		{"resolveLibraryImport", "Match imported profiles to library printers"},
		{"exportLibrary", "Export profiles as files Orca can read"},
		{"printCatalog", "Starter processes"},
		{"listCatalog", "Bundled printers, filaments or prints"},
		{"getCatalogEntry", "One bundled product with its settings"},
		{"printerCover", "Picture of a bundled printer"},
		{"listUserHeads", "Custom print head shapes"},
		{"saveUserHead", "Add a custom print head shape"},
		{"slotOffer", "Suggest where a project's filaments go on a printer"},
	}},
	{"Projects and workspace", [][2]string{
		{"listProjects", "Saved projects, newest first"},
		{"getProject", "One saved project"},
		{"saveProject", "Save a project. A new ID creates one"},
		{"renameProject", "Rename a project"},
		{"duplicateProject", "Copy a project"},
		{"archiveProject", "Move a project to the trash"},
		{"restoreProject", "Bring a project back from the trash"},
		{"projectReferences", "Which profiles each project uses"},
		{"projectThumbnail", "Picture of a project"},
		{"listFolders", "Project folders"},
		{"createFolder", "Create a folder"},
		{"updateFolder", "Rename or move a folder"},
		{"deleteFolder", "Delete a folder. Its projects move to the top level"},
		{"moveToFolder", "Move projects into a folder"},
		{"listVersions", "A project's saved versions and when each was printed"},
		{"getVersion", "A project as it was in one version"},
		{"versionSummary", "Profiles and picture of one version"},
		{"versionLayers", "Layer heights of the slice kept with a version"},
		{"sealVersion", "Keep the latest version from being replaced"},
		{"attachVersionSlice", "Keep a slice with a version"},
		{"openVersionSlice", "Bring back a slice kept with a version"},
		{"getWorkspace", "The project that's open, with its tab, camera and slices"},
		{"saveWorkspaceView", "Change which project, tab or camera opens next"},
		{"getProjectLease", "Who is editing a project"},
		{"claimProjectLease", "Take the editing lock before changing a project"},
		{"releaseProjectLease", "Give the editing lock back"},
		{"listDrafts", "Unsaved recovery drafts"},
		{"getDraft", "One recovery draft"},
		{"saveDraft", "Save a recovery draft"},
		{"deleteDraft", "Delete a recovery draft"},
		{"missingAssets", "Ask which project model files still need uploading"},
		{"uploadAsset", "Upload a model file used by a project"},
		{"downloadAsset", "Download a model file used by a project"},
		{"getSessionValue", "Shared session state from the web UI"},
		{"saveSessionValue", "Change shared session state"},
		{"getPreferences", "Web UI preferences"},
		{"savePreferences", "Change web UI preferences"},
		{"getBoot", "What the web UI needs for its first frame"},
	}},
	{"Server", [][2]string{
		{"getSettings", "Server settings with their limits and where each value came from"},
		{"changeSettings", "Change server settings. null restores a default"},
		{"getStorage", "Disk use by kind"},
		{"clearCaches", "Delete caches"},
		{"clearFinishedJobs", "Delete every finished slice"},
		{"getLogs", "Recent server log"},
		{"exportBackup", "Download settings, profiles and connections without secrets"},
		{"importBackup", "Restore a backup"},
		{"getUpdate", "Newest release"},
		{"downloadSource", "Source code of this build"},
		{"signIn", "Trade a token for a browser session cookie"},
		{"signOut", "End the browser session"},
		{"issueTicket", "Single-use ?ticket= for a read GET, valid for a minute"},
		{"listTokens", "Access tokens, without secrets"},
		{"createToken", "Create an access token. The secret is shown once"},
		{"revokeToken", "Revoke an access token"},
		{"devReset", "Erase all data. Only on development servers"},
	}},
}

var apiSummaries = func() map[string]string {
	out := map[string]string{}
	for _, group := range apiGroups {
		for _, op := range group.ops {
			out[op[0]] = op[1]
		}
	}
	return out
}()

type apiParam struct{ name, kind, doc string }

var waitParam = apiParam{"wait", "string", "Seconds to wait for the result, up to 60, or true for 60"}

var apiParams = map[string][]apiParam{
	"createSlice":   {waitParam},
	"getSlice":      {waitParam, {"full", "integer", "1 includes the engine record and every resolved setting"}, {"request", "integer", "0 leaves the request out"}},
	"listSlices":    {{"full", "integer", "1 includes the engine record and every resolved setting"}},
	"waitForSlice":  {{"for", "string", "slice (default), send or print"}, {"timeout", "integer", "1 to 300 seconds, default 60"}},
	"followSlice":   {{"logs", "integer", "0 leaves engine log lines out"}},
	"downloadSlice": {{"piece", "string", "Which side of a cut to download"}, {"format", "string", "gcode reads the G-code out of a .gcode.3mf"}},
	"getSliceMoves": {{"extended", "integer", "1 adds clearance values"}, {"form", "string", "Packed stream form the client understands"}, {"raw", "integer", "1 sends the stream unpacked"}},
	"inspectSlice": {{"fields", "string", "Comma-separated top-level fields to return, such as summary,checks"}, {"search", "string", "Find G-code lines with this text"}, {"regex", "boolean", "Treat search as a regular expression"},
		{"layer", "integer", "Read or search this layer, starting at 1"}, {"line", "integer", "Read or search from this line, starting at 1"}, {"context", "integer", "Lines around each match, up to 10"},
		{"limit", "integer", "Lines or matches to return, up to 1000, default 50"}, {"offset", "integer", "Skip this many"}},
	"compareSlices": {{"other", "string", "The slice to compare against"}, {"to", "string", "Same as other"}},
	"renderSlice": {{"mode", "string", "sheet or layer"}, {"layer", "integer", "Layer for mode=layer"}, {"z", "number", "Height in mm instead of a layer"}, {"bbox", "string", "Crop as x0,y0,x1,y1 in mm"}, {"zoom", "string", "hotspot:0 zooms to the first hotspot"},
		{"color_by", "string", "feature, speed, flow, extruder or z_delta"}, {"show_travels", "boolean", "Draw travel moves"}, {"compare_to", "string", "Slice to draw next to this one"}},
	"getGcodeLines":      {{"block", "integer", "Block number, starting at 0"}},
	"preflightSlice":     {{"printer", "string", "Saved printer ID"}, {"trays", "string", "Tray choices as filament:tray pairs, such as 1:ams0.2,2:ext"}, {"start", "boolean", "false checks an upload that doesn't start the print"}},
	"sendSlice":          {waitParam},
	"sliceTransfer":      {waitParam},
	"startQueuedPrint":   {waitParam},
	"reprint":            {waitParam},
	"sendPlan":           {{"printer", "string", "Saved printer ID"}},
	"matchSlicePrinters": {{"printer", "string", "Printer the tray choices belong to"}, {"trays", "string", "Tray choices as filament:tray pairs"}},
	"matchPrinters":      {{"printer", "string", "Printer the tray choices belong to"}, {"trays", "string", "Tray choices as filament:tray pairs"}},
	"sendFile":           {{"name", "string", "File name ending in .gcode or .gcode.3mf"}, {"start", "boolean", "Start printing after the upload"}, waitParam},
	"listSends":          {{"printer", "string", "Only this printer"}, {"offset", "integer", "Skip this many"}, {"limit", "integer", "Most to return"}},
	"listPrints":         {{"printer", "string", "Only prints sent to this printer"}, {"reprintable", "integer", "1 leaves out prints whose file is gone"}, {"offset", "integer", "Skip this many"}, {"limit", "integer", "Most to return, default 100"}},
	"fleetSummary":       {{"wait", "integer", "Seconds to wait for printers that are still connecting, up to 15, default 5"}},
	"getConnection":      {{"wait", "integer", "Seconds to wait for live status, up to 15, default 5"}},
	"liveEvents":         {{"after", "string", "Resume after this event ID"}, {"deltas", "integer", "1 sends only what changed"}},
	"listMethods":        {{"printer", "string", "Printer to check the methods against"}},
	"optionTooltips":     {{"v", "string", "Version from the options reply, for caching"}},
	"getLogs":            {{"lines", "integer", "Last lines to return"}, {"search", "string", "Only lines with this text"}, {"format", "string", "json returns lines and a total"}, {"download", "integer", "1 sends it as a file"}},
	"listProjects":       {{"archived", "integer", "1 lists the trash"}},
	"getProject":         {{"archived", "integer", "1 reads a project in the trash"}},
	"projectThumbnail":   {{"v", "string", "Version from the project list, for caching"}},
	"getWorkspace":       {{"project", "string", "Project to read instead of the open one"}},
	"getBoot":            {{"page", "string", "Page path to boot"}},
	"deleteDraft":        {{"throughSequence", "integer", "Newest sequence you have seen. A newer draft is kept"}},
}

var requiredParams = map[string][]string{"preflightSlice": {"printer"}, "sendPlan": {"printer"}, "sendFile": {"name"}, "deleteDraft": {"throughSequence"}, "getGcodeLines": {"block"}}

var pathChoices = map[string][]string{
	"/catalog/{kind}":      {"printers", "filaments", "prints"},
	"/catalog/{kind}/{id}": {"printers", "filaments", "prints"},
	"/library/{kind}":      libraryKinds,
	"/library/{kind}/{id}": libraryKinds,
	"/handy-models/{name}": sortedKeys(handyModels),
}

var apiStatuses = map[string][]string{
	"createSlice": {"200", "202"}, "patchPreview": {"200", "202"}, "planTopSurfaces": {"200", "202"}, "previewStress": {"200", "202"}, "orientForStrength": {"200", "202"}, "retrySlice": {"200", "202"},
	"claimSlice": {"204"}, "deleteSlice": {"204"}, "sendSlice": {"202", "200"}, "cancelSend": {"202"}, "sendFile": {"202", "200"}, "startQueuedPrint": {"202", "200"}, "reprint": {"202", "200"},
	"uploadFile": {"201"}, "uploadDigest": {"200", "201"}, "queuePrint": {"201"}, "removeQueuedPrint": {"204"}, "forgetPrint": {"204"},
	"saveConnection": {"200", "201"}, "importLegacyConnection": {"201"}, "deleteConnection": {"204"}, "controlPrinter": {"200"}, "deviceControl": {"200"},
	"addLibraryItem": {"201"}, "deleteLibraryItem": {"204"}, "deleteDraft": {"204"}, "saveWorkspaceView": {"204"}, "releaseProjectLease": {"204"},
	"signIn": {"204"}, "signOut": {"204"}, "issueTicket": {"201"}, "createToken": {"201"}, "revokeToken": {"204"},
}

var quietSuccess = map[string]string{"controlPrinter": "Done. This printer doesn't confirm commands", "deviceControl": "Done. This printer doesn't confirm commands"}

func (op apiOperation) describe(g *schemaGen) map[string]any {
	content := func(media string, schema any) map[string]any {
		return map[string]any{media: map[string]any{"schema": schema}}
	}
	binary := map[string]string{"type": "string", "format": "binary"}
	schema := func(value any) map[string]any { return g.schema(reflect.TypeOf(value)) }
	responses := map[string]any{"default": map[string]any{"description": "Something went wrong", "content": content("application/problem+json", map[string]string{"$ref": "#/components/schemas/Problem"})}}
	out := map[string]any{"operationId": op.id, "summary": apiSummaries[op.id], "responses": responses}
	for _, group := range apiGroups {
		if slices.ContainsFunc(group.ops, func(row [2]string) bool { return row[0] == op.id }) {
			out["tags"] = []string{group.title}
		}
	}
	if scope := op.scope(); scope != "" {
		out["x-scope"] = scope
	} else {
		out["security"] = []any{}
	}
	parameters := []any{}
	for _, part := range strings.Split(op.path, "/") {
		if strings.HasPrefix(part, "{") {
			shape := map[string]any{"type": "string"}
			if choices := pathChoices[op.path]; choices != nil && (part == "{kind}" || part == "{name}") {
				shape["enum"] = choices
			}
			parameters = append(parameters, map[string]any{"name": strings.Trim(part, "{}"), "in": "path", "required": true, "schema": shape})
		}
	}
	header := func(name, doc string, required bool) {
		parameters = append(parameters, map[string]any{"name": name, "in": "header", "required": required, "description": doc, "schema": map[string]string{"type": "string"}})
	}
	if op.id == "createSlice" || op.id == "getSlice" {
		header("Prefer", "wait=N, up to 60 seconds", false)
	}
	if slices.Contains([]string{"createSlice", "retrySlice", "patchPreview", "planTopSurfaces", "previewStress", "orientForStrength"}, op.id) {
		header("Idempotency-Key", "Repeat it to retry without slicing twice", false)
	}
	if strings.HasPrefix(op.path, "/projects/{id}") && op.method != "get" && op.id != "duplicateProject" || op.id == "getProjectLease" || op.id == "getWorkspace" {
		header(sessionHeader, "Any 8 to 100 letters, digits, dots, dashes or underscores that name your session. Use the one you claimed the lease with. Scripts can leave it out", false)
	}
	for _, param := range apiParams[op.id] {
		parameters = append(parameters, map[string]any{"name": param.name, "in": "query", "required": slices.Contains(requiredParams[op.id], param.name), "description": param.doc, "schema": map[string]string{"type": param.kind}})
	}
	if len(parameters) > 0 {
		out["parameters"] = parameters
	}
	ok := map[string]any{"description": "Success"}
	if op.output != nil {
		ok["content"] = content("application/json", schema(op.output))
	}
	if op.input != nil {
		out["requestBody"] = map[string]any{"required": true, "content": content("application/json", schema(op.input))}
	}
	if op.content != "" {
		switch {
		case op.method == "get" && op.output != nil:
			ok["content"] = content(op.content, schema(op.output))
		case op.method == "get" || op.input != nil:
			ok["content"] = content(op.content, binary)
		case op.content == "multipart/form-data":
			out["requestBody"] = map[string]any{"required": true, "content": content(op.content, map[string]any{"type": "object",
				"properties": map[string]any{"file": map[string]any{"type": "array", "items": binary}}})}
		default:
			out["requestBody"] = map[string]any{"required": true, "content": content(op.content, binary)}
		}
	}
	statuses := apiStatuses[op.id]
	if statuses == nil {
		statuses = []string{"200"}
	}
	for _, status := range statuses {
		responses[status] = ok
	}
	if text := quietSuccess[op.id]; text != "" {
		responses["204"] = map[string]any{"description": text}
	}
	switch op.id {
	case "mcp":
		responses["202"] = map[string]any{"description": "Accepted. Notifications get no answer"}
	case "createSlice":
		text := map[string]any{"schema": map[string]string{"type": "string"}}
		ok["headers"] = map[string]any{"Location": text, "Preference-Applied": text}
	case "sendSlice":
		responses["200"] = map[string]any{"description": "The preflight report for dry_run, or the finished transfer when wait was long enough",
			"content": content("application/json", map[string]any{"anyOf": []any{schema(preflightReport{}), schema(Transfer{})}})}
	case "getLogs":
		responses["200"] = map[string]any{"description": "Success", "content": map[string]any{"text/plain": map[string]any{"schema": binary}, "application/json": map[string]any{"schema": schema(logLines{})}}}
	case "exportLibrary":
		responses["200"] = map[string]any{"description": "One profile as JSON, or several as a zip", "content": map[string]any{"application/json": map[string]any{"schema": map[string]any{"type": "object", "description": "An Orca profile, from setting names to values", "additionalProperties": map[string]any{"type": []string{"string", "array"}, "items": map[string]string{"type": "string"}}}}, "application/zip": map[string]any{"schema": binary}}}
	case "deleteSlice":
		responses["202"] = map[string]any{"description": "Cancelling", "content": content("application/json", map[string]any{"type": "object",
			"properties": map[string]any{"id": map[string]string{"type": "string"}, "state": map[string]string{"type": "string"}}})}
	}
	return out
}

func (s *Server) openAPI(w http.ResponseWriter, r *http.Request) {
	g := &schemaGen{defs: map[string]any{}, names: map[string]reflect.Type{}}
	g.defs["Problem"] = map[string]any{"type": "object", "required": []string{"type", "title", "status", "detail", "code"}, "properties": map[string]any{
		"type":  map[string]string{"type": "string", "format": "uri-reference"},
		"title": map[string]string{"type": "string"}, "status": map[string]string{"type": "integer"},
		"detail": map[string]string{"type": "string"}, "code": map[string]string{"type": "string"},
		"recovery":             map[string]string{"type": "string"},
		"suggestions":          map[string]any{"type": "array", "items": map[string]string{"type": "string"}, "description": "Closest names when a printer, process, filament or method wasn't found"},
		"known_printers":       map[string]any{"type": "array", "items": map[string]string{"type": "string"}, "description": "Connected printers when no name comes close"},
		"credentials_endpoint": map[string]string{"type": "string", "description": "On raw G-code errors: where to read the details for talking to the printer directly"},
	}}
	paths := map[string]map[string]any{}
	for _, op := range s.activeOperations() {
		if paths[op.path] == nil {
			paths[op.path] = map[string]any{}
			if op.path == mcpPath {
				paths[op.path]["servers"] = []map[string]string{{"url": strings.TrimSuffix(op.address(r), mcpPath) + "/"}}
			}
		}
		paths[op.path][op.method] = op.describe(g)
	}
	tags := []map[string]string{}
	for _, group := range apiGroups {
		tags = append(tags, map[string]string{"name": group.title})
	}
	_, version := buildVersion()
	writeJSON(w, 200, map[string]any{
		"openapi": "3.1.0", "info": map[string]string{"title": "PancakeSlicer API", "version": "1.0.0", "x-build": version,
			"description": "Every path also works without /v1, where slices is jobs, files is blobs and sessions is access. Those older paths return plain error objects instead of application/problem+json."},
		"servers": []map[string]string{{"url": apiBase(r)}}, "paths": paths, "tags": tags,
		"security": []any{map[string]any{"bearerAuth": []string{}}, map[string]any{"sessionCookie": []string{}}, map[string]any{}},
		"components": map[string]any{"schemas": g.defs, "securitySchemes": map[string]any{
			"bearerAuth":    map[string]string{"type": "http", "scheme": "bearer"},
			"sessionCookie": map[string]string{"type": "apiKey", "in": "cookie", "name": sessionCookie},
		}},
	})
}

func (s *Server) apiCatalog(w http.ResponseWriter, r *http.Request) {
	base := apiBase(r)
	link := func(path, media string) []any { return []any{map[string]string{"href": base + path, "type": media}} }
	items := []any{}
	for _, op := range s.activeOperations() {
		items = append(items, map[string]any{"href": op.address(r), "title": apiSummaries[op.id], "method": []string{strings.ToUpper(op.method)}, "operation": []string{op.id}})
	}
	w.Header().Set("Content-Type", "application/linkset+json")
	_ = json.NewEncoder(w).Encode(map[string]any{"linkset": []any{map[string]any{"anchor": base, "service-desc": link("/openapi.json", "application/json"),
		"service-doc": link("/llms.txt", "text/plain"), "status": link("/healthz", "application/json"), "item": items}}})
}

const llmsRecipes = `## Common tasks

See everything: GET %[1]s/fleet/summary for printers, filament and queue. GET %[1]s/diagnostics for the server itself.

Slice a model: POST %[1]s/files with the model bytes, then POST %[1]s/slices?wait=60 with {"files":[{"name":"part.stl","sha256":"..."}],"printer":"...","process":"...","filaments":["..."]}. If state isn't done yet, GET %[1]s/slices/{id}/wait. List names with /printers, /processes and /filaments. Change settings with "settings":{"layer_height":"0.16"} (keys from /options).

Check a slice: GET %[1]s/slices/{id}/inspect. checks lists mid-air islands, overhangs, bridges, adhesion, thin walls and bed fit. Add search=M600 or layer=12 to read G-code, and fields=gcode to get only that. GET %[1]s/slices/{id}/compare?other={id2} shows what changed between two slices.

Print it: GET %[1]s/slices/{id}/preflight?printer={printer} first. When verdict is ready or review, POST its send object to %[1]s/slices/{id}/send. Then GET %[1]s/slices/{id}/wait?for=send, and for=print to wait for the end of the print. Starting a print moves real hardware, so ask the person first and make sure the bed is clear.

Something the API doesn't cover: POST %[1]s/printer-connections/{printer}/gcode with {"gcode":"M105"} sends raw G-code or Klipper commands. If that isn't enough, GET %[1]s/printer-connections/{printer}/credentials (admin) returns the address, secret and protocol details, so you can talk to the printer yourself. Keep that reply out of logs and chat.

`

func (s *Server) llmsText(w http.ResponseWriter, r *http.Request) {
	base := apiBase(r)
	root := strings.TrimSuffix(requestCookiePath(r), "/")
	active := map[string]apiOperation{}
	for _, op := range s.activeOperations() {
		active[op.id] = op
	}
	var b strings.Builder
	fmt.Fprintf(&b, "# PancakeSlicer\n\nOpenAPI spec: %s/openapi.json\n\n", base)
	fmt.Fprintf(&b, "Auth: send Authorization: Bearer <token> when the server has tokens. GET %[1]s/sessions says what you may do. Scopes are read, slice, print and admin. slice and print include read, and admin includes everything. POST %[1]s/tickets gives a single-use ?ticket= for a read GET.\n\n", base)
	b.WriteString("Errors are application/problem+json with a stable code and often a recovery hint. A 405 lists the methods an endpoint takes.\n\n")
	fmt.Fprintf(&b, "MCP: AI agents can use every tool at %s/mcp with the same token, or through the pancake command: claude mcp add pancakeslicer -- pancake mcp. The second way can also read and save files on the agent's own computer.\n\n", root)
	fmt.Fprintf(&b, llmsRecipes, base)
	b.WriteString("## Endpoints\n")
	for _, group := range apiGroups {
		fmt.Fprintf(&b, "\n### %s\n\n", group.title)
		for _, row := range group.ops {
			op, ok := active[row[0]]
			if !ok {
				continue
			}
			names := []string{}
			for _, param := range apiParams[op.id] {
				names = append(names, param.name)
			}
			query := ""
			if len(names) > 0 {
				query = "?" + strings.Join(names, "&")
			}
			fmt.Fprintf(&b, "%s %s%s %s", strings.ToUpper(op.method), op.address(r), query, op.id)
			if scope := op.scope(); scope != "" {
				fmt.Fprintf(&b, " [%s]", scope)
			}
			fmt.Fprintf(&b, ": %s\n", row[1])
		}
	}
	fmt.Fprintf(&b, "\nEvery path also works without /v1, where slices is jobs, files is blobs and sessions is access.\n")
	if s.cfg.Metrics {
		fmt.Fprintf(&b, "\nPrometheus metrics: %s/metrics [read]\n", root)
	}
	fmt.Fprintf(&b, "\nBambuddy and Orca slicer-api clients: %s<slice token>/\n\n## CLI\n\n%s\n", root+compatPrefix, cliHelp)
	w.Header().Set("Content-Type", "text/plain; charset=utf-8")
	_, _ = w.Write([]byte(b.String()))
}
