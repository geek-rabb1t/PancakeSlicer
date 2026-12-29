package main

import (
	"encoding/json"
	"strings"

	"github.com/OrcaSlicer/OrcaSlicer/server/resolve"
)

type gcodeBlock struct {
	Lines []string `json:"lines"`
	Total int      `json:"total" doc:"Lines in the whole file"`
}

type workspaceView struct {
	Project string                  `json:"project" doc:"Empty when no project is open"`
	Record  *projectFile            `json:"record,omitempty"`
	Drafts  []resumedDraft          `json:"drafts,omitempty"`
	Tab     string                  `json:"tab,omitempty"`
	Camera  json.RawMessage         `json:"camera,omitempty"`
	Slices  map[string]resumedSlice `json:"slices,omitempty"`
}

type updateView struct {
	Release *release `json:"release"`
}

type fontList struct {
	Fonts []struct {
		ID   string `json:"id"`
		Name string `json:"name"`
	} `json:"fonts"`
}

type connectionList struct {
	Enabled     bool              `json:"enabled"`
	Kinds       map[string]string `json:"kinds" doc:"Connection kinds this server supports, with their names"`
	Network     string            `json:"network,omitempty"`
	Connections []ConnectionView  `json:"connections"`
}

type discoveryView struct {
	Printers []DiscoveredPrinter `json:"printers"`
	Notes    []string            `json:"notes"`
}

type connectionSave struct {
	Kind       string  `json:"kind" doc:"bambu-lan, moonraker, octoprint, prusalink, duet, repetier, flashforge, creality, elegoolink or bambu-connect"`
	Name       string  `json:"name"`
	Host       string  `json:"host,omitempty" doc:"Address for bambu-lan, flashforge and creality"`
	URL        string  `json:"url,omitempty" doc:"Address for every other kind, such as http://192.168.1.20:7125"`
	Serial     string  `json:"serial,omitempty" doc:"bambu-lan and flashforge"`
	AccessCode string  `json:"access_code,omitempty" doc:"bambu-lan and flashforge"`
	Key        string  `json:"key,omitempty" doc:"API key or password for the other kinds"`
	ClearKey   bool    `json:"clear_key,omitempty" doc:"Forget the saved key"`
	Auth       string  `json:"auth,omitempty" doc:"digest for a PrusaLink username and password"`
	Username   string  `json:"username,omitempty"`
	Slug       string  `json:"slug,omitempty" doc:"Printer slug on Repetier Server"`
	Model      string  `json:"model,omitempty"`
	WebUI      *string `json:"web_ui,omitempty" doc:"Address of the printer's own web page"`
	Printer    string  `json:"printer,omitempty" doc:"Only for the test: use this printer's saved secret when none is given"`
}

type legacyConnection struct {
	Name   string            `json:"name"`
	Config map[string]string `json:"config" doc:"The profile's print_host, host_type, printhost_apikey and related settings"`
}

type macroResult struct {
	Running bool `json:"running" doc:"The macro was still running when the reply was sent"`
}

type cameraView struct {
	Cameras cameraList `json:"cameras"`
}

type cfsView struct {
	Slots []spoolSlot `json:"slots"`
}

type qidiBoxView struct {
	Slots []spoolSlot `json:"slots"`
}

type trayView struct {
	Trays []AMSTray `json:"trays"`
}

type slotList struct {
	Printers map[string]printerSlots `json:"printers"`
}

type writeRequest struct {
	OperationID      string `json:"operationId" doc:"Any unique string. Repeat it to retry safely"`
	ExpectedRevision uint64 `json:"expectedRevision" doc:"The revision you last read"`
}

type writeReceipt struct {
	Revision    uint64 `json:"revision"`
	OperationID string `json:"operationId"`
}

type projectListing struct {
	ID        string  `json:"id"`
	Name      string  `json:"name"`
	Objects   int     `json:"objects"`
	SavedAt   float64 `json:"savedAt"`
	Revision  uint64  `json:"revision"`
	FolderID  *string `json:"folderId"`
	Thumbnail *string `json:"thumbnail"`
}

type projectFile struct {
	Meta projectListing  `json:"meta"`
	Doc  json.RawMessage `json:"doc"`
}

type projectSave struct {
	writeRequest
	Record      projectFile `json:"record"`
	RetireDraft *draftRef   `json:"retireDraft,omitempty"`
}

type projectSaved struct {
	writeReceipt
	Project projectListing `json:"project"`
}

type projectRename struct {
	writeRequest
	Name string `json:"name"`
}

type projectCopy struct {
	writeRequest
	Name  string `json:"name"`
	NewID string `json:"newId"`
}

type draftSave struct {
	OperationID string          `json:"operationId"`
	Sequence    uint64          `json:"sequence"`
	Document    json.RawMessage `json:"document"`
	Metadata    json.RawMessage `json:"metadata,omitempty"`
	Supersedes  []draftRef      `json:"supersedes,omitempty"`
}

type draftReceipt struct {
	Sequence    uint64 `json:"sequence"`
	OperationID string `json:"operationId"`
}

type digestList struct {
	SHA256 []string `json:"sha256"`
}

type missingList struct {
	Missing []string `json:"missing"`
}

type assetReceipt struct {
	Key    string `json:"key"`
	SHA256 string `json:"sha256"`
}

type valueSave struct {
	writeRequest
	Document json.RawMessage `json:"document"`
}

type workspaceViewSave struct {
	Project string                 `json:"project" doc:"Project whose view to update"`
	Tab     string                 `json:"tab,omitempty" doc:"prepare, preview, device or library"`
	Camera  json.RawMessage        `json:"camera,omitempty"`
	Plates  map[string]resumePlate `json:"plates,omitempty"`
}

type leaseView struct {
	Held      bool         `json:"held"`
	Mine      bool         `json:"mine"`
	TTL       int64        `json:"ttlMs"`
	Heartbeat int64        `json:"heartbeatMs"`
	Holder    *leaseHolder `json:"holder,omitempty"`
}

type folderList struct {
	Revision uint64            `json:"revision"`
	Folders  []workspaceFolder `json:"folders"`
}

type folderCreate struct {
	writeRequest
	ID       string  `json:"id"`
	Name     string  `json:"name"`
	ParentID *string `json:"parentId"`
}

type folderUpdate struct {
	writeRequest
	Name     *string `json:"name,omitempty"`
	ParentID *string `json:"parentId,omitempty"`
}

type folderMove struct {
	writeRequest
	FolderID   *string  `json:"folderId"`
	ProjectIDs []string `json:"projectIds"`
}

type libraryDocumentShape struct {
	Schema       int                   `json:"schema"`
	Revision     uint64                `json:"revision"`
	Printers     []resolve.Printer     `json:"printers"`
	Filaments    []resolve.Filament    `json:"filaments"`
	Processes    []resolve.Process     `json:"processes"`
	Calibrations []resolve.Calibration `json:"calibrations"`
}

type libraryView struct {
	Document    libraryDocumentShape        `json:"document"`
	Problems    map[string]*resolve.Problem `json:"problems"`
	Notices     []*resolve.Problem          `json:"notices"`
	Revision    uint64                      `json:"revision,omitempty"`
	OperationID string                      `json:"operationId,omitempty"`
}

type librarySave struct {
	writeRequest
	Document libraryDocumentShape `json:"document"`
}

type libraryExport struct {
	Kind      string           `json:"kind" doc:"preset, current, printer, filament, process, printer_bundle or filament_bundle"`
	IDs       []string         `json:"ids,omitempty"`
	Targets   []exportTarget   `json:"targets,omitempty"`
	Printer   string           `json:"printer,omitempty"`
	Selection *resolve.Request `json:"selection,omitempty"`
	Type      string           `json:"type,omitempty"`
	Slot      int              `json:"slot,omitempty"`
}

type healthView struct {
	Status            string           `json:"status"`
	EngineState       string           `json:"engine_state"`
	ArtifactState     string           `json:"artifact_state"`
	Reason            string           `json:"reason" doc:"Why the engine isn't ready"`
	Manifest          *engineManifest  `json:"artifact_manifest"`
	Queued            int              `json:"queued"`
	Running           int              `json:"running"`
	MaxConcurrency    int              `json:"max_concurrency"`
	MaxQueue          int              `json:"max_queue"`
	AccessTokens      bool             `json:"access_tokens" doc:"This server has access tokens"`
	AccessRequired    bool             `json:"access_required" doc:"This request needs one and didn't send it"`
	LibrarySchema     int              `json:"library_schema"`
	WorkspaceSchema   int              `json:"workspace_schema"`
	ServerRevision    string           `json:"server_revision"`
	ResultCache       *resultCacheView `json:"result_cache"`
	DesktopReadyNonce string           `json:"desktop_ready_nonce,omitempty"`
}

type engineManifest struct {
	Backend      string            `json:"backend,omitempty"`
	BinarySHA256 string            `json:"binary_sha256,omitempty"`
	SourceSHA    string            `json:"source_sha,omitempty"`
	Features     map[string]bool   `json:"features,omitempty"`
	Platform     map[string]string `json:"platform,omitempty"`
	WaveModes    []string          `json:"wave_modes,omitempty"`
}

type resultCacheView struct {
	Enabled   bool   `json:"enabled,omitempty"`
	Artifact  string `json:"artifact_sha,omitempty"`
	Entries   int    `json:"entries"`
	Bytes     int64  `json:"bytes,omitempty"`
	MaxBytes  int64  `json:"max_bytes,omitempty"`
	Hits      uint64 `json:"hits"`
	Misses    uint64 `json:"misses"`
	Evictions uint64 `json:"evictions,omitempty"`
}

type openAPIDocument struct {
	OpenAPI    string                     `json:"openapi"`
	Info       map[string]string          `json:"info"`
	Servers    []map[string]string        `json:"servers"`
	Paths      map[string]json.RawMessage `json:"paths"`
	Components map[string]json.RawMessage `json:"components"`
	Tags       []map[string]string        `json:"tags"`
}

type optionInfo struct {
	Key       string          `json:"key"`
	Label     string          `json:"label"`
	FullLabel string          `json:"full_label"`
	Category  string          `json:"category"`
	Type      string          `json:"type"`
	Profile   string          `json:"profile" doc:"Which profile it belongs to: printer, process or filament"`
	Default   json.RawMessage `json:"default"`
	Min       float64         `json:"min"`
	Max       float64         `json:"max"`
	Unit      string          `json:"sidetext"`
	Values    []string        `json:"enum_values"`
	Labels    []string        `json:"enum_labels"`
	Mode      string          `json:"mode"`
	Nullable  bool            `json:"nullable"`
	ReadOnly  bool            `json:"readonly"`
	Records   []string        `json:"records"`
}

type optionTable struct {
	Schema   string                `json:"schema"`
	Tooltips string                `json:"tooltips" doc:"Where to read the help texts"`
	Options  map[string]optionInfo `json:"options"`
	DevReset bool                  `json:"devReset,omitempty"`
}

type printerChoices struct {
	Library map[string]resolve.Printer `json:"library" doc:"Your printers by ID"`
	Catalog []resolve.CatalogEntry     `json:"catalog" doc:"Bundled printers. Add a nozzle to slice for one, such as Bambu Lab P1S 0.4 nozzle"`
}

type filamentChoices struct {
	Library map[string]resolve.Filament `json:"library" doc:"Your filaments by ID"`
	Catalog []resolve.CatalogEntry      `json:"catalog" doc:"Bundled filaments"`
}

type processChoices struct {
	Library map[string]resolve.Process `json:"library" doc:"Your processes by ID"`
	Catalog []resolve.CatalogEntry     `json:"catalog" doc:"Bundled processes"`
}

type catalogList struct {
	Version   string                 `json:"version"`
	Printers  []catalogPrinterEntry  `json:"printers,omitempty"`
	Filaments []resolve.CatalogEntry `json:"filaments,omitempty"`
	Prints    []resolve.CatalogEntry `json:"prints,omitempty"`
}

type catalogRecord struct {
	ID         string                     `json:"id"`
	Vendor     string                     `json:"vendor,omitempty"`
	VendorName string                     `json:"vendor_name,omitempty"`
	Model      map[string]json.RawMessage `json:"model,omitempty" doc:"Printers: the machine model"`
	Variants   []catalogVariantInfo       `json:"variants,omitempty" doc:"Printers: one entry per nozzle"`
	Brand      string                     `json:"brand,omitempty"`
	Type       string                     `json:"type,omitempty" doc:"Filaments: the material"`
	Aliases    []string                   `json:"aliases,omitempty"`
	Base       map[string]string          `json:"base,omitempty" doc:"Setting values"`
	Tunings    []json.RawMessage          `json:"tunings,omitempty" doc:"Values that differ between printers"`
}

type catalogVariantInfo struct {
	ID      string `json:"id" doc:"Name to slice with"`
	Nozzle  string `json:"nozzle"`
	Default bool   `json:"default"`
}

type surfaceGridView struct {
	Pitch    float64    `json:"pitch_mm"`
	Origin   [2]float64 `json:"origin"`
	NX       int        `json:"nx"`
	NY       int        `json:"ny"`
	RMS      string     `json:"rms_mm" doc:"Base64 of nx times ny little-endian 32-bit floats"`
	MeshZ    string     `json:"mesh_z_mm" doc:"Same encoding"`
	Eligible string     `json:"eligible_fraction" doc:"Same encoding"`
}

type surfaceCheck struct {
	surfaceSettings
	Head   string `json:"head" doc:"Print head ID"`
	Meshes []struct {
		SHA256 string  `json:"sha256" doc:"A binary STL sent to /files"`
		RotZ   float64 `json:"rot_z"`
	} `json:"meshes"`
}

type surfaceReport struct {
	Schema        string `json:"schema"`
	Head          string `json:"head"`
	DuctIgnorable bool   `json:"duct_ignorable"`
	Objects       []struct {
		SHA256  string `json:"sha256"`
		Error   string `json:"error,omitempty"`
		Regions []struct {
			Kind   string  `json:"kind"`
			Facets string  `json:"facets" doc:"Packed triangle numbers"`
			Area   float64 `json:"area"`
			Span   float64 `json:"span"`
			Slope  float64 `json:"slope_max"`
			Status string  `json:"status"`
			Reason string  `json:"reason"`
			Limit  float64 `json:"limit_deg"`
		} `json:"regions,omitempty"`
	} `json:"objects"`
}

type stressReport struct {
	Summary struct {
		Nodes           int     `json:"nodes"`
		Elements        int     `json:"elements"`
		SkippedElements int     `json:"skipped_elements"`
		StressBlocks    int     `json:"stress_blocks"`
		LoadedNodes     int     `json:"loaded_nodes"`
		Loaded          float64 `json:"loaded_pct" doc:"Share of the part above the threshold"`
		Tension         float64 `json:"tension_pct"`
		LowConfidence   float64 `json:"low_confidence_pct"`
		Reference       float64 `json:"ref_p95_mpa"`
		Threshold       float64 `json:"threshold_mpa"`
		Peak            float64 `json:"peak_mpa"`
	} `json:"summary"`
	Box struct {
		Min  [3]float64 `json:"min"`
		Max  [3]float64 `json:"max"`
		Size [3]float64 `json:"size"`
	} `json:"bbox"`
	Vectors struct {
		Position  []float64 `json:"pos" doc:"x, y and z of each point in mm"`
		Direction []float64 `json:"dir" doc:"x, y and z of each unit vector"`
		Class     []int     `json:"cls" doc:"0 below the threshold, 1 tension, 2 compression"`
		Magnitude []float64 `json:"mag" doc:"MPa"`
		Voxel     float64   `json:"voxel" doc:"Spacing of the points in mm"`
	} `json:"vectors"`
}

type projectReferences struct {
	Complete  bool `json:"complete"`
	Documents []struct {
		ID      string `json:"id"`
		Name    string `json:"name"`
		Trashed bool   `json:"trashed"`
		Doc     struct {
			Printer       json.RawMessage `json:"printer,omitempty"`
			Process       json.RawMessage `json:"process,omitempty"`
			FilamentSlots json.RawMessage `json:"filamentSlots,omitempty"`
		} `json:"doc"`
	} `json:"documents"`
}

type versionEntry struct {
	projectVersion
	Sends []versionSend `json:"sends,omitempty"`
}

type versionList struct {
	Revision uint64         `json:"revision"`
	Versions []versionEntry `json:"versions" doc:"Newest first"`
}

type versionRecord struct {
	Meta json.RawMessage `json:"meta"`
	Doc  json.RawMessage `json:"doc" doc:"The project as it was"`
}

type versionLayers struct {
	Tops []float64 `json:"tops" doc:"Top of each layer in mm, empty when layers print out of order"`
}

type versionSummary struct {
	Meta struct {
		Thumbnail json.RawMessage `json:"thumbnail"`
	} `json:"meta"`
	Doc struct {
		Printer        json.RawMessage `json:"printer,omitempty"`
		Process        json.RawMessage `json:"process,omitempty"`
		FilamentSlots  json.RawMessage `json:"filamentSlots,omitempty"`
		SlotColours    json.RawMessage `json:"slotColours,omitempty"`
		Mixes          json.RawMessage `json:"mixes,omitempty"`
		FilamentEdits  json.RawMessage `json:"filamentEdits,omitempty"`
		ProjectPresets json.RawMessage `json:"projectPresets,omitempty"`
	} `json:"doc"`
}

type importPreview struct {
	Rows     []importRow     `json:"rows"`
	Projects []projectImport `json:"projects"`
	Revision uint64          `json:"revision"`
}

type importResolved struct {
	Records  []importRecord `json:"records"`
	Problems []string       `json:"problems"`
}

type headEnvelope struct {
	Schema     string            `json:"schema" doc:"orca.head_envelope.v1"`
	ID         string            `json:"id" doc:"Letters, digits, dashes and underscores"`
	Name       string            `json:"name,omitempty"`
	Provenance string            `json:"provenance,omitempty"`
	Boxes      []json.RawMessage `json:"boxes" doc:"Boxes around the parts of the head, with the nozzle tip at the origin"`
}

type libraryFields struct {
	ID       string                     `json:"id,omitempty" doc:"Starts with profile: or calibration:. Leave it out to get one"`
	Name     string                     `json:"name,omitempty"`
	Vendor   string                     `json:"vendor,omitempty" doc:"Printers"`
	Model    string                     `json:"model,omitempty" doc:"Printers: the bundled printer it is based on"`
	Nozzles  []resolve.Nozzle           `json:"nozzles,omitempty" doc:"Printers"`
	Slots    []resolve.Slot             `json:"slots,omitempty" doc:"Printers: the filament in each slot"`
	Process  string                     `json:"process,omitempty" doc:"Printers: the process to start with"`
	Machine  map[string]json.RawMessage `json:"machine,omitempty" doc:"Printers: changed settings"`
	Product  string                     `json:"product,omitempty" doc:"Filaments and processes: the bundled profile it is based on"`
	Settings map[string]json.RawMessage `json:"settings,omitempty" doc:"Filaments: changed settings"`
	Printers []string                   `json:"printers,omitempty" doc:"Filaments and processes: only for these printers"`
	Values   map[string]json.RawMessage `json:"values,omitempty" doc:"Processes and calibrations: setting values"`
	Filament string                     `json:"filament,omitempty" doc:"Calibrations"`
	Printer  string                     `json:"printer,omitempty" doc:"Calibrations"`
	Extruder int                        `json:"extruder,omitempty" doc:"Calibrations"`
	Nozzle   float64                    `json:"nozzle,omitempty" doc:"Calibrations"`
}

type libraryChange struct{ libraryFields }

type settingsChange struct{}

func settingsSchema() map[string]any {
	kinds := map[string]string{"int": "integer", "bool": "boolean", "list": "array"}
	properties := map[string]any{}
	for _, def := range settingDefs {
		kind := kinds[def.kind]
		if kind == "" {
			kind = "string"
		}
		property := map[string]any{"type": []string{kind, "null"}}
		if kind == "array" {
			property["items"] = map[string]string{"type": "string"}
		}
		if len(def.choices) > 0 {
			property["description"] = strings.Join(def.choices, ", ")
		} else if def.unit != "" {
			property["description"] = "In " + def.unit
		}
		properties[def.key] = property
	}
	return map[string]any{"type": "object", "description": "Only the settings to change. null goes back to the default", "properties": properties}
}
