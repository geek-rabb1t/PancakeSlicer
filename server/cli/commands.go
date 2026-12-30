package cli

import (
	"cmp"
	"fmt"
	"net/url"
	"strings"
	"time"
)

const profileFlags = `
printer=P               library printer or bundled printer variant
process=P               library or bundled process
filament=F...           filament in slot order, or "loaded"
method=ID               slicing method from profiles methods
set=KEY=VALUE...        change a slicer setting
printer-profile=FILE    printer profile JSON file
process-profile=FILE    process profile JSON file
filament-profile=FILE...  filament profile JSON file, in slot order`

const sliceFlags = profileFlags + `
slot=S...               printer slot number, tray (ams0.2, ext.L) or slot ID, in filament order
plate-index=N           plate of a 3MF, from 1
output=KIND             gcode, gcode.3mf or 3mf
name=NAME               file name for the result
event=EVENT...          something to do at a height, such as 12.4:pause
priority=P              interactive, normal or low
arrange                 arrange the parts first
orient                  turn the part to its best side first
flat                    slice without curved layers
low-memory              use less memory, more slowly
stiffness               also report how stiff each part is next to a solid one
mixed-temperatures      allow filaments with different temperatures
spec=JSON               full slice request; other flags are applied on top
wait                    wait for the slice (default)
no-wait                 return the slice ID right away`

const sendFlags = `
bed-leveling            level the bed first
flow-cali               calibrate flow first
vibration-cali          calibrate vibration first
timelapse               record a timelapse
tray=N=TRAY...          tray for a filament, such as 1=ams0.2
ifs-slot=TOOL=SLOT...   Flashforge IFS slot for a tool
ifs                     use the Flashforge IFS
override=SLOT...        send even though this slot holds another filament
accept=TEXT...          send despite a pre-flight error, worded as in the refusal
no-wait                 return once the upload starts
wait                    wait for the upload to finish (default)`

const startFlags = `
printer=SAVED           printer to use
bed-cleared             the bed is empty
tray=N=TRAY...          tray for a filament, such as 1=ams0.2
accept=TEXT...          accept a mismatch, worded as in the refusal
no-wait                 return once the upload starts
wait                    wait for the upload to finish (default)`

const connectionFlags = `
kind=KIND               bambu-lan, moonraker, octoprint, prusalink, duet, flashforge, creality, elegoolink, repetier or bambu-connect
name=NAME               name to show
host=HOST               address, for LAN printers
host-url=URL            address, for web-based printers
serial=SERIAL           serial number
access-code=CODE        LAN access code
key=KEY                 API key or password
username=NAME           user name
auth=KIND               apikey or digest
slug=SLUG               Repetier printer slug
model=MODEL             printer model
web-ui=URL              the printer's own web page
data=JSON               the same fields as JSON`

const outFlag = `
o=FILE  output file, or - for stdout`

const dataFlag = `
data=JSON  request body`

const takeFlag = `
take  take over a project that is open somewhere else`

const searchFlags = `
search=WORDS  keep entries with all of these words
limit=N       most entries to keep with --search (default 25)`

var commands []command

func get(path string) func(*call) error {
	return func(c *call) error { return c.get(c.fill(path)) }
}

func send(method, path string) func(*call) error {
	return func(c *call) error { return c.show(method, "/api/v1"+c.fill(path), nil) }
}

func post(path, example string) func(*call) error {
	return func(c *call) error { return c.post(c.fill(path), example) }
}

func fetch(path, ext string) func(*call) error {
	return func(c *call) error {
		name := c.str("o")
		if name == "" && ext != "" {
			name = c.args[0] + ext
		}
		return c.file(c.fill(path), name)
	}
}

func (c *call) fill(path string) string {
	for i, arg := range c.args {
		path = strings.ReplaceAll(path, fmt.Sprintf("{%d}", i), esc(arg))
	}
	return path
}

func onPrinter(method, action string) func(*call) error {
	return func(c *call) error {
		return c.onPrinter(func(_, base string) error { return c.show(method, base+action, nil) })
	}
}

func slotAction(action string) func(*call) error {
	return func(c *call) error {
		return c.act(action, func() (any, error) { return map[string]string{"slot": c.args[1]}, nil })
	}
}

func init() {
	commands = []command{
		{name: "connect", args: "[URL]", about: "save a server for the CLI and MCP, or show the one in use", max: 1, run: (*call).connectServer, view: "|url", flags: `
header=KEY:VALUE...  extra header for a sign-in proxy, saved with the server`},
		{name: "disconnect", about: "forget the saved server", run: (*call).disconnect},
		{name: "whoami", about: "server, token scopes and where they came from", run: (*call).whoami},
		{name: "status", about: "server health, or one printer with --printer", flags: "printer=SAVED  live status of this printer", run: func(c *call) error {
			if c.str("printer") == "" {
				return c.get("/healthz")
			}
			conn, err := c.printer(c.str("printer"))
			if err != nil {
				return err
			}
			return c.get("/printers/" + esc(conn.Printer) + "/status")
		}},
		{name: "about", about: "server version and licence", run: get("/about")},
		{name: "version", about: "version of this program", run: (*call).versionInfo},
		{name: "install-path", about: "put this program on your PATH", run: (*call).installPath, flags: `
dir=DIR    folder to install into
name=NAME  command name (default pancake)
copy       copy instead of linking
refresh    update an earlier install, or do nothing
remove     take it off again
force      replace a different program of that name`},
		{name: "completion", args: "bash|zsh|fish", about: "print a shell completion script", min: 1, run: (*call).completion},
		{name: "mcp", about: "MCP server for AI agents, as in: claude mcp add pancakeslicer -- pancake mcp", run: (*call).mcp},

		{name: "fleet", about: "every printer's state, temperatures, progress, trays and the queue", run: (*call).fleet},
		{name: "events", about: "follow live server events, one JSON line each", long: true, run: func(c *call) error { return c.stream("/api/v1/events") }},

		{name: "slice", args: "FILE|URL...", about: "slice a model and save the G-code", max: -1, long: true, run: (*call).slice, flags: sliceFlags + `
o=FILE                  output file, or - for stdout
local                   slice in this process, without a server
data-dir=DIR            data folder for --local
tool=FILE               engine for --local
resources=DIR           resources for --local`},
		{name: "print", args: "FILE|URL...", about: "slice, then start on --printer; --dry-run slices and checks only", max: -1, long: true, acts: true, run: (*call).slice, flags: sliceFlags + sendFlags},
		{name: "send", args: "SLICE|FILE.gcode", about: "send a slice, or a G-code file you have, to --printer", min: 1, long: true, acts: true, run: (*call).sendAny, flags: `
printer=SAVED           printer to send to
no-start                upload without starting (slices start by default)
start                   start after uploading (files don't by default)
name=NAME               file name on the printer` + sendFlags},
		{name: "inspect", args: "SLICE", about: "check a slice: time, flow, hotspots, curved layers, warnings", min: 1, flags: `
search=TEXT  also return G-code lines with this text
layer=N      also return G-code of this layer
line=N       also return G-code from this line
context=N    lines around each match
offset=N     matches to skip
limit=N      most lines to return`, run: func(c *call) error {
			q := map[string]string{}
			for _, key := range []string{"search", "layer", "line", "context", "offset", "limit"} {
				q[key] = c.str(key)
			}
			return c.get("/slices/" + esc(c.args[0]) + "/inspect" + query(q))
		}},
		{name: "compare", args: "SLICE SLICE", about: "what differs between two slices", min: 2, run: get("/slices/{0}/compare?to={1}")},
		{name: "preview", args: "SLICE", about: "draw a slice as a PNG (also: render)", min: 1, run: (*call).render, flags: `
mode=MODE         sheet or layer
layer=N           layer to draw, from 1
z=MM              height to draw
bbox=BOX          crop to x0,y0,x1,y1 in mm
zoom=TARGET       zoom in, such as hotspot:0
color-by=KIND     feature, speed, flow, extruder or z_delta
compare-to=SLICE  draw a second slice beside it
show-travels      draw travel moves` + outFlag},
		{name: "top-surfaces", args: "FILE...", about: "which top surfaces can be curved, on --printer or --head", min: 1, max: -1, long: true, run: (*call).topSurfaces, flags: profileFlags + `
plan                    plan with full profiles (default with --printer)
head=HEAD               print head ID
mode=ID                 slicing method
max-angle=DEG           steepest curved slope
min-area=MM             smallest area to curve, in mm²
rotate=DEG              turn the parts about Z
ignore-duct             leave the cooling duct out of the check`},
		{name: "stress", args: "FILE.frd|SHA256", about: "read an FEA stress result, and the settings that slice along it", min: 1, long: true, run: (*call).stress, flags: `
threshold=F      leave out weaker stress, 0.05 to 0.95 (default 0.3)
tension-ratio=R  follow tension from this share of the compression, 0 to 5 (default 0.5)
vectors          also print the stress vectors`},
		{name: "mesh", args: "OPERATION FILE...", about: "repair, simplify, export, cut, boolean, text, svg, explode, orient or arrange", min: 1, max: -1, long: true, run: (*call).mesh, flags: `
data=JSON    options of the operation, such as {"simplify_ratio":0.5}
piece=PIECE  piece of a cut to save
printer=P    printer, for orient and arrange
process=P    process, for orient and arrange` + outFlag},

		{name: "jobs list", about: "recent slices", run: (*call).jobs, view: "|id|id state filename created", flags: "full  include every submitted setting"},
		{name: "jobs get", args: "SLICE", about: "one slice's state and result", min: 1, long: true, run: (*call).job, flags: "wait  wait until it finishes\nfull  include every submitted setting"},
		{name: "jobs wait", args: "SLICE", about: "wait for a slice, or its upload or print with --for", min: 1, long: true, flags: "for=WHAT  slice, send or print", run: func(c *call) error {
			if c.str("for") == "" || c.str("for") == "slice" {
				return c.job()
			}
			return c.waitFor()
		}},
		{name: "jobs download", args: "SLICE", about: "save a slice's G-code", min: 1, flags: "piece=PIECE  piece of a cut" + outFlag, run: (*call).download},
		{name: "jobs cancel", args: "SLICE", about: "stop a slice", min: 1, run: send("POST", "/slices/{0}/cancel")},
		{name: "jobs retry", args: "SLICE", about: "slice again with the same request", min: 1, run: send("POST", "/slices/{0}/retry")},
		{name: "jobs delete", args: "SLICE", about: "delete a slice", min: 1, acts: true, run: send("DELETE", "/slices/{0}")},
		{name: "jobs events", args: "SLICE", about: "follow a slice, one JSON line per event", min: 1, long: true, run: func(c *call) error { return c.stream("/api/v1" + c.fill("/slices/{0}/events")) }},
		{name: "jobs printers", args: "SLICE", about: "which printers can take a slice", min: 1, run: get("/slices/{0}/printers"), view: "printers|printer|name state idle compatible"},
		{name: "jobs plan", args: "SLICE SAVED", about: "which AMS tray each filament would use", min: 2, run: func(c *call) error {
			conn, err := c.printer(c.args[1])
			if err != nil {
				return err
			}
			return c.get("/slices/" + esc(c.args[0]) + "/send/plan?printer=" + url.QueryEscape(conn.Printer))
		}},
		{name: "jobs transfer", args: "SLICE", about: "how sending a slice went", min: 1, run: get("/slices/{0}/send")},
		{name: "jobs cancel-send", args: "SLICE", about: "stop sending a slice", min: 1, acts: true, run: send("POST", "/slices/{0}/send/cancel")},
		{name: "jobs mapping", args: "SLICE", about: "nozzles and filaments in a Bambu slice", min: 1, run: get("/slices/{0}/bambu-mapping")},
		{name: "jobs lines", args: "SLICE BLOCK", about: "packed G-code line numbers", min: 2, flags: outFlag, run: fetch("/slices/{0}/gcode-lines?block={1}", ".lines")},
		{name: "jobs moves", args: "SLICE", about: "toolpaths in the app's packed format", min: 1, flags: "extended  include the extra columns" + outFlag, run: func(c *call) error {
			path := "/slices/{0}/moves"
			if c.on("extended") {
				path += "?extended=1"
			}
			return fetch(path, ".moves")(c)
		}},
		{name: "jobs surface", args: "SLICE", about: "curved surface heights", min: 1, run: get("/slices/{0}/surface-grid")},
		{name: "jobs part", args: "SLICE NAME", about: "save one exploded part", min: 2, flags: outFlag, run: func(c *call) error {
			return c.file(c.fill("/slices/{0}/exploded/{1}"), cmp.Or(c.str("o"), c.args[1]))
		}},

		{name: "queue list", about: "the print queue", run: get("/print-queue"), view: "items|id|id filename printer added error"},
		{name: "queue get", args: "ID", about: "one queued print", min: 1, run: func(c *call) error { return c.missing(get("/print-queue/{0}")(c), "reading one queue item") }},
		{name: "queue add", args: "SLICE|PRINT", about: "queue a slice, or an earlier print", min: 1, acts: true, view: "|id", flags: "printer=SAVED  only on this printer" + strings.Replace(sendFlags, "\nno-wait                 return once the upload starts\nwait                    wait for the upload to finish (default)", "", 1), run: func(c *call) error {
			options, err := c.options()
			if err != nil {
				return err
			}
			body := map[string]any{map[bool]string{true: "job", false: "print"}[jobID.MatchString(c.args[0])]: c.args[0], "options": options}
			if v := c.str("printer"); v != "" {
				conn, err := c.printer(v)
				if err != nil {
					return err
				}
				body["printer"] = conn.Printer
			}
			return c.show("POST", "/api/v1/print-queue", body)
		}},
		{name: "queue remove", args: "ID", about: "take a print off the queue", min: 1, acts: true, run: send("DELETE", "/print-queue/{0}")},
		{name: "queue reorder", args: "ID", about: "move a print, to the end unless --before", min: 1, acts: true, flags: "before=ID  queue item to go in front of", run: func(c *call) error {
			return c.show("PATCH", "/api/v1/print-queue/"+esc(c.args[0]), map[string]string{"before": c.str("before")})
		}},
		{name: "queue assign", args: "ID [SAVED]", about: "tie a print to one printer, or to any", min: 1, max: 2, acts: true, run: func(c *call) error {
			printer := ""
			if len(c.args) > 1 {
				conn, err := c.printer(c.args[1])
				if err != nil {
					return err
				}
				printer = conn.Printer
			}
			return c.show("PATCH", "/api/v1/print-queue/"+esc(c.args[0]), map[string]string{"printer": printer})
		}},
		{name: "queue start", args: "ID", about: "start a queued print; --dry-run checks the match", min: 1, long: true, acts: true, flags: startFlags, run: func(c *call) error {
			return c.startPrint("/api/v1/print-queue/" + esc(c.args[0]) + "/start")
		}},

		{name: "reprints list", about: "earlier prints that can be printed again", flags: "printer=SAVED  only from this printer", run: (*call).reprints, view: "prints|id|id filename printer_name last_sent outcome"},
		{name: "reprints start", args: "PRINT", about: "print one again; --dry-run checks the match", min: 1, long: true, acts: true, flags: startFlags, run: func(c *call) error {
			return c.startPrint("/api/v1/prints/" + esc(c.args[0]) + "/start")
		}},
		{name: "reprints get", args: "PRINT", about: "one print, and when it was sent", min: 1, run: func(c *call) error { return c.missing(get("/prints/{0}")(c), "reading one print") }},
		{name: "reprints download", args: "PRINT", about: "save its G-code", min: 1, flags: outFlag, run: func(c *call) error { return c.missing(fetch("/prints/{0}/gcode", ".gcode")(c), "downloading a print") }},
		{name: "reprints delete", args: "PRINT", about: "forget a print", min: 1, acts: true, run: func(c *call) error { return c.missing(send("DELETE", "/prints/{0}")(c), "forgetting a print") }},
		{name: "reprints printers", args: "PRINT", about: "which printers can take it", min: 1, run: get("/prints/{0}/printers"), view: "printers|printer|name state idle compatible"},
		{name: "reprints thumbnail", args: "PRINT", about: "save its picture", min: 1, flags: outFlag, run: fetch("/prints/{0}/thumbnail", ".png")},

		{name: "printers list", about: "library and bundled printers", run: func(c *call) error { return c.catalog("/printers") }, flags: searchFlags, view: "library+catalog|id|id name"},
		{name: "printers connections", about: "saved printer connections", run: get("/printer-connections"), view: "connections|printer|printer name kind host"},
		{name: "printers discover", about: "search the network for printers", run: send("POST", "/printer-connections/discover"), view: "printers|serial|name kind host url serial"},
		{name: "printers test", about: "try a connection without saving it", flags: connectionFlags, run: func(c *call) error { return c.connect(true) }},
		{name: "printers add", args: "PRINTER", about: "connect a library printer, or change its connection", min: 1, acts: true, flags: connectionFlags, view: "|printer", run: func(c *call) error { return c.connect(false) }},
		{name: "printers adopt", args: "PRINTER ID", about: "attach a connection that has no library printer", min: 2, acts: true, flags: "name=NAME  name to show", run: func(c *call) error {
			return c.show("POST", "/api/v1/printer-connections/"+esc(c.args[0])+"/adopt", map[string]string{"id": c.args[1], "name": c.str("name")})
		}},
		{name: "printers delete", args: "SAVED", about: "forget a connection", min: 1, acts: true, run: onPrinter("DELETE", "")},
		{name: "printers credentials", args: "SAVED", about: "address, password and protocol hints for talking to it directly (admin)", min: 1, run: func(c *call) error {
			return c.missing(onPrinter("GET", "/credentials")(c), "printer credentials")
		}},
		{name: "printers status", args: "SAVED", about: "live state, temperatures, progress and trays", min: 1, view: "|printer", run: func(c *call) error {
			return c.onPrinter(func(id, _ string) error { return c.get("/printers/" + esc(id) + "/status") })
		}},
		{name: "printers wait", args: "SAVED", about: "wait until it isn't printing", min: 1, long: true, run: (*call).waitPrinter},
		{name: "printers control", args: "SAVED pause|resume|stop|clear_error|restart_firmware", about: "control the print", min: 2, acts: true, run: func(c *call) error {
			return c.act("control", func() (any, error) { return map[string]string{"action": c.args[1]}, nil })
		}},
		{name: "printers device", args: "SAVED CONTROL VALUE", about: "nozzle, bed, chamber, fan, speed, speed_percent, flow_percent, z_offset, light, option and AMS switches", min: 3, acts: true, flags: `
fan=NAME     fan name, for fan
option=NAME  option name from the status, for option
extruder=N   extruder, for nozzle`, run: func(c *call) error { return c.act("device", c.device) }},
		{name: "printers gcode", args: "SAVED LINE...|@FILE|-", about: "send raw G-code or Klipper commands", min: 2, max: -1, acts: true, flags: `
force      send during a print
wait-s=N   seconds to wait for the commands, up to 60`, run: (*call).gcode},
		{name: "printers macro", args: "SAVED NAME", about: "run a Klipper macro", min: 2, acts: true, run: func(c *call) error {
			return c.act("macro", func() (any, error) { return map[string]string{"name": c.args[1]}, nil })
		}},
		{name: "printers skip", args: "SAVED OBJECT...", about: "skip objects of the running print", min: 2, max: -1, acts: true, run: func(c *call) error {
			return c.act("skip", func() (any, error) { return map[string]any{"objects": c.args[1:]}, nil })
		}},
		{name: "printers ams", args: "SAVED", about: "read the AMS trays", min: 1, run: onPrinter("POST", "/ams"), view: "trays|id|id ams slot type color name remaining grams_left active"},
		{name: "printers cfs", args: "SAVED", about: "read Creality CFS filaments", min: 1, run: onPrinter("GET", "/cfs")},
		{name: "printers load", args: "SAVED SLOT", about: "load filament from an AMS slot", min: 2, acts: true, run: slotAction("load")},
		{name: "printers unload", args: "SAVED", about: "unload filament", min: 1, acts: true, run: onPrinter("POST", "/unload")},
		{name: "printers tag", args: "SAVED SLOT", about: "read the spool tag in an AMS slot", min: 2, acts: true, run: slotAction("tag")},
		{name: "printers dry", args: "SAVED UNIT", about: "dry filament in an AMS, or stop with --hours 0", min: 2, acts: true, flags: "temp=N   temperature in °C\nhours=N  1 to 24, or 0 to stop", run: func(c *call) error {
			if !c.has("hours") || c.num("hours") > 0 && !c.has("temp") {
				return usage("printers dry needs --hours, and --temp unless hours is 0")
			}
			unit := 0
			if _, err := fmt.Sscan(c.args[1], &unit); err != nil {
				return usage("UNIT is the AMS ID from ams_units in the printer status")
			}
			return c.act("dry", func() (any, error) {
				return map[string]int{"unit": unit, "temp": c.num("temp"), "hours": c.num("hours")}, nil
			})
		}},
		{name: "printers tray", args: "SAVED SLOT", about: "tell the printer what an AMS slot holds", min: 2, acts: true, flags: `
colour=#RRGGBB  colour
color=#RRGGBB   colour
filament=F      library filament
type=TYPE       material, such as PLA
filament-id=ID  Bambu filament ID
nozzle-min=N    lowest nozzle temperature
nozzle-max=N    highest nozzle temperature`, run: func(c *call) error { return c.act("tray", c.tray) }},
		{name: "printers slots", args: "[SAVED]", about: "which library filament each slot uses", max: 1, run: func(c *call) error {
			if len(c.args) == 0 {
				return c.get("/printer-slots")
			}
			return c.onPrinter(func(id, _ string) error { return c.get("/printer-slots/" + esc(id)) })
		}},
		{name: "printers slot", args: "SAVED SLOT [FILAMENT]", about: "choose a slot's library filament", min: 2, max: 3, acts: true, flags: "clear  forget the choice", run: (*call).slot},
		{name: "printers cameras", args: "SAVED", about: "list cameras", min: 1, run: onPrinter("GET", "/camera"), view: "cameras|id|id name"},
		{name: "printers camera", args: "SAVED [CAMERA]", about: "save a picture", min: 1, max: 2, run: (*call).camera, flags: "seconds=N  length of a clip, for cameras that only stream video" + outFlag},
		{name: "printers thumbnail", args: "SAVED", about: "save the running print's picture", min: 1, flags: outFlag, run: func(c *call) error {
			return c.onPrinter(func(id, _ string) error { return c.file("/printer-connections/"+esc(id)+"/job-thumbnail", c.str("o")) })
		}},
		{name: "printers sends", args: "[SAVED]", about: "send history", max: 1, flags: "offset=N  skip this many\nlimit=N   return at most this many", run: (*call).sends, view: "sends|id|id printer filename state outcome layer started"},

		{name: "workspace get", about: "the project and view open in the app", flags: "project=ID  another project", run: func(c *call) error {
			return c.get("/workspace" + query(map[string]string{"project": c.str("project")}))
		}},
		{name: "workspace patch", about: "change the open project, tab, camera or plate slices", acts: true, flags: "project=ID  project to open\ntab=TAB     tab to show" + dataFlag, run: (*call).patchWorkspace},
		{name: "projects list", about: "saved projects", flags: "archived  show the trash", view: "|id|id name savedAt", run: func(c *call) error {
			if c.on("archived") {
				return c.get("/projects?archived=1")
			}
			return c.get("/projects")
		}},
		{name: "projects get", args: "ID", about: "one project", min: 1, flags: "archived  look in the trash", run: func(c *call) error {
			return c.get("/projects/" + esc(c.args[0]) + map[bool]string{true: "?archived=1"}[c.on("archived")])
		}},
		{name: "projects save", args: "ID", about: "create or replace a project", min: 1, acts: true, flags: takeFlag + dataFlag, run: (*call).saveProject},
		{name: "projects rename", args: "ID NAME", about: "rename a project", min: 2, acts: true, flags: takeFlag, run: func(c *call) error { return c.project("rename", map[string]any{"name": c.args[1]}) }},
		{name: "projects duplicate", args: "ID [NAME]", about: "copy a project", min: 1, max: 2, run: func(c *call) error {
			return c.project("duplicate", map[string]any{"newId": "cli-" + randomHex(), "name": strings.Join(c.args[1:], "")})
		}},
		{name: "projects archive", args: "ID", about: "move a project to the trash", min: 1, acts: true, flags: takeFlag, run: func(c *call) error { return c.project("archive", map[string]any{}) }},
		{name: "projects restore", args: "ID", about: "take a project out of the trash", min: 1, acts: true, flags: takeFlag, run: func(c *call) error { return c.project("restore", map[string]any{}) }},
		{name: "projects versions", args: "ID", about: "a project's versions", min: 1, run: get("/versions/{0}"), view: "versions|id|id revision at name"},
		{name: "projects version", args: "ID V", about: "what a version holds", min: 2, flags: "full  the whole document", run: func(c *call) error {
			if c.on("full") {
				return get("/versions/{0}/{1}")(c)
			}
			return get("/versions/{0}/{1}/summary")(c)
		}},
		{name: "projects layers", args: "ID V", about: "layer heights of the slice kept with a version", min: 2, run: get("/versions/{0}/{1}/layers")},
		{name: "projects seal", args: "ID", about: "keep the latest version", min: 1, acts: true, flags: takeFlag, run: func(c *call) error {
			return c.version(c.fill("/api/v1/versions/{0}/seal"), func(string) bool { return true }, func(revision uint64) any { return map[string]any{"revision": revision} })
		}},
		{name: "projects slice", args: "ID V", about: "attach a finished slice to a version", min: 2, acts: true, flags: takeFlag + "\njob=SLICE  slice to attach", run: func(c *call) error {
			if c.str("job") == "" {
				return usage("projects slice needs --job SLICE")
			}
			return c.version(c.fill("/api/v1/versions/{0}/{1}/slice"), func(id string) bool { return id == c.args[1] }, func(revision uint64) any {
				return map[string]any{"revision": revision, "jobId": c.str("job")}
			})
		}},
		{name: "projects open-slice", args: "ID V", about: "bring back a version's slice", min: 2, run: send("POST", "/versions/{0}/{1}/open-slice")},
		{name: "projects lease", args: "ID", about: "who is editing a project", min: 1, run: get("/project-leases/{0}")},

		{name: "folders list", about: "project folders", run: get("/folders"), view: "folders|id|id name parentId"},
		{name: "folders create", args: "NAME", about: "make a folder", min: 1, flags: "parent=FOLDER  folder to put it in", run: func(c *call) error {
			body := map[string]any{"id": "cli-" + randomHex(), "name": c.args[0]}
			if v := c.str("parent"); v != "" {
				body["parentId"] = v
			}
			return c.folder("", body)
		}},
		{name: "folders rename", args: "FOLDER NAME", about: "rename a folder", min: 2, acts: true, run: func(c *call) error { return c.folder("/{id}", map[string]any{"name": c.args[1]}) }},
		{name: "folders move", args: "FOLDER [PARENT]", about: "move a folder, to the top without PARENT", min: 1, max: 2, acts: true, run: func(c *call) error {
			body := map[string]any{"parentId": nil}
			if len(c.args) > 1 {
				body["parentId"] = c.args[1]
			}
			return c.folder("/{id}", body)
		}},
		{name: "folders add", args: "FOLDER PROJECT...", about: "put projects in a folder", min: 2, max: -1, acts: true, run: func(c *call) error {
			return c.folder("/move", map[string]any{"folderId": c.args[0], "projectIds": c.args[1:]})
		}},
		{name: "folders delete", args: "FOLDER", about: "delete a folder and keep its projects", min: 1, acts: true, run: func(c *call) error { return c.folder("/{id}/delete", map[string]any{}) }},

		{name: "library get", args: "[KIND [PROFILE]]", about: "saved profiles: all, one kind or one profile", max: 2, run: (*call).getLibrary},
		{name: "library import", args: "FILE...", about: "read profile files; --save keeps them", min: 1, max: -1, flags: "save  save what was read", run: (*call).importLibrary},
		{name: "library export", about: "export profiles", flags: dataFlag + outFlag, run: func(c *call) error {
			raw, err := c.data(`{"kind":"filament","ids":["ID"]}`)
			if err != nil {
				return err
			}
			if name := c.str("o"); name != "" {
				if err := c.save("POST", "/api/v1/library/export", raw, name); err != nil {
					return err
				}
				c.saved(name, nil)
				return nil
			}
			_, err = c.Do("POST", "/api/v1/library/export", raw, nil, c.out)
			return err
		}},
		{name: "library put", args: "KIND", about: "add a printer, process or filament, or change the fields given", min: 1, acts: true, flags: dataFlag, run: (*call).putLibrary},
		{name: "library delete", args: "KIND PROFILE", about: "delete one that nothing uses", min: 2, acts: true, run: (*call).deleteLibrary},
		{name: "library archive", args: "KIND PROFILE", about: "archive one, or bring it back", min: 2, acts: true, flags: "restore  bring it back", run: (*call).archiveLibrary},

		{name: "profiles printers", about: "library and bundled printers", flags: searchFlags, view: "library+catalog|id|id name", run: func(c *call) error { return c.catalog("/printers") }},
		{name: "profiles processes", about: "library and bundled processes", flags: searchFlags, view: "library+catalog|id|id name", run: func(c *call) error { return c.catalog("/processes") }},
		{name: "profiles filaments", about: "library and bundled filaments", flags: searchFlags, view: "library+catalog|id|id name", run: func(c *call) error { return c.catalog("/filaments") }},
		{name: "profiles methods", about: "slicing methods, and which work on --printer", flags: "printer=P  printer to check", view: "|id|id supported reason", run: func(c *call) error {
			return c.get("/methods" + query(map[string]string{"printer": c.str("printer")}))
		}},
		{name: "profiles options", about: "slicer settings", flags: searchFlags, run: func(c *call) error { return c.catalog("/options") }},
		{name: "profiles tooltips", about: "what each slicer setting does", run: get("/options/tooltips")},
		{name: "profiles resolve", about: "work out the final settings for a choice of profiles", flags: dataFlag, run: post("/resolve", `{"printer":"ID","print":"ID","filaments":["ID"]}`)},
		{name: "profiles catalog", args: "printers|filaments|prints [ID]", about: "bundled profiles", min: 1, max: 2, run: func(c *call) error {
			if len(c.args) > 1 {
				return get("/catalog/{0}/{1}")(c)
			}
			return get("/catalog/{0}")(c)
		}},
		{name: "profiles print-catalog", about: "bundled process families", run: get("/print-catalog")},
		{name: "profiles heads", about: "print head shapes you added", run: get("/user-heads")},
		{name: "profiles add-head", about: "add a print head shape", flags: dataFlag, acts: true, run: post("/user-heads", `@head.json`)},
		{name: "profiles slot-offer", about: "filaments that fit a slot", flags: dataFlag, run: post("/slot-offer", `@offer.json`)},

		{name: "settings get", args: "[KEY...]", about: "server settings", max: -1, run: (*call).getSettings},
		{name: "settings set", args: "KEY=VALUE...", about: "change server settings", min: 1, max: -1, acts: true, run: (*call).setSettings},
		{name: "settings unset", args: "KEY...", about: "go back to the default", min: 1, max: -1, acts: true, run: (*call).setSettings},
		{name: "settings disk", about: "what uses the disk", run: get("/storage"), view: "items|id|id bytes cache"},
		{name: "settings clear", args: "caches|jobs", about: "clear caches or finished slices", min: 1, acts: true, view: "items|id|id bytes cache", run: func(c *call) error {
			if c.args[0] != "caches" && c.args[0] != "jobs" {
				return usage("settings clear takes caches or jobs")
			}
			return c.show("DELETE", "/api/v1/storage/"+c.args[0], nil)
		}},
		{name: "settings diagnostics", about: "engine, disk, queue and printer health in one answer", run: func(c *call) error { return c.missing(c.get("/diagnostics"), "diagnostics") }},
		{name: "settings logs", about: "the server log", flags: "lines=N  last lines only" + outFlag, run: func(c *call) error {
			return c.save("GET", "/api/v1/logs"+query(map[string]string{"lines": c.str("lines")}), nil, cmp.Or(c.str("o"), "-"))
		}},
		{name: "backup export", about: "save profiles, projects and settings to a zip", flags: outFlag, run: func(c *call) error {
			return c.file("/backup", cmp.Or(c.str("o"), "pancakeslicer-backup-"+time.Now().Format("2006-01-02")+".zip"))
		}},
		{name: "backup restore", args: "FILE.zip", about: "bring a backup back", min: 1, acts: true, long: true, run: (*call).restoreBackup},
		{name: "tokens list", about: "access tokens", run: get("/tokens"), view: "tokens|id|id name scopes last_used"},
		{name: "tokens create", about: "make an access token", acts: true, flags: "name=NAME      what it's for\nscopes=SCOPES  read,slice,print,admin", run: (*call).createToken},
		{name: "tokens revoke", args: "ID", about: "revoke an access token", min: 1, acts: true, run: send("DELETE", "/tokens/{0}")},
		{name: "tokens ticket", about: "a one-minute, one-use ticket for a read-only link", run: send("POST", "/tickets"), view: "|ticket"},

		{name: "import-url", args: "URL", about: "fetch a model from a link", min: 1, flags: "name=NAME  file name\nfile=URL   which file, when the page has several", view: "files|sha256|name sha256", run: func(c *call) error {
			body := map[string]string{"url": c.args[0], "name": c.str("name")}
			if v := c.str("file"); v != "" {
				body["fileUrl"] = v
			}
			return c.show("POST", "/api/v1/imports/url", body)
		}},
		{name: "upload", args: "FILE...", about: "upload files and print their SHA-256", min: 1, max: -1, run: (*call).uploads, view: "files|sha256|name sha256"},
		{name: "api", args: "METHOD PATH", about: "call any endpoint in /api/v1/openapi.json", min: 2, run: (*call).api, flags: `
data=JSON            request body
file=FILE            send this file as the body
header=KEY:VALUE...  extra request header` + outFlag},

		{name: "methods", hidden: true, flags: "printer=P  printer to check", view: "|id|id supported reason", run: func(c *call) error {
			return c.get("/methods" + query(map[string]string{"printer": c.str("printer")}))
		}},
		{name: "options", hidden: true, flags: searchFlags, run: func(c *call) error { return c.catalog("/options") }},
		{name: "filaments", hidden: true, flags: searchFlags, view: "library+catalog|id|id name", run: func(c *call) error { return c.catalog("/filaments") }},
		{name: "processes", hidden: true, flags: searchFlags, view: "library+catalog|id|id name", run: func(c *call) error { return c.catalog("/processes") }},
		{name: "resolve", hidden: true, flags: dataFlag, run: post("/resolve", `{"printer":"ID","print":"ID","filaments":["ID"]}`)},
	}
	for i := range commands {
		if commands[i].max == 0 {
			commands[i].max = commands[i].min
		}
	}
}
