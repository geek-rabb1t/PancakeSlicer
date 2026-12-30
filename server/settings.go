package main

import (
	"bytes"
	"context"
	"encoding/json"
	"errors"
	"flag"
	"fmt"
	"io"
	"log"
	"maps"
	"net"
	"net/http"
	"net/netip"
	"os"
	"os/exec"
	"reflect"
	"runtime"
	"slices"
	"strconv"
	"strings"
	"sync"
	"sync/atomic"
	"time"
)

type settingDef struct {
	key, flag, env string
	kind, unit     string
	min, max       int
	choices        []string
	restart        bool
	usable         func(*Config) bool
	get            func(*Config) any
	set            func(*Config, any) error
}

func intSetting(key, flag, env, unit string, min, max int, at func(*Config) *int) settingDef {
	return settingDef{key: key, flag: flag, env: env, kind: "int", unit: unit, min: min, max: max,
		get: func(c *Config) any { return *at(c) }, set: func(c *Config, v any) error { *at(c) = v.(int); return nil }}
}

func megabyteSetting(key, flag, env string, min, max int, at func(*Config) *int64) settingDef {
	return settingDef{key: key, flag: flag, env: env, kind: "int", unit: "MB", min: min, max: max,
		get: func(c *Config) any { return int((*at(c) + 1<<20 - 1) >> 20) }, set: func(c *Config, v any) error { *at(c) = int64(v.(int)) << 20; return nil }}
}

func secondsSetting(key, flag, env string, min, max int, at func(*Config) *time.Duration) settingDef {
	return settingDef{key: key, flag: flag, env: env, kind: "int", unit: "s", min: min, max: max,
		get: func(c *Config) any { return int((*at(c) + time.Second - 1) / time.Second) },
		set: func(c *Config, v any) error { *at(c) = time.Duration(v.(int)) * time.Second; return nil }}
}

func switchSetting(key, flag, env string, at func(*Config) *bool) settingDef {
	return settingDef{key: key, flag: flag, env: env, kind: "bool",
		get: func(c *Config) any { return *at(c) }, set: func(c *Config, v any) error { *at(c) = v.(bool); return nil }}
}

func prefixSetting(key, flag, env string, at func(*Config) *[]netip.Prefix, check func(netip.Prefix) error) settingDef {
	return settingDef{key: key, flag: flag, env: env, kind: "list",
		get: func(c *Config) any {
			list := []string{}
			for _, prefix := range *at(c) {
				list = append(list, prefix.String())
			}
			return list
		},
		set: func(c *Config, v any) error {
			prefixes, err := parsePrefixes(v.([]string))
			if err != nil {
				return err
			}
			for _, prefix := range prefixes {
				if err := check(prefix); err != nil {
					return err
				}
			}
			*at(c) = prefixes
			return nil
		}}
}

const maxDiscoverySubnets = 8

var settingDefs = func() []settingDef {
	threads := intSetting("slice_threads", "slice-threads", "ORCA_WEB_SLICE_THREADS", "", 0, runtime.NumCPU(), func(c *Config) *int { return &c.SliceThreads })
	threads.usable = func(*Config) bool { return threadCapSupported && runtime.NumCPU() > 1 }
	lowMemory := switchSetting("low_memory", "low-memory", "ORCA_WEB_LOW_MEMORY", func(c *Config) *bool { return &c.LowMemory })
	lowMemory.usable = func(c *Config) bool { return engineOffers(c.Tool, "--low-memory") }
	memory := intSetting("job_memory_mb", "", "ORCA_WEB_JOB_MEMORY_MB", "MB", 0, 1<<20, func(c *Config) *int { return &c.JobMemoryMB })
	memory.usable = func(*Config) bool { return memoryCapSupported() }
	plainSet := memory.set
	memory.set = func(c *Config, v any) error {
		if mb := v.(int); mb > 0 && mb < 512 {
			return errors.New("Give a slice at least 512 MB.")
		}
		return plainSet(c, v)
	}
	liveEngines := intSetting("live_engines", "", "ORCA_WEB_LIVE_ENGINES", "", 0, 16, func(c *Config) *int { return &c.LiveEngines })
	liveEngines.usable = func(c *Config) bool { return engineOffers(c.Tool, "--serve") }
	liveMemory := intSetting("live_memory_mb", "", "ORCA_WEB_LIVE_MEMORY_MB", "MB", 0, 1<<20, func(c *Config) *int { return &c.LiveMemoryMB })
	liveMemory.usable = func(c *Config) bool { return liveMemorySupported && liveEngines.usable(c) }
	return []settingDef{
		intSetting("max_jobs", "max-jobs", "ORCA_WEB_MAX_JOBS", "", 1, 64, func(c *Config) *int { return &c.MaxJobs }),
		threads,
		lowMemory,
		memory,
		secondsSetting("job_timeout_s", "job-timeout", "ORCA_WEB_JOB_TIMEOUT", 0, 7*24*3600, func(c *Config) *time.Duration { return &c.JobTimeout }),
		intSetting("max_queue", "max-queue", "ORCA_WEB_MAX_QUEUE", "", -1, 10000, func(c *Config) *int { return &c.MaxQueue }),
		megabyteSetting("max_upload_mb", "max-upload", "ORCA_WEB_MAX_UPLOAD_MB", 1, 16384, func(c *Config) *int64 { return &c.MaxUploadSize }),
		intSetting("stage_cache_mb", "", "PANCAKE_STAGE_CACHE_MAX_MB", "MB", 0, 1<<20, func(c *Config) *int { return &c.StageCacheMB }),
		liveEngines,
		liveMemory,
		intSetting("result_cache_mb", "", "ORCA_WEB_RESULT_CACHE_BYTES", "MB", 0, 1<<20, func(c *Config) *int { return &c.ResultCacheMB }),
		intSetting("upload_cache_mb", "upload-cache-mb", "ORCA_WEB_UPLOAD_CACHE_MB", "MB", 256, 1<<20, func(c *Config) *int { return &c.UploadCacheMB }),
		secondsSetting("job_ttl_s", "job-ttl", "ORCA_WEB_JOB_TTL", 0, 365*24*3600, func(c *Config) *time.Duration { return &c.JobTTL }),
		intSetting("max_saved_jobs", "max-saved-jobs", "ORCA_WEB_MAX_SAVED_JOBS", "", 0, 100000, func(c *Config) *int { return &c.MaxSavedJobs }),
		megabyteSetting("disk_quota_mb", "disk-quota", "ORCA_WEB_DISK_QUOTA", 0, 1<<24, func(c *Config) *int64 { return &c.DiskQuota }),
		{key: "printer_network", flag: "printer-network", env: "ORCA_WEB_PRINTER_NETWORK", kind: "choice", choices: []string{"lan", "off"},
			get: func(c *Config) any { return c.PrinterNetwork }, set: func(c *Config, v any) error { c.PrinterNetwork = v.(string); return nil }},
		{key: "printer_hosts", kind: "list",
			get: func(c *Config) any { return append([]string{}, c.PrinterHosts...) },
			set: func(c *Config, v any) error {
				hosts := v.([]string)
				for _, host := range hosts {
					policy, err := parseHostPolicy(host, "")
					if err != nil || policy == nil || host == "lan" {
						return fmt.Errorf("%q isn't an IP address, a range such as 203.0.113.0/24, or a host name.", host)
					}
					if !desktopRun() && slices.ContainsFunc(policy.prefixes, func(p netip.Prefix) bool { return p.Addr().IsLoopback() }) {
						return fmt.Errorf("%s is the server itself. Whoever runs it can allow that with ORCA_WEB_PRINTER_NETWORK.", host)
					}
				}
				c.PrinterHosts = hosts
				return nil
			}},
		switchSetting("printer_discovery", "printer-discovery", "ORCA_WEB_PRINTER_DISCOVERY", func(c *Config) *bool { return &c.PrinterDiscovery }),
		prefixSetting("discovery_subnets", "discovery-subnets", "ORCA_WEB_DISCOVERY_SUBNETS", func(c *Config) *[]netip.Prefix { return &c.DiscoverySubnets }, func(p netip.Prefix) error {
			if !p.Addr().Is4() || p.Bits() < 24 {
				return fmt.Errorf("%s is too large to search. Use a /24 or smaller, such as 192.168.1.0/24.", p)
			}
			return nil
		}),
		switchSetting("background_printers", "background-printers", "ORCA_WEB_BACKGROUND_PRINTERS", func(c *Config) *bool { return &c.BackgroundPrinters }),
		switchSetting("warm_cameras", "warm-cameras", "ORCA_WEB_WARM_CAMERAS", func(c *Config) *bool { return &c.WarmCameras }),
		secondsSetting("printer_timeout_s", "printer-timeout", "ORCA_WEB_PRINTER_TIMEOUT", 1, 60, func(c *Config) *time.Duration { return &c.PrinterTimeout }),
		secondsSetting("camera_timeout_s", "camera-timeout", "ORCA_WEB_CAMERA_TIMEOUT", 5, 120, func(c *Config) *time.Duration { return &c.CameraTimeout }),
		prefixSetting("trusted_proxies", "trusted-proxies", "ORCA_WEB_TRUSTED_PROXIES", func(c *Config) *[]netip.Prefix { return &c.TrustedProxies }, func(p netip.Prefix) error {
			if p.Bits() == 0 {
				return errors.New("Trusting every address would let anyone fake theirs.")
			}
			return nil
		}),
		{key: "allowed_hosts", flag: "allowed-hosts", env: "ORCA_WEB_ALLOWED_HOSTS", kind: "list",
			get: func(c *Config) any {
				list := []string{}
				for _, host := range c.AllowedHosts {
					if strings.HasPrefix(host, ".") {
						host = "*" + host
					}
					list = append(list, host)
				}
				return list
			},
			set: func(c *Config, v any) error {
				hosts, err := parseHosts(v.([]string))
				if err == nil {
					c.AllowedHosts = hosts
				}
				return err
			}},
		{key: "release_feed", flag: "release-feed", env: "ORCA_WEB_RELEASE_FEED", kind: "choice", choices: []string{"stable", "dev", "off"},
			get: func(c *Config) any {
				switch c.ReleaseFeed {
				case "":
					return "off"
				case officialReleases:
					return "stable"
				}
				return c.ReleaseFeed
			},
			set: func(c *Config, v any) error { c.ReleaseFeed = v.(string); return nil }},
		switchSetting("request_log", "request-log", "ORCA_WEB_REQUEST_LOG", func(c *Config) *bool { return &c.RequestLog }),
		{key: "listen", flag: "listen", env: "ORCA_WEB_LISTEN", kind: "text", restart: true,
			get: func(c *Config) any { return c.Listen },
			set: func(c *Config, v any) error {
				host, port, err := net.SplitHostPort(strings.TrimSpace(v.(string)))
				if n, bad := strconv.ParseUint(port, 10, 16); err != nil || bad != nil || n == 0 || host != "" && !validHostName(host) && net.ParseIP(host) == nil {
					return errors.New("Use an address and port, such as 0.0.0.0:6868.")
				}
				c.Listen = net.JoinHostPort(host, port)
				return nil
			}},
	}
}()

func settingByKey(key string) *settingDef {
	for i := range settingDefs {
		if settingDefs[i].key == key {
			return &settingDefs[i]
		}
	}
	return nil
}

func settingPins(flags *flag.FlagSet) map[string]string {
	given := map[string]bool{}
	flags.Visit(func(f *flag.Flag) { given[f.Name] = true })
	pins := map[string]string{}
	for _, def := range settingDefs {
		if def.flag != "" && given[def.flag] {
			pins[def.key] = "--" + def.flag
		} else if strings.TrimSpace(os.Getenv(def.env)) != "" {
			pins[def.key] = def.env
		}
	}
	if pin := pins["printer_network"]; pin != "" {
		pins["printer_hosts"] = pin
	}
	return pins
}

func (def *settingDef) decode(raw json.RawMessage) (any, error) {
	switch def.kind {
	case "int":
		var v int
		if json.Unmarshal(raw, &v) != nil || v < def.min || v > def.max {
			return nil, fmt.Errorf("Enter a whole number from %d to %d.", def.min, def.max)
		}
		return v, nil
	case "bool":
		var v bool
		if json.Unmarshal(raw, &v) != nil {
			return nil, errors.New("Send true or false.")
		}
		return v, nil
	case "choice":
		var v string
		if json.Unmarshal(raw, &v) != nil || !slices.Contains(def.choices, v) {
			return nil, fmt.Errorf("Choose one of %s.", strings.Join(def.choices, ", "))
		}
		return v, nil
	case "list":
		var v []string
		if json.Unmarshal(raw, &v) != nil || len(v) > 64 {
			return nil, errors.New("Send a list of at most 64 entries.")
		}
		return v, nil
	}
	var v string
	if json.Unmarshal(raw, &v) != nil || len(v) > 300 {
		return nil, errors.New("Send text of at most 300 characters.")
	}
	return v, nil
}

func (def *settingDef) apply(c *Config, raw json.RawMessage) error {
	v, err := def.decode(raw)
	if err != nil {
		return err
	}
	if def.key == "discovery_subnets" && len(v.([]string)) > maxDiscoverySubnets {
		return fmt.Errorf("Search at most %d subnets.", maxDiscoverySubnets)
	}
	return def.set(c, v)
}

type settingError struct {
	key, code string
	status    int
	args      []any
}

func (e *settingError) Error() string { return newFailure(e.code, e.args...).Error }

type liveSettings struct {
	mu      sync.Mutex
	path    string
	base    Config
	started Config
	saved   map[string]json.RawMessage
	current atomic.Pointer[Config]
	changed []func(before, after *Config)
}

type settingsDocument struct {
	Schema   int                        `json:"schema"`
	Settings map[string]json.RawMessage `json:"settings"`
}

func (c *Config) live() *Config {
	if c.Live == nil {
		return c
	}
	return c.Live.current.Load()
}

func openSettings(cfg *Config) error {
	l := &liveSettings{path: cfg.SettingsFile, base: *cfg, saved: map[string]json.RawMessage{}}
	raw, err := os.ReadFile(l.path)
	if err != nil && !errors.Is(err, os.ErrNotExist) {
		return fmt.Errorf("saved settings %s: %w", l.path, err)
	}
	if err == nil {
		var doc settingsDocument
		if err := json.Unmarshal(raw, &doc); err != nil {
			aside := l.path + ".invalid"
			log.Printf("WARNING: saved settings %s can't be read (%v); kept as %s and starting with the defaults", l.path, err, aside)
			if err := os.Rename(l.path, aside); err != nil {
				return err
			}
		} else if doc.Settings != nil {
			l.saved = doc.Settings
		}
	}
	next := l.base
	for _, def := range settingDefs {
		value, ok := l.saved[def.key]
		if !ok {
			continue
		}
		if pin := cfg.Pins[def.key]; pin != "" {
			log.Printf("settings: %s comes from %s, so the saved value is unused", def.key, pin)
		} else if err := def.apply(&next, value); err != nil {
			log.Printf("WARNING: saved setting %s is ignored: %v", def.key, err)
		}
	}
	cfg.Live, cfg.Listen = l, next.Listen
	next.Live, l.base.Live = l, l
	l.started = next
	l.current.Store(&next)
	setPrinterDialTimeout(next.PrinterTimeout)
	return nil
}

func (l *liveSettings) onChange(fn func(before, after *Config)) {
	if l == nil {
		return
	}
	l.mu.Lock()
	l.changed = append(l.changed, fn)
	l.mu.Unlock()
}

func (l *liveSettings) update(patch map[string]json.RawMessage, allow func(*Config) error) error {
	l.mu.Lock()
	defer l.mu.Unlock()
	saved := maps.Clone(l.saved)
	for key, value := range patch {
		def := settingByKey(key)
		if def == nil {
			return &settingError{key, "setting_unknown", 400, []any{key}}
		}
		if pin := l.base.Pins[key]; pin != "" {
			return &settingError{key, "setting_locked", 409, []any{pin}}
		}
		if def.usable != nil && !def.usable(&l.base) {
			return &settingError{key, "setting_unsupported", 409, nil}
		}
		if string(bytes.TrimSpace(value)) == "null" {
			delete(saved, key)
			continue
		}
		scratch := l.base
		if err := def.apply(&scratch, value); err != nil {
			return &settingError{key, "setting_invalid", 400, []any{err.Error()}}
		}
		if reflect.DeepEqual(def.get(&scratch), def.get(&l.base)) {
			delete(saved, key)
		} else {
			saved[key], _ = json.Marshal(def.get(&scratch))
		}
	}
	next := l.base
	for _, def := range settingDefs {
		if value, ok := saved[def.key]; ok && l.base.Pins[def.key] == "" {
			_ = def.apply(&next, value)
		}
	}
	if allow != nil {
		if err := allow(&next); err != nil {
			return err
		}
	}
	if maps.EqualFunc(saved, l.saved, func(a, b json.RawMessage) bool { return bytes.Equal(a, b) }) {
		return nil
	}
	raw, err := json.MarshalIndent(settingsDocument{Schema: 1, Settings: saved}, "", "  ")
	if err != nil {
		return err
	}
	if err := durableWrite(l.path, append(raw, '\n')); err != nil {
		return err
	}
	before := l.current.Load()
	l.saved = saved
	l.current.Store(&next)
	setPrinterDialTimeout(next.PrinterTimeout)
	for _, fn := range l.changed {
		fn(before, &next)
	}
	return nil
}

type settingView struct {
	Value       any      `json:"value"`
	Default     any      `json:"default"`
	Source      string   `json:"source"`
	LockedByEnv bool     `json:"lockedByEnv"`
	LockedBy    string   `json:"lockedBy,omitempty"`
	Supported   bool     `json:"supported"`
	Kind        string   `json:"kind"`
	Unit        string   `json:"unit,omitempty"`
	Min         *int     `json:"min,omitempty"`
	Max         *int     `json:"max,omitempty"`
	Choices     []string `json:"choices,omitempty"`
	Restart     bool     `json:"restart,omitempty"`
	Pending     bool     `json:"pending,omitempty"`
}

type settingsView struct {
	Mode     string                 `json:"mode"`
	Settings map[string]settingView `json:"settings"`
	Server   serverInfo             `json:"server"`
}

type serverInfo struct {
	Started  time.Time `json:"started"`
	Listen   string    `json:"listen"`
	Platform string    `json:"platform"`
	CPUs     int       `json:"cpus"`
	Go       string    `json:"go"`
}

var processStarted = time.Now().UTC()

func (l *liveSettings) view() map[string]settingView {
	current := l.current.Load()
	out := make(map[string]settingView, len(settingDefs))
	for _, def := range settingDefs {
		v := settingView{Value: def.get(current), Default: def.get(&l.base), Source: "default", Supported: def.usable == nil || def.usable(&l.base),
			Kind: def.kind, Unit: def.unit, Choices: def.choices, Restart: def.restart}
		if def.kind == "int" {
			low, high := def.min, def.max
			v.Min, v.Max = &low, &high
		}
		if pin := l.base.Pins[def.key]; pin != "" {
			v.LockedByEnv, v.LockedBy, v.Source = true, pin, "env"
			if strings.HasPrefix(pin, "--") {
				v.Source = "flag"
			}
		} else if !reflect.DeepEqual(v.Value, v.Default) {
			v.Source = "saved"
		}
		v.Pending = def.restart && !reflect.DeepEqual(v.Value, def.get(&l.started))
		out[def.key] = v
	}
	return out
}

func (s *Server) settingsView() settingsView {
	mode := "server"
	if desktopRun() {
		mode = "desktop"
	}
	return settingsView{Mode: mode, Settings: s.cfg.Live.view(), Server: s.serverInfo()}
}

func (s *Server) serverInfo() serverInfo {
	return serverInfo{Started: processStarted, Listen: s.cfg.Listen, Platform: runtime.GOOS + "/" + runtime.GOARCH, CPUs: runtime.NumCPU(), Go: runtime.Version()}
}

func (s *Server) keepsAccess(r *http.Request) func(*Config) error {
	return func(next *Config) error {
		if s.hostAllowedUnder(next, r, loopbackHost(s.cfg.Listen)) {
			return nil
		}
		return &settingError{"allowed_hosts", "setting_locks_out", 409, []any{r.Host}}
	}
}

func settingFailure(w http.ResponseWriter, err error) {
	var problem *settingError
	if !errors.As(err, &problem) {
		fail(w, storageStatus(err), "settings_not_saved", storageCause(err))
		return
	}
	writeJSON(w, problem.status, struct {
		failure
		Setting string `json:"setting"`
	}{newFailure(problem.code, problem.args...), problem.key})
}

func (s *Server) settingsRoutes(mux router) {
	if s.cfg.Live == nil {
		return
	}
	mux.HandleFunc("GET /api/settings", func(w http.ResponseWriter, r *http.Request) {
		w.Header().Set("Cache-Control", "no-store")
		writeJSON(w, 200, s.settingsView())
	})
	mux.HandleFunc("PATCH /api/settings", func(w http.ResponseWriter, r *http.Request) {
		w.Header().Set("Cache-Control", "no-store")
		raw, err := io.ReadAll(http.MaxBytesReader(w, r.Body, 64<<10))
		var patch map[string]json.RawMessage
		if err != nil || json.Unmarshal(raw, &patch) != nil || patch == nil {
			fail(w, 400, "settings_body")
			return
		}
		if err := s.cfg.Live.update(patch, s.keepsAccess(r)); err != nil {
			settingFailure(w, err)
			return
		}
		audit(map[string]any{"event": "settings_changed", "settings": sortedKeys(patch), "client": s.clientIP(r)})
		writeJSON(w, 200, s.settingsView())
	})
	s.storageRoutes(mux)
	s.backupRoutes(mux)
	mux.HandleFunc("GET /api/logs", serveLog)
}

var engineUsage struct {
	sync.Mutex
	tool string
	text []byte
}

func engineOffers(tool, option string) bool {
	engineUsage.Lock()
	defer engineUsage.Unlock()
	if engineUsage.tool != tool {
		ctx, cancel := context.WithTimeout(context.Background(), 10*time.Second)
		defer cancel()
		cmd := exec.CommandContext(ctx, tool, "--help")
		cmd.Env = engineEnv(os.TempDir())
		cmd.WaitDelay = 5 * time.Second
		configureKill(cmd)
		text, _ := cmd.CombinedOutput()
		engineUsage.tool, engineUsage.text = tool, text
	}
	return bytes.Contains(engineUsage.text, []byte(option))
}
