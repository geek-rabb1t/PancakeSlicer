package main

import (
	"context"
	"errors"
	"flag"
	"fmt"
	"io"
	"log"
	"math"
	"net"
	"net/http"
	"net/netip"
	"os"
	"os/signal"
	"path/filepath"
	"strconv"
	"strings"
	"syscall"
	"time"

	"github.com/OrcaSlicer/OrcaSlicer/server/cli"
	"github.com/OrcaSlicer/OrcaSlicer/server/resolve"
)

type Config struct {
	LocalRun              bool
	SurfaceManifest       string
	ArtifactQualification string
	NativeHealth          *engineHealth
	SourceURL             string
	SourceArchive         string
	DataDir               string
	Listen                string
	Tool                  string
	Resources             string
	SupportFinsNode       string
	SupportFinsCLI        string
	SupportFinsElectron   bool
	JobRoot               string
	StaticDir             string
	BasePath              string
	MaxJobs               int
	JobTimeout            time.Duration
	JobTTL                time.Duration
	MaxUploadSize         int64
	UploadMinRate         int64
	SubmitRate            float64
	SubmitBurst           int
	MaxClientJobs         int
	MaxQueue              int
	BearerToken           string
	DiskQuota             int64
	PrintArchiveQuota     int64
	RequestLog            bool
	Metrics               bool
	TrustedProxies        []netip.Prefix
	AllowedHosts          []string
	PrinterNetwork        string
	PrinterHosts          []string
	ReleaseFeed           string
	ReleaseToken          string
	ShareDir              string
	PrinterStore          *printerStore
	Options               *cachedResponse
	Engine                EngineBuild
	SettingsFile          string
	CustomEngine          bool
	SliceThreads          int
	LowMemory             bool
	JobMemoryMB           int
	StageCacheMB          int
	LiveEngines           int
	LiveMemoryMB          int
	ResultCacheMB         int
	UploadCacheMB         int
	MaxSavedJobs          int
	PrinterDiscovery      bool
	DiscoverySubnets      []netip.Prefix
	BackgroundPrinters    bool
	WarmCameras           bool
	PrinterTimeout        time.Duration
	CameraTimeout         time.Duration
	Pins                  map[string]string
	Live                  *liveSettings
}

func env(key, def string) string {
	if v, ok := os.LookupEnv(key); ok {
		return v
	}
	return def
}

func envInt(key string, def int) int {
	if v, err := strconv.Atoi(env(key, "")); err == nil {
		return v
	}
	return def
}

func envDuration(key string, def time.Duration) time.Duration {
	if v, err := time.ParseDuration(env(key, "")); err == nil {
		return v
	}
	return def
}

func envBool(key string) bool { return envSwitch(key, false) }

func envSwitch(key string, def bool) bool {
	if v, err := strconv.ParseBool(env(key, "")); err == nil {
		return v
	}
	return def
}

func parseHosts(list []string) ([]string, error) {
	hosts := []string{}
	for _, entry := range list {
		if strings.TrimSpace(entry) == "" {
			continue
		}
		host, err := parseAllowedHost(entry)
		if err != nil {
			return nil, err
		}
		hosts = append(hosts, host)
	}
	return hosts, nil
}

func parsePrefixes(list []string) ([]netip.Prefix, error) {
	prefixes := []netip.Prefix{}
	for _, entry := range list {
		entry = strings.TrimSpace(entry)
		if entry == "" {
			continue
		}
		if ip, err := netip.ParseAddr(entry); err == nil {
			prefixes = append(prefixes, netip.PrefixFrom(ip.Unmap(), ip.Unmap().BitLen()))
			continue
		}
		prefix, err := netip.ParsePrefix(entry)
		if err != nil {
			return nil, fmt.Errorf("invalid address range %q", entry)
		}
		prefixes = append(prefixes, prefix)
	}
	return prefixes, nil
}

func defaultJobTimeout() time.Duration {
	if desktopRun() {
		return 0
	}
	return 15 * time.Minute
}

func desktopRun() bool { return os.Getenv("ORCA_DESKTOP_READY_NONCE") != "" }

func parseConfig(flags *flag.FlagSet, args []string) Config {
	var c Config
	flags.StringVar(&c.SurfaceManifest, "surface-manifest", env("ORCA_WEB_SURFACE_MANIFEST", env("ORCA_WEB_ARTIFACT_MANIFEST", "")), "native identity manifest")
	flags.StringVar(&c.ArtifactQualification, "artifact-qualification", env("ORCA_WEB_ARTIFACT_QUALIFICATION", ""), "exact native reference qualification ready record")
	flags.StringVar(&c.SourceArchive, "source-archive", env("ORCA_WEB_SOURCE_ARCHIVE", ""), "mounted Corresponding Source archive matching build metadata (ORCA_WEB_SOURCE_ARCHIVE)")
	flags.StringVar(&c.SourceURL, "source-url", env("ORCA_WEB_SOURCE_URL", ""), "Corresponding Source repository URL or exact URL containing {revision} (ORCA_WEB_SOURCE_URL)")
	flags.StringVar(&c.DataDir, "data-dir", env("ORCA_WEB_DATA_DIR", "data"), "persistent user preset directory (ORCA_WEB_DATA_DIR)")
	flags.StringVar(&c.Listen, "listen", env("ORCA_WEB_LISTEN", "127.0.0.1:8780"), "listen address (ORCA_WEB_LISTEN)")
	flags.StringVar(&c.Tool, "tool", env("ORCA_WEB_TOOL", "build-nogui/tests/fff_print/nonplanar_slice_tool"), "nonplanar_slice_tool path (ORCA_WEB_TOOL)")
	flags.StringVar(&c.Resources, "resources", env("ORCA_WEB_RESOURCES", "resources"), "resources directory holding profiles/ and nonplanar/ (ORCA_WEB_RESOURCES)")
	flags.StringVar(&c.SupportFinsNode, "support-fins-node", env("ORCA_WEB_SUPPORT_FINS_NODE", ""), "Node 20.10+ or Electron executable for Support Fins (ORCA_WEB_SUPPORT_FINS_NODE)")
	flags.StringVar(&c.SupportFinsCLI, "support-fins-cli", env("ORCA_WEB_SUPPORT_FINS_CLI", ""), "bundled Support Fins CLI path (ORCA_WEB_SUPPORT_FINS_CLI)")
	flags.BoolVar(&c.SupportFinsElectron, "support-fins-electron", envBool("ORCA_WEB_SUPPORT_FINS_ELECTRON"), "use Electron's Node-compatible runtime without a process address-space cap")
	flags.StringVar(&c.JobRoot, "job-root", env("ORCA_WEB_JOB_ROOT", filepath.Join(os.TempDir(), "orca-webapp-jobs")), "scratch directory for job files (ORCA_WEB_JOB_ROOT)")
	flags.StringVar(&c.StaticDir, "static", env("ORCA_WEB_STATIC", "web/dist"), "static front end to serve at / when it exists (ORCA_WEB_STATIC)")
	flags.StringVar(&c.BasePath, "base-path", env("ORCA_WEB_BASE_PATH", ""), "path prefix a reverse proxy forwards without stripping, such as /slicer; requests without it are still served (ORCA_WEB_BASE_PATH)")
	flags.IntVar(&c.MaxJobs, "max-jobs", envInt("ORCA_WEB_MAX_JOBS", 2), "slices running at once; more jobs queue (ORCA_WEB_MAX_JOBS)")
	flags.DurationVar(&c.JobTimeout, "job-timeout", envDuration("ORCA_WEB_JOB_TIMEOUT", defaultJobTimeout()), "wall-clock limit of one slice; 0 disables (ORCA_WEB_JOB_TIMEOUT)")
	flags.DurationVar(&c.JobTTL, "job-ttl", envDuration("ORCA_WEB_JOB_TTL", 2*time.Hour), "finished job retention; 0 disables automatic expiry (ORCA_WEB_JOB_TTL)")
	flags.Int64Var(&c.MaxUploadSize, "max-upload", int64(envInt("ORCA_WEB_MAX_UPLOAD_MB", 512))<<20, "largest accepted upload in bytes (ORCA_WEB_MAX_UPLOAD_MB in MB)")
	flags.Int64Var(&c.UploadMinRate, "upload-min-rate", int64(envInt("ORCA_WEB_UPLOAD_MIN_RATE", 4096)), "minimum upload bytes per second after a 60-second grace (ORCA_WEB_UPLOAD_MIN_RATE)")
	rate, _ := strconv.ParseFloat(env("ORCA_WEB_SUBMIT_RATE", "0"), 64)
	flags.Float64Var(&c.SubmitRate, "submit-rate", rate, "job submission tokens per second per IP; 0 disables (ORCA_WEB_SUBMIT_RATE)")
	flags.IntVar(&c.SubmitBurst, "submit-burst", envInt("ORCA_WEB_SUBMIT_BURST", 1), "submission bucket capacity (ORCA_WEB_SUBMIT_BURST)")
	flags.IntVar(&c.MaxClientJobs, "max-client-jobs", envInt("ORCA_WEB_MAX_CLIENT_JOBS", 0), "active jobs per IP; 0 disables (ORCA_WEB_MAX_CLIENT_JOBS)")
	flags.IntVar(&c.MaxQueue, "max-queue", envInt("ORCA_WEB_MAX_QUEUE", 64), "waiting jobs; -1 unlimited, 0 no waiting (ORCA_WEB_MAX_QUEUE)")
	flags.StringVar(&c.BearerToken, "bearer-token", env("ORCA_WEB_BEARER_TOKEN", ""), "bootstrap admin bearer token (ORCA_WEB_BEARER_TOKEN)")
	quota, _ := strconv.ParseInt(env("ORCA_WEB_DISK_QUOTA", "0"), 10, 64)
	flags.Int64Var(&c.DiskQuota, "disk-quota", quota, "job directory quota in bytes; 0 disables (ORCA_WEB_DISK_QUOTA)")
	archive, err := strconv.ParseInt(env("ORCA_WEB_PRINT_ARCHIVE_QUOTA", strconv.FormatInt(10<<30, 10)), 10, 64)
	if err != nil {
		archive = 10 << 30
	}
	flags.Int64Var(&c.PrintArchiveQuota, "print-archive-quota", archive, "bytes of sent prints kept for reprinting, oldest dropped first; 0 keeps all (ORCA_WEB_PRINT_ARCHIVE_QUOTA)")
	flags.BoolVar(&c.RequestLog, "request-log", envBool("ORCA_WEB_REQUEST_LOG"), "JSON request logging (ORCA_WEB_REQUEST_LOG)")
	flags.BoolVar(&c.Metrics, "metrics", envBool("ORCA_WEB_METRICS"), "expose GET /metrics (ORCA_WEB_METRICS)")
	flags.StringVar(&c.PrinterNetwork, "printer-network", env("ORCA_WEB_PRINTER_NETWORK", "lan"), "where printers may live, for printer connections and Send: lan (private IPv4/IPv6 ranges), localhost, CIDRs and host names, or off (ORCA_WEB_PRINTER_NETWORK)")
	flags.StringVar(&c.ReleaseFeed, "release-feed", env("ORCA_WEB_RELEASE_FEED", "stable"), "update notices channel: stable, dev, off, or GitHub owner/repo (ORCA_WEB_RELEASE_FEED)")
	flags.StringVar(&c.ReleaseToken, "release-token", env("ORCA_WEB_RELEASE_TOKEN", ""), "token for a private -release-feed, sent only to GitHub's API (ORCA_WEB_RELEASE_TOKEN)")
	flags.BoolVar(&c.CustomEngine, "custom-engine", envBool("ORCA_WEB_CUSTOM_ENGINE"), "run an engine that isn't the one in the manifest; its slices aren't qualified (ORCA_WEB_CUSTOM_ENGINE)")
	flags.StringVar(&c.SettingsFile, "settings-file", env("ORCA_WEB_SETTINGS", ""), "settings saved from the app; empty keeps settings.json in the data directory (ORCA_WEB_SETTINGS)")
	flags.IntVar(&c.SliceThreads, "slice-threads", envInt("ORCA_WEB_SLICE_THREADS", 0), "CPU threads one slice may use; 0 uses them all (ORCA_WEB_SLICE_THREADS)")
	flags.BoolVar(&c.LowMemory, "low-memory", envBool("ORCA_WEB_LOW_MEMORY"), "slice with less memory, more slowly (ORCA_WEB_LOW_MEMORY)")
	flags.IntVar(&c.MaxSavedJobs, "max-saved-jobs", envInt("ORCA_WEB_MAX_SAVED_JOBS", 0), "finished jobs to keep; 0 keeps them until they expire (ORCA_WEB_MAX_SAVED_JOBS)")
	flags.IntVar(&c.UploadCacheMB, "upload-cache-mb", envInt("ORCA_WEB_UPLOAD_CACHE_MB", 8192), "uploaded model cache in MB (ORCA_WEB_UPLOAD_CACHE_MB)")
	flags.BoolVar(&c.PrinterDiscovery, "printer-discovery", envSwitch("ORCA_WEB_PRINTER_DISCOVERY", true), "search the network for printers when asked (ORCA_WEB_PRINTER_DISCOVERY)")
	subnets := flags.String("discovery-subnets", env("ORCA_WEB_DISCOVERY_SUBNETS", ""), "comma-separated subnets printer discovery also searches (ORCA_WEB_DISCOVERY_SUBNETS)")
	flags.BoolVar(&c.BackgroundPrinters, "background-printers", envSwitch("ORCA_WEB_BACKGROUND_PRINTERS", true), "stay connected to printers while no page is open (ORCA_WEB_BACKGROUND_PRINTERS)")
	flags.BoolVar(&c.WarmCameras, "warm-cameras", envSwitch("ORCA_WEB_WARM_CAMERAS", true), "keep printer cameras streaming while nobody watches (ORCA_WEB_WARM_CAMERAS)")
	flags.DurationVar(&c.PrinterTimeout, "printer-timeout", envDuration("ORCA_WEB_PRINTER_TIMEOUT", 5*time.Second), "how long to wait for a printer to accept a connection (ORCA_WEB_PRINTER_TIMEOUT)")
	flags.DurationVar(&c.CameraTimeout, "camera-timeout", envDuration("ORCA_WEB_CAMERA_TIMEOUT", 30*time.Second), "how long to wait for a camera picture (ORCA_WEB_CAMERA_TIMEOUT)")
	flags.StringVar(&c.ShareDir, "share-dir", env("ORCA_WEB_SHARE_DIR", ""), "server folder the browser may open files from and save files to; empty disables (ORCA_WEB_SHARE_DIR)")
	c.StageCacheMB = envInt("PANCAKE_STAGE_CACHE_MAX_MB", 1024)
	c.LiveEngines = envInt("ORCA_WEB_LIVE_ENGINES", 2)
	c.LiveMemoryMB = envInt("ORCA_WEB_LIVE_MEMORY_MB", 4096)
	c.ResultCacheMB = int((int64(envInt("ORCA_WEB_RESULT_CACHE_BYTES", 512<<20)) + 1<<20 - 1) >> 20)
	c.JobMemoryMB = envInt("ORCA_WEB_JOB_MEMORY_MB", 0)
	proxies := flags.String("trusted-proxies", env("ORCA_WEB_TRUSTED_PROXIES", ""), "comma-separated trusted proxy CIDRs (ORCA_WEB_TRUSTED_PROXIES)")
	allowedHosts := flags.String("allowed-hosts", env("ORCA_WEB_ALLOWED_HOSTS", ""), "comma-separated host names accepted in Host and Origin headers (ORCA_WEB_ALLOWED_HOSTS)")
	if err := flags.Parse(args); err != nil {
		log.Fatal(err)
	}
	if err := validateSourceURL(c.SourceURL); err != nil {
		log.Fatal(err)
	}
	if c.SubmitRate < 0 || math.IsNaN(c.SubmitRate) || math.IsInf(c.SubmitRate, 0) || c.SubmitBurst < 1 || c.MaxClientJobs < 0 || c.MaxQueue < -1 || c.DiskQuota < 0 || c.PrintArchiveQuota < 0 {
		log.Fatal("invalid public deployment limits")
	}
	if c.TrustedProxies, err = parsePrefixes(strings.Split(*proxies, ",")); err != nil {
		log.Fatal(err)
	}
	if c.DiscoverySubnets, err = parsePrefixes(strings.Split(*subnets, ",")); err != nil {
		log.Fatal(err)
	}
	if c.AllowedHosts, err = parseHosts(strings.Split(*allowedHosts, ",")); err != nil {
		log.Fatal(err)
	}
	if c.JobMemoryMB != 0 && (c.JobMemoryMB < 64 || c.JobMemoryMB > 1<<30) {
		log.Fatal("invalid ORCA_WEB_JOB_MEMORY_MB")
	}
	if c.SliceThreads < 0 || c.MaxSavedJobs < 0 || c.UploadCacheMB < 0 || c.PrinterTimeout <= 0 || c.CameraTimeout <= 0 {
		log.Fatal("slice-threads, max-saved-jobs and upload-cache-mb must be nonnegative; printer-timeout and camera-timeout must be positive")
	}
	c.Pins = settingPins(flags)
	if c.MaxJobs < 1 {
		log.Fatal("max-jobs must be positive")
	}
	if c.JobTimeout < 0 || c.JobTTL < 0 || c.MaxUploadSize <= 0 || c.UploadMinRate <= 0 {
		log.Fatal("max-upload and upload-min-rate must be positive; job-timeout and job-ttl must be nonnegative")
	}
	if c.SourceArchive != "" {
		if abs, err := filepath.Abs(c.SourceArchive); err == nil {
			c.SourceArchive = abs
		}
	}
	if c.SettingsFile == "" {
		c.SettingsFile = filepath.Join(c.DataDir, "settings.json")
	}
	for _, p := range []*string{&c.SettingsFile, &c.Tool, &c.Resources, &c.JobRoot, &c.StaticDir, &c.DataDir} {
		if abs, err := filepath.Abs(*p); err == nil {
			*p = abs
		}
	}
	for _, p := range []*string{&c.SupportFinsNode, &c.SupportFinsCLI, &c.ShareDir} {
		if *p != "" {
			if abs, err := filepath.Abs(*p); err == nil {
				*p = abs
			}
		}
	}
	return c
}

func startService(cfg *Config) (*JobManager, *resolve.Catalog, error) {
	tokens, err := newTokenStore(cfg.DataDir)
	if err != nil {
		return nil, nil, err
	}
	if !cfg.LocalRun {
		if err := openSettings(cfg); err != nil {
			return nil, nil, err
		}
	}
	live := cfg.live()
	if cfg.BearerToken != "" && len(strings.TrimSpace(cfg.BearerToken)) < 20 {
		log.Printf("WARNING: ORCA_WEB_BEARER_TOKEN is shorter than 20 characters; use a long random value")
	}
	if len(live.TrustedProxies) > 0 && cfg.BearerToken == "" && !tokens.required() {
		log.Printf("WARNING: trusted proxies are set without an access token; anyone the proxy lets through can use this service")
	}
	if st, err := os.Stat(filepath.Join(cfg.Resources, "profiles")); err != nil || !st.IsDir() {
		return nil, nil, fmt.Errorf("no profiles directory under %s", cfg.Resources)
	}
	hosts, err := live.printerPolicy(cfg.Listen)
	if err != nil {
		return nil, nil, err
	}
	if hosts != nil || cfg.Live != nil {
		if cfg.PrinterStore, err = loadPrinterStore(filepath.Join(cfg.DataDir, "printers"), cfg.Resources, hosts); err != nil {
			if hosts != nil {
				return nil, nil, err
			}
			log.Printf("printer connections: %v", err)
		} else {
			cfg.PrinterStore.archiveQuota = cfg.PrintArchiveQuota
		}
	}
	if hosts != nil {
		log.Printf("printer connections: %d saved; printers may live at %s", len(cfg.PrinterStore.printers), hosts)
		if cfg.BearerToken == "" {
			if !tokens.required() {
				log.Printf("WARNING: printer connections are on without a bearer token; anyone who can reach this service can add printers and start prints")
			}
		}
	}
	var catalog *resolve.Catalog
	catalogLoaded := make(chan error, 1)
	go func(dir string) {
		var err error
		catalog, err = loadCatalog(dir)
		catalogLoaded <- err
	}(filepath.Join(cfg.Resources, "catalog"))
	if err := checkEngineBuild(cfg, func(c *Config) (err error) {
		if c.Options, err = loadOptions(c); err != nil {
			return err
		}
		if err = checkMethodModes(c.Options); err != nil {
			return err
		}
		return configureResolve(c.Options.plain)
	}); err != nil {
		return nil, nil, err
	}
	if err := <-catalogLoaded; err != nil {
		return nil, nil, err
	}
	if err := checkStarters(catalog); err != nil {
		return nil, nil, err
	}
	log.Printf("catalog %s: %d printers, %d prints, %d filaments", catalog.Version, len(catalog.Printers), len(catalog.Prints), len(catalog.Filaments))
	jobs, err := NewJobManager(*cfg)
	if err != nil {
		return nil, nil, err
	}
	return jobs, catalog, nil
}

func main() {
	args := os.Args[1:]
	if len(args) > 0 && args[0] != "serve" && cli.Starts(args[0]) {
		os.Exit(runCLI(args))
	}
	if len(args) > 0 && args[0] == "serve" {
		args = args[1:]
	}
	log.SetOutput(io.MultiWriter(os.Stderr, serverLog))
	cfg := parseConfig(flag.CommandLine, args)
	if cfg.SourceURL == "" && cfg.SourceArchive == "" {
		log.Printf("WARNING: no Corresponding Source offer configured; operator must set ORCA_WEB_SOURCE_URL or ORCA_WEB_SOURCE_ARCHIVE (AGPL-3.0 section 13)")
	}
	if cfg.SourceArchive != "" {
		if file, err := openSourceArchive(cfg); err != nil {
			log.Printf("WARNING: Corresponding Source archive rejected: %v (AGPL-3.0 section 13)", err)
		} else {
			file.Close()
		}
	}
	listener, err := net.Listen("tcp", cfg.Listen)
	if err != nil {
		log.Fatal(err)
	}
	if cfg.ShareDir != "" {
		if st, err := os.Stat(cfg.ShareDir); err != nil || !st.IsDir() {
			log.Fatalf("shared folder %s is not a directory", cfg.ShareDir)
		}
		log.Printf("shared folder: %s", cfg.ShareDir)
	}
	jobs, catalog, err := startService(&cfg)
	if err != nil {
		log.Fatal(err)
	}
	go recheckEngine(cfg, jobs.cfg.NativeHealth)
	handler, closePrinters := NewServer(cfg, jobs, catalog)
	srv := &http.Server{Addr: cfg.Listen, Handler: handler, ReadHeaderTimeout: 10 * time.Second, ReadTimeout: 10 * time.Second, MaxHeaderBytes: 2 << 20}

	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()
	if os.Getenv("ORCA_DESKTOP_PARENT_PIPE") != "" {
		go func() {
			io.Copy(io.Discard, os.Stdin)
			stop()
		}()
	}
	shutdownDone := make(chan struct{})
	go func() {
		defer close(shutdownDone)
		<-ctx.Done()
		closeLiveStreams()
		jobs.Shutdown()
		shutdownCtx, cancel := context.WithTimeout(context.Background(), 5*time.Second)
		defer cancel()
		closePrinters(shutdownCtx)
		if err := srv.Shutdown(shutdownCtx); err != nil {
			log.Printf("HTTP shutdown: %v", err)
			srv.Close()
		}
		jobs.Cleanup()
	}()
	log.Printf("listening on %s (tool %s, resources %s, jobs %s, %d at once)", cfg.Listen, cfg.Tool, cfg.Resources, cfg.JobRoot, cfg.live().MaxJobs)
	if err := srv.Serve(listener); err != nil && !errors.Is(err, http.ErrServerClosed) {
		log.Fatal(err)
	}
	<-shutdownDone
}
