package main

import (
	"context"
	"errors"
	"net"
	"net/url"
	"strings"
)

type printerDriver interface {
	capabilities() printerCapabilities
	importProfile(edit *connectionEdit, config map[string]string)
	address(edit *connectionEdit, sp *storedPrinter) (*url.URL, error)
	validate(p *PrinterConfig, resources string) error
	probe(ctx context.Context, p *PrinterConfig, u *url.URL) *url.URL
	test(ctx context.Context, p *PrinterConfig, secret string) PrinterTest
	status(ctx context.Context, mon *monitor, secret string) error
	send(ctx context.Context, u *upload) (string, error)
	control(ctx context.Context, s *Server, p *PrinterConfig, secret, action string) (*commandResult, error)
	controlDevice(ctx context.Context, s *Server, p *PrinterConfig, secret string, in bambuControlRequest, st PrinterStatus) (*commandResult, error)
	skip(ctx context.Context, s *Server, p *PrinterConfig, secret string, ids []string) (*commandResult, error)
	cameras(ctx context.Context, p *PrinterConfig) (cameraList, error)
	stream(ctx context.Context, p *PrinterConfig, camera cameraSource, emit func([]byte, bool)) error
}

type printerCapabilities struct {
	label       string
	hostType    string
	output      string
	external    bool
	needsSecret bool
	accessCode  bool
	login       bool
	noWebUI     bool
	noTelemetry bool
	pinned      bool
	keepsModel  bool
	keepsCard   bool
	bedLeveling bool
	ams         bool
	ifs         bool
	cfs         bool
	qidiBox     bool
	skipObjects bool
	limited     func(*PrinterConfig) bool
}

var printerDrivers = map[string]printerDriver{
	"bambu-lan":     bambuDriver{},
	"bambu-connect": bambuConnectDriver{},
	"moonraker":     moonrakerDriver{},
	"octoprint":     octoprintDriver{},
	"prusalink":     prusalinkDriver{},
	"duet":          duetDriver{},
	"flashforge":    flashforgeDriver{},
	"creality":      crealityDriver{},
	"elegoolink":    elegooDriver{},
	"repetier":      repetierDriver{},
}

func (p *PrinterConfig) driver() printerDriver { return printerDrivers[p.Kind] }

func (p *PrinterConfig) capabilities() printerCapabilities { return kindCapabilities(p.Kind) }

func kindCapabilities(kind string) printerCapabilities {
	if d := printerDrivers[kind]; d != nil {
		return d.capabilities()
	}
	return printerCapabilities{}
}

func connectionKinds() map[string]string {
	out := map[string]string{}
	for kind, d := range printerDrivers {
		out[kind] = d.capabilities().label
	}
	return out
}

func kindForHostType(hostType string) string {
	for kind, d := range printerDrivers {
		if hostType != "" && d.capabilities().hostType == hostType {
			return kind
		}
	}
	return ""
}

type baseDriver struct{}

func (baseDriver) importProfile(edit *connectionEdit, config map[string]string) {
	address := strings.TrimPrefix(strings.TrimPrefix(edit.URL, "http://"), "https://")
	if port := strings.TrimSpace(config["printhost_port"]); port != "" && !strings.Contains(address, ":") {
		edit.URL += ":" + port
	}
}

func (baseDriver) address(edit *connectionEdit, sp *storedPrinter) (*url.URL, error) {
	u, err := hostURL(edit.URL)
	if err != nil {
		return nil, err
	}
	sp.URL, sp.Auth, sp.Username, sp.Slug = u.String(), edit.Auth, edit.Username, ""
	return u, nil
}

func (baseDriver) validate(p *PrinterConfig, _ string) error {
	if err := validateURL(p); err != nil {
		return err
	}
	if p.Slug != "" {
		return errors.New("Printer slug is just for Repetier Server printers.")
	}
	return nil
}

func (baseDriver) probe(context.Context, *PrinterConfig, *url.URL) *url.URL { return nil }

func (baseDriver) control(context.Context, *Server, *PrinterConfig, string, string) (*commandResult, error) {
	return nil, errors.New("Pause, resume, and stop aren't hooked up for this kind of printer connection yet.")
}

func (baseDriver) controlDevice(context.Context, *Server, *PrinterConfig, string, bambuControlRequest, PrinterStatus) (*commandResult, error) {
	return nil, errors.New("Live temp and fan controls aren't available over this connection yet.")
}

func (baseDriver) skip(context.Context, *Server, *PrinterConfig, string, []string) (*commandResult, error) {
	return nil, errors.New("This printer can't skip objects.")
}

func (baseDriver) cameras(context.Context, *PrinterConfig) (cameraList, error) {
	return cameraList{}, nil
}

func (baseDriver) stream(ctx context.Context, p *PrinterConfig, camera cameraSource, emit func([]byte, bool)) error {
	err := httpCamera(ctx, p, camera.upstream, emit)
	var uerr *url.Error
	if errors.As(err, &uerr) {
		u, perr := url.Parse(uerr.URL)
		if perr != nil {
			u = &url.URL{}
		}
		uerr.URL = (&url.URL{Scheme: u.Scheme, Host: u.Host, Path: u.Path}).String()
	}
	return err
}

func validateURL(p *PrinterConfig) error {
	u, err := hostURL(p.URL)
	if err != nil {
		return err
	}
	p.URL = u.String()
	if p.TLS == "" && u.Scheme == "https" {
		p.TLS = "system"
	}
	if u.Scheme == "http" && p.TLS != "" {
		return errors.New("TLS settings only kick in for HTTPS URLs.")
	}
	if p.TLS == "bambu-ca" || p.TLS == "tofu" {
		return errors.New("TLS mode " + p.TLS + " is just for Bambu Lab printers.")
	}
	if p.Host != "" || p.Serial != "" {
		return errors.New("Host IP and serial number are just for Bambu Lab printers.")
	}
	return nil
}

func validateHost(p *PrinterConfig) error {
	if p.Host == "" || strings.ContainsAny(p.Host, "/:@ ") && net.ParseIP(p.Host) == nil {
		return errors.New("Pop in your printer's IP address or hostname for Host.")
	}
	return nil
}

func hostAddress(host, port string) *url.URL {
	return &url.URL{Scheme: "tcp", Host: net.JoinHostPort(host, port)}
}

func importHost(edit *connectionEdit) {
	host := strings.TrimSuffix(strings.TrimPrefix(strings.TrimPrefix(edit.URL, "http://"), "https://"), "/")
	if h, _, err := net.SplitHostPort(host); err == nil {
		host = h
	}
	edit.URL, edit.Key, edit.Host = "", "", host
}
