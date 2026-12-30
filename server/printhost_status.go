package main

import (
	"bytes"
	"context"
	"encoding/json"
	"errors"
	"fmt"
	"io"
	"net/http"
	"net/url"
	"time"
)

type PrinterMessage struct {
	Code    string `json:"code"`
	Message string `json:"message,omitempty"`
}

type PrinterStatus struct {
	NozzleTemps    []NozzleTemp       `json:"nozzle_temps,omitempty"`
	Job            *deviceJob         `json:"job,omitempty"`
	StartedAt      *time.Time         `json:"started_at,omitempty"`
	SpeedMode      *int               `json:"speed_mode,omitempty"`
	SpeedPercent   *int               `json:"speed_percent,omitempty"`
	FlowPercent    *int               `json:"flow_percent,omitempty"`
	ZOffset        *int               `json:"z_offset,omitempty"`
	Macros         []string           `json:"macros,omitempty"`
	Light          *bool              `json:"light,omitempty"`
	Messages       []PrinterMessage   `json:"messages,omitempty"`
	ErrorCode      int                `json:"error_code,omitempty"`
	Options        map[string]bool    `json:"options,omitempty"`
	Printer        string             `json:"printer"`
	Link           LinkState          `json:"link"`
	Online         bool               `json:"online"`
	State          string             `json:"state"`
	Detail         string             `json:"detail,omitempty"`
	File           string             `json:"file,omitempty"`
	Progress       *float64           `json:"progress,omitempty"`
	Elapsed        *int               `json:"elapsed_s,omitempty"`
	FileEstimate   *int               `json:"file_estimate_s,omitempty"`
	SlicerEstimate *int               `json:"slicer_estimate_s,omitempty"`
	Remaining      *int               `json:"remaining_s,omitempty"`
	Layer          *int               `json:"layer,omitempty"`
	Layers         *int               `json:"layers,omitempty"`
	Nozzle         *Temp              `json:"nozzle,omitempty"`
	Bed            *Temp              `json:"bed,omitempty"`
	Chamber        *Temp              `json:"chamber,omitempty"`
	Nozzles        []NozzleStatus     `json:"nozzles,omitempty"`
	Fans           map[string]float64 `json:"fans,omitempty"`
	Controls       *BambuControls     `json:"controls,omitempty"`
	Trays          []AMSTray          `json:"trays,omitempty"`
	AMS            []AMSUnit          `json:"ams_units,omitempty"`
	AMSSettings    *AMSSettings       `json:"ams_settings,omitempty"`
	CFSSlots       int                `json:"cfs_slots,omitempty"`
	QidiPrinter    bool               `json:"qidi_printer,omitempty"`
	ExternalChange bool               `json:"external_change,omitempty"`
	QidiBox        bool               `json:"qidi_box_connected,omitempty"`
	Objects        []PrintObject      `json:"objects,omitempty"`
	SkippedObjects []string           `json:"skipped_objects,omitempty"`
	CurrentObject  string             `json:"current_object,omitempty"`
	At             time.Time          `json:"at"`
	cannotSkip     bool
	bambuNew       bool
	bambuNewAMS    bool
	failureLevel   string
	subtask        string
}

type Temp struct {
	Actual float64 `json:"actual"`
	Target float64 `json:"target"`
}

func ptr[T any](v T) *T { return &v }

func httpSession(ctx context.Context, p *PrinterConfig, secret string) (*hostSession, *url.URL, error) {
	base, _ := url.Parse(p.URL)
	client, err := hostClient(ctx, p, base)
	if err != nil {
		return nil, nil, err
	}
	return &hostSession{client: client, printer: p, secret: secret}, base, nil
}

func (h *hostSession) call(ctx context.Context, method, target string, body []byte, out any) (int, error) {
	for attempt := 0; ; attempt++ {
		var reader io.Reader
		if body != nil {
			reader = bytes.NewReader(body)
		}
		req, err := http.NewRequestWithContext(ctx, method, target, reader)
		if err != nil {
			return 0, err
		}
		if body != nil {
			req.Header.Set("Content-Type", "application/json")
		}
		resp, err := h.do(req)
		if err != nil {
			return 0, err
		}
		raw, _ := io.ReadAll(io.LimitReader(resp.Body, 1<<20))
		resp.Body.Close()
		if resp.StatusCode == 401 && h.printer.Auth == "digest" && attempt == 0 {
			if h.digest = parseDigest(resp.Header.Get("WWW-Authenticate")); h.digest != nil {
				continue
			}
		}
		switch {
		case resp.StatusCode == 401 || resp.StatusCode == 403:
			return resp.StatusCode, credentialsRejected(h.printer)
		case resp.StatusCode < 200 || resp.StatusCode > 299:
			return resp.StatusCode, fmt.Errorf("The printer returned HTTP %d%s", resp.StatusCode, jsonMessage(raw))
		}
		if out != nil && len(raw) > 0 {
			if err := decodeLoose(raw, out); err != nil {
				return resp.StatusCode, fmt.Errorf("The printer returned an unexpected response format.")
			}
		}
		return resp.StatusCode, nil
	}
}

func jsonMessage(raw []byte) string {
	var j struct {
		Error   json.RawMessage `json:"error"`
		Message string          `json:"message"`
	}
	if decodeLoose(raw, &j) != nil {
		return ""
	}
	text := j.Message
	var nested struct {
		Message string `json:"message"`
	}
	if text == "" && decodeLoose(j.Error, &nested) == nil {
		text = nested.Message
	}
	if text == "" {
		json.Unmarshal(j.Error, &text)
	}
	if len(text) > 200 {
		text = text[:200] + "..."
	}
	if text == "" {
		return ""
	}
	return ": " + text
}

func testHTTP(ctx context.Context, p *PrinterConfig, secret, path string) (*hostSession, *url.URL, PrinterTest) {
	h, base, err := httpSession(ctx, p, secret)
	if err == nil {
		err = h.preflight(ctx, base.JoinPath(path).String())
	}
	if err != nil {
		return nil, nil, hostFailure(err)
	}
	return h, base, PrinterTest{OK: true, Stage: "ok", Message: "Connected to " + p.capabilities().label}
}

func cmpOr(a, b string) string {
	if a != "" {
		return a
	}
	return b
}

func hostFailure(err error) PrinterTest {
	stage := "host"
	if errors.Is(err, errHostRefused) {
		stage = "address"
	}
	return PrinterTest{Stage: stage, Message: err.Error()}
}

func (h *hostSession) persist() {
	if t, ok := h.client.Transport.(*http.Transport); ok {
		t.DisableKeepAlives, t.MaxIdleConnsPerHost, t.IdleConnTimeout = false, 1, time.Minute
	}
}

func pollHTTP(ctx context.Context, mon *monitor, secret string, status func(context.Context, *hostSession, *url.URL) (PrinterStatus, error)) error {
	h, base, err := httpSession(ctx, mon.cfg, secret)
	if err != nil {
		return err
	}
	h.persist()
	defer h.client.CloseIdleConnections()
	return mon.poll(ctx, 10*time.Second, func(ctx context.Context) (PrinterStatus, error) { return status(ctx, h, base) })
}

func deref(v *float64) float64 {
	if v == nil {
		return 0
	}
	return *v
}
