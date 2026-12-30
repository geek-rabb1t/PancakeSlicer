package main

import (
	"context"
	"encoding/base64"
	"encoding/json"
	"errors"
	"fmt"
	"io"
	"net"
	"net/http"
	"net/url"
	"os"
	"slices"
	"strings"
	"time"
)

type cameraSDP struct {
	Type string `json:"type"`
	SDP  string `json:"sdp"`
}

type crealityCameraStatus struct {
	Video      *int     `json:"video"`
	WebRTC     *int     `json:"webrtcSupport"`
	Features   []string `json:"features"`
	VideoToken string   `json:"videoToken"`
}

func (s crealityCameraStatus) available() bool {
	return s.Video != nil && *s.Video == 1 && s.WebRTC != nil && *s.WebRTC == 1
}

func (ws *crealityWS) readCameraStatus(withToken bool) (crealityCameraStatus, error) {
	var status crealityCameraStatus
	if err := ws.sendJSON(map[string]any{"method": "get", "params": map[string]int{"ReqPrinterPara": 1}}); err != nil {
		return status, err
	}
	tokenRequested := false
	for {
		raw, err := ws.readMessage()
		if err != nil {
			if tokenRequested && errors.Is(err, os.ErrDeadlineExceeded) {
				return status, nil
			}
			return status, err
		}
		var report crealityCameraStatus
		if decodeLoose(raw, &report) != nil {
			continue
		}
		if report.Video != nil {
			status.Video = report.Video
		}
		if report.WebRTC != nil {
			status.WebRTC = report.WebRTC
		}
		if report.Features != nil {
			status.Features = report.Features
		}
		if report.VideoToken != "" {
			status.VideoToken = strings.TrimSpace(report.VideoToken)
		}
		if status.Video != nil && *status.Video == 0 || status.WebRTC != nil && *status.WebRTC == 0 {
			return status, nil
		}
		if !status.available() {
			continue
		}
		if !withToken || status.Features != nil && (!slices.Contains(status.Features, "videoInfo.videoEncryption") || status.VideoToken != "") {
			return status, nil
		}
		if !tokenRequested {
			if err := ws.sendJSON(map[string]any{"method": "get", "params": map[string]int{"getToken": 1}}); err != nil {
				return status, err
			}
			tokenRequested = true
			ws.conn.SetReadDeadline(time.Now().Add(2 * time.Second))
		}
	}
}

func (crealityDriver) cameras(ctx context.Context, p *PrinterConfig) (cameraList, error) {
	ws, err := dialCrealityWS(ctx, p)
	if err != nil {
		return nil, err
	}
	defer ws.close()
	ws.conn.SetReadDeadline(time.Now().Add(4 * time.Second))
	status, err := ws.readCameraStatus(false)
	if err != nil {
		return nil, errCamerasUnreported
	}
	list := cameraList{}
	if status.available() {
		list.add(p, "Chamber camera", "webrtc", "")
	}
	return list, nil
}

func (s *Server) printerCameraOffer(w http.ResponseWriter, r *http.Request) {
	p := s.sends.printer(r.PathValue("printer"))
	if p == nil {
		s.noPrinter(w, r.PathValue("printer"), "printer_doesnt_have_network")
		return
	}
	if p.Kind != "creality" || r.PathValue("camera") != "0" {
		fail(w, http.StatusNotFound, "no_camera_set_up")
		return
	}
	var offer cameraSDP
	if err := json.NewDecoder(http.MaxBytesReader(w, r.Body, 64<<10)).Decode(&offer); err != nil || offer.Type != "offer" || !strings.HasPrefix(offer.SDP, "v=0\r\n") {
		fail(w, http.StatusBadRequest, "camera_webrtc_invalid")
		return
	}
	if ok, retry := s.sends.allowBurst("device "+s.clientIP(r), deviceBurst, deviceRate); !ok {
		w.Header().Set("Retry-After", fmt.Sprint(min(retry, 86400)))
		fail(w, http.StatusTooManyRequests, "slow_down_too_many")
		return
	}
	ctx, cancel := context.WithTimeout(r.Context(), 12*time.Second)
	defer cancel()
	answer, err := crealityCameraAnswer(ctx, p, offer)
	if errors.Is(err, errCrealityCameraUnavailable) {
		fail(w, http.StatusNotFound, "no_camera_set_up")
		return
	}
	if err != nil {
		switch ctx.Err() {
		case context.DeadlineExceeded:
			fail(w, http.StatusGatewayTimeout, "camera_webrtc_unavailable", "The printer didn't provide a video session in time.")
		case context.Canceled:
		default:
			fail(w, http.StatusBadGateway, "camera_webrtc_unavailable", err.Error())
		}
		return
	}
	w.Header().Set("Cache-Control", "no-store")
	writeJSON(w, http.StatusOK, answer)
}

var errCrealityCameraUnavailable = errors.New("no camera")

func crealityCameraAnswer(ctx context.Context, p *PrinterConfig, offer cameraSDP) (cameraSDP, error) {
	ws, err := dialCrealityWS(ctx, p)
	if err != nil {
		return cameraSDP{}, err
	}
	defer ws.close()
	status, err := ws.readCameraStatus(true)
	if err != nil {
		return cameraSDP{}, errors.New("The printer didn't provide a video session.")
	}
	if !status.available() {
		return cameraSDP{}, errCrealityCameraUnavailable
	}
	encrypted := slices.Contains(status.Features, "videoInfo.videoEncryption")
	if encrypted && status.VideoToken == "" {
		return cameraSDP{}, errors.New("The printer encrypts its camera but didn't send a video token.")
	}
	if encrypted || status.VideoToken != "" {
		return crealityCameraSignal(ctx, p, "80", status.VideoToken, offer)
	}
	return crealityCameraSignal(ctx, p, "8000", "", offer)
}

func crealityCameraSignal(ctx context.Context, p *PrinterConfig, port, token string, offer cameraSDP) (cameraSDP, error) {
	target := &url.URL{Scheme: "http", Host: net.JoinHostPort(p.Host, port), Path: "/call/webrtc_local"}
	client, err := hostClient(ctx, p, target)
	if err != nil {
		return cameraSDP{}, err
	}
	payload, err := json.Marshal(struct {
		cameraSDP
		Token string `json:"token,omitempty"`
	}{offer, token})
	if err != nil {
		return cameraSDP{}, err
	}
	encoded := base64.StdEncoding.EncodeToString(payload)
	req, err := http.NewRequestWithContext(ctx, http.MethodPost, target.String(), strings.NewReader(encoded))
	if err != nil {
		return cameraSDP{}, err
	}
	req.Header.Set("Content-Type", "plain/text")
	resp, err := client.Do(req)
	if err != nil {
		return cameraSDP{}, errors.New("Couldn't reach the printer's camera service.")
	}
	defer resp.Body.Close()
	if resp.StatusCode != http.StatusOK {
		return cameraSDP{}, fmt.Errorf("The printer's camera service returned HTTP %d.", resp.StatusCode)
	}
	const limit = 128 << 10
	wire, err := io.ReadAll(io.LimitReader(resp.Body, limit+1))
	if err != nil || len(wire) > limit {
		return cameraSDP{}, errors.New("Couldn't read the printer's camera answer.")
	}
	decoded, err := base64.StdEncoding.DecodeString(strings.TrimSpace(string(wire)))
	var answer cameraSDP
	if err != nil || json.Unmarshal(decoded, &answer) != nil || answer.Type != "answer" || !strings.HasPrefix(answer.SDP, "v=0\r\n") {
		return cameraSDP{}, errors.New("The printer's camera sent an answer this server can't read.")
	}
	return answer, nil
}
