package main

import (
	"bufio"
	"context"
	"encoding/base64"
	"encoding/json"
	"errors"
	"fmt"
	"io"
	"net"
	"net/http"
	"net/url"
	"regexp"
	"slices"
	"strconv"
	"strings"
	"time"
)

type flashforgeConsole struct {
	conn net.Conn
	r    *bufio.Reader
	stop func() bool
}

type flashforgeDriver struct{ baseDriver }

func (flashforgeDriver) capabilities() printerCapabilities {
	return printerCapabilities{label: "Flashforge (LAN)", hostType: "flashforge", output: "gcode", accessCode: true, ifs: true}
}

func (flashforgeDriver) importProfile(edit *connectionEdit, config map[string]string) {
	importHost(edit)
	edit.Serial, edit.AccessCode = strings.ToUpper(strings.TrimSpace(config["flashforge_serial_number"])), strings.TrimSpace(config["printhost_apikey"])
}

func (flashforgeDriver) address(edit *connectionEdit, sp *storedPrinter) (*url.URL, error) {
	sp.Host, sp.Serial = edit.Host, edit.Serial
	return hostAddress(edit.Host, "8899"), nil
}

func (flashforgeDriver) validate(p *PrinterConfig, _ string) error {
	if err := validateHost(p); err != nil {
		return err
	}
	if p.Serial != "" && !bambuSerial.MatchString(p.Serial) {
		return errors.New("Pop in your printer's serial number here.")
	}
	if p.URL != "" || p.TLS != "" {
		return errors.New("Flashforge printers want the Host IP field instead of a URL.")
	}
	return nil
}

func flashforgeTarget(ctx context.Context, p *PrinterConfig, port string) (string, error) {
	target, err := p.hosts.resolve(ctx, &url.URL{Scheme: "tcp", Host: net.JoinHostPort(p.Host, port)})
	if err != nil {
		var refused *hostRefusal
		if errors.As(err, &refused) {
			audit(map[string]any{"event": "printer_host_refused", "printer": p.Printer, "reason": refused.reason})
		}
		return "", err
	}
	return target.String(), nil
}

func flashforgeDial(ctx context.Context, p *PrinterConfig) (*flashforgeConsole, error) {
	target, err := flashforgeTarget(ctx, p, "8899")
	if err != nil {
		return nil, err
	}
	conn, err := printerDialer().DialContext(ctx, "tcp", target)
	if err != nil {
		return nil, netError(err, "the printer")
	}
	limitSendBuffer(conn)
	c := &flashforgeConsole{conn: conn, r: bufio.NewReader(conn), stop: context.AfterFunc(ctx, func() { conn.Close() })}
	if _, err := c.command("M601 S1", 10*time.Second); err != nil {
		c.conn.Close()
		return nil, err
	}
	return c, nil
}

func (c *flashforgeConsole) command(cmd string, timeout time.Duration) (string, error) {
	c.conn.SetDeadline(time.Now().Add(timeout))
	if _, err := io.WriteString(c.conn, "~"+cmd+"\r\n"); err != nil {
		return "", netError(err, "the printer")
	}
	var lines []string
	var total int
	for {
		raw, err := c.r.ReadSlice('\n')
		if errors.Is(err, bufio.ErrBufferFull) {
			return "", errors.New("Flashforge printer sent an unexpectedly large reply.")
		}
		if err != nil {
			return "", netError(err, "the printer")
		}
		total += len(raw)
		if total > 64<<10 || len(lines) >= 256 {
			return "", errors.New("Flashforge printer sent an unexpectedly large reply.")
		}
		line := strings.TrimSpace(string(raw))
		if strings.EqualFold(line, "ok") {
			return strings.Join(lines, "\n"), nil
		}
		if line != "" {
			lines = append(lines, line)
		}
	}
}

func (c *flashforgeConsole) close() {
	c.command("M602", 3*time.Second)
	c.stop()
	c.conn.Close()
}

var flashforgeUnsafe = regexp.MustCompile(`[^A-Za-z0-9._-]`)

func flashforgeFilename(name string) string {
	name = flashforgeUnsafe.ReplaceAllString(name, "_")
	if name == "" {
		return "print.gcode"
	}
	return name
}

func flashforgeAPI(p *PrinterConfig, secret string) bool { return p.Serial != "" && secret != "" }

func (flashforgeDriver) send(ctx context.Context, u *upload) (string, error) {
	name := flashforgeFilename(u.filename)
	if flashforgeAPI(u.printer, u.secret) {
		return sendFlashforgeAPI(ctx, u, name)
	}
	c, err := flashforgeDial(ctx, u.printer)
	if err != nil {
		return "", err
	}
	defer c.close()
	if _, err := c.command(fmt.Sprintf("M28 %d 0:/user/%s", u.size, name), 30*time.Second); err != nil {
		return "", err
	}
	c.conn.SetDeadline(time.Time{})
	if _, err := io.Copy(c.conn, progressReader{io.LimitReader(u.file, u.size), u.progress}); err != nil {
		return "", netError(err, "the printer")
	}
	if _, err := c.command("M29", 2*time.Minute); err != nil {
		return "", fmt.Errorf("Hmm, the Flashforge printer didn't confirm it saved %s: %w", name, err)
	}
	if !u.start {
		return "Uploaded " + name + " to " + u.printer.Name + ".", nil
	}
	u.starting()
	if _, err := c.command("M23 0:/user/"+name, 30*time.Second); err != nil {
		return "", fmt.Errorf("Uploaded %s, but couldn't start the print automatically: %w", name, err)
	}
	return "Uploaded " + name + " to " + u.printer.Name + " and started printing.", nil
}

func flashforgeClient(ctx context.Context, p *PrinterConfig) (*http.Client, string, error) {
	target, err := flashforgeTarget(ctx, p, "8898")
	if err != nil {
		return nil, "", err
	}
	dial := func(ctx context.Context, network, _ string) (net.Conn, error) {
		conn, err := printerDialer().DialContext(ctx, "tcp", target)
		if err == nil {
			limitSendBuffer(conn)
		}
		return conn, err
	}
	client := &http.Client{Transport: &http.Transport{Proxy: nil, DialContext: dial, ResponseHeaderTimeout: 2 * time.Minute, DisableKeepAlives: true}}
	return client, "http://" + net.JoinHostPort(p.Host, "8898"), nil
}

func flashforgeReply(resp *http.Response) error {
	_, err := flashforgeBody(resp)
	return err
}

func flashforgeBody(resp *http.Response) ([]byte, error) {
	var reply struct {
		Code    *replyCode     `json:"code"`
		Message string         `json:"message"`
		Detail  map[string]any `json:"detail"`
	}
	raw, _ := io.ReadAll(io.LimitReader(resp.Body, 64<<10))
	if resp.StatusCode < 200 || resp.StatusCode > 299 {
		return nil, fmt.Errorf("The printer returned HTTP %d.", resp.StatusCode)
	}
	if decodeLoose(raw, &reply) != nil {
		return nil, errors.New("Unreadable response from the printer.")
	}
	accepted := reply.Detail != nil || strings.EqualFold(reply.Message, "success")
	if reply.Code != nil {
		accepted = *reply.Code == 0
	}
	if !accepted {
		if strings.Contains(strings.ToLower(reply.Message), "access code") {
			return nil, &connError{"access_code", "Check code rejected — verify serial and check code in Connection settings."}
		}
		reason := "it didn't confirm it"
		if reply.Code != nil {
			reason = fmt.Sprintf("code %d", *reply.Code)
		}
		return nil, fmt.Errorf("The printer rejected that request: %s", cmpOr(reply.Message, reason))
	}
	return raw, nil
}

type flashforgeSlot struct {
	id              int
	loaded          bool
	material, color string
}

func flashforgeKey(m map[string]any, key string) any {
	if v, ok := m[key]; ok {
		return v
	}
	return m[strings.ToUpper(key[:1])+key[1:]]
}

func flashforgeInt(v any) (int, bool) {
	text, _ := scalarText(v)
	if n, ok := looseInt(text); ok {
		return int(n), true
	}
	b, err := strconv.ParseBool(strings.ToLower(text))
	return boolInt(b), err == nil
}

func flashforgeSlots(raw []byte) []flashforgeSlot {
	var reply struct {
		Detail map[string]any `json:"detail"`
	}
	if decodeLoose(raw, &reply) != nil || reply.Detail == nil {
		return nil
	}
	station, _ := flashforgeKey(reply.Detail, "matlStationInfo").(map[string]any)
	infos, _ := flashforgeKey(station, "slotInfos").([]any)
	var slots []flashforgeSlot
	for i, v := range infos {
		entry, ok := v.(map[string]any)
		if !ok {
			continue
		}
		slot := flashforgeSlot{id: i + 1}
		if id, ok := flashforgeInt(flashforgeKey(entry, "slotId")); ok {
			slot.id = id
		}
		loaded, _ := flashforgeInt(flashforgeKey(entry, "hasFilament"))
		slot.loaded = loaded != 0
		slot.material, _ = flashforgeKey(entry, "materialName").(string)
		slot.color, _ = flashforgeKey(entry, "materialColor").(string)
		slots = append(slots, slot)
	}
	return slots
}

type gcodeFilament struct {
	tool            int
	material, color string
}

func gcodeFilaments(r io.Reader) ([]gcodeFilament, error) {
	var colors, types, used []string
	sc := bufio.NewScanner(r)
	sc.Buffer(make([]byte, 64<<10), 4<<20)
	for sc.Scan() {
		line := sc.Text()
		if !strings.HasPrefix(line, "; filament") {
			continue
		}
		key, value, ok := strings.Cut(strings.TrimPrefix(line, "; "), " = ")
		if !ok {
			continue
		}
		switch {
		case key == "filament_colour" && colors == nil:
			colors = strings.Split(value, ";")
		case key == "filament_type" && types == nil:
			types = strings.Split(value, ";")
		case key == "filament used [mm]" && used == nil:
			used = strings.Split(value, ",")
		}
	}
	if err := sc.Err(); err != nil {
		return nil, err
	}
	var out []gcodeFilament
	for i, color := range colors {
		if used != nil && i >= len(used) {
			continue
		}
		if i < len(used) {
			if mm, err := strconv.ParseFloat(strings.TrimSpace(used[i]), 64); err == nil && mm <= 0 {
				continue
			}
		}
		f := gcodeFilament{tool: i, color: strings.TrimSpace(color)}
		if i < len(types) {
			f.material = strings.TrimSpace(types[i])
		}
		out = append(out, f)
	}
	return out, nil
}

func flashforgeRGB(hex string) (int, int, int) {
	hex = strings.TrimPrefix(strings.TrimSpace(hex), "#")
	if len(hex) < 6 {
		return 0, 0, 0
	}
	v, err := strconv.ParseUint(hex[:6], 16, 32)
	if err != nil {
		return 0, 0, 0
	}
	return int(v >> 16 & 0xff), int(v >> 8 & 0xff), int(v & 0xff)
}

type flashforgeMapping struct {
	ToolID            int    `json:"toolId"`
	SlotID            int    `json:"slotId"`
	MaterialName      string `json:"materialName"`
	ToolMaterialColor string `json:"toolMaterialColor"`
	SlotMaterialColor string `json:"slotMaterialColor"`
}

func flashforgeMappings(slots []flashforgeSlot, filaments []gcodeFilament, picks map[int]int, override []string) ([]flashforgeMapping, error) {
	picked := slices.ContainsFunc(filaments, func(f gcodeFilament) bool { return picks[f.tool] != 0 })
	var out []flashforgeMapping
	for _, f := range filaments {
		pick := picks[f.tool]
		anyMaterial := pick != 0 && slices.Contains(override, strconv.Itoa(f.tool+1))
		r, g, b := flashforgeRGB(f.color)
		var best *flashforgeSlot
		bestDistance := 0
		for i := range slots {
			s := &slots[i]
			if !s.loaded || s.id < 1 || s.id > 4 || pick != 0 && s.id != pick || !anyMaterial && f.material != "" && !strings.EqualFold(strings.TrimSpace(s.material), f.material) {
				continue
			}
			sr, sg, sb := flashforgeRGB(s.color)
			if d := (r-sr)*(r-sr) + (g-sg)*(g-sg) + (b-sb)*(b-sb); best == nil || d < bestDistance {
				best, bestDistance = s, d
			}
		}
		if best == nil && pick != 0 {
			return nil, fmt.Errorf("IFS slot %d needs %s loaded for filament %d.", pick, cmpOr(f.material, "filament"), f.tool+1)
		}
		if best == nil && picked {
			return nil, fmt.Errorf("No IFS slot has %s loaded for filament %d.", cmpOr(f.material, "filament"), f.tool+1)
		}
		if best == nil {
			return nil, nil
		}
		out = append(out, flashforgeMapping{ToolID: f.tool, SlotID: best.id, MaterialName: best.material, ToolMaterialColor: f.color, SlotMaterialColor: best.color})
	}
	return out, nil
}

func sendFlashforgeAPI(ctx context.Context, u *upload, name string) (string, error) {
	client, base, err := flashforgeClient(ctx, u.printer)
	if err != nil {
		return "", err
	}
	detail, _ := json.Marshal(map[string]string{"serialNumber": u.printer.Serial, "checkCode": u.secret})
	req, err := http.NewRequestWithContext(ctx, "POST", base+"/detail", strings.NewReader(string(detail)))
	if err != nil {
		return "", err
	}
	req.Header.Set("Content-Type", "application/json")
	resp, err := client.Do(req)
	if err != nil {
		return "", netError(err, "the printer")
	}
	raw, err := flashforgeBody(resp)
	resp.Body.Close()
	if err != nil {
		return "", err
	}
	station, tools, mappings := "false", "0", []byte("[]")
	slots, picks := flashforgeSlots(raw), u.options.ifsSlots
	useIFS := u.start && (u.options.flashforgeIFS == nil || *u.options.flashforgeIFS)
	if useIFS && (len(picks) > 0 || slices.ContainsFunc(slots, func(s flashforgeSlot) bool { return s.loaded })) {
		filaments, err := gcodeFilaments(io.NewSectionReader(u.file, 0, u.size))
		if len(picks) > 0 && (err != nil || len(filaments) == 0) {
			return "", errors.New("Couldn't read the print's filaments — reslice to pick IFS slots.")
		}
		mapped, err := flashforgeMappings(slots, filaments, picks, u.options.ifsOverride)
		if err != nil {
			return "", err
		}
		if len(mapped) > 0 {
			station, tools = "true", strconv.Itoa(len(mapped))
			mappings, _ = json.Marshal(mapped)
		}
	}
	req, err = multipartUpload(ctx, base+"/uploadGcode", "gcodeFile", name, u.size, progressReader{io.LimitReader(u.file, u.size), u.progress}, nil)
	if err != nil {
		return "", err
	}
	for k, v := range map[string]string{"serialNumber": u.printer.Serial, "checkCode": u.secret, "fileSize": strconv.FormatInt(u.size, 10), "printNow": strconv.FormatBool(u.start),
		"levelingBeforePrint": strconv.FormatBool(u.start && u.options.bedLeveling), "flowCalibration": "false", "firstLayerInspection": "false", "timeLapseVideo": "false", "useMatlStation": station, "gcodeToolCnt": tools, "materialMappings": base64.StdEncoding.EncodeToString(mappings)} {
		req.Header.Set(k, v)
	}
	if u.start {
		u.starting()
	}
	if resp, err = client.Do(req); err != nil {
		return "", netError(err, "the printer")
	}
	defer resp.Body.Close()
	if err := flashforgeReply(resp); err != nil {
		return "", err
	}
	if u.start {
		return "Uploaded " + name + " to " + u.printer.Name + " and started printing.", nil
	}
	return "Uploaded " + name + " to " + u.printer.Name + ".", nil
}

var (
	flashforgeTemps    = regexp.MustCompile(`(T0|B):\s*(-?[\d.]+)\s*/\s*(-?[\d.]+)`)
	flashforgeProgress = regexp.MustCompile(`SD printing byte\s+(\d+)\s*/\s*(\d+)`)
	flashforgeLayer    = regexp.MustCompile(`Layer:\s*(\d+)\s*/\s*(\d+)`)
)

func flashforgeField(text, key string) string {
	for _, line := range strings.Split(text, "\n") {
		if v, ok := strings.CutPrefix(strings.TrimSpace(line), key+":"); ok {
			return strings.TrimSpace(v)
		}
	}
	return ""
}

func statusFlashforge(c *flashforgeConsole) (PrinterStatus, error) {
	st := PrinterStatus{Online: true}
	info, err := c.command("M119", 10*time.Second)
	if err != nil {
		return st, err
	}
	machine := flashforgeField(info, "MachineStatus")
	st.Detail, st.File = machine, flashforgeField(info, "CurrentFile")
	st.State = map[string]string{"READY": "idle", "BUILDING_FROM_SD": "printing", "BUILDING": "printing", "PAUSED": "paused", "BUILDING_COMPLETED": "finished", "BUSY": "busy"}[machine]
	if st.State == "" {
		st.State = "busy"
	}
	if st.State == "printing" && flashforgeField(info, "MoveMode") == "PAUSED" {
		st.State, st.Detail = "paused", "PAUSED"
	}
	if temps, err := c.command("M105", 10*time.Second); err == nil {
		for _, m := range flashforgeTemps.FindAllStringSubmatch(temps, -1) {
			actual, _ := strconv.ParseFloat(m[2], 64)
			target, _ := strconv.ParseFloat(m[3], 64)
			if m[1] == "B" {
				st.Bed = &Temp{actual, target}
			} else {
				st.Nozzle = &Temp{actual, target}
			}
		}
	}
	if st.State == "printing" || st.State == "paused" {
		if job, err := c.command("M27", 10*time.Second); err == nil {
			if m := flashforgeProgress.FindStringSubmatch(job); m != nil {
				done, _ := strconv.ParseFloat(m[1], 64)
				total, _ := strconv.ParseFloat(m[2], 64)
				if total > 0 {
					st.Progress = ptr(done / total)
				}
			}
			if m := flashforgeLayer.FindStringSubmatch(job); m != nil {
				layer, _ := strconv.Atoi(m[1])
				layers, _ := strconv.Atoi(m[2])
				if layers > 0 && (layer < layers || st.Progress != nil && *st.Progress > 0) {
					st.Layer, st.Layers = &layer, &layers
				}
			}
		}
	}
	return st, nil
}

func (flashforgeDriver) status(ctx context.Context, mon *monitor, _ string) error {
	return mon.poll(ctx, 15*time.Second, func(ctx context.Context) (PrinterStatus, error) {
		c, err := flashforgeDial(ctx, mon.cfg)
		if err != nil {
			return PrinterStatus{}, err
		}
		defer c.close()
		return statusFlashforge(c)
	})
}

func (flashforgeDriver) test(ctx context.Context, p *PrinterConfig, secret string) PrinterTest {
	c, err := flashforgeDial(ctx, p)
	if err != nil {
		return hostFailure(err)
	}
	info, err := c.command("M115", 10*time.Second)
	c.close()
	if err != nil {
		return hostFailure(err)
	}
	model := flashforgeField(info, "Machine Type")
	if flashforgeAPI(p, secret) {
		client, base, err := flashforgeClient(ctx, p)
		if err != nil {
			return hostFailure(err)
		}
		body, _ := json.Marshal(map[string]string{"serialNumber": p.Serial, "checkCode": secret})
		req, err := http.NewRequestWithContext(ctx, "POST", base+"/detail", strings.NewReader(string(body)))
		if err != nil {
			return hostFailure(err)
		}
		req.Header.Set("Content-Type", "application/json")
		resp, err := client.Do(req)
		if err != nil {
			return hostFailure(netError(err, "the printer"))
		}
		err = flashforgeReply(resp)
		resp.Body.Close()
		if err != nil {
			return PrinterTest{Stage: "access_code", Message: err.Error()}
		}
	} else if serial := flashforgeField(info, "SN"); p.Serial != "" && serial != "" && !strings.EqualFold(serial, p.Serial) {
		return PrinterTest{Stage: "serial", Message: "Hmm, that printer reports serial number " + serial + ", not " + p.Serial + "."}
	}
	return PrinterTest{OK: true, Stage: "ok", Message: "Connected to " + cmpOr(model, "the Flashforge printer"), Model: model}
}

func (flashforgeDriver) control(ctx context.Context, _ *Server, p *PrinterConfig, _, action string) (*commandResult, error) {
	c, err := flashforgeDial(ctx, p)
	if err != nil {
		return nil, err
	}
	defer c.close()
	_, err = c.command(map[string]string{"pause": "M25", "resume": "M24", "stop": "M26"}[action], 15*time.Second)
	return nil, err
}
