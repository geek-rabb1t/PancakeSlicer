package main

import (
	"encoding/json"
	"errors"
	"fmt"
	"net"
	"net/http"
	"net/netip"
	"net/url"
	"strconv"
	"strings"
)

func defaultSchemePort(scheme string) string {
	switch strings.ToLower(scheme) {
	case "http":
		return "80"
	case "https":
		return "443"
	default:
		return ""
	}
}

func sameHostPort(scheme, originHost, reqHost string) bool {
	oh, op := splitHost(originHost)
	rh, rp := splitHost(reqHost)
	if oh == "" || oh != rh {
		return false
	}
	def := defaultSchemePort(scheme)
	if op == "" {
		op = def
	}
	if rp == "" {
		rp = def
	}
	return op == rp
}

func parseOriginURL(origin string) (*url.URL, bool) {
	if origin == "" {
		return nil, false
	}
	u, err := url.Parse(origin)
	if err != nil || (u.Scheme != "http" && u.Scheme != "https") || u.Host == "" || u.User != nil || u.Path != "" || u.RawQuery != "" || u.Fragment != "" {
		return nil, false
	}
	return u, true
}

func originHostForAllowed(u *url.URL) string {
	h, p := splitHost(u.Host)
	if h == "" {
		return ""
	}
	if p == "" {
		p = defaultSchemePort(u.Scheme)
	}
	if p != "" {
		return net.JoinHostPort(h, p)
	}
	return h
}

func originAllowed(origin string, allowed []string) bool {
	if len(allowed) == 0 {
		return false
	}
	u, ok := parseOriginURL(origin)
	if !ok {
		return false
	}
	return allowedHost(originHostForAllowed(u), allowed)
}

func (s *Server) sameOrigin(r *http.Request) bool {
	return sameOrigin(r, s.cfg.live().AllowedHosts)
}

func sameOrigin(r *http.Request, allowed []string) bool {
	origin := r.Header.Get("Origin")
	switch r.Header.Get("Sec-Fetch-Site") {
	case "same-origin", "none":
		return true
	case "":
		if origin == "" {
			return true
		}
		u, ok := parseOriginURL(origin)
		if !ok {
			return false
		}
		return sameHostPort(u.Scheme, u.Host, r.Host) || allowedHost(originHostForAllowed(u), allowed)
	default:
		return originAllowed(origin, allowed)
	}
}

func (s *Server) applyCORS(w http.ResponseWriter, r *http.Request) bool {
	origin := r.Header.Get("Origin")
	if !originAllowed(origin, s.cfg.live().AllowedHosts) {
		return false
	}
	w.Header().Add("Vary", "Origin")
	w.Header().Set("Access-Control-Allow-Origin", origin)
	w.Header().Set("Access-Control-Allow-Credentials", "true")
	if r.Method == http.MethodOptions && r.Header.Get("Access-Control-Request-Method") != "" {
		w.Header().Add("Vary", "Access-Control-Request-Method")
		w.Header().Add("Vary", "Access-Control-Request-Headers")
		w.Header().Set("Access-Control-Allow-Methods", "GET, HEAD, POST, PUT, PATCH, DELETE, OPTIONS")
		if reqHeaders := r.Header.Get("Access-Control-Request-Headers"); reqHeaders != "" {
			w.Header().Set("Access-Control-Allow-Headers", reqHeaders)
		}
		w.WriteHeader(http.StatusNoContent)
		return true
	}
	return false
}

func splitHost(raw string) (string, string) {
	if h, p, err := net.SplitHostPort(raw); err == nil {
		return strings.ToLower(strings.TrimSuffix(strings.Trim(h, "[]"), ".")), p
	}
	return strings.ToLower(strings.TrimSuffix(strings.Trim(raw, "[]"), ".")), ""
}

func loopbackHost(host string) bool {
	h, _ := splitHost(host)
	if h == "localhost" || strings.HasSuffix(h, ".localhost") {
		return true
	}
	ip, err := netip.ParseAddr(h)
	return err == nil && ip.Unmap().IsLoopback()
}

func ipLiteralHost(host string) bool {
	h, _ := splitHost(host)
	_, err := netip.ParseAddr(h)
	return err == nil
}

func parseAllowedHost(raw string) (string, error) {
	entry := strings.ToLower(strings.TrimSpace(raw))
	if entry == "" {
		return "", errors.New("empty allowed host")
	}
	if strings.HasPrefix(entry, "*.") || strings.HasPrefix(entry, ".") {
		suffix := strings.TrimSuffix(strings.TrimPrefix(strings.TrimPrefix(entry, "*."), "."), ".")
		if !validHostName(suffix) {
			return "", fmt.Errorf("invalid allowed host %q", raw)
		}
		return "." + suffix, nil
	}
	host, port := entry, ""
	if h, p, err := net.SplitHostPort(entry); err == nil {
		if n, err := strconv.ParseUint(p, 10, 16); err != nil || n == 0 {
			return "", fmt.Errorf("invalid allowed host %q", raw)
		}
		host, port = h, p
	}
	host = strings.TrimSuffix(strings.Trim(host, "[]"), ".")
	if ip, err := netip.ParseAddr(host); err == nil {
		if port != "" {
			return net.JoinHostPort(ip.String(), port), nil
		}
		return ip.String(), nil
	}
	if !validHostName(host) {
		return "", fmt.Errorf("invalid allowed host %q", raw)
	}
	if port != "" {
		return net.JoinHostPort(host, port), nil
	}
	return host, nil
}

func allowedHost(raw string, allowed []string) bool {
	if len(allowed) == 0 || raw == "" {
		return false
	}
	host, port := splitHost(raw)
	if host == "" {
		return false
	}
	for _, entry := range allowed {
		if strings.HasPrefix(entry, ".") {
			if len(host) > len(entry) && strings.HasSuffix(host, entry) {
				return true
			}
			continue
		}
		if eh, ep, err := net.SplitHostPort(entry); err == nil {
			if host == eh && (port == ep || (port == "" && (ep == "80" || ep == "443"))) {
				return true
			}
			continue
		}
		if host == entry {
			return true
		}
	}
	return false
}

func (s *Server) trustedPeer(r *http.Request) bool { return s.cfg.live().trustsPeer(r) }

func (c *Config) trustsPeer(r *http.Request) bool {
	if len(c.TrustedProxies) == 0 {
		return false
	}
	host, _, err := net.SplitHostPort(r.RemoteAddr)
	if err != nil {
		host = r.RemoteAddr
	}
	peer, err := netip.ParseAddr(host)
	return err == nil && c.trusts(peer.Unmap())
}

func (s *Server) hostAllowed(r *http.Request, loopbackListen bool) bool {
	return s.hostAllowedUnder(s.cfg.live(), r, loopbackListen)
}

func (s *Server) hostAllowedUnder(c *Config, r *http.Request, loopbackListen bool) bool {
	if c.trustsPeer(r) {
		if len(c.AllowedHosts) == 0 {
			return true
		}
		return r.Host != "" && (loopbackHost(r.Host) || ipLiteralHost(r.Host) || allowedHost(r.Host, c.AllowedHosts))
	}
	if loopbackListen {
		return r.Host != "" && (loopbackHost(r.Host) || allowedHost(r.Host, c.AllowedHosts))
	}
	if !s.tokens.required() || len(c.AllowedHosts) > 0 {
		return r.Host != "" && (loopbackHost(r.Host) || ipLiteralHost(r.Host) || allowedHost(r.Host, c.AllowedHosts))
	}
	return true
}

func (s *Server) setAccessCookie(w http.ResponseWriter, r *http.Request, value string, maxAge int, path string) {
	secure := r.TLS != nil || (s.trustedPeer(r) && strings.EqualFold(r.Header.Get("X-Forwarded-Proto"), "https"))
	http.SetCookie(w, &http.Cookie{Name: sessionCookie, Value: value, Path: path, MaxAge: maxAge, HttpOnly: true,
		SameSite: http.SameSiteStrictMode, Secure: secure})
}

func (s *Server) saveAccess(w http.ResponseWriter, r *http.Request) {
	var in struct {
		Token string `json:"token"`
	}
	if json.NewDecoder(http.MaxBytesReader(w, r.Body, 4096)).Decode(&in) != nil {
		fail(w, 400, "access_token_body")
		return
	}
	w.Header().Set("Cache-Control", "no-store")
	client := s.clientIP(r)
	s.tokens.mu.Lock()
	err := s.tokens.loadLocked()
	var token *Token
	if err == nil {
		token = s.tokens.bySecretLocked(strings.TrimSpace(in.Token))
	}
	s.tokens.mu.Unlock()
	if err != nil {
		fail(w, 503, "http_internal", "Token storage isn't available right now.")
		return
	}
	if token == nil {
		if s.tokens.throttled(client) {
			fail(w, 429, "access_token_throttled")
			return
		}
		s.tokens.authFailed(client)
		fail(w, 401, "access_token_wrong")
		return
	}
	s.tokens.authSucceeded(client)
	secret, err := s.tokens.startSession(token)
	if err != nil {
		fail(w, 503, "http_internal", "Oops! Couldn't save that session.")
		return
	}
	s.setAccessCookie(w, r, secret, int(sessionTTL.Seconds()), requestCookiePath(r))
	w.WriteHeader(204)
}

func (s *Server) forgetAccess(w http.ResponseWriter, r *http.Request) {
	if cookie, err := r.Cookie(sessionCookie); err == nil {
		if err := s.tokens.endSession(cookie.Value); err != nil {
			fail(w, 503, "http_internal", "Oops! Couldn't clear that session.")
			return
		}
	}
	current := requestCookiePath(r)
	s.setAccessCookie(w, r, "", -1, current)
	if base := strings.TrimSuffix("/"+strings.Trim(s.cfg.BasePath, "/"), "/") + "/"; base != current {
		s.setAccessCookie(w, r, "", -1, base)
	} else if current != "/" {
		s.setAccessCookie(w, r, "", -1, "/")
	}
	w.WriteHeader(204)
}

func loopbackPeer(r *http.Request) bool {
	host, _, err := net.SplitHostPort(r.RemoteAddr)
	if err != nil {
		host = r.RemoteAddr
	}
	ip, err := netip.ParseAddr(host)
	return err == nil && ip.Unmap().IsLoopback()
}

func forwarded(r *http.Request) bool {
	for _, name := range []string{"X-Forwarded-For", "Forwarded", "X-Real-IP"} {
		if len(r.Header.Values(name)) > 0 {
			return true
		}
	}
	return false
}

func scopePath(r *http.Request) (string, bool) {
	parts := strings.Split(r.URL.EscapedPath(), "/")
	for i, part := range parts {
		decoded, err := url.PathUnescape(part)
		if err != nil {
			return "", false
		}
		parts[i] = strings.ReplaceAll(decoded, "/", "%2F")
	}
	return strings.Join(parts, "/"), true
}

func routeScope(r *http.Request) string {
	path, ok := scopePath(r)
	if !ok || path == "/api/logs" || path == "/api/backup" {
		return "admin"
	}
	if rest, ok := strings.CutPrefix(path, "/api/printer-connections/"); ok && strings.HasSuffix(rest, "/credentials") {
		return "admin"
	}
	switch path {
	case "/api/healthz", "/api/access":
		return ""
	}
	if !strings.HasPrefix(path, "/api/") && path != "/metrics" {
		return ""
	}
	if path == "/api/tokens" || strings.HasPrefix(path, "/api/tokens/") {
		return "admin"
	}
	if path == "/api/tickets" || r.Method == "GET" || r.Method == "HEAD" {
		return "read"
	}
	switch path {
	case "/api/resolve", "/api/slot-offer", "/api/library/import", "/api/library/import/resolve", "/api/library/export":
		return "read"
	case "/api/jobs", "/api/blobs", "/api/patch-preview", "/api/top-surfaces", "/api/top-surfaces/plan", "/api/stress/inspect", "/api/stress/preview", "/api/stress/orient", "/api/imports/url":
		return "slice"
	}
	if strings.HasPrefix(path, "/api/blobs/") {
		return "slice"
	}
	switch path {
	case "/api/preferences", "/api/session", "/api/folders", "/api/workspace", "/api/share/file", "/api/share/folder":
		return "slice"
	}
	for _, prefix := range []string{"/api/projects/", "/api/drafts/", "/api/project-leases/", "/api/assets/", "/api/folders/"} {
		if strings.HasPrefix(path, prefix) {
			return "slice"
		}
	}
	if strings.HasPrefix(path, "/api/jobs/") {
		if strings.Contains(strings.TrimPrefix(path, "/api/jobs/"), "/send") {
			return "print"
		}
		if strings.HasSuffix(path, "/wait") {
			return "read"
		}
		return "slice"
	}
	if strings.HasPrefix(path, "/api/versions/") && (strings.HasSuffix(path, "/seal") || strings.HasSuffix(path, "/slice") || strings.HasSuffix(path, "/open-slice")) {
		return "slice"
	}
	for _, prefix := range []string{"/api/printer-slots/", "/api/print-queue/", "/api/prints/"} {
		if strings.HasPrefix(path, prefix) || path+"/" == prefix {
			return "print"
		}
	}
	if r.Method == "POST" && strings.HasPrefix(path, "/api/printer-connections/") {
		id, action, ok := strings.Cut(strings.TrimPrefix(path, "/api/printer-connections/"), "/")
		if ok && id != "" {
			switch action {
			case "control", "device", "skip", "macro", "tray", "unload", "load", "tag", "dry", "ams", "files", "gcode":
				return "print"
			}
			if strings.HasPrefix(action, "camera/") {
				return "read"
			}
		}
	}
	return "admin"
}

func (s *Server) tokenRoutes(mux router) {
	mux.HandleFunc("GET /api/tokens", func(w http.ResponseWriter, r *http.Request) {
		w.Header().Set("Cache-Control", "no-store")
		list, err := s.tokens.list()
		if err != nil {
			fail(w, 503, "http_internal", "Token storage isn't available right now.")
			return
		}
		writeJSON(w, 200, map[string]any{"tokens": list})
	})
	mux.HandleFunc("POST /api/tokens", func(w http.ResponseWriter, r *http.Request) {
		w.Header().Set("Cache-Control", "no-store")
		var in tokenRequest
		if json.NewDecoder(http.MaxBytesReader(w, r.Body, 4096)).Decode(&in) != nil {
			fail(w, 400, "http_invalid", "Give your token a name and at least one scope.")
			return
		}
		actor := s.tokens.identify(r)
		if actor == nil && !s.tokens.required() && !s.directLocal(r) {
			fail(w, 403, "first_token_local")
			return
		}
		token, secret, err := s.tokens.create(actor, in.Name, in.Scopes, in.Ephemeral)
		switch {
		case errors.Is(err, errTokenRequired):
			fail(w, 401, "access_token_required")
			return
		case errors.Is(err, errTokenStorage):
			fail(w, 503, "http_internal", "Token storage isn't available right now.")
			return
		case err != nil:
			fail(w, 400, "http_invalid", err.Error())
			return
		}
		token.Hash = ""
		writeJSON(w, 201, createdToken{Token: token, Secret: secret})
	})
	mux.HandleFunc("DELETE /api/tokens/{id}", func(w http.ResponseWriter, r *http.Request) {
		w.Header().Set("Cache-Control", "no-store")
		ok, err := s.tokens.revoke(r.PathValue("id"))
		switch {
		case errors.Is(err, errLastAdmin):
			fail(w, 409, "http_invalid", "Revoke the other tokens before removing the last admin token.")
		case err != nil:
			fail(w, 503, "http_internal", "Token storage isn't available right now.")
		case !ok:
			fail(w, 404, "http_invalid", "Couldn't find a token with that ID.")
		default:
			w.WriteHeader(204)
		}
	})
	mux.HandleFunc("POST /api/tickets", func(w http.ResponseWriter, r *http.Request) {
		token := s.tokens.identify(r)
		if token == nil {
			fail(w, 401, "access_token_required")
			return
		}
		w.Header().Set("Cache-Control", "no-store")
		writeJSON(w, 201, map[string]any{"ticket": s.tokens.ticket(token), "expires_in": 60})
	})
}
