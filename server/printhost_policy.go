package main

import (
	"cmp"
	"context"
	"errors"
	"fmt"
	"net"
	"net/netip"
	"net/url"
	"slices"
	"strconv"
	"strings"
	"sync/atomic"
	"time"
)

var printerDialTimeout atomic.Int64

func setPrinterDialTimeout(d time.Duration) { printerDialTimeout.Store(int64(d)) }

func printerDialer() *net.Dialer {
	return &net.Dialer{Timeout: cmp.Or(time.Duration(printerDialTimeout.Load()), 5*time.Second)}
}

type hostPolicy struct {
	prefixes []netip.Prefix
	names    []string
	ports    []uint16
	pinned   bool
}

var deniedPrefixes = []netip.Prefix{
	netip.MustParsePrefix("0.0.0.0/8"),
	netip.MustParsePrefix("169.254.0.0/16"),
	netip.MustParsePrefix("255.255.255.255/32"),
	netip.MustParsePrefix("fd00:ec2::254/128"),
}

var nat64 = netip.MustParsePrefix("64:ff9b::/96")

var lanPrefixes = []string{"10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16", "100.64.0.0/10", "fc00::/7"}

func (c *Config) printerNetwork() string {
	if len(c.PrinterHosts) == 0 || strings.TrimSpace(c.PrinterNetwork) == "off" {
		return c.PrinterNetwork
	}
	return c.PrinterNetwork + "," + strings.Join(c.PrinterHosts, ",")
}

func (c *Config) printerPolicy(listen string) (*hostPolicy, error) {
	hosts, err := parseHostPolicy(c.printerNetwork(), listen)
	if hosts != nil {
		hosts.pinned = c.Pins["printer_network"] != ""
	}
	return hosts, err
}

func parseHostPolicy(list, listen string) (*hostPolicy, error) {
	switch strings.TrimSpace(list) {
	case "off":
		return nil, nil
	case "":
		return nil, errors.New("Printer network setting is empty—set it to 'lan', a list of CIDRs/hostnames, or 'off'.")
	}
	h := &hostPolicy{}
	for _, entry := range strings.FieldsFunc(list, func(r rune) bool { return r == ',' || r == ' ' || r == '\n' || r == '\t' }) {
		if entry == "localhost" {
			h.prefixes = append(h.prefixes, netip.MustParsePrefix("127.0.0.0/8"), netip.MustParsePrefix("::1/128"))
		} else if entry == "lan" {
			for _, p := range lanPrefixes {
				h.prefixes = append(h.prefixes, netip.MustParsePrefix(p))
			}
		} else if prefix, err := netip.ParsePrefix(entry); err == nil {
			h.prefixes = append(h.prefixes, unmapPrefix(prefix.Masked()))
		} else if ip, err := netip.ParseAddr(entry); err == nil {
			ip = ip.Unmap()
			h.prefixes = append(h.prefixes, netip.PrefixFrom(ip, ip.BitLen()))
		} else if name := strings.ToLower(strings.TrimSuffix(entry, ".")); validHostName(strings.TrimPrefix(name, ".")) {
			h.names = append(h.names, name)
		} else {
			return nil, fmt.Errorf("Invalid printer-network entry '%q'—use 'lan', a CIDR range, an IP address, or a hostname.", entry)
		}
	}
	if _, port, err := net.SplitHostPort(listen); err == nil {
		if n, err := strconv.ParseUint(port, 10, 16); err == nil {
			h.ports = append(h.ports, uint16(n))
		}
	}
	return h, nil
}

func unmapPrefix(p netip.Prefix) netip.Prefix {
	if p.Addr().Is4In6() && p.Bits() >= 96 {
		return netip.PrefixFrom(p.Addr().Unmap(), p.Bits()-96)
	}
	return p
}

func validHostName(name string) bool {
	if name == "" || len(name) > 253 {
		return false
	}
	for _, label := range strings.Split(name, ".") {
		if label == "" || len(label) > 63 || label[0] == '-' || label[len(label)-1] == '-' {
			return false
		}
		for _, r := range label {
			if !(r >= 'a' && r <= 'z' || r >= '0' && r <= '9' || r == '-') {
				return false
			}
		}
	}
	return true
}

func (h *hostPolicy) String() string {
	var parts []string
	for _, p := range h.prefixes {
		parts = append(parts, p.String())
	}
	return strings.Join(append(parts, h.names...), ", ")
}

var errHostRefused = errors.New("This server's network settings don't allow connecting to printers at that address.")

const notAllowed = "not in the allowed list"

type hostRefusal struct{ reason, step string }

func (e *hostRefusal) Error() string { return errHostRefused.Error() + e.step }
func (e *hostRefusal) Unwrap() error { return errHostRefused }

func (h *hostPolicy) step(reason string) string {
	switch {
	case reason != notAllowed && reason != "loopback":
		return ""
	case h.pinned || reason == "loopback" && !desktopRun():
		return " Whoever runs this server can allow it with ORCA_WEB_PRINTER_NETWORK."
	}
	return " To allow it, add it in Settings, under Printers."
}

func hostURL(typed string) (*url.URL, error) {
	typed = strings.TrimSpace(typed)
	if !strings.Contains(typed, "://") {
		typed = "http://" + typed
	}
	u, err := url.Parse(typed)
	if err != nil || (u.Scheme != "http" && u.Scheme != "https") || u.Hostname() == "" || u.User != nil || u.RawQuery != "" || u.Fragment != "" || strings.Trim(u.Path, "/") != "" {
		return nil, errors.New("Enter your printer's IP address or hostname (optionally with :port, no URL path).")
	}
	if p := u.Port(); p != "" {
		if n, err := strconv.ParseUint(p, 10, 16); err != nil || n == 0 {
			return nil, errors.New("Port number must be between 1 and 65535.")
		}
	}
	host := strings.ToLower(strings.TrimSuffix(u.Hostname(), "."))
	if _, err := netip.ParseAddr(host); err != nil && !validHostName(host) {
		return nil, errors.New("Enter your printer's IP address or hostname (optionally with :port, no URL path).")
	}
	return &url.URL{Scheme: u.Scheme, Host: u.Host}, nil
}

func urlPort(u *url.URL) uint16 {
	if p, err := strconv.ParseUint(u.Port(), 10, 16); err == nil {
		return uint16(p)
	}
	return map[string]uint16{"http": 80, "https": 443}[u.Scheme]
}

func (h *hostPolicy) resolve(ctx context.Context, u *url.URL) (netip.AddrPort, error) {
	port := urlPort(u)
	for _, own := range h.ports {
		if port == own {
			return netip.AddrPort{}, &hostRefusal{reason: fmt.Sprintf("port %d is this service's own", port)}
		}
	}
	host := strings.ToLower(strings.TrimSuffix(u.Hostname(), "."))
	var addrs []netip.Addr
	if ip, err := netip.ParseAddr(host); err == nil {
		addrs = []netip.Addr{ip}
	} else {
		ctx, cancel := context.WithTimeout(ctx, 5*time.Second)
		defer cancel()
		if addrs, err = net.DefaultResolver.LookupNetIP(ctx, "ip", host); err != nil || len(addrs) == 0 {
			return netip.AddrPort{}, errors.New("Couldn't find that printer address on the network.")
		}
	}
	named := false
	for _, name := range h.names {
		named = named || host == name || strings.HasPrefix(name, ".") && strings.HasSuffix(host, name)
	}
	for _, ip := range addrs {
		if reason := h.check(ip.Unmap().WithZone(""), named); reason != "" {
			return netip.AddrPort{}, &hostRefusal{fmt.Sprintf("%s resolves to %s: %s", host, ip, reason), h.step(reason)}
		}
	}
	target := addrs[0]
	if i := slices.IndexFunc(addrs, func(ip netip.Addr) bool { return ip.Unmap().Is4() }); i > 0 && target.IsLoopback() {
		target = addrs[i]
	}
	return netip.AddrPortFrom(target.Unmap().WithZone(""), port), nil
}

func (h *hostPolicy) check(ip netip.Addr, named bool) string {
	if nat64.Contains(ip) {
		embedded := ip.As16()
		if reason := denied(netip.AddrFrom4([4]byte(embedded[12:]))); reason != "" {
			return "NAT64 of " + reason
		}
	}
	if ip.IsLoopback() && slices.ContainsFunc(h.prefixes, func(p netip.Prefix) bool { return p.Addr().IsLoopback() && p.Contains(ip) }) {
		return ""
	}
	if reason := denied(ip); reason != "" {
		return reason
	}
	if named {
		return ""
	}
	for _, p := range h.prefixes {
		if p.Contains(ip) && (!ip.Is4() || p.Bits() >= 31 || ip != p.Addr() && ip != lastAddr(p)) {
			return ""
		}
	}
	return notAllowed
}

func denied(ip netip.Addr) string {
	switch {
	case ip.IsLoopback():
		return "loopback"
	case ip.IsUnspecified():
		return "unspecified"
	case ip.IsMulticast():
		return "multicast"
	case ip.IsLinkLocalUnicast():
		return "link-local"
	}
	for _, p := range deniedPrefixes {
		if p.Contains(ip) {
			return "reserved (" + p.String() + ")"
		}
	}
	return ""
}

func lastAddr(p netip.Prefix) netip.Addr {
	a := p.Addr().As4()
	host := uint32(1)<<(32-p.Bits()) - 1
	v := (uint32(a[0])<<24 | uint32(a[1])<<16 | uint32(a[2])<<8 | uint32(a[3])) | host
	return netip.AddrFrom4([4]byte{byte(v >> 24), byte(v >> 16), byte(v >> 8), byte(v)})
}
