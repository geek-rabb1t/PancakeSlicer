package main

import (
	"context"
	"encoding/json"
	"errors"
	"io"
	"log"
	"net/http"
	"os"
	"path/filepath"
	"slices"
	"strconv"
	"strings"
	"sync"
	"time"
	"unicode"
)

type queuedPrint struct {
	ID       string    `json:"id"`
	Print    string    `json:"print"`
	Printer  string    `json:"printer"`
	Filename string    `json:"filename"`
	Options  sendBody  `json:"options"`
	Added    time.Time `json:"added"`
	Transfer string    `json:"transfer,omitempty"`
	Error    string    `json:"error,omitempty"`
}

type printQueue struct {
	path     string
	mu       sync.Mutex
	items    []queuedPrint
	revision uint64
}

type queueRequest struct {
	Job     string    `json:"job,omitempty"`
	Print   string    `json:"print,omitempty"`
	Printer string    `json:"printer,omitempty"`
	Options *sendBody `json:"options,omitempty"`
}

type queueEdit struct {
	Printer *string `json:"printer,omitempty"`
	Before  *string `json:"before,omitempty"`
}

type startRequest struct {
	Printer    string         `json:"printer"`
	BedCleared bool           `json:"bed_cleared"`
	Accept     []string       `json:"accept,omitempty"`
	Trays      map[int]string `json:"trays,omitempty"`
}

type queuedView struct {
	queuedPrint
	Summary *printSummary `json:"summary,omitempty"`
	Matches []printMatch  `json:"matches"`
}

type printQueueView struct {
	Items []queuedView      `json:"items"`
	Next  map[string]string `json:"next"`
}

const printQueueCap = 500
const claimedTransfer = "claimed"

var (
	errQueueMissing = errors.New("missing")
	errQueueSending = errors.New("sending")
	errQueueFull    = errors.New("full")
)

func loadPrintQueue(dir string, history *sendHistory) *printQueue {
	q := &printQueue{path: filepath.Join(dir, "print-queue.json"), revision: 1}
	b, err := os.ReadFile(q.path)
	if errors.Is(err, os.ErrNotExist) {
		return q
	}
	var file struct {
		Items []queuedPrint `json:"items"`
	}
	if err == nil {
		err = json.Unmarshal(b, &file)
	}
	if err != nil {
		log.Printf("warning: print queue %s could not be read; kept as %s.invalid: %v", q.path, q.path, err)
		os.Rename(q.path, q.path+".invalid")
		return q
	}
	for _, item := range file.Items {
		if item.Transfer != "" {
			if history.accepted(item.Transfer) {
				continue
			}
			item.Transfer, item.Error = "", "The service restarted during this transfer. Check the printer before starting again."
		}
		q.items = append(q.items, item)
	}
	if len(q.items) != len(file.Items) {
		if err := q.saveLocked(q.items); err != nil {
			log.Printf("warning: cannot save the print queue: %v", err)
		}
	}
	return q
}

func (q *printQueue) saveLocked(items []queuedPrint) error {
	b, err := json.MarshalIndent(map[string]any{"items": append([]queuedPrint{}, items...)}, "", " ")
	if err == nil {
		err = writeFileAtomic(q.path, b)
	}
	if err != nil {
		return err
	}
	q.items = items
	q.revision++
	return nil
}

func (q *printQueue) current() uint64 {
	q.mu.Lock()
	defer q.mu.Unlock()
	return q.revision
}

func (q *printQueue) touch() {
	q.mu.Lock()
	defer q.mu.Unlock()
	q.revision++
}

func (q *printQueue) reset() {
	q.mu.Lock()
	defer q.mu.Unlock()
	q.items = nil
	q.revision++
}

func (q *printQueue) list() []queuedPrint {
	q.mu.Lock()
	defer q.mu.Unlock()
	return slices.Clone(q.items)
}

func (q *printQueue) prints() map[string]bool {
	out := map[string]bool{}
	for _, item := range q.list() {
		out[item.Print] = true
	}
	return out
}

func (q *printQueue) get(id string) (queuedPrint, bool) {
	for _, item := range q.list() {
		if item.ID == id {
			return item, true
		}
	}
	return queuedPrint{}, false
}

func (q *printQueue) add(item queuedPrint) error {
	q.mu.Lock()
	defer q.mu.Unlock()
	if len(q.items) >= printQueueCap {
		return errQueueFull
	}
	return q.saveLocked(append(slices.Clone(q.items), item))
}

func (q *printQueue) change(id string, edit func([]queuedPrint, int) []queuedPrint) error {
	q.mu.Lock()
	defer q.mu.Unlock()
	items := slices.Clone(q.items)
	at := slices.IndexFunc(items, func(item queuedPrint) bool { return item.ID == id })
	if at < 0 {
		return errQueueMissing
	}
	if items[at].Transfer != "" {
		return errQueueSending
	}
	return q.saveLocked(edit(items, at))
}

func (q *printQueue) release(id, reason string) {
	q.mu.Lock()
	defer q.mu.Unlock()
	items := slices.Clone(q.items)
	for i := range items {
		if items[i].ID == id {
			items[i].Transfer, items[i].Error = "", reason
			if err := q.saveLocked(items); err != nil {
				q.items = items
				q.revision++
				log.Printf("warning: cannot save the print queue: %v", err)
			}
			return
		}
	}
}

func (q *printQueue) sending(id, transfer string) {
	if id == "" {
		return
	}
	q.mu.Lock()
	defer q.mu.Unlock()
	items := slices.Clone(q.items)
	for i := range items {
		if items[i].ID == id {
			items[i].Transfer = transfer
		}
	}
	if err := q.saveLocked(items); err != nil {
		q.items = items
		q.revision++
		log.Printf("warning: cannot save the print queue: %v", err)
	}
}

func (q *printQueue) settle(id string, t Transfer) {
	if id == "" {
		return
	}
	if t.State != TransferDone {
		q.release(id, t.Error)
		return
	}
	q.mu.Lock()
	defer q.mu.Unlock()
	items := slices.DeleteFunc(slices.Clone(q.items), func(item queuedPrint) bool { return item.ID == id })
	if err := q.saveLocked(items); err != nil {
		q.items = items
		q.revision++
		log.Printf("warning: cannot save the print queue: %v", err)
	}
}

func (h *sendHistory) accepted(id string) bool {
	h.mu.Lock()
	defer h.mu.Unlock()
	return slices.ContainsFunc(h.list, func(t Transfer) bool { return t.ID == id && t.State == TransferDone })
}

func (s *Server) printQueueRoutes(mux router) {
	guarded := func(next http.HandlerFunc) http.HandlerFunc {
		return func(w http.ResponseWriter, r *http.Request) {
			if !s.sends.enabled() {
				fail(w, 403, "printer_network_connections_disabled")
				return
			}
			next(w, r)
		}
	}
	mux.HandleFunc("GET /api/print-queue", s.listPrintQueue)
	mux.HandleFunc("GET /api/print-queue/{id}", s.getQueuedPrint)
	mux.HandleFunc("POST /api/print-queue", guarded(s.queuePrint))
	mux.HandleFunc("PATCH /api/print-queue/{id}", guarded(s.editQueuedPrint))
	mux.HandleFunc("DELETE /api/print-queue/{id}", guarded(s.removeQueuedPrint))
	mux.HandleFunc("POST /api/print-queue/{id}/start", guarded(s.startQueuedPrint))
	mux.HandleFunc("GET /api/jobs/{id}/printers", s.jobPrinters)
	mux.HandleFunc("GET /api/prints", s.listPrints)
	mux.HandleFunc("GET /api/prints/{id}", s.getPrint)
	mux.HandleFunc("DELETE /api/prints/{id}", s.deletePrint)
	mux.HandleFunc("GET /api/prints/{id}/gcode", s.downloadPrint)
	mux.HandleFunc("GET /api/prints/{id}/printers", s.printPrinters)
	mux.HandleFunc("GET /api/prints/{id}/thumbnail", s.printThumbnail)
	mux.HandleFunc("POST /api/prints/{id}/start", guarded(s.reprint))
}

func queueFailure(w http.ResponseWriter, err error) {
	switch {
	case errors.Is(err, errQueueMissing):
		fail(w, 404, "print_queue_missing")
	case errors.Is(err, errQueueSending):
		fail(w, 409, "print_queue_sending")
	case errors.Is(err, errQueueFull):
		fail(w, 409, "print_queue_full")
	default:
		fail(w, storageStatus(err), "print_queue_storage", storageCause(err))
	}
}

func readBody(w http.ResponseWriter, r *http.Request, into any) bool {
	raw, err := io.ReadAll(http.MaxBytesReader(w, r.Body, 8<<10))
	return err == nil && json.Unmarshal(raw, into) == nil
}

func (s *Server) queueView(ctx context.Context) (printQueueView, error) {
	view := printQueueView{Items: []queuedView{}, Next: map[string]string{}}
	items := s.sends.queue.list()
	if len(items) == 0 {
		return view, nil
	}
	defer s.sends.hub.subscribe()()
	lib, err := s.libraryDocument()
	if err != nil {
		return view, err
	}
	recs := []*printRecord{}
	for _, item := range items {
		if rec := s.sends.archive.get(item.Print); rec != nil {
			recs = append(recs, rec)
		}
	}
	targets := s.printTargets(ctx, lib, recs...)
	for _, item := range items {
		row := queuedView{queuedPrint: item, Summary: s.sends.archive.summary(item.Print), Matches: []printMatch{}}
		if rec := s.sends.archive.get(item.Print); rec != nil {
			for _, t := range targets {
				if item.Printer != "" && item.Printer != t.cfg.Printer {
					continue
				}
				m := t.match(lib, rec, nil)
				row.Matches = append(row.Matches, m)
				if item.Transfer == "" && view.Next[t.cfg.Printer] == "" && (m.Compatible || item.Printer != "") && !m.blocked() {
					view.Next[t.cfg.Printer] = item.ID
				}
			}
			sortMatches(row.Matches)
		}
		view.Items = append(view.Items, row)
	}
	return view, nil
}

func (s *Server) listPrintQueue(w http.ResponseWriter, r *http.Request) {
	view, err := s.queueView(r.Context())
	if err != nil {
		libraryFailure(w, 503, "library_unavailable", "Profiles could not be read.", "retry_storage", 0)
		return
	}
	writeJSON(w, 200, view)
}

func (s *Server) getQueuedPrint(w http.ResponseWriter, r *http.Request) {
	view, err := s.queueView(r.Context())
	if err != nil {
		libraryFailure(w, 503, "library_unavailable", "Profiles could not be read.", "retry_storage", 0)
		return
	}
	for _, item := range view.Items {
		if item.ID == r.PathValue("id") {
			writeJSON(w, 200, item)
			return
		}
	}
	fail(w, 404, "print_queue_missing")
}

func (s *Server) queueTarget(w http.ResponseWriter, r *http.Request, rec *printRecord, printer string) bool {
	if rec.Broken {
		fail(w, 409, "print_incompatible", rec.Fault)
		return false
	}
	if printer == "" {
		return true
	}
	p := s.sends.printer(printer)
	if p == nil || p.capabilities().external {
		s.noPrinter(w, printer, "printer_isnt_connected_add")
		return false
	}
	lib, err := s.libraryDocument()
	if err != nil {
		libraryFailure(w, 503, "library_unavailable", "Profiles could not be read.", "retry_storage", 0)
		return false
	}
	m := s.printTarget(r.Context(), p, lib, rec).match(lib, rec, nil)
	for _, problem := range m.Problems {
		if problem.Block && slices.Contains([]string{"file", "printer", "bed"}, problem.Code) {
			fail(w, 409, "print_incompatible", problem.Text)
			return false
		}
	}
	return true
}

func (s *Server) queuePrint(w http.ResponseWriter, r *http.Request) {
	var body queueRequest
	if !readBody(w, r, &body) || (body.Job == "") == (body.Print == "") {
		fail(w, 400, "print_queue_body")
		return
	}
	options := sendBody{}
	if body.Options != nil {
		options = *body.Options
	}
	filename := options.Filename
	options.Printer, options.Start, options.Filename, options.Override, options.Accept, options.Trays, options.DryRun = "", nil, "", nil, nil, nil, false
	if options.ExternalChange != nil && *options.ExternalChange {
		options.ExternalChange = nil
	}
	var rec *printRecord
	var err error
	if body.Job != "" {
		j := s.jobs.Get(body.Job)
		if j == nil || !s.ownsJob(r, j) {
			fail(w, 404, "couldnt_find_slice_job")
			return
		}
		if !s.printableJob(w, r, j) {
			return
		}
		if rec, err = s.printRecord(j); err != nil {
			fail(w, 422, "print_unreadable", err.Error())
			return
		}
		if filename != "" && !validPrintName(filename, rec.Output) {
			fail(w, 400, "filename_must_basename_ending", rec.Output)
			return
		}
		if !s.queueTarget(w, r, rec, body.Printer) {
			return
		}
		if rec, err = s.archivePrint(j, filename); err != nil {
			fail(w, storageStatus(err), "print_queue_storage", storageCause(err))
			return
		}
	} else {
		rec = s.sends.archive.get(body.Print)
		if rec == nil || s.sends.archive.touch(rec.ID) != nil || !s.sends.archive.summary(rec.ID).Reprintable {
			fail(w, 404, "print_not_archived")
			return
		}
		if filename != "" && !validPrintName(filename, rec.Output) {
			fail(w, 400, "filename_must_basename_ending", rec.Output)
			return
		}
		if !s.queueTarget(w, r, rec, body.Printer) {
			return
		}
	}
	item := queuedPrint{ID: newSendID(), Print: rec.ID, Printer: body.Printer, Filename: cmpOr(filename, rec.Filename), Options: options, Added: time.Now().UTC()}
	if err := s.sends.queue.add(item); err != nil {
		queueFailure(w, err)
		return
	}
	s.sends.hub.bump()
	audit(map[string]any{"event": "print_queued", "print": rec.ID, "printer": body.Printer, "client": s.clientIP(r)})
	writeJSON(w, 201, item)
}

func validPrintName(name, output string) bool {
	return !strings.ContainsAny(name, "/\\") && len(name) <= 240 && strings.IndexFunc(name, unicode.IsControl) < 0 && strings.HasSuffix(strings.ToLower(name), "."+output) && !strings.HasPrefix(name, ".")
}

func (s *Server) editQueuedPrint(w http.ResponseWriter, r *http.Request) {
	id := r.PathValue("id")
	var body queueEdit
	if !readBody(w, r, &body) {
		fail(w, 400, "print_queue_body")
		return
	}
	item, ok := s.sends.queue.get(id)
	if !ok {
		fail(w, 404, "print_queue_missing")
		return
	}
	if body.Printer != nil {
		rec := s.sends.archive.get(item.Print)
		if rec == nil {
			fail(w, 404, "print_not_archived")
			return
		}
		if !s.queueTarget(w, r, rec, *body.Printer) {
			return
		}
	}
	err := s.sends.queue.change(id, func(items []queuedPrint, at int) []queuedPrint {
		if body.Printer != nil {
			items[at].Printer, items[at].Error = *body.Printer, ""
		}
		item = items[at]
		if body.Before != nil && *body.Before != id {
			items = slices.Delete(items, at, at+1)
			to := slices.IndexFunc(items, func(other queuedPrint) bool { return other.ID == *body.Before })
			if to < 0 {
				to = len(items)
			}
			items = slices.Insert(items, to, item)
		}
		return items
	})
	if err != nil {
		queueFailure(w, err)
		return
	}
	s.sends.hub.bump()
	writeJSON(w, 200, item)
}

func (s *Server) removeQueuedPrint(w http.ResponseWriter, r *http.Request) {
	if err := s.sends.queue.change(r.PathValue("id"), func(items []queuedPrint, at int) []queuedPrint { return slices.Delete(items, at, at+1) }); err != nil {
		queueFailure(w, err)
		return
	}
	s.sends.hub.bump()
	w.WriteHeader(204)
}

func (s *Server) startQueuedPrint(w http.ResponseWriter, r *http.Request) {
	item, ok := s.sends.queue.get(r.PathValue("id"))
	if !ok {
		fail(w, 404, "print_queue_missing")
		return
	}
	var body startRequest
	if !readBody(w, r, &body) || body.Printer == "" {
		fail(w, 400, "print_start_body")
		return
	}
	if item.Printer != "" && item.Printer != body.Printer {
		fail(w, 409, "print_queue_printer")
		return
	}
	options := item.Options
	options.Filename = item.Filename
	s.startPrint(w, r, item.Print, body, options, item.ID)
}

func (s *Server) reprint(w http.ResponseWriter, r *http.Request) {
	var body startRequest
	if !readBody(w, r, &body) || body.Printer == "" {
		fail(w, 400, "print_start_body")
		return
	}
	s.startPrint(w, r, r.PathValue("id"), body, sendBody{}, "")
}

func (s *Server) startPrint(w http.ResponseWriter, r *http.Request, id string, body startRequest, options sendBody, queued string) {
	m := s.sends
	rec := m.archive.get(id)
	if rec == nil || m.archive.touch(id) != nil || !m.archive.summary(id).Reprintable {
		fail(w, 404, "print_not_archived")
		return
	}
	p := m.printer(body.Printer)
	if p == nil || p.capabilities().external {
		s.noPrinter(w, body.Printer, "printer_isnt_connected_add")
		return
	}
	if !body.BedCleared {
		fail(w, 409, "bed_not_cleared", p.Name)
		return
	}
	defer m.hub.subscribe()()
	m.hub.watched(r.Context(), p.Printer, 15*time.Second, func(st PrinterStatus) bool {
		return st.Online && (!p.capabilities().ams || st.Trays != nil) || !st.Online && st.State != "connecting"
	})
	lib, err := s.libraryDocument()
	if err != nil {
		libraryFailure(w, 503, "library_unavailable", "Profiles could not be read.", "retry_storage", 0)
		return
	}
	match := s.printTarget(r.Context(), p, lib, rec).match(lib, rec, body.Trays)
	if !match.Idle {
		fail(w, 409, "printer_not_ready", p.Name, match.State)
		return
	}
	for _, block := range []bool{true, false} {
		for _, problem := range match.Problems {
			if problem.Block != block || !block && slices.Contains(body.Accept, problem.Text) {
				continue
			}
			code := map[bool]string{true: "print_incompatible", false: "print_mismatch"}[block]
			refusal := newFailure(code, problem.Text)
			writeJSON(w, 409, map[string]any{"error": refusal.Error, "code": refusal.Code, "step": refusal.Step, "match": match})
			return
		}
	}
	options.Printer, options.Start, options.Accept, options.Trays = p.Printer, ptr(true), body.Accept, map[int]string{}
	picked := map[int]int{}
	for _, slot := range match.Slots {
		if slot.Tray == nil {
			continue
		}
		options.Trays[slot.Filament] = slot.Tray.Key
		if !slot.Matched {
			options.Override = append(options.Override, slot.Slot)
		}
		if n, err := strconv.Atoi(slot.Tray.Key); err == nil {
			picked[slot.Filament-1] = n
		}
	}
	options.IFSSlots = nil
	if p.capabilities().ifs && len(picked) > 0 && len(picked) == len(match.Slots) && (options.FlashforgeIFS == nil || *options.FlashforgeIFS) {
		options.IFSSlots = picked
	}
	if queued != "" {
		if err := m.queue.change(queued, func(items []queuedPrint, at int) []queuedPrint {
			items[at].Transfer, items[at].Error = claimedTransfer, ""
			return items
		}); err != nil {
			queueFailure(w, err)
			return
		}
	}
	started := false
	defer func() {
		if !started && queued != "" {
			m.queue.release(queued, "")
		}
		m.hub.bump()
	}()
	owner := ""
	if t := requestToken(r); t != nil {
		owner = t.ID
	}
	j, err := s.restorePrint(rec, s.clientIP(r), owner)
	if err != nil {
		var refused *admissionError
		if errors.As(err, &refused) {
			admissionFailure(w, err)
			return
		}
		fail(w, storageStatus(err), "print_unreadable", storageCause(err))
		return
	}
	if started = s.startSend(w, r, j, options, queued); !started {
		s.dropFinished(j)
	}
}
