package main

import (
	"context"
	"errors"
	"log"
	"math/rand/v2"
	"slices"
	"time"
)

func (m *SendManager) close(ctx context.Context) {
	m.hub.close()
	m.cameras.close()
	done := make(chan struct{})
	go func() {
		m.hub.running.Wait()
		m.cameras.running.Wait()
		close(done)
	}()
	select {
	case <-done:
	case <-ctx.Done():
		log.Printf("printer connections: some were still closing at shutdown")
	}
}

type backoff struct{ first, most, last time.Duration }

func (b *backoff) next(limit time.Duration) time.Duration {
	b.last = min(max(b.first, 2*b.last), b.most)
	return time.Duration(float64(min(b.last, limit)) * (0.8 + 0.4*rand.Float64()))
}

func (b *backoff) reset() { b.last = 0 }

func rest(ctx context.Context, d time.Duration, wake <-chan struct{}) bool {
	timer := time.NewTimer(d)
	defer timer.Stop()
	select {
	case <-ctx.Done():
	case <-timer.C:
	case <-wake:
		return true
	}
	return false
}

const (
	cameraListInterval = time.Minute
	cameraRetryFirst   = 2 * time.Second
	cameraRetryMost    = 5 * time.Minute
	cameraSettled      = time.Minute
)

type cameraKeeper struct {
	cfg    *PrinterConfig
	cancel context.CancelFunc
	list   cameraList
}

func (h *cameraHub) keep(want map[string]*PrinterConfig) {
	h.mu.Lock()
	defer h.mu.Unlock()
	for key, k := range h.keepers {
		if h.closed || want[key] != k.cfg {
			k.cancel()
			delete(h.keepers, key)
		}
	}
	if h.closed {
		return
	}
	for key, p := range want {
		if h.keepers[key] == nil {
			ctx, cancel := context.WithCancel(context.Background())
			k := &cameraKeeper{cfg: p, cancel: cancel}
			h.keepers[key] = k
			h.running.Add(1)
			go h.keepListed(ctx, k)
		}
	}
}

func (h *cameraHub) known(p *PrinterConfig) cameraList {
	h.mu.Lock()
	defer h.mu.Unlock()
	if k := h.keepers[p.Printer]; k != nil && k.cfg == p {
		return k.list
	}
	return nil
}

func (h *cameraHub) sources(ctx context.Context, p *PrinterConfig) (cameraList, error) {
	if list := h.known(p); list != nil {
		return list, nil
	}
	ctx, cancel := context.WithTimeout(ctx, 10*time.Second)
	defer cancel()
	list, err := p.driver().cameras(ctx, p)
	if errors.Is(err, errCamerasUnreported) {
		return cameraList{}, nil
	}
	return list, err
}

func (h *cameraHub) keepListed(ctx context.Context, k *cameraKeeper) {
	defer h.running.Done()
	holds := map[cameraSource]context.CancelFunc{}
	retry := backoff{first: cameraRetryFirst, most: cameraRetryMost}
	for h.hub.awaitOnline(ctx, k.cfg.Printer) {
		lctx, cancel := context.WithTimeout(ctx, 10*time.Second)
		list, err := k.cfg.driver().cameras(lctx, k.cfg)
		cancel()
		if errors.Is(err, errCamerasUnreported) && k.list == nil {
			list, err = cameraList{}, nil
		}
		if err != nil {
			rest(ctx, retry.next(cameraRetryMost), nil)
			continue
		}
		retry.reset()
		h.mu.Lock()
		changed := k.list == nil || !slices.Equal(k.list, list)
		k.list = list
		h.mu.Unlock()
		if changed {
			h.hub.bump()
		}
		for camera, stop := range holds {
			if !slices.Contains(list, camera) {
				stop()
				delete(holds, camera)
			}
		}
		for _, camera := range list {
			if holds[camera] == nil && camera.Format != "webrtc" {
				hctx, stop := context.WithCancel(ctx)
				holds[camera] = stop
				h.running.Add(1)
				go h.hold(hctx, k.cfg, camera)
			}
		}
		rest(ctx, cameraListInterval, nil)
	}
}

func (h *cameraHub) hold(ctx context.Context, p *PrinterConfig, camera cameraSource) {
	defer h.running.Done()
	key, own := cameraKey(p, camera), &camera
	h.mu.Lock()
	h.warm[key] = own
	h.mu.Unlock()
	defer func() {
		h.mu.Lock()
		defer h.mu.Unlock()
		if h.warm[key] == own {
			delete(h.warm, key)
			h.settle(key)
		}
	}()
	retry := backoff{first: cameraRetryFirst, most: cameraRetryMost}
	for h.hub.awaitOnline(ctx, p.Printer) {
		h.mu.Lock()
		feed := h.open(p, camera)
		h.mu.Unlock()
		if feed == nil {
			return
		}
		began := time.Now()
		select {
		case <-ctx.Done():
			return
		case <-feed.done:
		}
		if time.Since(began) > cameraSettled {
			retry.reset()
		}
		rest(ctx, retry.next(cameraRetryMost), nil)
	}
}
