import { appUrl } from '../app-url';
import { useEffect, useMemo, useRef, useState } from 'react';
import { responseError } from '../api/access';
import { Icon } from '../components/Icon';
import { Glyph } from '../components/Glyph';
import { useStore } from '../state/store';
import { connectionOf, type Camera } from './connections';
import { WebRTCCamera } from './WebRTCCamera';

type ManagedMediaSourceCtor = typeof MediaSource;

function mediaSourceCtor(): { Ctor: ManagedMediaSourceCtor; managed: boolean } | null {
  if (typeof globalThis.MediaSource === 'function') return { Ctor: globalThis.MediaSource, managed: false };
  const managed = (globalThis as { ManagedMediaSource?: ManagedMediaSourceCtor }).ManagedMediaSource;
  if (typeof managed === 'function') return { Ctor: managed, managed: true };
  return null;
}

function MP4Camera({ url, onError, onRatio }: { url: string; onError(message: string): void; onRatio(ratio: number): void }) {
  const video = useRef<HTMLVideoElement>(null);
  useEffect(() => {
    const support = mediaSourceCtor();
    const element = video.current;
    if (!support || !element) {
      onError('Live camera streaming isn\'t supported in this browser.');
      return;
    }
    const { Ctor, managed } = support;
    const abort = new AbortController();
    let media: MediaSource;
    let objectURL = '';
    const run = async () => {
      try {
        const response = await fetch(url, { signal: abort.signal });
        if (!response.ok) throw await responseError(response);
        if (!response.body) throw new Error('Live camera streaming isn\'t supported in this browser.');
        const reader = response.body.getReader();
        let init = new Uint8Array(0), codec = '';
        while (!codec) {
          const chunk = await reader.read();
          if (chunk.done) throw new Error('The camera stream disconnected before video could start.');
          const joined = new Uint8Array(init.length + chunk.value.length); joined.set(init); joined.set(chunk.value, init.length); init = joined;
          if (init.length > 2 << 20) throw new Error('The camera sent an unexpectedly large video header.');
          for (let i = 4; i + 8 < init.length; i++) {
            if (init[i] === 97 && init[i + 1] === 118 && init[i + 2] === 99 && init[i + 3] === 67) {
              codec = `avc1.${[...init.slice(i + 5, i + 8)].map((v) => v.toString(16).padStart(2, '0')).join('')}`; break;
            }
          }
        }
        const mime = `video/mp4; codecs="${codec}"`;
        if (!Ctor.isTypeSupported(mime)) throw new Error('Your browser or device doesn\'t support decoding this camera\'s H.264 video stream.');
        if (abort.signal.aborted) return;
        if (media.readyState !== 'open') throw new Error('Camera stream disconnected');
        const buffer = media.addSourceBuffer(mime);
        const waitUpdate = (work: () => void) => new Promise<void>((resolve, reject) => {
          if (abort.signal.aborted) { reject(abort.signal.reason); return; }
          const done = () => { cleanup(); resolve(); }, failed = () => { cleanup(); reject(new Error('Oops! Couldn\'t decode the live video stream from the camera.')); };
          const cleanup = () => { buffer.removeEventListener('updateend', done); buffer.removeEventListener('error', failed); abort.signal.removeEventListener('abort', failed); };
          buffer.addEventListener('updateend', done, { once: true }); buffer.addEventListener('error', failed, { once: true }); abort.signal.addEventListener('abort', failed, { once: true });
          try { work(); } catch (error) { cleanup(); reject(error); }
        });
        const append = (data: Uint8Array) => waitUpdate(() => buffer.appendBuffer(data as Uint8Array<ArrayBuffer>));
        const catchUp = () => {
          if (!buffer.buffered.length) return;
          const start = buffer.buffered.start(0), end = buffer.buffered.end(buffer.buffered.length - 1);
          if (end - element.currentTime > 3 || element.currentTime < start) element.currentTime = Math.max(start, end - 0.5);
        };
        await append(init);
        catchUp();
        void element.play().catch(() => {});
        while (!abort.signal.aborted) {
          const { done, value } = await reader.read();
          if (done) throw new Error('Camera stream disconnected');
          if (abort.signal.aborted) return;
          if (media.readyState !== 'open') throw new Error('Camera stream disconnected');
          await append(value);
          catchUp();
          if (buffer.buffered.length) {
            const end = buffer.buffered.end(buffer.buffered.length - 1);
            if (end > 20 && buffer.buffered.start(0) < end - 20) {
              await waitUpdate(() => buffer.remove(0, end - 15));
            }
          }
        }
      } catch (error) { if (!abort.signal.aborted) onError(error instanceof Error ? error.message : 'Camera unavailable'); }
      finally { abort.abort(); }
    };
    try {
      media = new Ctor();
      media.addEventListener('sourceopen', () => void run(), { once: true });
      if (managed) {
        element.disableRemotePlayback = true;
        element.srcObject = media as unknown as MediaProvider;
      } else {
        objectURL = URL.createObjectURL(media);
        element.src = objectURL;
      }
    } catch (error) {
      abort.abort();
      if (objectURL) URL.revokeObjectURL(objectURL);
      onError(error instanceof Error ? error.message : 'Live camera streaming isn\'t supported in this browser.');
      return;
    }
    return () => {
      abort.abort();
      element.srcObject = null;
      element.removeAttribute('src');
      element.load();
      if (objectURL) URL.revokeObjectURL(objectURL);
    };
  }, [url, onError]);
  return <video ref={video} autoPlay muted playsInline aria-label="Live printer camera" onResize={(e) => { const v = e.currentTarget; if (v.videoWidth && v.videoHeight) onRatio(v.videoWidth / v.videoHeight); }} />;
}

function MJPEGCamera({ url, onError, onRatio }: { url: string; onError(message: string): void; onRatio(ratio: number): void }) {
  const image = useRef<HTMLImageElement>(null);
  useEffect(() => {
    const element = image.current!;
    element.src = url;
    return () => element.removeAttribute('src');
  }, [url]);
  return <img ref={image} alt="Live printer camera" onLoad={(e) => { const img = e.currentTarget; if (img.naturalWidth && img.naturalHeight) onRatio(img.naturalWidth / img.naturalHeight); }}
    onError={() => onError('Oops! Couldn\'t connect to the camera—check your printer\'s access code and make sure LAN Liveview is turned on.')} />;
}

function PrinterStill({ cover }: { cover?: string }) {
  const [failed, fail] = useState<string>();
  return cover && failed !== cover ? <img className="device-camera-still" src={cover} alt="" onError={() => fail(cover)} /> : null;
}

export function DeviceCamera({ printer, cover, light, lightLabel, cameraLabel, busy, onLight }: { printer: string; cover?: string; light?: boolean; lightLabel: string; cameraLabel?: string; busy: boolean; onLight(): void }) {
  const frame = useRef<HTMLElement>(null);
  const [ratio, setRatio] = useState(16 / 9);
  const [fullscreenError, setFullscreenError] = useState('');
  const fullscreen = () => {
    const el = frame.current;
    const video = el?.querySelector('video') as (HTMLVideoElement & { webkitEnterFullscreen?(): void }) | null;
    if (document.fullscreenElement) {
      void document.exitFullscreen?.().catch(() => setFullscreenError('Fullscreen isn\'t available right now'));
    } else if (typeof el?.requestFullscreen === 'function') {
      void el.requestFullscreen().catch(() => setFullscreenError('Fullscreen isn\'t available right now'));
    } else if (typeof video?.webkitEnterFullscreen === 'function') {
      try { video.webkitEnterFullscreen(); } catch { setFullscreenError('Fullscreen isn\'t available right now'); }
    } else {
      setFullscreenError('Fullscreen isn\'t available right now');
    }
  };
  const warm = useStore((s) => JSON.stringify(connectionOf(s.printerConnections, printer)?.cameras ?? null));
  const [listed, setListed] = useState<Camera[]>(), [selected, select] = useState('');
  const [error, setError] = useState(''), [watching, watch] = useState(true), [attempt, retry] = useState(0);
  const known = useMemo(() => JSON.parse(warm) as Camera[] | null, [warm]);
  const cameras = useMemo(() => (known ?? listed ?? []).map((c) => ({ ...c, url: appUrl(c.url) })), [known, listed]);
  const loading = !known && !listed;
  useEffect(() => { setError(''); }, [attempt, warm]);
  useEffect(() => {
    if (known) return;
    const abort = new AbortController();
    setListed(undefined);
    void fetch(appUrl(`/api/printer-connections/${encodeURIComponent(printer)}/camera`), { signal: abort.signal }).then(async (r) => {
      if (!r.ok) throw await responseError(r);
      const result = await r.json() as { cameras: Camera[] };
      if (!abort.signal.aborted) setListed(result.cameras);
    }).catch((e: unknown) => { if (!abort.signal.aborted) setError(e instanceof Error ? e.message : 'Camera unavailable'); });
    return () => abort.abort();
  }, [printer, attempt, !known]);
  const camera = cameras.find((x) => x.id === selected) ?? cameras[0];
  if (error || (!loading && !camera)) {
    const why = error.replace(/^Camera unavailable\.?\s*/i, '');
    return <section className="device-camera device-camera-off" aria-label="Camera"><PrinterStill cover={cover} />
      {error && <div className="device-camera-why" role="status"><strong>Camera unavailable</strong>{why && <span>{why}</span>}
        <button type="button" className="btn" onClick={() => retry(attempt + 1)}>Reconnect</button></div>}</section>;
  }
  return <section ref={frame} className={`device-camera ${watching ? '' : 'camera-hidden'}`} aria-label="Camera">
    {!watching ? <div className="device-camera-hidden"><span>Camera hidden</span><button type="button" className="btn" onClick={() => watch(true)}>Show camera</button></div>
      : <><div className="device-camera-frame" style={{ aspectRatio: ratio }}>
        {loading ? <p role="status">Connecting camera…</p>
          : !camera ? <p>No LAN camera set up</p>
          : camera.format === 'mjpeg' ? <MJPEGCamera key={`${camera.url}:${attempt}`} url={camera.url} onError={setError} onRatio={setRatio} />
          : camera.format === 'webrtc' ? <WebRTCCamera key={`${camera.url}:${attempt}`} url={camera.url} onError={setError} onRatio={setRatio} />
          : <MP4Camera key={`${camera.url}:${attempt}`} url={camera.url} onError={setError} onRatio={setRatio} />}
      </div><div className="device-camera-toolbar">
        <span className="device-camera-label">{cameraLabel ?? camera?.name ?? 'Camera'}</span>
        {cameras.length > 1 && <select aria-label="Camera" value={camera?.id ?? ''} onChange={(e) => { select(e.target.value); setError(''); }}>{cameras.map((x) => <option key={x.id} value={x.id}>{x.name}</option>)}</select>}
        {light != null && <button type="button" aria-label={lightLabel} aria-pressed={light} disabled={busy} onClick={onLight}><Icon name={light ? 'monitor_lamp_on' : 'monitor_lamp_off'} size={18} /></button>}
        {camera && <button type="button" aria-label="Fullscreen camera" onClick={fullscreen}><Glyph name="fullscreen" size={18} /></button>}
        {camera && <button type="button" aria-label="Hide camera" onClick={() => watch(false)}><Glyph name="minus" size={18} /></button>}
      </div>{fullscreenError && <span className="device-camera-note" role="status">{fullscreenError}</span>}</>}
  </section>;
}
