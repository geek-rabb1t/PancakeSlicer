import { useEffect, useRef } from 'react';
import { mutation, responseError } from '../api/access';

function waitForIce(peer: RTCPeerConnection, signal: AbortSignal): Promise<void> {
  if (peer.iceGatheringState === 'complete') return Promise.resolve();
  return new Promise((resolve, reject) => {
    const cleanup = () => {
      clearTimeout(timer);
      peer.removeEventListener('icegatheringstatechange', change);
      signal.removeEventListener('abort', abort);
    };
    const change = () => {
      if (peer.iceGatheringState === 'complete') {
        cleanup();
        resolve();
      }
    };
    const abort = () => { cleanup(); reject(signal.reason); };
    const timer = setTimeout(() => { cleanup(); resolve(); }, 5000);
    peer.addEventListener('icegatheringstatechange', change);
    signal.addEventListener('abort', abort, { once: true });
    if (signal.aborted) abort();
  });
}

const mdnsPlaceholder = '192.0.2.1';
const UNREACHABLE = 'This browser has to be on the same network as the printer.', UNSUPPORTED = 'This browser can\'t play this camera\'s video.';

function crealityOffer(sdp: string): string {
  return sdp.split('\r\n').map((line) => {
    if (!line.startsWith('a=candidate:')) return line;
    const fields = line.split(' ');
    if (!fields[4]?.endsWith('.local')) return line;
    fields[4] = mdnsPlaceholder;
    return fields.join(' ');
  }).join('\r\n');
}

export function WebRTCCamera({ url, onError, onRatio }: { url: string; onError(message: string): void; onRatio(ratio: number): void }) {
  const video = useRef<HTMLVideoElement>(null);
  useEffect(() => {
    const element = video.current;
    if (!element) return;
    if (typeof RTCPeerConnection !== 'function') {
      onError(UNSUPPORTED);
      return;
    }
    const abort = new AbortController();
    let peer: RTCPeerConnection | undefined;
    const fail = (message: string) => {
      if (!abort.signal.aborted) onError(message);
    };
    const timeout = setTimeout(() => fail(UNREACHABLE), 20000);
    const loaded = () => clearTimeout(timeout);
    element.addEventListener('loadeddata', loaded, { once: true });

    const start = async () => {
      const connection = new RTCPeerConnection({ iceServers: [] });
      peer = connection;
      connection.addEventListener('connectionstatechange', () => {
        if (connection.connectionState === 'failed') fail(UNREACHABLE);
      });
      connection.addEventListener('track', ({ track, streams }) => {
        if (track.kind !== 'video' || abort.signal.aborted) return;
        element.srcObject = streams[0] ?? new MediaStream([track]);
        void element.play().catch(() => {});
      });
      const transceiver = connection.addTransceiver('video', { direction: 'recvonly' });
      const codecs = RTCRtpReceiver.getCapabilities?.('video')?.codecs.filter((codec) => codec.mimeType.toLowerCase() === 'video/h264');
      if (codecs && !codecs.length) throw new Error(UNSUPPORTED);
      const codec = codecs?.find((entry) => entry.sdpFmtpLine?.includes('packetization-mode=1') && entry.sdpFmtpLine.includes('profile-level-id=42e01f'))
        ?? codecs?.find((entry) => entry.sdpFmtpLine?.includes('packetization-mode=1')) ?? codecs?.[0];
      if (codec) transceiver.setCodecPreferences?.([codec]);
      await connection.setLocalDescription(await connection.createOffer());
      await waitForIce(connection, abort.signal);
      if (abort.signal.aborted || !connection.localDescription) return;
      const offer = { type: connection.localDescription.type, sdp: crealityOffer(connection.localDescription.sdp) };
      const response = await mutation(url, { method: 'POST', signal: abort.signal, headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(offer) }, false, abort.signal, undefined, true);
      if (!response.ok) throw await responseError(response);
      const answer = await response.json() as RTCSessionDescriptionInit;
      if (!abort.signal.aborted) await connection.setRemoteDescription(answer);
    };
    void start().catch((error: unknown) => fail(error instanceof Error ? error.message : 'Camera unavailable'));
    return () => {
      abort.abort();
      clearTimeout(timeout);
      element.removeEventListener('loadeddata', loaded);
      peer?.close();
      element.srcObject = null;
    };
  }, [url, onError]);
  return <video ref={video} autoPlay muted playsInline aria-label="Live printer camera" onResize={(event) => {
    const { videoWidth, videoHeight } = event.currentTarget;
    if (videoWidth && videoHeight) onRatio(videoWidth / videoHeight);
  }}/>;
}
