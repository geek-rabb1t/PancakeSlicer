import { setState, type State } from '../state/store';
import { pickFiles } from '../file-picker';

interface StreamLayers { layers: { first: number }[]; layerEnd: number[] }
let stream: { key: string; data: StreamLayers } | null = null;
export const setLoadedStream = (s: typeof stream) => { stream = s; };

export function layerOfMove(data: StreamLayers, move: number): number | null {
  let lo = 0, hi = data.layers.length - 1, k = -1;
  while (lo <= hi) {
    const mid = (lo + hi) >> 1;
    if (data.layers[mid].first <= move) { k = mid; lo = mid + 1; } else hi = mid - 1;
  }
  return k >= 0 && move < data.layerEnd[k] ? k : null;
}

let pending: number | null = null;
let onJump: (() => void) | null = null;
export function jumpToMove(move: number) {
  pending = move;
  setState({ tab: 'preview' });
  onJump?.();
}
export const takeJump = () => { const m = pending; pending = null; return m; };
export const peekJump = () => pending;
export const setJumpListener = (l: typeof onJump) => { onJump = l; };

let fileSequence = 0;
export const activePreviewFile = (s: State) => s.tab === 'preview' ? s.previewFile : undefined;

export function previewFile(file: File) {
  setState({ tab: 'preview', previewFile: { file, id: 'file:' + ++fileSequence, ready: false } });
}

export function openGcode() {
  pickFiles('.gcode,.GCODE,.gco,.GCO,.g,.G,.3mf,.3MF', ([file]) => {
    if (file) previewFile(file);
  });
}
