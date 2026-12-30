import { OrderBar } from './OrderBar';
import { phoneSheetQuery } from '../workspace-sheet';
import { Skeleton } from './Skeleton';
import { loadSource, noteViewerProgress, viewerFirstMoves, viewerReady, viewerError, scrubViewer } from '../flow/viewer';
import { Suspense, useEffect, useLayoutEffect, useMemo, useReducer, useRef, useState } from 'react';
import { getState, printerPreset, setState, subscribeStore, toast, useStore } from '../state/store';
import { layerOfMove, peekJump, previewFile, setJumpListener, setLoadedStream, takeJump } from '../preview/jump';
import { setCompareWanted, useCompareWanted, useStandardData } from '../compare';
import { useMethods } from '../methods';
import { computeRanges, drawMasks, mergeRanges, EXTENDED_VIEWS, hexToRgb, type ColorContext, type NonplanarColor, type Ranges, type ViewType, type Visibility } from '../preview/colors';
import { loadMoves, prewarmMovesLoader, type LoadHandlers, type PreviewData } from '../preview/data';
import { extendJob, movesSource, setExtendedView, takeStandby, type MovesSource } from '../preview/standby';
import { LIVE_VIEWS, clearLiveFrame, liveFrame, onLiveFrame, seamSpan, setLiveFocus } from '../preview/live-frame';
import { NonplanarHover, explain, type HoverInfo } from '../preview/hover';
import { PreviewScene } from '../preview/PreviewScene';
import { loadSurfaceGrid, useSurfaceGrid } from '../preview/surface-grid';
import { clearanceScale, loadClearanceScale } from '../preview/clearance';
import { Legend } from './PreviewLegend';
import { usePhysics } from './PhysicsPanel';
import type { PhysicsColors } from '../preview/colors';
import { LayerSlider } from './PreviewSliders';
import { EventList, EventMenu, eventTicks } from './LayerEvents';
import { ownsKeys } from '../keys';
import { numberDialog, openFileDialog, slice } from '../actions';
import { toggleViewOption, useViewOptions } from '../plater/viewOptions';
import { filamentColor } from '../plater/filamentColor';
import { setVisibleToolpaths } from '../preview/visible';
import { preloadable } from '../preloadable';
import { filamentTicks, moveAtLine, nextStop, previewStops, type StopKind } from '../preview/stops';
import './preview.css';
import { slotFilaments } from '../profiles/slots';
import { PreflightPanel } from './PreflightPanel';
import { readPreflight, type PreflightFinding } from '../preview/preflight';

const SHOW_STATS = new URLSearchParams(location.search).has('stats');
const ExplainLegend = preloadable(() => import('./PreviewExplain').then((m) => ({ default: m.ExplainLegend })));
const CompareView = preloadable(() => import('./PreviewExplain').then((m) => ({ default: m.CompareView })));
const ViewSwitches = preloadable(() => import('./PreviewExplain').then((m) => ({ default: m.ViewSwitches })));
const SliceDiff = preloadable(() => import('./SliceDiff').then((m) => ({ default: m.SliceDiff })));
const SliceDiffSummary = preloadable(() => import('./SliceDiff').then((m) => ({ default: m.SliceDiffSummary })));
const DoneComparing = preloadable(() => import('./SliceDiff').then((m) => ({ default: m.DoneComparing })));
const MethodsCompare = preloadable(() => import('./MethodsCompare').then((m) => ({ default: m.MethodsCompare })));
const DoneMethods = preloadable(() => import('./MethodsCompare').then((m) => ({ default: m.DoneMethods })));
const setStandardCompare = (on: boolean) => setCompareWanted(on ? 'standard' : null);
const GcodeWindow = preloadable(() => import('./GcodeWindow'));
const ToolPosition = preloadable(() => import('./ToolPosition'));

export const jobColours = () => slotFilaments(getState()).map((_, i) => filamentColor(getState(), i + 1));

export function colorContext(d: PreviewData, ui: Pick<PreviewUi, 'view' | 'nonplanar'>, ranges: Ranges, physics?: PhysicsColors | null): ColorContext {
  const extruderColors = (d.meta.extruder_colors?.length ? d.meta.extruder_colors : jobColours()).map(hexToRgb);
  return { view: ui.view, nonplanar: ui.nonplanar, ranges, extruderColors, colorPrintColors: (d.meta.color_print_colors ?? []).map(hexToRgb), clearance: clearanceScale(), physics: physics ?? undefined };
}

let current: { key: string; file?: File; data: PreviewData; cancel(): void } | null = null;
let coming: { key: string; data: PreviewData; cancel(): void } | null = null;
let live: { header(d: PreviewData): void; chunk(d: PreviewData): void; done(d: PreviewData): void; error(d: PreviewData): void; swapping(d: PreviewData): void; swapped(d: PreviewData): void; stay(): void } | null = null;

export const canExtend = (d: PreviewData) => !!d.sourceUrl && d.sourceUrl === getState().api?.movesUrl(getState().job.id ?? '');

const dropComing = () => { coming?.cancel(); coming = null; };

function startSwap(src: MovesSource) {
  dropComing();
  const mine = (d: PreviewData) => coming?.data === d;
  const on = {
    chunk: (d: PreviewData) => live?.swapping(d),
    done: (d: PreviewData) => {
      if (live) return live.swapped(d);
      current?.cancel();
      current = coming;
      coming = null;
    },
    error: () => live?.stay(),
  };
  const handlers: LoadHandlers = {
    header: () => {},
    chunk: (d) => { if (mine(d)) on.chunk(d); },
    done: (d) => { if (mine(d)) on.done(d); },
    error: (d) => { if (mine(d)) { coming = null; on.error(); } },
  };
  const handle = takeStandby(src.key, handlers) ?? loadMoves(src, handlers, getState().job.colours ?? jobColours());
  coming = { key: src.key, ...handle };
  if (handle.data.error) { coming = null; on.error(); }
  else if (handle.data.done) on.done(handle.data);
  else if (handle.data.loaded) on.chunk(handle.data);
}

function startLoad(src: MovesSource) {
  dropComing();
  current?.cancel();
  loadSource({ id: src.key });
  const mine = (d: PreviewData) => current?.data === d;
  const note = (d: PreviewData) => noteViewerProgress({ id: src.key, loaded: d.loaded, total: d.n, bytes: d.bytes });
  const handlers: LoadHandlers = {
    header: (d) => { if (!mine(d)) return; note(d); live?.header(d); },
    chunk: (d) => { if (!mine(d)) return; note(d); live?.chunk(d); viewerFirstMoves(src.key, d.loaded); },
    done: (d) => mine(d) && (live ? live.done(d) : viewerReady(src.key, d.loaded)),
    error: (d) => mine(d) && (live ? live.error(d) : viewerError(src.key, d.error ?? 'Oops! Couldn\'t load the 3D preview')),
  };
  const handle = takeStandby(src.key, handlers) ?? loadMoves(src, handlers, src.key.startsWith('job:') ? getState().job.colours ?? jobColours() : undefined);
  current = { key: src.key, file: src.file, ...handle };
  setLoadedStream({ key: src.key, data: handle.data });
  if (live || !handle.data.loaded) return;
  note(handle.data);
  if (handle.data.done) viewerReady(src.key, handle.data.loaded); else viewerFirstMoves(src.key, handle.data.loaded);
}

subscribeStore(() => {
  const { job } = getState();
  if (live) return;
  const src = job.state === 'done' && job.id ? source() : null;
  if (src?.key.startsWith('job:')) {
    if (src.key !== current?.key) startLoad(src);
  } else if (current?.key.startsWith('job:')) {
    current.cancel();
    current = null;
    setLoadedStream(null);
  }
});

function source(): MovesSource | null {
  const q = new URLSearchParams(location.search).get('moves');
  if (q) return { key: `url:${q}`, url: q };
  return movesSource(getState().job);
}

const layerShare = (d: PreviewData, k: number) => {
  const L = d.layers, last = L.length - 1;
  if (k <= 0 || last <= 0) return 0;
  if (k >= last) return 1;
  const z0 = L[0].z, z1 = L[last].z;
  return z1 > z0 ? Math.min(1, Math.max(0, (L[k].z - z0) / (z1 - z0))) : k / last;
};

export function sharedRanges(d: PreviewData, other: PreviewData | null, ui: Pick<PreviewUi, 'view' | 'nonplanar' | 'vis'>): Ranges {
  const slope = ui.view === 'nonplanar' && ui.nonplanar === 'slope';
  if (slope) d.computeSlope();
  if (ui.view === 'visible_lines') { d.computeVisibleLines(); other?.computeVisibleLines(); }
  if (!other?.header) return computeRanges(d, ui.vis);
  if (slope) other.computeSlope();
  return mergeRanges(computeRanges(d, ui.vis), computeRanges(other, ui.vis));
}

export interface PreviewUi {
  view: ViewType;
  nonplanar: NonplanarColor;
  vis: Visibility;
  shells: boolean;
  surface: boolean;
}

export function PreviewView() {
  const job = useStore((s) => s.job);
  const objects = useStore((s) => s.objects);
  const host = useRef<HTMLDivElement>(null);
  const sceneRef = useRef<PreviewScene | null>(null);
  const [, bump] = useReducer((x: number) => x + 1, 0);
  const { gcodeWindow } = useViewOptions();
  const openedFile = useStore((s) => s.previewFile), dropped = openedFile?.file;
  const [extendTick, setExtendTick] = useState(0);
  const [data, setData] = useState<PreviewData | null>(current?.data ?? null);
  const [ui, setUi] = useState<PreviewUi>({
    view: 'feature',
    nonplanar: 'shell',
    vis: { travel: false, wipe: false, retract: false, unretract: false, seam: true, hiddenRoles: new Set() },
    shells: false,
    surface: false,
  });
  const ownStatus = data?.sourceUrl && job.id && data.sourceUrl === getState().api?.movesUrl(job.id) ? job.status : undefined;
  const grid = useSurfaceGrid(ownStatus, ui.surface);
  useEffect(() => {
    if (data?.done && ownStatus?.has_surface_grid) loadSurfaceGrid(ownStatus.id).catch(() => {});
  }, [data?.done, ownStatus?.id, ownStatus?.has_surface_grid]);
  const [layers, setLayers] = useState<[number, number]>([0, Number.MAX_SAFE_INTEGER]);
  const [movePos, setMovePos] = useState<number | null>(null);
  const ranges = useRef<Ranges | null>(null);
  const hover = useRef(new NonplanarHover());
  const drawRange = useRef<[number, number]>([1, 1]);
  const [tip, setTip] = useState<(HoverInfo & { x: number; y: number }) | null>(null);
  const tapAt = useRef<{ x: number; y: number } | null>(null);
  const showTip = (e: React.PointerEvent, busy: boolean) => {
    const scene = sceneRef.current;
    const r = host.current!.getBoundingClientRect();
    const x = e.clientX - r.left, y = e.clientY - r.top;
    const cells = !busy && scene ? grid : null;
    if (cells) {
      const cell = scene!.pickSurface(x, y);
      return setTip(cell < 0 ? null : { title: `Top error ${Math.round(cells.rms[cell] * 1000)} µm`, body: '', x, y });
    }
    if (ui.view !== 'nonplanar' || busy || !scene || !data?.states) return tip && setTip(null);
    const id = hover.current.pick(data, scene.camera, r.width, r.height, drawRange.current, ui.vis.hiddenRoles, x, y);
    setTip(id < 0 ? null : { ...explain(data, id, job.status?.record), x, y });
  };
  const lastRanges = useRef(0);
  const loadBump = useRef<{ pending: boolean; timer: number } | null>(null);
  useEffect(() => () => { clearTimeout(loadBump.current?.timer); loadBump.current = null; }, []);
  const bumpLoad = () => {
    if (loadBump.current) return void (loadBump.current.pending = true);
    bump();
    const slot = { pending: false, timer: 0 };
    loadBump.current = slot;
    slot.timer = window.setTimeout(() => {
      loadBump.current = null;
      if (slot.pending) bump();
    }, 100);
  };
  const events = useStore((s) => s.events);
  const [eventMenu, setEventMenu] = useState<{ anchor: DOMRect; layer: number } | null>(null);
  const [oneLayer, setOneLayer] = useState(false);
  const oneBackup = useRef<number | null>(null);
  const methods = !!useMethods();
  const wantedCompare = useCompareWanted();
  const compare = methods ? null : wantedCompare;
  const setCompare = setStandardCompare;

  const [epoch, setEpoch] = useState(0);
  const [restoring, setRestoring] = useState(false);
  const lostCount = useRef(0);
  useEffect(() => {
    const scene = new PreviewScene(host.current!);
    sceneRef.current = scene;
    let retry = 0;
    scene.onLost = () => {
      setRestoring(true);
      retry = window.setTimeout(() => setEpoch((n) => n + 1), Math.min(400 * 2 ** lostCount.current++, 6000));
    };
    const settled = window.setTimeout(() => { lostCount.current = 0; setRestoring(false); }, 1500);
    let lastBump = 0;
    if (SHOW_STATS) scene.onFrame = () => {
      if (performance.now() - lastBump > 500) {
        lastBump = performance.now();
        bump();
      }
    };
    return () => {
      clearTimeout(retry);
      clearTimeout(settled);
      scene.onLost = null;
      scene.dispose();
      sceneRef.current = null;
    };
  }, [epoch]);

  const machine = useStore(printerPreset);
  useEffect(() => sceneRef.current?.setBed(machine), [machine, epoch]);
  useEffect(() => sceneRef.current?.setShells(objects, ui.shells), [objects, ui.shells, epoch]);

  const physics = usePhysics(data, ui.view === 'physics');
  const physicsColors = useRef<PhysicsColors | null>(null);
  physicsColors.current = ui.view === 'physics' ? physics.colors : null;
  const colorCtx = (d: PreviewData) => colorContext(d, ui, ranges.current!, physicsColors.current);
  const other = useStandardData();
  const comparingRef = useRef(false);
  const recolor = (d: PreviewData) => {
    ranges.current = sharedRanges(d, comparingRef.current ? other : null, ui);
    lastRanges.current = performance.now();
    sceneRef.current?.setColors(colorCtx(d));
  };

  const handlers: NonNullable<typeof live> = {
    header: (d) => {
      sceneRef.current?.setData(d);
      setData(d);
      ranges.current = computeRanges(d, ui.vis);
      sceneRef.current?.setColors(colorCtx(d));
      bump();
    },
    chunk: (d) => {
      if (!ranges.current || (ui.view !== 'feature' && performance.now() - lastRanges.current > 500)) recolor(d);
      sceneRef.current?.sync();
      bumpLoad();
    },
    done: (d) => {
      recolor(d);
      if (current) viewerReady(current.key, d.loaded);
      bump();
    },
    error: (d) => {
      sceneRef.current?.clear();
      if (current) viewerError(current.key, d.error ?? 'Oops! Couldn\'t load the 3D preview');
      setData(d);
      bump();
    },
    swapping: (d) => {
      const scene = sceneRef.current;
      if (!scene || !d.header) return;
      if (scene.backData !== d) scene.setBackData(d);
      scene.syncBack(ui.view === 'feature' ? colorCtx(d) : null);
    },
    swapped: (d) => {
      const scene = sceneRef.current, key = coming!.key;
      if (!scene) return;
      const old = data?.layers ?? [], last = d.layers.length - 1;
      const near = (z: number) => { let at = 0; for (let i = 1; i <= last; ++i) if (Math.abs(d.layers[i].z - z) < Math.abs(d.layers[at].z - z)) at = i; return at; };
      const top = !old.length || layers[1] >= old.length - 1 ? Number.MAX_SAFE_INTEGER : near(old[layers[1]].z), low = !old.length || layers[0] <= 0 ? 0 : near(old[Math.min(layers[0], old.length - 1)].z);
      try {
        if (scene.backData !== d) scene.setBackData(d);
        ranges.current = sharedRanges(d, null, ui);
        scene.syncBack(colorCtx(d));
        if (ui.view !== 'feature') scene.recolorBack(colorCtx(d), 0, d.loaded);
        scene.setLive(null);
        scene.promote();
      } catch {
        return handlers.stay();
      }
      const high = Math.min(top, last), [from] = d.layerSpan(oneLayer ? high : low, high), [, to] = d.layerSpan(high, high);
      scene.setDrawState({ range: [from, to], ...drawMasks(ui.vis, false) }, null);
      drawRange.current = [from, to];
      current?.cancel();
      current = coming;
      coming = null;
      setLoadedStream({ key, data: d });
      loadSource({ id: key });
      noteViewerProgress({ id: key, loaded: d.loaded, total: d.n, bytes: d.bytes });
      viewerReady(key, d.loaded);
      setLayers([low, top]);
      setMovePos(null);
      setData(d);
      clearLiveFrame();
      prewarmMovesLoader();
    },
    stay: () => {
      const src = source();
      clearLiveFrame();
      sceneRef.current?.clear();
      ranges.current = null;
      if (src) startLoad(src);
      setData(null);
    },
  };
  const comparingNow = useRef(false);
  const showFrame = (d: PreviewData, low: number, high: number, whole: boolean) => {
    const scene = sceneRef.current, top = d.layers[high], frame = liveFrame();
    if (!scene) return;
    if (!frame || !top || !whole || !LIVE_VIEWS.has(ui.view) || grid || methods || comparingNow.current) return scene.setLive(null);
    if (frame.kind === 'seams') return scene.setLive(frame, seamSpan(frame, d.layers[low].z, top.z));
    if (Math.abs(frame.z - top.z) > 2e-3) return scene.setLive(null);
    scene.setLive(frame, [1, frame.data.n], d.layerSpan(high, high)[0]);
  };
  const restorePreview = (d: PreviewData) => {
    const scene = sceneRef.current;
    if (!d.header || d.error || !scene || scene.holds(d)) return;
    try {
      scene.setData(d);
      recolor(d);
      scene.sync();
    } catch (error) {
      d.error = String(error instanceof Error ? error.message : error);
      if (current?.data === d) current.cancel();
      handlers.error(d);
    }
  };
  useLayoutEffect(() => {
    live = handlers;
    return () => {
      if (live === handlers) live = null;
    };
  });
  useEffect(() => setEventMenu(null), [data]);
  useEffect(() => {
    const src = dropped ? { key: `file:${dropped.name}:${dropped.size}`, file: dropped } : source();
    if (!src) {
      loadSource(null);
      if (current) {
        current.cancel();
        current = null;
        setLoadedStream(null);
      }
      sceneRef.current?.clear();
      setData(null);
      setMovePos(null);
      return;
    }
    const held = current?.key === src.key && current.file === src.file;
    if (!held && !dropped && src.key.startsWith('job:') && current?.key.startsWith('job:') && current.data.done && !current.data.error && data === current.data && sceneRef.current?.holds(data)) {
      startSwap(src);
      return;
    }
    if (!held) {
      sceneRef.current?.clear();
      ranges.current = null;
      startLoad(src);
      setLayers([0, Number.MAX_SAFE_INTEGER]);
      setMovePos(null);
    }
    if (current && (held || current.data.header)) {
      if (held) loadSource({id: src.key});
      if (current.data.error) viewerError(src.key, current.data.error);
      else if (current.data.done) viewerReady(src.key, current.data.loaded);
      setData(current.data);
      restorePreview(current.data);
      return;
    }
    setData(null);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [job.id, job.state, dropped, extendTick]);

  useEffect(() => {
    if (!data?.header || data.error) return;
    recolor(data);
    bump();
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [ui.view, ui.nonplanar, ui.vis, physics.colors]);

  const deformBase = useRef<{ data: PreviewData; pos: Float32Array } | null>(null);
  useEffect(() => {
    const scene = sceneRef.current, d = data, base = deformBase.current;
    const disp = physics.shown?.disp;
    const want = !!d?.done && ui.view === 'physics' && physics.deform > 0 && !!disp && disp.length === d.loaded * 3;
    if (base && (base.data !== d || !want)) {
      base.data.pos.set(base.pos);
      deformBase.current = null;
      if (scene && base.data === d && scene.holds(d)) scene.updatePositions();
    }
    if (!want || !scene || !d || !disp) return;
    if (!deformBase.current) deformBase.current = { data: d, pos: d.pos.slice(0, d.loaded * 3) };
    const src = deformBase.current.pos, k = physics.deform;
    for (let i = 0; i < d.loaded * 3; ++i) d.pos[i] = src[i] + disp[i] * k;
    scene.updatePositions();
  }, [ui.view, physics.deform, physics.shown, data, data?.done]);
  useEffect(() => () => { const b = deformBase.current; if (b) b.data.pos.set(b.pos); deformBase.current = null; }, []);

  const layerCount = data?.layers.length ?? 0;
  const hi = Math.min(layers[1], Math.max(0, layerCount - 1));
  const lo = oneLayer ? hi : Math.min(layers[0], Math.max(0, layerCount - 1));
  const [topFirst, topEnd] = data && layerCount ? data.layerSpan(hi, hi) : [1, 1];
  const topMoves = Math.max(0, topEnd - topFirst);
  const pos = movePos == null ? topMoves : Math.min(movePos, topMoves);
  const setPhysicsCursor = physics.setCursor;
  useEffect(() => { if (ui.view === 'physics') setPhysicsCursor(topFirst + pos - 1); }, [setPhysicsCursor, ui.view, topFirst, pos]);
  const seekOrder = (vertex: number) => {
    if (!data?.layers.length) return;
    const move = Math.max(1, Math.min(data.loaded - 1, vertex));
    const layer = layerOfMove(data, move);
    if (layer === null) return;
    setLayers(([first]) => [Math.min(first, layer), layer]);
    setMovePos(move - data.layers[layer].first + 1);
  };
  useEffect(() => {
    const opened = getState().previewFile;
    if (!opened || current?.file !== opened.file || current.data !== data) return;
    const ready = data.done && !data.error && data.loaded > 0 && /\.(gcode|gco|g|3mf)$/i.test(opened.file.name);
    if (opened.ready !== ready) setState({ previewFile: { ...opened, ready } });
  }, [openedFile, data, data?.done, data?.error]);
  const jumpToStop = (kind: StopKind, forward: boolean) => {
    if (!data?.done) return;
    const move = nextStop(previewStops(data)[kind], topFirst + pos - 1, forward);
    if (move === null) return toast(kind === 'pause' ? 'no_pauses_in_print' : 'no_filament_changes_in_print');
    scrubViewer(move, layerOfMove(data, move) ?? 0);
    seekOrder(move);
  };
  const [jumpTick, setJumpTick] = useState(0);
  useEffect(() => {
    setJumpListener(() => setJumpTick((n) => n + 1));
    return () => setJumpListener(null);
  }, []);
  useEffect(() => {
    const move = peekJump();
    if (move == null || !data?.layers.length) return;
    const k = layerOfMove(data, move);
    if (k === null) return;
    takeJump();
    setLayers([0, k]);
    setMovePos(move - data.layers[k].first + 1);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [data, data?.loaded, data?.done, jumpTick]);
  useEffect(() => {
    if (epoch > 0 && data && current?.data === data) restorePreview(data);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [epoch]);
  useEffect(() => {
    const scene = sceneRef.current;
    if (!scene || !data) return;
    const [s0] = layerCount ? data.layerSpan(lo, hi) : [1];
    const s1 = topFirst + pos;
    drawRange.current = [s0, s1];
    const vis = ui.view === 'physics' && physics.channel === 'string' ? { ...ui.vis, travel: true } : ui.vis;
    scene.setDrawState({ range: [s0, s1], ...drawMasks(vis, !!grid) }, pos < topMoves ? s1 - 1 : null);
    showFrame(data, lo, hi, pos === topMoves);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [data, data?.loaded, data?.done, lo, hi, pos, topFirst, topMoves, ui.vis, ui.surface, ui.view, physics.channel, layerCount, job.status, grid, epoch]);
  useLayoutEffect(() => onLiveFrame(() => { if (data) showFrame(data, lo, hi, pos === topMoves); }));
  useEffect(() => () => onLiveFrame(() => {}), []);
  const focusZ = data?.done && layerCount ? data.layers[hi].z : null;
  useEffect(() => {
    setLiveFocus(focusZ);
    return () => setLiveFocus(null);
  }, [focusZ]);

  (window as unknown as { __preview: unknown }).__preview = {
    scene: sceneRef.current,
    data: current?.data,
    setLayers: (a: number, b: number) => { setLayers([a, b]); setMovePos(null); },
    setMove: (p: number | null) => setMovePos(p),
    setView: (view: ViewType, nonplanar?: NonplanarColor) => setUi((u) => ({ ...u, view, nonplanar: nonplanar ?? u.nonplanar })),
    setVis: (v: Partial<Visibility>, shells?: boolean) => setUi((u) => ({ ...u, vis: { ...u.vis, ...v }, shells: shells ?? u.shells })),
  };

  useEffect(() => { setVisibleToolpaths(data?.done ? { data, layers: [lo, hi] } : null); }, [data, data?.done, lo, hi]);
  useEffect(() => () => setVisibleToolpaths(null), []);
  useEffect(() => { oneBackup.current = null; }, [layerCount]);
  const toggleOneLayer = () => {
    if (!layerCount) return;
    const top = layerCount - 1, cur = Math.min(layers[1], top);
    if (oneLayer) {
      oneBackup.current = cur;
      setLayers([0, Number.MAX_SAFE_INTEGER]);
    } else {
      const back = oneBackup.current === null || oneBackup.current > top ? Math.floor(top / 2) : oneBackup.current;
      setLayers([0, cur === top ? back : cur]);
    }
    setOneLayer(!oneLayer);
    setMovePos(null);
  };
  const jumpToLayer = () => {
    if (!layerCount) return;
    void numberDialog('Jump to layer', `Jump to layer (1–${layerCount}):`, hi + 1, 1, layerCount).then((n) => {
      if (n === null) return;
      setLayers(([a]) => [Math.min(a, n - 1), n - 1]);
      setMovePos(null);
    });
  };

  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      if (ownsKeys(e) || e.ctrlKey || e.metaKey || e.altKey || getState().tab !== 'preview') return;
      if (['ArrowUp', 'ArrowDown', 'PageUp', 'PageDown', 'ArrowLeft', 'ArrowRight', 'Home', 'End'].includes(e.key)) scrubViewer(topFirst + pos - 1, hi);
      if (['ArrowUp', 'ArrowDown', 'PageUp', 'PageDown'].includes(e.key)) {
        const d = (e.key.endsWith('Up') ? 1 : -1) * (e.key.startsWith('Page') ? 10 : e.shiftKey ? 5 : 1);
        setLayers(([a, b]) => [a, Math.max(a, Math.min(layerCount - 1, Math.min(b, layerCount - 1) + d))]);
        setMovePos(null);
      } else if (e.key === 'ArrowLeft' || e.key === 'ArrowRight') {
        const d = e.key === 'ArrowRight' ? 1 : -1;
        setMovePos((p) => Math.max(1, Math.min(topMoves, (p ?? topMoves) + d)));
      } else if (e.key === 'c' || e.key === 'C') toggleViewOption('gcodeWindow');
      else if (e.key === 'l' || e.key === 'L') toggleOneLayer();
      else if (e.key === 'G' && e.shiftKey) jumpToLayer();
      else if (e.key.toLowerCase() === 'p') jumpToStop('pause', !e.shiftKey);
      else if (e.key.toLowerCase() === 't') jumpToStop('filament', !e.shiftKey);
      else if (e.key === 'Home') setMovePos(1);
      else if (e.key === 'End') setMovePos(null);
      else return;
      e.preventDefault();
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [layerCount, topMoves, oneLayer, layers, hi, topFirst, pos, data]);

  const ticks = useMemo(() => { const own = data?.layers.length ? eventTicks(events, data.layers) : []; return data ? [...own, ...filamentTicks(data, own)] : own; }, [events, data, data?.done, layerCount]);
  const record = ownStatus?.record;
  const comparing = !!compare && !!record && !job.stale;
  const preflight = useMemo(() => readPreflight(record), [record]);
  const [finding, setFinding] = useState<PreflightFinding | null>(null);
  useEffect(() => setFinding(null), [preflight]);
  useEffect(() => {
    if (finding) sceneRef.current?.setMark([finding.x, finding.y, finding.z], finding.severity === 'error' ? '--danger' : '--status-warn');
    else sceneRef.current?.setMark(null);
  }, [finding, epoch]);
  const showFinding = (next: PreflightFinding | null) => {
    setFinding(next);
    if (!next || !data?.layers.length) return;
    const move = moveAtLine(data, next.line), layer = next.line ? layerOfMove(data, move) ?? 0 : 0;
    scrubViewer(move, layer);
    setLayers(([first]) => [Math.min(first, layer), layer]);
    setMovePos(null);
  };
  comparingRef.current = comparing;
  comparingNow.current = !!compare;
  useEffect(() => {
    if (!data?.header || data.error) return;
    recolor(data);
    bump();
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [other, other?.done, comparing]);
  const hasGrid = !!ownStatus?.has_surface_grid;
  const before = comparing && compare === 'previous';
  const explainKey = useMemo(() => methods ? <Suspense fallback={null}><MethodsCompare /></Suspense> : data && record && (
    <Suspense fallback={null}>
      {comparing && compare === 'previous' ? <><SliceDiff data={data} record={record} /><div className="np-toggles"><ViewSwitches ui={ui} setUi={setUi} hasSurfaceGrid={hasGrid} /></div></>
        : <ExplainLegend data={data} record={record} hasSurfaceGrid={hasGrid} ui={ui} setUi={setUi} compare={comparing && compare === 'standard'} setCompare={setCompare} />}
    </Suspense>
  ), [data, data?.done, record, hasGrid, ui, comparing, compare, setCompare, methods]);
  useEffect(() => sceneRef.current?.setSurface(data?.error ? null : grid), [grid, data, data?.error, epoch]);
  useEffect(() => {
    void loadClearanceScale(record).then((changed) => { if (changed && data?.header && !data.error && current?.data === data) { recolor(data); bump(); } });
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [record]);
  useEffect(() => {
    setExtendedView(EXTENDED_VIEWS.has(ui.view));
    if (!data?.header || data.header.extended || !EXTENDED_VIEWS.has(ui.view)) return;
    const id = getState().job.id;
    if (!dropped && id && canExtend(data)) {
      extendJob(id);
      setExtendTick((t) => t + 1);
    } else setUi((u) => ({ ...u, view: 'feature' }));
  }, [data, ui.view]);
  const status = job.state === 'running' || job.state === 'submitting'
    ? null
    : !data && !source() && !dropped
    ? job.state === 'done' || methods ? null : objects.length ? 'Not sliced yet' : 'Plate is empty'
    : data?.error
      ? /^404 /.test(data.error)
        ? 'The slicing service didn\'t generate 3D preview data for this job, but you can still export your sliced file!'
        : `Oops! Couldn't load toolpaths: ${data.error}`
      : null;

  return (
    <div
      className={comparing ? 'preview compare' : 'preview'}
      onDragOver={(e) => e.preventDefault()}
      onDrop={(e) => {
        const f = e.dataTransfer.files[0];
        if (f && /\.(moves|bin|gz)$/i.test(f.name)) {
          e.preventDefault();
          e.stopPropagation();
          previewFile(f);
        }
      }}
    >
      <div
        ref={host}
        className="preview-canvas"
        onPointerLeave={(e) => e.pointerType === 'mouse' && setTip(null)}
        onPointerMove={(e) => {
          if (e.pointerType !== 'mouse') return e.buttons && tip && setTip(null);
          showTip(e, e.buttons !== 0);
        }}
        onDoubleClick={(e) => {
          const move = data?.header ? sceneRef.current?.pick(e.clientX, e.clientY) : null;
          if (move == null) return;
          scrubViewer(move, layerOfMove(data!, move) ?? 0);
          seekOrder(move);
        }}
        onPointerDown={(e) => (tapAt.current = { x: e.clientX, y: e.clientY })}
        onPointerUp={(e) => {
          const t = tapAt.current;
          tapAt.current = null;
          if (e.pointerType !== 'mouse' && t && Math.hypot(e.clientX - t.x, e.clientY - t.y) < 8) showTip(e, false);
        }}
      />
      {tip && (
        <div className="preview-tip" style={{ left: tip.x + 16, top: tip.y + 16 }}>
          <b>{tip.title}</b>
          {tip.body && <div>{tip.body}</div>}
        </div>
      )}
      {restoring && <div className="preview-status" role="status"><span>Restoring the 3D view…</span></div>}
      {status && !restoring && (
        <div className="preview-status" role="status">
          <span>{status}</span>
          {status === 'Not sliced yet' && <button type="button" className="btn-primary" onClick={() => void slice()}>Slice plate</button>}
          {status === 'Plate is empty' && <button type="button" className="btn-primary" onClick={() => { setState({ tab: 'prepare' }); openFileDialog(); }}>Add model</button>}
        </div>
      )}
      {data?.header && (
        <Legend
          data={data}
          ui={ui}
          setUi={setUi}
          loaded={data.loaded}
          ranges={ranges.current}
          physics={physics}
          scene={sceneRef.current}
          explainOnly={!!grid || methods}
          summary={before ? <Suspense fallback={null}><SliceDiffSummary record={record!} /></Suspense> : undefined}
          headAction={methods ? <Suspense fallback={null}><DoneMethods /></Suspense> : before && <Suspense fallback={null}><DoneComparing /></Suspense>}
          explain={explainKey}
          preflight={preflight && data.done && !methods && !comparing && <PreflightPanel report={preflight} selected={finding} onSelect={showFinding} />}
        />
      )}
      {job.state === 'done' && !methods && !data?.header && !data?.error && (
        <div className={phoneSheetQuery.matches ? 'legend closed' : 'legend'} role="status" aria-busy="true" aria-label="Loading toolpaths">
          <div className="lg-head"><Skeleton width={88} height={14} style={{ margin: '7px 0' }} /></div>
          {!phoneSheetQuery.matches && <><div className="lg-summary">
            {[0, 1].map((i) => <div key={i} className="lg-stat"><Skeleton width={84} height={22} style={{ margin: '2px 0' }} /><Skeleton width={56} height={10} style={{ margin: '3px 0' }} /></div>)}
          </div>
          <div className="lg-scroll"><div className="lg-roles">
            {[70, 60, 75, 55, 80, 65, 50, 60].map((w, i) => <div key={i} className="lg-role-row"><Skeleton block width={14} height={6} /><Skeleton width={`${w}%`} height={10} /><Skeleton width={36} height={10} /></div>)}
          </div></div></>}
        </div>
      )}
      {methods && !data?.header && (
        <div className="legend" aria-label="Legend">
          <div className="lg-head"><Suspense fallback={null}><DoneMethods /></Suspense></div>
          <div className="lg-scroll">{explainKey}</div>
        </div>
      )}
      {comparing && data?.header && (
        <Suspense fallback={null}>
          <CompareView source={compare!} data={data} record={record!} scene={sceneRef.current} ui={ui}
            span={[layerShare(data, lo), layerShare(data, hi)]} />
        </Suspense>
      )}
      {layerCount > 0 && (
        <LayerSlider
          layers={data!.layers}
          lo={oneLayer ? 0 : lo}
          hi={hi}
          oneLayer={oneLayer}
          onChange={(a, b) => {
            setLayers(oneLayer ? ([x]) => [x, b] : [a, b]);
            setMovePos(null);
          }}
          ticks={ticks}
          onPlus={(anchor) => setEventMenu({ anchor, layer: hi })}
        />
      )}
      {layerCount > 0 && (
        <EventList
          onPick={(z) => {
            const i = data!.layers.findIndex((l) => l.z >= z - 1e-3);
            if (i >= 0) setLayers(([a]) => [Math.min(a, i), i]);
          }}
        />
      )}
      {eventMenu && data && (
        <EventMenu
          anchor={eventMenu.anchor}
          layer={eventMenu.layer}
          z={Math.round(data.layers[eventMenu.layer].z * 1e4) / 1e4}
          onClose={() => setEventMenu(null)}
          onJump={jumpToLayer}
        />
      )}
      {layerCount > 0 && topMoves > 0 && (
        <OrderBar data={data!} at={topFirst + pos - 1} onSeek={seekOrder}
          gcodeOpen={gcodeWindow} onGcode={() => toggleViewOption('gcodeWindow')} oneLayer={oneLayer} onOneLayer={toggleOneLayer} />
      )}
      {layerCount > 0 && pos < topMoves && data!.states && topFirst + pos - 1 < data!.loaded && (
        <Suspense fallback={null}><ToolPosition data={data!} at={topFirst + pos - 1} view={ui.view} /></Suspense>
      )}
      {gcodeWindow && layerCount > 0 && topMoves > 0 && (
        <Suspense fallback={null}><GcodeWindow line={data!.gcode[topFirst + pos - 1]} file={dropped} onLine={(line) => { const move = moveAtLine(data!, line); scrubViewer(move, layerOfMove(data!, move) ?? 0); seekOrder(move); }} onClose={() => toggleViewOption('gcodeWindow')} /></Suspense>
      )}
    </div>
  );
}
