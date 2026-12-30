import { DEMO } from '../demo/config';
import { hasPrintableObjects, jobFields, plateSignature } from '../slice-input';
import { documentGeneration, onLeaveDocument } from '../state/history';
import { SLICE_INPUTS, getState, subscribeStore, useStore, type JobView, type State } from '../state/store';
import { blobDigest } from '../api/blobs';
import type { JobRequest } from '../api/types';
import { preference, preferenceText, savedPreferencesSnapshot, subscribeSavedPreferences } from '../saved-preferences';
import { printerReady } from '../workspace-sheet';
import { plateJob, runJob, type JobSink } from '../actions';
import { methodsOpen } from '../methods';
import { slotFilaments } from '../profiles/slots';
import { filamentColor } from '../plater/filamentColor';
import { dropStandby, prepareMoves } from '../preview/standby';
import { clearLiveFrame, liveFocus, showLiveFrame } from '../preview/live-frame';
import { loadPreviewView } from '../components/preview-loader';
import { createMachine, useMachine } from './fsm';
import { untouchedProject } from './project';
import { lease } from './project-lease';
import { summarize, type SliceSummary } from './slice';
import { versionView } from './version-view';

export const AUTO_SLICE = 'orca.auto_slice';
export const LOST = 'auto_slice_lost';
const IDLE_MS = 500, LIVE_MS = 60, HEAVY_S = 8;

export interface AutoRun {
  signature: string;
  colours: string[];
  id?: string;
  pct: number;
  stage: string;
  submitted: boolean;
  open: boolean;
  job?: JobView;
  sink: JobSink | null;
  stop(): void;
}

type AutoState = 'idle' | 'waiting' | 'slicing' | 'ready';
type AutoEvent = { type: 'EDIT' } | { type: 'STOP' } | { type: 'NOW' } | { type: 'READY'; run: AutoRun } | { type: 'FAIL'; run: AutoRun; again?: boolean } | { type: 'TAKE' } | { type: 'REFUSE'; signature: string };
interface AutoContext { run: AutoRun | null; refused: string | null }

const drop = (c: AutoContext) => { c.run?.stop(); dropStandby(); return { run: null }; };
const fail = (c: AutoContext, e: { run: AutoRun; again?: boolean }) => (clearLiveFrame(), { ...drop(c), ...(e.again ? {} : { refused: e.run.signature }) });
const refuse = { target: 'idle', action: (c: AutoContext, e: { signature: string }) => (clearLiveFrame(), { ...drop(c), refused: e.signature }) } as const;
const mine = (c: AutoContext, e: { run: AutoRun }) => c.run === e.run;
const live = { EDIT: { target: 'waiting', action: drop }, STOP: { target: 'idle', action: (c: AutoContext) => { clearLiveFrame(); return drop(c); } }, TAKE: { target: 'idle', action: () => ({ run: null }) }, REFUSE: refuse } as const;

export const autoSlice = createMachine<AutoState, AutoEvent, AutoContext>({
  id: 'auto-slice', initial: 'idle', context: { run: null, refused: null },
  states: {
    idle: { on: { EDIT: 'waiting', REFUSE: refuse } },
    waiting: { after: { ms: () => following() ? LIVE_MS : IDLE_MS, target: 'slicing' }, on: { EDIT: 'waiting', STOP: { target: 'idle', action: () => clearLiveFrame() }, NOW: 'slicing', REFUSE: refuse } },
    slicing: { entry: () => ({ run: begin() }), on: { ...live,
      READY: { target: 'ready', guard: mine },
      FAIL: { target: 'idle', guard: mine, action: fail } } },
    ready: { on: { ...live, FAIL: { target: 'idle', guard: mine, action: fail } } },
  },
});

export const autoSliceOn = () => preferenceText(AUTO_SLICE) !== '0';
const following = (s = getState()) => s.tab === 'preview' && !s.previewFile && s.job.state === 'done' && !!s.job.id && !s.job.calib && !methodsOpen();

const heavy = new Map<string, number[]>();
const plateKey = (s: State, generation = documentGeneration()) => `${generation}:${s.plateIndex}`;
export function sliceCost(s: State): NonNullable<JobSink['spent']> {
  const key = plateKey(s);
  return (seconds, finished) => {
    if (seconds > HEAVY_S) heavy.set(key, s.objects.map((o) => o.id));
    else if (finished) heavy.delete(key);
  };
}
const heavyPlate = (s: State) => heavy.get(plateKey(s))?.every((id) => s.objects.some((o) => o.id === id)) ?? false;

const allowed = (s: State) => !DEMO && !!s.api && !s.api.mock && savedPreferencesSnapshot().hydrated && autoSliceOn()
  && s.profileLibraryLoad.state === 'ready' && (s.tab === 'preview' ? !s.previewFile : s.tab === 'prepare' && !untouchedProject()) && !document.hidden
  && s.job.state !== 'running' && s.job.state !== 'submitting' && hasPrintableObjects(s) && printerReady(s) && !heavyPlate(s)
  && !methodsOpen() && !['viewing', 'lost'].includes(lease.get().value) && versionView.get().value === 'latest';

const answered = (s: State, signature: string) => signature === autoSlice.get().context.refused
  || s.job.plateSignature === signature && !s.job.calib && !s.job.stale && (s.job.state === 'done' || s.job.state === 'failed');

let claims: Promise<unknown> = Promise.resolve();
function claim(run: AutoRun) {
  const { api } = getState();
  if (api && run.id) claims = api.claim(run.id).then((kept) => { if (!kept) run.sink?.failed('', LOST); });
}
export function attachAutoSlice(run: AutoRun, sink: JobSink) {
  run.sink = sink;
  claim(run);
}

const QUICK_KEYS = /^(sparse_infill_|infill_|wall_loops$|wall_generator$|wall_sequence$|seam_|top_shell_|bottom_shell_|top_surface_|bottom_surface_|internal_solid_infill_|ironing_|brim_|skirt_|only_one_wall_|(outer|inner)_wall_(speed|line_width)$)/;
interface Repeat { state: State; request: JobRequest; uploaded: { name: string; sha256: string }[]; trim(s: State): State }
let repeat: Repeat | null = null, begun = 0;

async function remember(state: State, request: JobRequest) {
  const [{ slicedSlots }, ...sums] = await Promise.all([import('../printers/slot-check'), ...request.files.map((f) => blobDigest(f.blob))]);
  repeat = { state, request, uploaded: request.files.map((f, i) => ({ name: f.name, sha256: sums[i] })), trim: slicedSlots };
}

function repeated(s: State): JobRequest | null {
  const r = repeat;
  if (!r || !following(s) || s.project || SLICE_INPUTS.some((k) => k !== 'dirty' && k !== 'resolved' && k !== 'catalogReads' && s[k] !== r.state[k])) return null;
  const now = s.dirty, was = r.state.dirty;
  if (Object.keys(now).some((k) => k !== 'process' && now[k as keyof typeof now] !== was[k as keyof typeof was])) return null;
  const keys = new Set([...Object.keys(now.process), ...Object.keys(was.process)]);
  for (const k of keys) if (String(now.process[k]) !== String(was.process[k]) && !QUICK_KEYS.test(k)) return null;
  return { ...r.request, ...jobFields(r.trim(s)), uploaded: r.uploaded };
}

function begin(): AutoRun | null {
  begun = performance.now();
  const s = getState(), api = s.api;
  const signature = api && allowed(s) ? plateSignature(s) : null;
  if (!api || signature === null || answered(s, signature)) {
    queueMicrotask(() => { if (!autoSlice.get().context.run) autoSlice.send({ type: 'STOP' }); });
    return null;
  }
  let stopped = false, abort = () => {};
  const run: AutoRun = {
    signature, colours: slotFilaments(s).map((_, i) => filamentColor(s, i + 1)), pct: 0, stage: 'uploading', submitted: false, open: false, sink: null,
    stop() {
      stopped = true;
      abort();
      if (run.job?.id && !run.sink) void api.cancel(run.job.id, true).catch(() => undefined);
    },
  };
  const submit = (request: JobRequest) => {
    run.submitted = true;
    const focus = following(s) ? liveFocus() : null;
    abort = runJob(api, { ...request, priority: 'speculative', ...(focus === null ? {} : { live: true, focus }) }, signature, {
      frame: (data) => { if (!run.job) showLiveFrame(data); },
      progress: (p) => {
        const accepted = !run.id && !!p.id;
        Object.assign(run, p);
        if (run.sink && accepted) claim(run);
        run.sink?.progress(p);
      },
      done: (job) => {
        const first = !run.job;
        run.job = { ...job, colours: run.colours };
        if (run.sink) return run.sink.done(run.job);
        if (!first) return;
        void loadPreviewView();
        if (!following()) void prepareMoves(run.job).catch(() => undefined);
        autoSlice.send({ type: 'READY', run });
        if (following()) void import('../actions').then((m) => { if (autoSlice.get().context.run === run) m.adoptAutoSlice(true); });
      },
      failed: (error, code) => {
        repeat = null;
        const dropped = code === 'job_canceled' || code === 'couldnt_find_slice_job';
        if (run.sink) run.sink.failed(error, run.id && !dropped ? code : LOST);
        else autoSlice.send({ type: 'FAIL', run, again: dropped || code === 'connection_lost' || code === 'blob_missing' });
      },
      spent: sliceCost(s),
    });
  };
  const again = repeated(s);
  if (again) {
    submit(again);
    return run;
  }
  void (async () => {
    await claims;
    const request = await plateJob(s, false).catch(() => null);
    if (stopped) return;
    if (!request || typeof request === 'string') return autoSlice.send({ type: 'FAIL', run });
    submit(request);
    void remember(s, request).catch(() => undefined);
    if (run.open && getState().tab === 'preview') void import('../actions').then((m) => m.adoptAutoSlice(true));
  })();
  return run;
}

export function takeAutoSlice(signature: string): AutoRun | null {
  const { run } = autoSlice.get().context;
  if (!run?.submitted || run.signature !== signature) { stopAutoSlice(); return null; }
  autoSlice.send({ type: 'TAKE' });
  return run;
}

export const stopAutoSlice = () => autoSlice.send({ type: 'STOP' });
export const refuseAutoSlice = () => autoSlice.send({ type: 'REFUSE', signature: plateSignature(getState()) });

export function openAutoSlice(): boolean {
  if (autoSlice.get().value === 'waiting') autoSlice.send({ type: 'NOW' });
  const { run } = autoSlice.get().context;
  if (!run) return false;
  if (!run.submitted) run.open = true;
  return run.submitted;
}

let started = false;
export function startAutoSlice() {
  if (started || DEMO) return;
  started = true;
  let seen = getState(), visible = !document.hidden;
  const arm = () => {
    const s = getState(), on = allowed(s), first = autoSlice.get().value !== 'waiting' && performance.now() - begun > LIVE_MS;
    autoSlice.send({ type: on ? 'EDIT' : 'STOP' });
    if (on && first && repeated(s)) autoSlice.send({ type: 'NOW' });
  };
  const settle = () => {
    const { value, context } = autoSlice.get(), s = getState();
    if (value !== 'idle' && answered(s, plateSignature(s))) { stopAutoSlice(); return; }
    if (value === 'waiting') { if (!allowed(s)) stopAutoSlice(); }
    else if (value === 'idle' && allowed(s) && !s.job.calib && !answered(s, plateSignature(s))) arm();
    else if (context.run && !autoSliceOn()) stopAutoSlice();
  };
  subscribeStore(() => {
    const s = getState(), was = seen;
    seen = s;
    if (s.docRevision !== was.docRevision) {
      const { run } = autoSlice.get().context;
      if (!run || plateSignature(s) !== run.signature) arm();
    } else if (s.tab !== was.tab || s.api !== was.api || s.job.state !== was.job.state || s.job.plateSignature !== was.job.plateSignature || s.job.stale !== was.job.stale || s.profileLibraryLoad !== was.profileLibraryLoad) settle();
  });
  let on = preference(AUTO_SLICE), hydrated = savedPreferencesSnapshot().hydrated;
  subscribeSavedPreferences(() => {
    const next = savedPreferencesSnapshot().hydrated;
    if (on === preference(AUTO_SLICE) && hydrated === next) return;
    on = preference(AUTO_SLICE); hydrated = next;
    settle();
  });
  document.addEventListener('visibilitychange', () => { if (visible !== !document.hidden) { visible = !document.hidden; if (visible) settle(); } });
  lease.subscribe(settle);
  versionView.subscribe(settle);
  onLeaveDocument(stopAutoSlice);
  settle();
}

export interface Estimate { summary: SliceSummary; fresh: boolean }
let last: { generation: number; plate: number; summary: SliceSummary; job: JobView } | null = null;
export function useEstimate(): Estimate | null {
  const { value, context } = useMachine(autoSlice);
  const job = useStore((s) => s.job), plate = useStore((s) => s.plateIndex);
  const generation = documentGeneration();
  const shown = job.state === 'done' && !job.stale && !job.calib ? job : value === 'ready' ? context.run?.job : undefined;
  if (shown && last?.job !== shown) last = { generation, plate, summary: summarize(shown), job: shown };
  if (!last || last.generation !== generation || last.plate !== plate) return null;
  if (shown) return { summary: last.summary, fresh: true };
  return value === 'waiting' || value === 'slicing' || job.state === 'running' || job.state === 'submitting' ? { summary: last.summary, fresh: false } : null;
}
