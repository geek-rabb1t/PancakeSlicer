import { ownValues } from './profiles/view';
import { failureCode, responseError, type ApiError } from './api/access';
import { preferenceText, savePreferences } from './saved-preferences';
import { prepareProfileLibraryHydration } from './profiles/library-hydration';
import { beginBusy, startupBusy, withBusy, type BusyToken } from './state/busy';
import { beginSlicePreview, bindSlicePreview } from './flow/preview-navigation';
import { project as projectFlow } from './flow/project';
import { app } from './flow/app';
import { importing } from './flow/import';
import { output } from './flow/output';
import { LOST, attachAutoSlice, openAutoSlice, refuseAutoSlice, sliceCost, stopAutoSlice, takeAutoSlice } from './flow/auto-slice';
import { standbyReady } from './preview/standby';
importing.machine.subscribe((s) => {
  if (s.value === 'running') app.send({ type: 'IMPORT' });
  else if (app.get().value !== 'booting') app.send({ type: 'SETTLED', hasObjects: getState().objects.length > 0 });
});
import type * as THREE from 'three';
import { T3 } from './three-runtime';
import type { Config, ConfigValue, JobRequest, JobStatus, PresetType } from './api/types';
import { sliceProgress } from './api/progress';
import { connect, surfaceConfigBlocker, type Api } from './api/client';
import { validateProfileSubmission } from './profiles/submission';
import { shortTime } from './preview/format';
import { exportKind } from './export-format';
import { calibProject, firstLayer, hasPrintableObjects, jobFields, outputKind, plateSignature } from './slice-input';
import { readsStressFile } from './stress';
import { arrange, bakeStl, bedBounds, fillWith, freeSpots, instanceBox, loadMesh, loadProject, nearestFreeSpot, nextFreeSpot, parsePoints, partMatrix, plateJson, outsideBed } from './plater/geometry';
import { copiesIn, plainName } from './plater/object-names';
import { arrangeSettings } from './plater/arrangeSettings';
import type { ProjectItem } from './plater/threemf';
import { projectEdits } from './plater/projectTransforms';
import type { DiskLink } from './plater/reimport';
import { turnToFit } from './plater/turnToFit';
import { confirmDialog, numberDialog, promptDialog } from './components/Ask';
import { savedStepOptions, stepImportDialog, type StepImportOptions } from './components/StepImportDialog';
import {
  IDLE_JOB, PRESET_META, effectiveConfig, getState, newId, presetEdits, printerPreset, resolvePreset, selectPrinter, setState, toast, type JobView, type PlateObject, type State, type Volume,
} from './state/store';
import { captureUndo, documentGeneration, leaveDocument, newDocument, undoable } from './state/history';
import { clearPlateJobs, currentPlates, packing } from './plater/plates';
import { nativeSupportCapable } from './settings-env';
import { preferredHeight } from './profiles/context';
import { loadPreviewView } from './components/preview-loader';
import { slotFilaments } from './profiles/slots';
import { filamentColor } from './plater/filamentColor';
import { DEMO } from './demo/config';
import { recordWarnings } from './engine-warnings';
import { pickFiles } from './file-picker';
import { calibrationRun, rememberCalibration } from './calibration-result';

export async function init() {
  app.send({ type: 'BOOT' });
  try { indexedDB.deleteDatabase('pancake.library'); } catch {}
  const api = await connectService();
  setState({ api }); startupBusy.relabel('Loading presets');
  if (!api.mock) {
    void import('./plater/orientPrompt').then((m) => m.startOrientPrompt());
    void import('./plater/wipeTower').then((m) => m.startWipeTower());
  }
  if (!api.mock) void import('./printers/connections').then((m) => m.followConnections());
  await loadCatalog();
}

async function connectService(): Promise<Api> {
  for (let delay = 500, wait = 5000; ; delay = Math.min(delay * 2, 5000), wait = Math.min(wait * 2, 15_000)) {
    try { return await connect(wait); } catch {  }
    await new Promise<void>((resolve) => {
      const done = () => { clearTimeout(timer); window.removeEventListener('online', done); resolve(); };
      const timer = setTimeout(done, delay); window.addEventListener('online', done);
    });
  }
}

export async function loadCatalog() { await (await import('./profiles/catalog-startup')).loadCatalog(); }

function switchingChanges(s: State, type: PresetType, slot = 0): Config {
  const name = type === 'machine' ? s.printer : type === 'process' ? s.process : slotFilaments(s)[slot];
  const { config, record } = resolvePreset(s, type, name);
  const project = type === 'filament' ? s.projectPresets?.filaments[slot] : s.projectPresets?.[type];
  const text = (v: ConfigValue) => JSON.stringify(Array.isArray(v) ? v.map(String) : String(v));
  const baseline = Object.fromEntries(Object.entries(project ?? {}).filter(([k, v]) =>
    !PRESET_META.test(k) && (config[k] === undefined || text(v) !== text(config[k]))));
  return { ...(type === 'process' ? {} : ownValues(type, record)), ...baseline, ...presetEdits(s, type, slot) };
}

export function switchPreset(type: PresetType, slot: number, name: string, edits: 'discard' | 'transfer' = 'transfer') {
  const result=undoable(type === 'machine' ? 'Change printer' : type === 'process' ? 'Change process preset' : 'Change filament preset',
    () => applyPresetSwitch(type, slot, name, edits));
  return result;
}

function applyPresetSwitch(type: PresetType, slot: number, name: string, edits: 'discard' | 'transfer') {
  const before = getState();
  const current = type === 'machine' ? before.printer : type === 'process' ? before.process : slotFilaments(before)[slot];
  let kept = 0, dropped = 0;
  if (name === current) return { kept, dropped };
  const carry = (scope: PresetType, target: string, sourceSlot = 0) => {
    if (edits === 'discard') return {};
    const config = resolvePreset(getState(), scope, target).config;
    return Object.fromEntries(Object.entries(switchingChanges(before, scope, sourceSlot)).filter(([key]) => {
      if (PRESET_META.test(key)) return false;
      if (scope === 'filament' && (key === 'filament_colour' || key === 'default_filament_colour')) return false;
      if (key in config) { kept++; return true; }
      dropped++;
      return false;
    }));
  };
  if (type === 'machine') {
    selectPrinter(name);
    const selected = getState();
    if (selected.printer === name && selected.printer !== before.printer) savePreferences({'orca.printer':name,'orca.vendor':resolvePreset(selected,'machine',name).base?.vendor ?? ''});
    return {kept,dropped};
  }
  const carried = carry(type, name, slot);
  const preferred = type === 'process' ? preferredHeight(before, name) : undefined;
  setState((st) => {
    const filamentEdits = { ...st.filamentEdits };
    let projectPresets = st.projectPresets;
    if (type === 'filament') {
      const filaments = slotFilaments(st).map((f, i) => i === slot ? carried
        : { ...st.projectPresets?.filaments[i], ...filamentEdits[f] });
      slotFilaments(st).forEach((f) => delete filamentEdits[f]);
      delete filamentEdits[name];
      projectPresets = { machine: {}, process: {}, ...projectPresets, filaments };
    } else if (projectPresets) projectPresets = { ...projectPresets, process: {} };
    const patch: Partial<State> = {
      dirty: type === 'process' ? { ...st.dirty, process: carried } : st.dirty,
      filamentEdits,
      projectPresets,
      ...(type === 'process' ? { process: name, ...(preferred ? { processVariant: { layerHeight: preferred } } : {}) } : {}),
    };
    return patch;
  });
  if (type === 'filament') void import('./profiles/slot-writes').then(({ editStrip }) => editStrip((strip) => ({ ...strip, filaments: strip.filaments.map((f, i) => (i === slot ? name : f)) }), 'Filament'));
  void import('./profiles/printer-setups').then((m) => m.saveSelectionStrip());
  return { kept, dropped };
}

export function bedArea() {
  return parsePoints(printerPreset(getState())?.config.printable_area);
}

const bedBlocked = () => parsePoints(printerPreset(getState())?.config.bed_exclude_area);

export async function printerBed(): Promise<THREE.Vector2[]> {
  const answer = await (await import('./flow/resolved')).selectionAnswer();
  const area = parsePoints(answer.printer.values.printable_area);
  if (area.length < 3) throw new Error(`Hmm, ${printerPreset(getState())?.name ?? 'The printer'} doesn't have a bed shape (printable_area).`);
  return area;
}

export async function importFiles(files: FileList | File[], opts: { sourceUrl?: string; canImport?: () => boolean; direct?: boolean; entries?: (FileSystemEntry | null)[]; link?: DiskLink } = {}): Promise<number> {
  let list = [...files];
  const reimport = await import('./plater/reimport');
  opts.entries?.forEach((entry, i) => { if (entry?.isFile && list[i]) reimport.follow(list[i], entry as FileSystemFileEntry); });
  const canImport = opts.canImport ?? (() => true);
  if (!list.length || !canImport()) return 0;
  if (!opts.link) setState({ tab: 'prepare' });
  const generation = documentGeneration();
  let imported = 0;
  for (const file of list.filter((f) => /\.3mf$/i.test(f.name))) {
    imported += await (await import('./plater/import-project')).importObjects(file, false, opts.sourceUrl, canImport, opts.direct);
    if (generation !== documentGeneration() || !canImport()) return imported;
  }
  list = list.filter((f) => !/\.3mf$/i.test(f.name));
  if (!list.length) return imported;
  if (getState().project && false) {
    toast('youre_viewing_imported_3mf');
    return imported;
  }
  const project = !!getState().project;
  for (const f of list) void import('./api/blobs').then(({ blobDigest }) => blobDigest(f)).catch(() => {});
  const step = /\.(step|stp)$/i;
  list = list.filter((f) => /\.(stl|obj|3mf|drc)$/i.test(f.name) || step.test(f.name) ||
    (toast('isnt_supported_3d_model', { name: f.name, value: ', STEP' }), false));
  const steps = list.filter((f) => step.test(f.name)), api = getState().api;
  let options: StepImportOptions | null = opts.link?.step ?? null;
  if (!opts.link && steps.length && api && !api.mock && !DEMO) {
    options = opts.direct ? savedStepOptions() : await stepImportDialog(steps.length === 1 ? `Import ${steps[0].name}` : `Import ${steps.length} STEP files`);
    if (generation !== documentGeneration() || !canImport()) return imported;
    if (!options) list = list.filter((f) => !step.test(f.name));
  }
  if (!list.length) return imported;
  const dispose = (o: PlateObject) => { o.geometry.dispose(); o.volumes?.forEach((v) => v.geometry.dispose()); };
  const task = importing.begin('loading');
  const added: PlateObject[] = [];
  for (const f of list) {
    let busy: BusyToken | undefined;
    try {
      const { geometry, source, volumes, z }: LoadedStep = step.test(f.name) ? await loadStep(f, options, task.signal)
        : { geometry: await loadMesh(f, (pct) => { if (task.current()) { task.progress(pct, 'meshing'); const label = `Loading ${f.name} ${Math.round(pct)}%`; if (busy) busy.relabel(label); else busy = beginBusy(label, task.signal); } }, true), source: f };
      if (!task.current()) { geometry.dispose(); volumes?.forEach((v) => v.geometry.dispose()); break; }
      if (source !== f) reimport.followAs(f, source, options);
      added.push({
        id: newId(), name: source.name, geometry, simplification: geometry.userData.simplification, rotX: 0, rotY: 0, scale: [1, 1, 1], extruder: 1, source, settings: {}, ...(volumes?.length ? { volumes } : {}), ...(opts.sourceUrl ? { sourceUrl: opts.sourceUrl } : {}),
        instances: [{ id: newId(), x: 0, y: 0, rotZ: 0, ...(z ? { z } : {}) }],
      });
    } catch (e) {
      if (!task.current()) break;
      task.fail(e);
      toast('couldnt_load', { name: f.name, detail: e instanceof Error ? e.message : String(e) });
    } finally {
      busy?.end();
    }
  }
  if (!task.current() || !canImport()) { added.forEach(dispose); task.done(); return imported; }
  if (!added.length) { task.done(); return imported; }
  let area: THREE.Vector2[];
  try { area = await printerBed(); }
  catch (e) {
    added.forEach(dispose);
    if (task.current()) { task.fail(e); toast('couldnt_place', { value: added.map((o) => o.name).join(', '), detail: e instanceof Error ? e.message : String(e) }); }
    return imported;
  }
  if (!task.current() || !canImport()) { added.forEach(dispose); task.done(); return imported; }
  const versions = await reimport.newVersions(added, opts.link);
  if (!task.current() || !canImport()) { added.forEach(dispose); task.done(); return imported; }
  if (opts.link && !versions.size) { added.forEach(dispose); task.done(); return imported; }
  const height = Number(printerPreset(getState())?.config.printable_height ?? 0) || Infinity;
  const fresh = added.filter((o) => !versions.has(o)).map((o) => {
    const first = o.instances[0], turn = outsideBed([arrange([o], area)[0]], area, height).size ? turnToFit(o, area, height, bedBlocked()) : null;
    return { ...o, instances: Array.from({ length: copiesIn(o.name) }, (_, i) => ({ ...first, id: i ? newId() : first.id, rotZ: turn ?? first.rotZ })) };
  });
  const simplified = added.flatMap((o) => o.simplification ? [o.simplification] : []);
  if (simplified.length) void import('./simplify/ui').then((m) => m.noteSimplified(simplified));
  const place = (list: PlateObject[]) => list.length && undoable(list.length > 1 ? 'Add objects' : 'Add object', () => setState((s) => {
    const bed = bedBounds(area);
    const objects = !project && !s.objects.length ? arrange(list, area, packing(s, list)) : list.reduce((all, o) => {
      const done = { ...o, instances: [] as PlateObject['instances'] };
      for (const at of o.instances) {
        const one = { ...o, instances: [at] }, placed = done.instances.length ? [...all, done] : all;
        const box = instanceBox(o, at), size = box.getSize(new T3.Vector3()).addScalar(10), c = box.getCenter(new T3.Vector3());
        const near = project ? undefined : nearestFreeSpot(placed, new T3.Vector2(size.x, size.y), bed.center, area);
        let spot = near ? { x: near.x + at.x - c.x, y: near.y + at.y - c.y } : nextFreeSpot(placed, one, area) ?? (project ? bed.center : undefined);
        if (!spot) {
          const packed = arrange([...all, o], area, packing(s, [...all, o]));
          if (!outsideBed(packed, area, Infinity).size) return packed;
          const right = Math.max(bed.max.x, ...placed.flatMap((x) => x.instances.map((i) => instanceBox(x, i).max.x)));
          spot = { x: right + size.x / 2 + at.x - c.x, y: bed.center.y + at.y - c.y };
        }
        done.instances = [...done.instances, { ...at, x: spot.x, y: spot.y }];
      }
      return [...all, done];
    }, s.objects);
    const last = list[list.length - 1];
    return { objects, selected: { object: last.id, instance: last.instances[0].id, allInstances: true } };
  }));
  const news = [...versions.keys()], copies = fresh.filter((o) => o.instances.length > 1);
  const dated = [...getState().objects, ...getState().projectPlates.flatMap((p) => p.objects)].filter((o) => [...versions.values()].some((old) => old.has(o.source)));
  if (news.length) undoable('Update from file', () => { setState((s) => reimport.putVersions(s, versions, area)); place(fresh); });
  else place(fresh);
  const back = captureUndo();
  if (news.length) toast('object_updated', { name: news.length > 1 ? `${news.length} parts` : dated[0].name },
    { action: opts.link ? { label: 'Undo', run: back } : { label: 'Keep both', run: () => { if (back()) place([...news, ...fresh]); } } });
  else if (copies.length) toast('copies_from_name', { n: copies.reduce((n, o) => n + o.instances.length, 0), value: copies.length > 1 ? 's' : '' },
    { action: { label: copies.length > 1 ? 'One of each' : 'Only one', run: () => { if (back()) place(fresh.map((o) => ({ ...o, instances: [o.instances[0]] }))); } } });
  task.done();
  return imported + added.length;
}

type LoadedStep = { geometry: THREE.BufferGeometry; source: File; volumes?: Volume[]; z?: number };

async function loadStep(f: File, options: StepImportOptions | null, signal?: AbortSignal): Promise<LoadedStep> {
  const s = getState();
  if (!s.api || s.api.mock) throw new Error(`Oops! Importing STEP files (${f.name}) requires a connection to the slicing service.`);
  return withBusy(`Loading ${f.name}`, () => meshStep(s, f, options, signal), signal);
}
async function meshStep(s: ReturnType<typeof getState>, f: File, options: StepImportOptions | null, signal?: AbortSignal): Promise<LoadedStep> {
  if (!s.api) throw new Error(`Oops! Importing STEP files (${f.name}) requires a connection to the slicing service.`);
  const { library } = jobFields(s, true);
  const id = await s.api.submit({ library: { ...library, filaments: [], slots: [] }, project: {}, events: [], output: '3mf', files: [{ name: f.name, blob: f }],
    ...(options ? { step_linear_deflection: options.linear, step_angle_deflection: options.angle, step_split_compound: options.split } : {}) }, signal);
  let converted: Blob;
  try {
    if (signal?.aborted) throw new DOMException('Import canceled', 'AbortError');
    await new Promise<void>((resolve, reject) => {
      let unsubscribe = () => {};
      const abort = () => { unsubscribe(); reject(new DOMException('Import canceled', 'AbortError')); };
      signal?.addEventListener('abort', abort, { once: true });
      unsubscribe = s.api!.events(id, {
        progress() {},
        done() { unsubscribe(); signal?.removeEventListener('abort', abort); resolve(); },
        error(message) { unsubscribe(); signal?.removeEventListener('abort', abort); reject(new Error(`${f.name}: ${message}`)); },
      });
    });
    const response = await fetch(s.api.downloadUrl(id), { signal });
    if (!response.ok) throw new Error(`${f.name}: ${response.status} ${response.statusText}`);
    converted = await response.blob();
  } finally {
    void s.api.cancel(id).catch(() => {});
  }
  const stem = f.name.replace(/\.(step|stp|drc)$/i, '');
  let items: ProjectItem[] = [], object: PlateObject | undefined;
  await loadProject(new File([converted], `${stem}.3mf`), {
    items(list) { items = list; },
    mesh(i, geometry, centre) {
      const { name, extruder, part } = items[i];
      if (!part) object = { geometry, rotX: 0, rotY: 0, scale: [1, 1, 1], volumes: [], instances: [{ id: 0, x: centre.x, y: centre.y, z: centre.z, rotZ: 0 }] } as unknown as PlateObject;
      else if (object) object.volumes!.push({ id: newId(), name, type: part.type, ...partMatrix(object.instances[0], geometry, centre), extruder, settings: {} });
    },
    missing() {},
  }, true);
  if (!object) throw new Error(`Oops! We couldn't find any 3D geometry inside ${f.name}.`);
  const { geometry, volumes, instances: [at] } = object;
  return { geometry, volumes, z: at.z! - instanceBox(object, at).min.z, source: new File([await bakeStl(object)], `${stem}.stl`) };
}

export async function openProject(file: File) {
  await (await import('./plater/import-project')).importObjects(file, true);
}

export function emptyPlate(): Partial<State> {
  return {
    tab: 'prepare', objects: [], selected: null, gizmo: 'none', project: null, projectPlates: [], plateIndex: 1,
    projectName: null, projectMaterials: null, projectSlotValues: null, projectSlots: null, projectProfileContexts: {},
    events: [], job: IDLE_JOB, wipeTowerPos: {}, wipeTower: null, cut: null, slant: null, meshErrors: {}, orientPrompts: {},
    orientDismissed: [], orientConfirm: null, recommendedStyle: {}, dialog: null, flushDialog: false, calibDialog: null,
    appDialog: null, contextMenu: null, renaming: null, slideOut: null, settingsFocus: null,
  };
}

export function clearPlate(preserveProfiles = false) {
  clearPlateJobs();
  setState((s) => {
    const cleared = emptyPlate();
    if (preserveProfiles) return cleared;
    const defaults = { printer: '', process: '', processVariant: null, profileSnapshots: null, projectPresets: null,
      dirty: { machine: {}, process: {} }, filamentEdits: {} };
    return { ...cleared, ...defaults, ...prepareProfileLibraryHydration({ ...s, ...cleared, ...defaults }, s.records,
      { startup: true, remembered: preferenceText('orca.printer') }) };
  });
}

let creatingProject:Promise<boolean>|null=null;
export function newProject(preserveProfiles = false):Promise<boolean> {
  if(creatingProject)return creatingProject;
  creatingProject=(async()=>{
    const offerUndo=await replacePlate('New Project','Start a new project? Anything currently on the plate will be cleared.');
    if(!offerUndo)return false;
    if (!preserveProfiles) await (await import('./profiles/transactions')).refreshLibrary(true);
    leaveDocument(); clearPlate(preserveProfiles); newDocument(true); offerUndo();
    return true;
  })().finally(()=>{creatingProject=null;});
  return creatingProject;
}

async function replacePlate(title: string, question: string): Promise<(() => void) | null> {
  const s = getState();
  const projects = await import('./flow/project');
  if (projects.storing()) { try { await projects.flushProject(); } catch { return null; } }
  if (!s.objects.length && !s.projectPlates.some((p) => p.objects.length)) return () => {};
  if (!projects.storing()) return (await confirmDialog(title, question)) ? () => {} : null;
  if (title === 'New Project') return () => {};
  return () => toast('opened', undefined, { action: { label: 'Undo', run: () => { const id = projects.previousProject(); if (id) void projects.openProject(id); } } });
}

export function openProjectDialog() {
  pickFiles('.3mf,.3MF', (files) => openProject(files[0]));
}

export function openFileDialog() { pickModelFiles(importFiles); }

export function pickModelFiles(onFiles: (files: FileList) => unknown) {
  pickFiles(['stl', 'obj', '3mf', 'step', 'stp'].flatMap((e) => [`.${e}`, `.${e.toUpperCase()}`]).join(','), onFiles, true);
}

export function arrangeAll(allPlates = true) {
  const s = getState();
  const locked = !!s.projectPlates.find((p) => p.index === s.plateIndex)?.locked;
  if (locked && !allPlates) return toast('plate_locked');
  if (!s.project && s.api && !s.api.mock) return locked ? toast('plate_locked') : void import('./plater/operations').then((m) => m.arrangeNative());
  const area = bedArea(), { distance, rotation } = arrangeSettings();
  const place = (objects: PlateObject[]) => arrange(objects, area, { ...packing(s), spacing: distance || undefined, rotate: rotation });
  undoable('Arrange', () => setState((st) => ({
    ...(locked ? {} : { objects: place(st.objects) }),
    ...(allPlates && !st.project ? { projectPlates: st.projectPlates.map((p) => (p.index === st.plateIndex || p.locked || !p.objects.length ? p : { ...p, objects: place(p.objects) })) } : {}),
  })));
}

export function addInstance() {
  const s = getState();
  const o = s.objects.find((ob) => ob.id === s.selected?.object);
  if (!o || o.project && (o.project.placeholder)) return;
  const src = o.instances.find((i) => i.id === s.selected!.instance) ?? o.instances[0];
  const spot = nextFreeSpot(s.objects, { ...o, instances: [src] }, bedArea());
  const inst = { id: newId(), x: spot?.x ?? src.x, y: spot?.y ?? src.y, rotZ: src.rotZ, z: src.z, printable: src.printable };
  undoable('Increase Instances', () => setState((st) => {
    const objects = st.objects.map((ob) => (ob.id === o.id ? { ...ob, instances: [...ob.instances, inst] } : ob));
    return { objects: spot ? objects : arrange(objects, bedArea(), packing(st)), selected: { object: o.id, instance: inst.id } };
  }));
}

export function removeInstance() {
  const s = getState();
  const o = s.objects.find((ob) => ob.id === s.selected?.object);
  if (!o || o.instances.length < 2) return;
  const keep = o.instances.slice(0, -1);
  undoable('Decrease Instances', () => setState((st) => ({
    objects: st.objects.map((ob) => (ob.id === o.id ? { ...ob, instances: keep } : ob)),
    selected: { object: o.id, instance: keep[keep.length - 1].id },
  })));
}

export async function setInstanceCount() {
  const s = getState();
  const o = s.objects.find((ob) => ob.id === s.selected?.object);
  if (!o || o.project && (o.project.placeholder)) return;
  const num = await numberDialog('Copies of the selected object', 'Number of copies:', o.instances.length, 0, 1000);
  if (num === null || num === o.instances.length) return;
  undoable(`Set number of copies to ${num}`, () => setState((st) => {
    const cur = st.objects.find((ob) => ob.id === o.id);
    if (!cur) return {};
    if (num === 0) return { objects: st.objects.filter((ob) => ob.id !== o.id), selected: null };
    const src = cur.instances[cur.instances.length - 1], missing = num - cur.instances.length;
    const spots = missing > 0 ? freeSpots(st.objects, { ...cur, instances: [src] }, bedArea(), missing) : [], full = missing > spots.length;
    const next: PlateObject = { ...cur, instances: [...cur.instances.slice(0, num),
      ...Array.from({ length: Math.max(0, missing) }, (_, k) => ({ id: newId(), x: spots[k]?.x ?? src.x, y: spots[k]?.y ?? src.y, rotZ: src.rotZ, z: src.z, printable: src.printable }))] };
    const objects = st.objects.map((ob) => (ob.id === o.id ? next : ob));
    const last = next.instances[next.instances.length - 1];
    return { objects: full ? arrange(objects, bedArea(), packing(st)) : objects, selected: { object: o.id, instance: last.id } };
  }));
}

export function fillBed() {
  const s = getState();
  const o = s.objects.find((ob) => ob.id === s.selected?.object);
  if (!o || o.project && (o.project.placeholder)) return;
  const src = o.instances[o.instances.length - 1];
  const filled = fillWith(s.objects, o, bedArea(), () => ({ id: newId(), x: src.x, y: src.y, rotZ: src.rotZ, z: src.z, printable: src.printable }), packing(s));
  if (!filled) return toast('plate_full_theres_no');
  if (!filled.added) return toast('plate_full_couldnt_fit');
  undoable('Arrange', () => setState({ objects: filled.objects, selected: { object: o.id, instance: o.instances[0].id, allInstances: true } }));
}

export { outputKind } from './slice-input';
export { confirmDialog, numberDialog, promptDialog };

const PROFILES_MOVED = 'Your selected profiles were changed in another tab or device. Slice again to use the latest version.';
export async function jobRequest(s = getState(), saving = false): Promise<JobRequest> {
  if (!saving) {
    if(s.profileLibraryLoad.state!=='ready')throw new Error(s.profileLibraryLoad.state==='failed'?s.profileLibraryLoad.error:'Hang tight—finishing profile setup before slicing.');
    const {flushLibraryWrites}=await import('./profiles/library-writes');await flushLibraryWrites();
    const profiles = validateProfileSubmission(s);
    const [{methodAvailability},{methodSelectionProblem}]=await Promise.all([import('./profiles/method-context'),import('./profiles/capabilities')]);
    const availability=methodAvailability(s), global=effectiveConfig(s,'process');
    const effective=[global,...s.objects.flatMap(o=>[ {...global,...o.settings},...(o.volumes ?? []).map(v=>({...global,...o.settings,...v.settings})),...(o.ranges ?? []).flatMap(r=>(o.volumes?.filter(v=>v.type === 'part') ?? [undefined]).map(v=>({...global,...o.settings,...v?.settings,...r.settings})))])];
    for(const config of effective) {const problem=methodSelectionProblem(availability,config);if(problem) throw new Error(`That slicing method isn't available right now: ${problem.reason}`);}
    const [{readLibrary},{getRecord}]=await Promise.all([import('./persist/profile-library'),import('./profiles/records')]), remote=await readLibrary();
    for (const { key, revision } of profiles) {
      const persisted = getRecord(remote, key);
      if (!persisted || revision !== persisted.revision) throw Object.assign(new Error(PROFILES_MOVED), { code: 'profiles_moved' });
    }
    const configs = [effectiveConfig(s, 'process'), ...s.objects.flatMap((o) =>
      [o.settings, ...o.volumes?.map((v) => v.settings) ?? [], ...o.ranges?.map((r) => r.settings) ?? []])];
    for (const config of configs) {
      const reason = surfaceConfigBlocker(config);
      if (reason) throw new Error(reason);
    }
  }
  const fields = jobFields(s, saving);

  if (s.project) {
    const { added, volumes } = fields.project_edits ? projectEdits(s) : { added: [], volumes: [] };
    const { files } = added.length ? await plateJson(added, firstLayer(s)) : { files: [] };
    const parts = await Promise.all(volumes.map(({ o, k }) => bakeStl({ ...o, geometry: o.volumes![k].geometry }, new T3.Matrix4())));
    return { ...fields, files: [{ name: s.project.name, blob: s.project as Blob }, ...files, ...volumes.map(({ name }, i) => ({ name, blob: parts[i] }))] };
  }
  if (saving && (s.projectPlates.length > 1 || s.projectPlates.some((p) => Object.keys(p.settings).length || p.name || p.locked))) {
    const plates = currentPlates(s);
    const { plate, files } = await plateJson(plates.flatMap((p) => p.objects), firstLayer(s), readsStressFile(s));
    plates.flatMap((p) => p.objects.map(() => p.index)).forEach((index, k) => { plate.objects[k].plate = index; });
    plate.plates = plates.map((p) => ({ index: p.index, name: p.name, settings: Object.fromEntries(Object.entries(p.settings).map(([k, v]) => [k, String(v)])), ...(p.locked ? { locked: true } : {}) }));
    return { ...fields, plate, files };
  }
  const { plate, files } = await plateJson(s.objects, firstLayer(s), readsStressFile(s));
  return { ...fields, plate, files };
}

(window as unknown as { __jobId: unknown }).__jobId = () => getState().job.id;
(window as unknown as { __signature: unknown }).__signature = () => plateSignature(getState());
(window as unknown as { __job: unknown }).__job = async () => {
  const r = await jobRequest();
  return {
    files: r.files.map((f) => `${f.name} (${f.blob.size} bytes)`),
    library: JSON.stringify({ ...r.library, project: r.project }), plate: r.plate && JSON.stringify(r.plate), project_instances: r.project_instances,
    events: r.events.length ? JSON.stringify(r.events) : undefined, output: r.output,
  };
};

let sliceGeneration = 0;

export function outsideVolumeWarning(s = getState()): string | null {
  const machine = printerPreset(s);
  if (!machine || machine.config.printable_area === undefined) return null;
  const objects = s.objects.filter((o) => !o.project?.placeholder);
  if (!objects.length) return null;
  const area = parsePoints(machine.config.printable_area), height = Number(machine.config.printable_height ?? 1e6);
  const outside = outsideBed(objects, area, height), bed = bedBounds(area);
  const lines = objects.flatMap((o) => o.instances.filter((i) => outside.has(i.id)).slice(0, 1).map((i) => {
    const b = instanceBox(o, i), name = plainName(o.name);
    if (b.max.z > height + 1e-3) return `${name} is ${b.max.z.toFixed(1)} mm tall; the printer prints up to ${height} mm.`;
    const past = Math.max(bed.min.x - b.min.x, b.max.x - bed.max.x, bed.min.y - b.min.y, b.max.y - bed.max.y);
    return `${name} sticks out${past > 0.05 ? ` ${past.toFixed(1)} mm` : ''} past the edge of the plate.`;
  }));
  return lines.length ? lines.join('\n') : null;
}

export function turnsToFit(s = getState()): Map<number, number> {
  const area = bedArea(), height = Number(printerPreset(s)?.config.printable_height ?? 0) || Infinity, outside = outsideBed(s.objects, area, height);
  return new Map(s.objects.flatMap((o) => {
    const turn = !o.project && o.instances.some((i) => outside.has(i.id)) ? turnToFit(o, area, height, bedBlocked()) : null;
    return turn === null ? [] : [[o.id, o.instances[0].rotZ + turn] as const];
  }));
}

export function turnOntoBed() {
  const turns = turnsToFit();
  undoable('Turn to fit', () => setState((s) => ({ objects: arrange(s.objects.map((o) => turns.has(o.id) ? { ...o, instances: o.instances.map((i) => ({ ...i, rotZ: turns.get(o.id)! })) } : o), bedArea(), packing(s)) })));
}

export interface JobSink {
  progress(p: { pct: number; stage: string; id?: string }): void;
  done(job: JobView): void;
  failed(error: string, code: string): void;
  spent?(seconds: number, finished: boolean): void;
  frame?(data: string): void;
}

export function runJob(api: Api, request: JobRequest, signature: string, sink: JobSink, calib?: string): () => void {
  let live = true, id: string | undefined, stop: (() => void) | undefined, began = 0, spent = false;
  const quiet = request.priority === 'speculative';
  const spend = (finished: boolean) => { if (began && !spent) sink.spent?.((performance.now() - began) / 1000, finished); spent = true; };
  const submission = new AbortController();
  void (async () => {
    try {
      id = await api.submit(request, submission.signal, (fraction) => live && sink.progress({ pct: Math.round(fraction * 100), stage: 'uploading' }));
      if (!live) return void api.cancel(id, quiet).catch(() => undefined);
      sink.progress({ id, pct: 0, stage: 'queued' });
      const calibLog: string[] = [];
      let pct = 0, resulted = false;
      const complete = (status: JobStatus) => sink.done({ id: id!, state: 'done', pct: 100, stage: 'done', status, plateSignature: signature, warnings: recordWarnings(status.record), ...(calib ? { calib, calibLog } : {}) });
      stop = api.events(id, {
        progress: (e) => {
          if (!live || resulted) return;
          if (e.stage === 'cached') spent = true;
          else if (e.stage !== 'queued') began ||= performance.now();
          const progress = sliceProgress(e);
          if (e.stage === 'verify' && e.pct >= 100 && request.output === 'gcode.3mf') progress.stage = 'Packaging sliced plate';
          if (progress.pct >= pct || progress.queuePosition) sink.progress({ id, ...progress });
          pct = Math.max(pct, progress.pct);
        },
        result: (status) => {
          if (!live || resulted) return;
          resulted = true;
          spend(true);
          complete(status);
        },
        done: (status) => {
          if (!live) return;
          live = false;
          spend(true);
          complete(status);
        },
        error: (msg, code) => {
          if (!live) return;
          live = false;
          sink.failed(msg, code);
        },
        frame: (data) => { if (live && !resulted) sink.frame?.(data); },
        ...(calib ? { log: (stream: string, line: string) => { if (stream === 'stdout' && line.startsWith('calib_')) calibLog.push(line); } } : {}),
      });
    } catch (e) {
      if (!live) return;
      live = false;
      sink.failed(String(e), failureCode(e));
    }
  })();
  return () => {
    const wasLive = live;
    live = false;
    submission.abort();
    stop?.();
    if (wasLive) spend(false);
    if (wasLive && id) void api.cancel(id, quiet).catch(() => undefined);
  };
}

export async function plateJob(s = getState(), ask = true, remap?: (apply: () => void) => State | null): Promise<JobRequest | string | null> {
  const offers = await import('./flow/project-slots');
  if (offers.offerUndecided()) return offers.OFFER_UNDECIDED;
  const outside = outsideVolumeWarning(s);
  if (outside) return outside;
  const slots = await import('./printers/slot-check'), issues = slots.slotIssues(s);
  if (issues.missing.size) {
    const text = [`${slots.missingText(issues)}.`, ...(issues.empty.size ? [`${slots.emptyText(issues)}. Choose its filament under the printer.`] : [])].join('\n');
    if (!slotFilaments(s).some(Boolean)) return text;
    if (!ask || !(await confirmDialog('Oops, that slot isn\'t available', text, ['Move to a free slot', 'Cancel']))) return ask ? null : text;
    const apply = () => slots.remapMissing(issues);
    if (!remap) {
      apply();
      return plateJob(getState(), ask);
    }
    const next = remap(apply);
    return next && plateJob(next, ask, remap);
  }
  if (issues.empty.size) return `${slots.emptyText(issues)}. Choose its filament under the printer first.`;
  const finConflicts = (await import('./plater/supportFins')).supportFinsConflicts(s);
  if (finConflicts) return finConflicts;
  if (nativeSupportCapable(s) && (String(effectiveConfig(s, 'process').support_style) === 'native' || s.objects.some((o) => o.settings.support_style === 'native'))) {
    const conflicts = (await import('./plater/nativeSupport')).nativeSupportConflicts(s);
    if (conflicts && !ask) return conflicts;
    if (conflicts && !(await confirmDialog('Native support', `${conflicts} Would you like to slice anyway?`))) return null;
  }
  return jobRequest(slots.slicedSlots(s));
}

let cancelJob: (() => void) | null = null;

function sliceScope(s: State) {
  const generation = ++sliceGeneration, document = documentGeneration(), projectId = projectFlow.get().context.id, plate = s.plateIndex;
  return () => generation === sliceGeneration && document === documentGeneration() && projectId === projectFlow.get().context.id && plate === getState().plateIndex;
}

const sliceSink = (signature: string, current: () => boolean, navigation: number, extra: Partial<JobView>, finished?: () => void): JobSink => ({
  progress: ({ id, ...p }) => { if (!current()) return; bindSlicePreview(navigation, id); setState(st => id ? {job: {...st.job, id, state: 'running', ...p}} : st.job.state === 'submitting' ? {job: {...st.job, ...p}} : {}); },
  done: (job) => { if (!current()) return; bindSlicePreview(navigation, job.id); finished?.(); setState({job: {...job, ...extra, stale: plateSignature(getState()) !== signature}}); },
  failed: (error, errorCode) => { if (current()) setState(st => ({job: {...st.job, state: 'failed', error, errorCode}})); },
});

export function adoptAutoSlice(open: boolean): boolean {
  const s = getState();
  if (!s.api || s.job.state === 'running' || s.job.state === 'submitting') return false;
  const signature = plateSignature(s), run = takeAutoSlice(signature);
  if (!run) return false;
  const current = sliceScope(s), ready = run.job;
  const shown = open || !!ready && standbyReady(ready) && !curveRefused({ ...s, job: ready });
  const navigation = shown ? 0 : beginSlicePreview(signature);
  if (!shown) bindSlicePreview(navigation, run.id);
  const sink = sliceSink(signature, current, navigation, { colours: run.colours });
  cancelJob = run.stop;
  setState({ tab: shown ? 'preview' : 'prepare', job: ready ?? { id: run.id, state: run.id ? 'running' : 'submitting', pct: run.pct, stage: run.stage, plateSignature: signature } });
  attachAutoSlice(run, { ...sink, failed: (error, code) => {
    if (code !== LOST) return sink.failed(error, code);
    if (!current()) return;
    cancelJob = null;
    setState({ job: IDLE_JOB });
    void slice();
  } });
  return true;
}

export function openPreview() {
  if (getState().tab !== 'preview' && openAutoSlice() && adoptAutoSlice(true)) return;
  setState({ tab: 'preview' });
}

export async function slice(calib?: { kind: string; params: string; head?: string }) {
  if (DEMO) return void toast('demo_no_engine');
  let s = getState();
  if (!s.api || (!calib && !hasPrintableObjects(s)) ||
    s.job.state === 'running' || s.job.state === 'submitting') return;
  if (calib) stopAutoSlice();
  else if (adoptAutoSlice(false)) return true;
  const api = s.api, current = sliceScope(s);
  let signature = plateSignature(s);
  const unchanged = () => current() && getState().api === api && plateSignature(getState()) === signature;
  const [{methodAvailability}, {methodSelectionProblem}] = await Promise.all([import('./profiles/method-context'), import('./profiles/capabilities')]);
  if (!unchanged()) return;
  const methodProblem = methodSelectionProblem(methodAvailability(s), effectiveConfig(s, 'process'));
  if (methodProblem) return void setState({ job: { state: 'failed', pct: 0, stage: '', error: `That slicing method isn't available right now: ${methodProblem.reason}`, errorCode: 'slice_refused' } });
  const { library, output } = jobFields(s);
  const request = calib ? { library, project: calibProject(s, calib.kind), output, events: [], files: [], calib: calib.kind, calib_params: calib.params, calib_head: calib.head }
    : await plateJob(s, true, (apply) => {
      if (!unchanged()) return null;
      apply();
      s = getState();
      signature = plateSignature(s);
      return s;
    }).catch(async (e: unknown) => {
      if ((e as { code?: string }).code !== 'profiles_moved' || !unchanged()) return String(e);
      await (await import('./profiles/transactions')).refreshLibrary();
      if (current()) setState({ job: { state: 'failed', pct: 0, stage: '', error: PROFILES_MOVED, errorCode: 'slice_refused' } });
      return null;
    });
  if (!unchanged() || request === null) return;
  if (typeof request === 'string') return void setState({ job: { state: 'failed', pct: 0, stage: '', error: request, errorCode: 'slice_refused' } });
  const navigation = beginSlicePreview(signature), calibration = calib && calibrationRun(s, calib.kind, calib.params);
  void loadPreviewView();
  setState({ tab: 'prepare', job: { state: 'submitting', pct: 0, stage: 'uploading', plateSignature: signature, calib: calib?.kind, calibration } });
  const colours = slotFilaments(s).map((_, i) => filamentColor(s, i + 1));
  cancelJob = runJob(api, request, signature, {
    ...sliceSink(signature, current, navigation, { calibration, colours }, () => { if (calibration) rememberCalibration(calibration); }),
    ...(calib ? {} : { spent: sliceCost(s) }),
  }, calib?.kind);
  return true;
}

export async function sliceAndSend() {
  const open = () => { const s = getState(); if (canExport(s) && ['prepare', 'preview'].includes(s.tab) && !s.appDialog) setState({ appDialog: 'send' }); };
  if (canExport()) return open();
  if (await slice()) (await import('./flow/slice')).whenFresh(open);
}

export function cancelSlice() {
  void import('./flow/slice').then((m) => m.cancelSlice());
  refuseAutoSlice();
  ++sliceGeneration;
  cancelJob?.();
  cancelJob = null;
  setState({ job: { state: 'canceled', pct: 0, stage: '' } });
}

const stamp = (d: Date) => `${d.getFullYear()}${String(d.getMonth() + 1).padStart(2, '0')}${String(d.getDate()).padStart(2, '0')}-${[d.getHours(), d.getMinutes(), d.getSeconds()].map((n) => String(n).padStart(2, '0')).join('')}`;

function templateBlock(text: string, lookup: (key: string, idx?: string) => string): string | null {
  const tokens = text.match(/"[^"]*"|[a-z_][a-z_0-9]*(?:\[[a-z_0-9]+\])?|\d+(?:\.\d+)?|==|!=|\+/g) ?? [];
  if (tokens.join('').replace(/\s/g, '') !== text.replace(/\s/g, '')) return null;
  let i = 0;
  const word = (w: string) => tokens[i] === w && ++i > 0;
  const value = (): string | null => {
    const t = tokens[i++];
    if (t === undefined || ['if', 'then', 'else', 'elsif', 'endif', '+', '==', '!='].includes(t)) return null;
    if (t.startsWith('"')) return t.slice(1, -1);
    if (/^\d/.test(t)) return t;
    const m = t.match(/^([a-z_][a-z_0-9]*)(?:\[([a-z_0-9]+)\])?$/)!;
    return lookup(m[1], m[2]);
  };
  const sum = (): string | null => {
    let out = value();
    while (out !== null && word('+')) { const next = value(); out = next === null ? null : out + next; }
    return out;
  };
  const test = (): boolean | null => {
    const a = sum();
    if (a === null) return null;
    if (word('==')) { const b = sum(); return b === null ? null : a === b; }
    if (word('!=')) { const b = sum(); return b === null ? null : a !== b; }
    return a !== '' && a !== '0' && a !== 'false';
  };
  const branch = (): string | null => {
    if (!word('if')) return sum();
    let picked: string | null | undefined;
    for (;;) {
      const ok = test();
      if (ok === null || !word('then')) return null;
      const v = sum();
      if (v === null) return null;
      if (ok && picked === undefined) picked = v;
      if (word('elsif')) continue;
      if (word('else')) { const e = sum(); if (e === null) return null; if (picked === undefined) picked = e; }
      return word('endif') ? picked ?? '' : null;
    }
  };
  const out = branch();
  return i === tokens.length ? out : null;
}

export function exportFilename(s = getState(), kind: 'gcode' | 'gcode.3mf' = outputKind(s)): string {
  const base = s.job.calib ?? (s.projectName ?? s.project?.name ?? s.objects[0]?.name)?.replace(/\.(stl|obj|3mf|drc)$/i, '') ?? 'plate';
  const time = Number((s.job.status?.record as { text_summary?: Record<string, string> } | undefined)?.text_summary?.estimated_time_s);
  const firstTool = Math.max(0, Math.min(...s.objects.map((o) => o.extruder - 1)));
  const vars: Config = {
    ...effectiveConfig(s, 'machine'), ...effectiveConfig(s, 'filament'), ...effectiveConfig(s, 'process'),
    input_filename_base: base, initial_tool: firstTool, initial_extruder: firstTool,
    plate_name: s.projectPlates.find((p) => p.index === s.plateIndex)?.name ?? '', plate_number: String(s.plateIndex).padStart(2, '0'), timestamp: stamp(new Date()),
    ...(Number.isFinite(time) ? { print_time: shortTime(time) } : {}),
  };
  let unknown = false;
  const at = (v: ConfigValue | undefined, i: number) => {
    const list = Array.isArray(v) ? v : typeof v === 'string' && v.includes(';') ? v.split(';') : [v];
    return list[Math.min(i, list.length - 1)];
  };
  const lookup = (key: string, idx?: string) => {
    const v = idx === undefined ? vars[key] : at(vars[key], /^\d+$/.test(idx) ? Number(idx) : Number(vars[idx] ?? 0));
    if (v === undefined) unknown = true;
    return String(Array.isArray(v) ? v[0] : v ?? '');
  };
  const name = String(vars.filename_format ?? '').replace(/\{([^{}]*)\}|\[([a-z_]+)(?:\[([a-z_0-9]+)\])?\]/g, (_, block?: string, key?: string, idx?: string) => {
    if (block === undefined) { const v = lookup(key!, idx); if (!v) unknown = true; return v; }
    const v = templateBlock(block, lookup);
    if (v === null || /^[a-z_]+(\[[a-z_0-9]+\])?$/.test(block.trim()) && !v) unknown = true;
    return v ?? '';
  });
  const stem = !name || unknown ? base : name.replace(/\.gcode$/i, '').replace(/[<>:/\\|?*"]/g, '_');
  return `${stem}.${kind}`;
}

export function canExport(s = getState()): boolean {
  return s.job.state === 'done' && !!s.job.id && !!s.job.plateSignature && !s.job.stale &&
    !outsideVolumeWarning(s) && !curveRefused(s);
}

export const curveRefused = (s: State) => !!(s.job.status?.record as { could_not_curve?: unknown[] } | undefined)?.could_not_curve?.length;

export function fileUse(machine = printerPreset(getState())) {
  const printer = machine?.model?.replace(/^Bambu Lab /, '') ?? 'printer';
  return machine?.vendor === 'BBL'
    ? `Copy the file onto your ${printer}'s microSD card to start printing.`
    : `Copy the file onto your ${printer}'s USB drive to start printing.`;
}

export const STALE_RESULT_TIP = 'Settings changed since the last slice; slice again';

export function exportBlocked(s: State) {
  if (!s.objects.length) return toast('export_nothing_to_export');
  const outside = outsideVolumeWarning(s);
  if (outside) return toast('export_outside_volume', { detail: outside });
  if (s.job.state === 'running' || s.job.state === 'submitting') return toast('export_still_slicing');
  if (s.job.state === 'done' && !s.job.stale && curveRefused(s)) return toast('export_could_not_curve');
  return s.job.state === 'done' ? toast('export_stale_slice') : toast('export_not_sliced');
}

export async function download(format?: 'gcode' | 'gcode.3mf') {
  if (DEMO) return void toast('demo_no_engine');
  const s = getState();
  if (!s.api || !canExport(s) || !s.job.id) return void (s.api && exportBlocked(s));
  const kind = format ?? exportKind(s), fmt = kind === outputKind(s) ? undefined : kind;
  const task = output.begin('exporting');
  let href: string;
  try {
    const r = await fetch(s.api.downloadUrl(s.job.id, fmt), { signal: task.signal });
    if (!r.ok) throw r.status === 409 ? await responseError(r) : new Error(`${r.status} ${r.statusText}`);
    href = URL.createObjectURL(await r.blob());
  } catch (e) {
    if (!task.current()) return;
    task.fail(e);
    if ((e as ApiError).code === 'could_not_curve') toast('export_refused_curve', { detail: (e as ApiError).message });
    else toast('export_failed', { detail: e instanceof Error ? e.message : e });
    return;
  }
  if (!task.current() || getState().job.id !== s.job.id || !canExport()) {
    URL.revokeObjectURL(href);
    return;
  }
  const a = document.createElement('a');
  a.href = href;
  a.download = exportFilename(s, kind);
  setState((st) => ({ job: { ...st.job, exported: a.download } }));
  document.body.appendChild(a);
  a.click();
  task.done();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(href), 60000);
}

export const toolbarOperation = (operation: 'orient' | 'split' | 'split-parts', all = false) =>
  import('./plater/operations').then((m) => m.run(operation, all));

export async function saveProject(as = false) {
  if (import.meta.env.MODE === 'demo') return void toast('not_available_demo_mode');
  const saving = await import('./saveProject');
  return saving.saveProject(as);
}

export function toggleText() {
  const s = getState();
  if (s.tab !== 'prepare') return;
  if (s.gizmo === 'text') return setState({ gizmo: 'none' });
  void import('./plater/text').then((m) => {
    if (m.editedText()) return setState({ gizmo: 'text' });
    const o = s.objects.find((x) => x.id === s.selected?.object);
    if (o && (o.project?.placeholder || o.native || s.selected?.all)) return toast('select_one_object_plate');
    void m.addText(o ? o.id : null);
  });
}

export const canBoolean = (s: State) => {
  const o = s.objects.find((x) => x.id === s.selected?.object);
  return !!o && !s.selected?.all && !o.project?.placeholder && !o.native && !!o.volumes?.length;
};
export function toggleBoolean() {
  const s = getState();
  if (s.gizmo === 'boolean' || canBoolean(s)) setState({ gizmo: s.gizmo === 'boolean' ? 'none' : 'boolean' });
}

export function toggleSvg() {
  const s = getState();
  if (s.tab !== 'prepare') return;
  if (s.gizmo === 'svg') return setState({ gizmo: 'none' });
  void import('./plater/svg').then((m) => {
    if (m.editedSvg()) return setState({ gizmo: 'svg' });
    const o = s.objects.find((x) => x.id === s.selected?.object);
    if (o && (o.project?.placeholder || o.native || s.selected?.all)) return toast('select_one_object_plate_2');
    void m.addSvg(o ? o.id : null);
  });
}
