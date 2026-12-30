import { stockSetting } from '../engine-warnings';
import { detailTexts, riskTexts } from '../engine-warning-text';
import { SEP } from '../separator';
import { preprintMaterialChecks } from '../multinozzle/material-checks';
import { useSlicedMapping } from '../multinozzle/sliced-mapping';
import { preprintWarnings, spoolWarnings } from '../multinozzle/preprint';
import type { SendFilament } from '../multinozzle/ams';
import { valueAt } from '../multinozzle/config';
import { nozzleCount } from '../profiles/view';
import { useEffect, useMemo, useReducer, useRef, useState, type ReactNode } from 'react';
import { SlotChip } from './SlotChip';
import { Skeleton } from './Skeleton';
import { printerModel } from '../printers/capabilities';
import { Check } from './Check';
import { Dropdown } from './Dropdown';
import { confirmDialog } from './Ask';
import { Modal, ModalBody, ModalFooter, ModalTitle } from './Modal';
import { download, exportFilename, outputKind } from '../actions';
import { activePreviewFile } from '../preview/jump';
import { printerSend, usePrinterSend, type Transfer } from '../flow/transfer';
import { filamentColor } from '../plater/filamentColor';
import { effectiveConfig, getState, toast, useStore, type State } from '../state/store';
import { profileInfo, variantOf } from '../profiles/view';
import { lineRead, loadedLine, tuningFor } from '../catalog/read';
import { ConnectionEditor } from '../printers/ConnectionEditor';
import { slotOf } from '../printers/slots';
import { setupOf } from '../printers/device-slots';
import { DeviceCamera } from '../printers/DeviceCamera';
import { connectionOf, connectionOutput, controlDevice, KIND_LABEL, presenceStatus, readQidiSendPlan, readTrays, type PrinterStatus, type QidiSendPlan, type Tray } from '../printers/connections';
import { printerCapabilities } from '../printers/capabilities';
import { noticeSend, openDevice, sendOutcome, type SendOutcome } from '../printers/sendOutcome';
import { FaultNote, FilamentMap, PrinterTargets, TargetSkeleton, type Fault } from '../printers/PrintTargets';
import { ANY_PRINTER, blocked as blockedMatch, canQueue, materialText, noticeQueued, queuePrint, ready, useMatches, type PrintMatch, type TrayPicks } from '../printers/print-queue';
import '../printers/printers.css';
import '../printers/device.css';
import { slotFilaments } from '../profiles/slots';
import { summarize } from '../flow/slice';
import { readStatistics, spacedTime } from '../preview/format';
import { preflightFault } from '../preview/preflight';
import { preferenceJson, savePreferences } from '../saved-preferences';

const OPTIONS_KEY = 'orca.web.sendOptions';
const savedOptions = () => preferenceJson<Record<string, Record<string, boolean>>>(OPTIONS_KEY, {});

const sentence = (s: string) => s.charAt(0).toUpperCase() + s.slice(1);
const errorText = (e: unknown) => sentence(e instanceof Error ? e.message : String(e));
const qidiSlotNumber = (slot: QidiSendPlan['slots'][number]) => (slot.box - 1) * 4 + slot.slot;
const setupName = (id: string) => profileInfo(getState(), 'machine', id).name || id;
function useFilamentLines(products: string[]) {
  const [, bump] = useReducer((x: number) => x + 1, 0), key = products.join('\n');
  useEffect(() => { const stops = products.filter(Boolean).map((p) => lineRead('filaments', p).subscribe(bump)); return () => stops.forEach((stop) => stop()); }, [key]); // eslint-disable-line react-hooks/exhaustive-deps
  return products.map((p) => p ? loadedLine('filaments', p) : undefined);
}

let unwatch = () => {};
function closeSend(close: () => void) {
  const { value, context } = printerSend.machine.get();
  const t = context.transfer && (getState().printerConnections.transfers.find((x) => x.id === context.transfer!.id) ?? context.transfer);
  if (t && (value === 'sending' || value === 'sent')) noticeSend(t);
  if (value === 'connecting') {
    unwatch = printerSend.machine.subscribe((now) => {
      if (now.value === 'connecting') return;
      unwatch();
      if (now.context.transfer) noticeSend(now.context.transfer);
      else if (now.value === 'failed') toast('senddialog_failed', { detail: sentence(now.context.error) });
    });
  }
  if (value === 'sent' || value === 'failed') printerSend.reset();
  close();
}

type OpenedFile = NonNullable<State['previewFile']>;
const openedName = (file: File) => file.name.replace(/\.(gco|g)$/i, '.gcode').replace(/(?<!\.gcode)\.3mf$/i, '.gcode.3mf');
const openedOutput = (file: File) => /\.3mf$/i.test(file.name) ? 'gcode.3mf' : 'gcode';

function useFileMatches(opened: OpenedFile | undefined): PrintMatch[] | undefined {
  const { connections, status, live } = useStore((s) => s.printerConnections), records = useStore((s) => s.records.printers);
  if (!opened) return undefined;
  const output = openedOutput(opened.file);
  return connections.filter((c) => c.printer && c.kind !== 'bambu-connect').map((c) => {
    const st = status[c.printer], name = records.find((r) => r.id === c.printer)?.name ?? c.name, takes = connectionOutput(c.kind) === output;
    const state = !live || !st || !st.online && st.link === 'connecting' ? 'connecting' : st.online ? st.state : 'offline';
    return { printer: c.printer, name, state, idle: ['idle', 'finished', 'failed', 'unknown'].includes(state), compatible: takes, slots: [], trays: [], reports_filament: false, remaining_s: st?.remaining_s,
      problems: takes ? [] : [{ code: 'file', text: output === 'gcode' ? 'Upload only' : `Takes .${connectionOutput(c.kind)} files`, block: output !== 'gcode' }] };
  });
}

export default function SendDialog({ close: dismiss }: { close: () => void }) {
  const close = () => closeSend(dismiss);
  const [opened] = useState(() => activePreviewFile(getState())), fileMatches = useFileMatches(opened);
  useEffect(() => unwatch(), []);
  const plate = useStore((s) => s.printer);
  const jobId = useStore((s) => s.job.id), jobReady = useStore((s) => s.job.state === 'done' && !s.job.stale);
  const connections = useStore((s) => s.printerConnections.connections).filter((c) => c.printer);
  const [target, setTarget] = useState<string>(), [picks, setPicks] = useState<TrayPicks>({}), first = useRef<string>(undefined);
  const { matches: jobMatches, error } = useMatches(!opened && jobId && jobReady ? { job: jobId } : null, target, picks), matches = fileMatches ?? jobMatches;
  if (first.current === undefined && matches) first.current = connections.some((c) => c.printer === plate) ? plate : matches.find(ready)?.printer ?? plate;
  const printer = target ?? first.current ?? plate, any = printer === ANY_PRINTER;
  const select = (next: string) => { setTarget(next); setPicks({}); };
  const name = useStore(() => setupName(printer)), plateName = useStore(() => setupName(plate));
  const connection = useStore((s) => connectionOf(s.printerConnections, printer));
  const status = useStore((s) => s.printerConnections.status[printer]);
  const [editing, setEditing] = useState(false);
  const setup = !any && (!connection || editing);
  const live = useStore((s) => s.printerConnections.live);
  const presence = connection && presenceStatus(live, connection, status);
  const apart = connections.some((c) => c.printer === plate && c.kind !== 'bambu-connect') ? undefined
    : { printer: plate, name: plateName, state: connections.some((c) => c.printer === plate) ? 'Bambu Connect' : 'Not connected' };
  const count = connections.filter((c) => c.kind !== 'bambu-connect').length + (apart ? 1 : 0);
  const listed = count > 1 && (opened || jobReady) && !editing && !error;
  const record = useStore((s) => s.job.status?.record), [accepted, setAccepted] = useState('');
  const fault = !opened && jobReady ? matches?.flatMap((m) => m.problems).find((p) => p.code === 'gcode') ?? preflightFault(record) : undefined;
  const note = fault && <FaultNote fault={fault} accepted={accepted} onAccept={setAccepted} />, held = !!fault && (!!fault.block || accepted !== fault.text);
  const title = setup && !listed ? 'Printer connection' : 'Send to printer';
  const head = <>
    {listed ? <section className="send-section" aria-label="Printer"><div className="send-section-head"><h3>Printer</h3><button type="button" className="btn send-action" disabled={any || !connection} onClick={() => setEditing(true)}>Connection</button></div>
      {matches ? <PrinterTargets matches={matches} value={printer} onChange={select} apart={apart} any={!opened} /> : <TargetSkeleton rows={count + 1} />}</section>
      : <div className="send-target">
        <span className="send-target-name">{name}</span>
        <span className="send-target-state status-text" data-tone={presence?.tone ?? 'offline'}>{presence?.label ?? 'Not connected'}</span>
        {connection && <button type="button" className="btn send-action" onClick={() => setEditing(!editing)}>{editing ? 'Done' : 'Connection'}</button>}
      </div>}
    {setup && <ConnectionEditor key={printer} printer={printer} name={name} onSaved={() => setEditing(false)} />}
  </>;
  return (
    <Modal size="m" className="send-dialog" label={title} onClose={close}>
      <ModalTitle title={title} onClose={close} />
      {opened && connection && !editing ? <SendFileView key={printer} close={close} printer={printer} head={head} edit={() => setEditing(true)} opened={opened} />
        : any && jobId ? <QueueView close={close} jobId={jobId} ready={jobReady && !held} head={head} note={note} />
        : connection && !editing ? <SendView key={printer} close={close} printer={printer} head={head} edit={() => setEditing(true)} match={matches?.find((m) => m.printer === printer)} matchError={error} fault={fault} note={note} held={held}
          pick={(filament, tray) => { setTarget(printer); setPicks((was) => ({ ...was, [filament]: tray })); }} />
        : <ModalBody className="send-body">{head}</ModalBody>}
    </Modal>
  );
}

function useQueue(jobId: string | null, close: () => void) {
  const [busy, setBusy] = useState(false), [failure, setFailure] = useState('');
  const add = async (printer: string, name: string, options: Record<string, unknown>) => {
    if (!jobId) return;
    setBusy(true); setFailure('');
    try { await queuePrint({ job: jobId }, printer, { filename: exportFilename(), ...options }); close(); noticeQueued(name); }
    catch (e) { setFailure(errorText(e)); setBusy(false); }
  };
  return { busy, failure, add };
}

function QueueView({ close, jobId, ready, head, note }: { close: () => void; jobId: string; ready: boolean; head: ReactNode; note: ReactNode }) {
  const queue = useQueue(jobId, close), plateIndex = useStore((s) => s.plateIndex);
  return <>
    <ModalBody className="send-body">
      {head}
      <p className="send-file" title={exportFilename()}><span>{exportFilename()}</span><span>Plate {plateIndex}</span></p>
      {note}
      {queue.failure && <div role="alert" className="warning-text">{queue.failure}</div>}
    </ModalBody>
    <ModalFooter><button type="button" className="btn-primary" disabled={!ready || queue.busy} onClick={() => void queue.add(ANY_PRINTER, 'any matching printer', {})}>Add to queue</button></ModalFooter>
  </>;
}

function SendProgress({ outcome, transfer: t, status, busy, uploaded = 0, cancellable, file, blocked, retry, edit, close }: {
  outcome: SendOutcome; transfer: Transfer | null; status?: PrinterStatus; busy: boolean; uploaded?: number; cancellable: boolean; file: ReactNode; blocked: boolean; retry(): void; edit(): void; close(): void }) {
  const settled = !busy, failedSend = outcome.tone === 'error';
  const jobLine = settled && t?.outcome === 'printing' && status?.online ? status.state === 'busy' ? 'Preparing to print…'
    : status.state === 'printing' || status.state === 'paused' ? [status.state === 'paused' ? 'Paused' : '', status.progress != null ? `${Math.round(status.progress * 100)}%` : '',
      status.remaining_s ? `${Math.round(status.remaining_s / 60)} min left` : ''].filter(Boolean).join(SEP) : '' : '';
  const bar = !t ? uploaded : t.state === 'uploading' ? t.sent / Math.max(1, t.total) : t.state === 'starting' ? 1
    : jobLine && status?.progress != null && (status.state === 'printing' || status.state === 'paused') ? status.progress : null;
  const meter = busy ? outcome.detail : jobLine;
  return <>
    <ModalBody className="send-body send-state">
      <div className="send-state-text" role={failedSend ? 'alert' : 'status'}>
        <h3 data-tone={outcome.tone}>{outcome.title}</h3>
        {file}
        {!busy && outcome.detail && <p>{outcome.detail}</p>}
        {failedSend && t?.recovery && <p className="send-recovery">{t.recovery}</p>}
      </div>
      {(bar != null || meter) && <div className="send-meter">
        {bar != null && <div className="progress"><div className="progress-fill" style={{ width: `${100 * bar}%` }} /></div>}
        {meter && <span>{meter}</span>}
      </div>}
    </ModalBody>
    <ModalFooter>
      {busy && t?.state !== 'starting' ? <button type="button" className="btn" disabled={!cancellable} onClick={() => printerSend.cancel()}>Cancel upload</button> : busy ? <button type="button" className="btn-primary" onClick={close}>Done</button> : failedSend ? <>
        {t?.reason === 'credentials' && <button type="button" className="btn" onClick={() => { printerSend.reset(); edit(); }}>Connection settings</button>}
        <button type="button" className="btn-primary" disabled={blocked} onClick={retry}>Retry</button>
      </> : <>
        <button type="button" className="btn" onClick={() => { close(); openDevice(); }}>Open in Device</button>
        <button type="button" className="btn-primary" onClick={close}>Done</button>
      </>}
    </ModalFooter>
  </>;
}

function SendFileView({ close, printer, head, edit, opened }: { close: () => void; printer: string; head: ReactNode; edit(): void; opened: OpenedFile }) {
  const connection = useStore((s) => connectionOf(s.printerConnections, printer))!;
  const status = useStore((s) => s.printerConnections.status[printer]);
  const current = useStore((s) => activePreviewFile(s)?.id === opened.id && !!activePreviewFile(s)?.ready);
  const name = openedName(opened.file), output = openedOutput(opened.file), kind = connection.kind;
  const sendState = usePrinterSend(), { transfer, error } = sendState.context;
  const busy = sendState.value === 'connecting' || sendState.value === 'sending', [uploaded, setUploaded] = useState(0);
  const mine = transfer && transfer.printer === printer && sendState.context.jobId === opened.id ? transfer : null;
  const shown = useStore((s) => (mine && s.printerConnections.transfers.find((t) => t.id === mine.id)) || mine);
  const outcome = shown ? sendOutcome(shown) : busy ? { tone: 'progress' as const, title: `Sending to ${connection.name}`, detail: uploaded < 1 ? `Uploading ${Math.round(100 * uploaded)}%` : 'Connecting to the printer…' } : null;
  const running = status?.online && (status.state === 'printing' || status.state === 'paused' || status.state === 'busy');
  const blocked = !current ? 'This file is no longer open in Preview.' : kind === 'bambu-connect' ? 'Bambu Connect only takes plates you slice here.'
    : output === 'gcode.3mf' && connectionOutput(kind) !== output ? `${KIND_LABEL[kind]} takes .${connectionOutput(kind)} files; this is a .${output} file.` : '';
  const uploadOnly = kind === 'bambu-lan';
  const send = (start: boolean) => { setUploaded(0); void printerSend.submitFile(printer, opened.id, opened.file, name, start, setUploaded); };
  const file = <p className="send-file" title={name}><span>{name}</span></p>;
  useEffect(() => {
    const now = printerSend.machine.get();
    if (now.context.jobId && (now.context.jobId !== opened.id || now.context.target !== printer) && now.value !== 'sending') printerSend.reset();
  }, [opened.id, printer]);
  if (outcome && (busy || sendState.value === 'sent' || mine?.state === 'failed' || mine?.state === 'cancelled'))
    return <SendProgress outcome={outcome} transfer={shown} status={status} busy={busy} uploaded={uploaded} cancellable={shown ? shown.state === 'uploading' : uploaded < 1} file={file} blocked={!!blocked} retry={() => send(!!shown?.start)} edit={edit} close={close} />;
  return <>
    <ModalBody className="send-body">
      {head}
      {file}
      {blocked && <div className="warning-text">{blocked}</div>}
      {running && !uploadOnly && !blocked && <p className="send-note" role="status">{connection.name} is {status!.state === 'paused' ? 'paused mid-print' : 'printing'}. Use Upload only right now.</p>}
      {error && <div role="alert" className="warning-text">{sentence(error)}</div>}
    </ModalBody>
    <ModalFooter>
      <button type="button" className={uploadOnly ? 'btn-primary' : 'btn'} disabled={busy || !!blocked} onClick={() => send(false)}>Upload only</button>
      {!uploadOnly && <button type="button" className="btn-primary" disabled={busy || !!blocked || running} onClick={() => send(true)}>Print</button>}
    </ModalFooter>
  </>;
}

function SendView({ close, printer, head, edit, match, matchError, fault, note, held, pick }: { close: () => void; printer: string; head: ReactNode; edit(): void;
  match?: PrintMatch; matchError: string; fault?: Fault; note: ReactNode; held: boolean; pick(filament: number, tray: string): void }) {
  const connection = useStore((s) => connectionOf(s.printerConnections, printer))!;
  const status = useStore((s) => s.printerConnections.status[printer]);
  const jobId = useStore((s) => s.job.id);
  const jobReady = useStore((s) => s.job.state === 'done' && !s.job.stale);
  const plateIndex = useStore((s) => s.plateIndex), sent = useStore((s) => s.job), stats = useMemo(() => summarize(sent), [sent]);
  const output = useStore(outputKind);
  const kind = connection.kind, bambu = kind === 'bambu-lan';
  const fits = connectionOutput(kind) === output;
  const machineConfig = useStore((s) => effectiveConfig(s, 'machine'));
  const record = useStore((s) => setupOf(s, printer));
  const model = useStore((s) => printerModel(s, printer)) || connection.model || '';
  const capabilities = printerCapabilities(model);
  const elegoo = kind === 'elegoolink';
  const flashforge = kind === 'flashforge' && !!connection.serial && connection.has_secret;
  const ad5x = flashforge && /ad5x|adventurer\s*5x/i.test(`${model} ${connection.model ?? ''}`);
  const [saved] = useState(() => savedOptions()[printer] ?? {});
  const [useIFS, setUseIFS] = useState(saved.useIFS ?? true);
  const [leveling, setLeveling] = useState(saved.leveling ?? (kind !== 'elegoolink' && kind !== 'flashforge'));
  const [flowCali, setFlowCali] = useState(saved.flowCali ?? false);
  const [vibration, setVibration] = useState(saved.vibration ?? true);
  const [timelapse, setTimelapse] = useState(saved.timelapse ?? false);
  const qidi = kind === 'moonraker' && status?.online === true && status.qidi_printer === true;
  const [qidiPlan, setQidiPlan] = useState<QidiSendPlan | null>(null);
  const [qidiError, setQidiError] = useState('');
  const [useQidiBox, setUseQidiBox] = useState(false);
  const [qidiSlots, setQidiSlots] = useState<Record<number, number>>({});
  useEffect(() => {
    setQidiPlan(null); setQidiError(''); setQidiSlots({}); setUseQidiBox(false);
    if (!qidi || !jobId || !jobReady || !fits) return;
    let live = true;
    readQidiSendPlan(jobId, printer).then((next) => {
      if (!live) return;
      const used = next.filaments ?? [], loaded = new Set(next.slots.map(qidiSlotNumber));
      const external = used.length === 1 && !!next.external && used[0].tool + 1 === qidiSlotNumber(next.external);
      setQidiSlots(Object.fromEntries(used.filter(({ tool }) => loaded.has(tool + 1)).map(({ tool }) => [tool, tool + 1])));
      setUseQidiBox(next.connected && next.slots.length > 0 && !external);
      setQidiPlan(next);
    }, (e) => { if (live) setQidiError(errorText(e)); });
    return () => { live = false; };
  }, [qidi, jobId, jobReady, fits, printer]);
  const qidiRows = (qidiPlan?.filaments ?? []).map((f) => ({ ...f, pick: useQidiBox ? qidiSlots[f.tool] : 0, slot: qidiPlan!.slots.find((slot) => qidiSlotNumber(slot) === qidiSlots[f.tool]) }));
  const qidiBlocks = qidiRows.filter((row) => row.pick === undefined).map((row) => `Choose a QIDI Box slot for filament ${row.tool + 1}.`);
  const qidiWarningsFor = ({ external, loaded }: QidiSendPlan) => {
    if (useQidiBox) return qidiRows.filter((row) => row.slot && row.slot.type.toLowerCase() !== row.type.toLowerCase())
      .map((row) => `Filament ${row.tool + 1}: slot ${row.pick} has ${row.slot!.type || 'an unknown material'}, the print expects ${row.type || 'another material'}.`);
    const other = external && qidiRows.find((row) => row.type.toLowerCase() !== external.type.toLowerCase());
    return [
      ...(loaded === false ? ['No filament is loaded. Load the external spool on the printer before printing.'] : []),
      ...(qidiRows.length > 1 ? [`This print uses ${qidiRows.length} filaments. Without the QIDI Box, all of it prints from the external spool.`] : []),
      ...(other ? [`The external spool is set to ${external.type}, the print expects ${other.type || 'another material'}.`] : []),
    ];
  };
  const qidiWarnings = qidiPlan ? qidiWarningsFor(qidiPlan) : [];
  const [externalChange, setExternalChange] = useState(true);
  const products = useStore((s) => slotFilaments(s).map((id) => profileInfo(s, 'filament', id).product ?? '').join('\n')).split('\n');
  const lines = useFilamentLines(products), variant = useStore((s) => variantOf(s, printer).id);
  const filamentKey = useStore((s) => JSON.stringify(slotFilaments(s).map((key, i) => {
    const config = effectiveConfig(s, 'filament', i), line = lines[i];
    return { key, type: valueAt(config.filament_type, 0), color: filamentColor(s, i + 1), name: products[i] || profileInfo(s, 'filament', key).name,
      vendor: valueAt(config.filament_vendor, 0), id: line && tuningFor(line, variant)?.source.filament_id, requiredHRC: Number(valueAt(config.required_nozzle_HRC, 0, '0')),
      printable: Number(valueAt(config.filament_printable, 0, '3')), compatibility: Number(valueAt(config.filament_extruder_compatibility, 0, '0')) };
  })));
  const multiNozzle = useStore((st) => nozzleCount(st, printer)) > 1;
  const sliced = useSlicedMapping(jobId, bambu && jobReady);
  const filaments = useMemo(() => (JSON.parse(filamentKey) as SendFilament[]).map((filament, i) => {
    const nozzle = sliced?.mapping?.filament_map[i];
    const material = sliced?.mapping?.materials.find((row) => row.slot === i + 1);
    return { ...filament, ...material, color: filament.color || material?.color || '', hasFilamentSwitch: sliced?.mapping?.has_filament_switch, ...(multiNozzle && nozzle && nozzle > 0 ? { extruder: nozzle - 1 } : {}) };
  }), [filamentKey, sliced?.mapping, multiNozzle]);
  const liveTrays = status?.online ? status.trays : undefined;
  const [readTraysList, setReadTrays] = useState<Tray[] | null>(null);
  const trays = liveTrays ?? readTraysList;
  const [amsError, setAmsError] = useState('');
  const mapped = !!match?.reports_filament;
  const shown = useMemo(() => filaments.map((_, i) => { const key = match?.slots.find((slot) => slot.filament === i + 1)?.tray?.key; return trays?.find((t) => slotOf(t) === key)?.id ?? -1; }), [filaments, match, trays]);
  const mismatched = (match?.slots ?? []).filter((slot) => slot.tray && !slot.matched);
  const usedSlots = new Set(match?.slots.length ? match.slots.map((slot) => slot.filament) : (sliced?.mapping?.materials ?? []).filter((m) => m.object || m.support).map((m) => m.slot));
  const external = (match?.slots ?? []).filter((slot) => trays?.some((t) => slotOf(t) === slot.tray?.key && t.kind === 'external') || slot.tray?.key.startsWith('ext'));
  const shared = external.filter((slot) => external.some((other) => other !== slot && other.tray!.key === slot.tray!.key));
  const offline = !status?.online, swaps = bambu && shared.length > 0 && (offline || !!status.external_change), swapping = swaps && !offline && externalChange;
  const swapsAll = swapping && mismatched.every((slot) => shared.includes(slot));
  const listed = filaments.flatMap((f, i) => !usedSlots.size || usedSlots.has(i + 1) ? [{ f, i }] : []);
  const sendState = usePrinterSend();
  const { transfer, error } = sendState.context;
  const busy = sendState.value === 'connecting' || sendState.value === 'sending';
  const [working, setWorking] = useState('');

  useEffect(() => {
    const current = printerSend.machine.get().context;
    if (current.jobId && (current.jobId !== jobId || current.target !== printer) && printerSend.machine.get().value !== 'sending') printerSend.reset();
  }, [jobId, printer]);
  useEffect(() => {
    setReadTrays(null); setAmsError('');
    if (!bambu || liveTrays) return;
    let live = true;
    readTrays(printer).then((list) => { if (live) setReadTrays(list); }, (e) => { if (live) setAmsError(errorText(e)); });
    return () => { live = false; };
  }, [bambu, printer, !!liveTrays]);

  const inUse = new Set(listed.map(({ i }) => i));
  const materials = bambu && record ? preprintMaterialChecks(record, status, filaments, shown, trays ?? []).filter((row) => inUse.has(row.filament)) : [];
  const problems = match?.problems.filter((p) => p.code !== 'file' && p.code !== 'gcode' && !(p.code === 'material' && (ad5x && !useIFS || swapsAll && !p.block))) ?? [];
  const grams: number[] = [];
  for (const f of readStatistics(sent.status?.record?.statistics)?.per_extruder ?? []) grams[f.extruder_id] = f.used_filament_g;
  const warnings = [...problems.filter((p) => !p.block).map((p) => p.text),
    ...(bambu && record ? [...preprintWarnings(record, machineConfig, status, listed.map(({ f }) => f)), ...spoolWarnings(shown, trays ?? [], grams), ...materials.filter((row) => !row.blocked).map((row) => row.message)] : []),
    ...(bambu && shared.length && !swapping ? [offline ? 'Multi-color with external needs the printer online.' : `Filaments ${shared.map((slot) => slot.filament).join(', ')} share the external spool. The printer won't pause to swap them.`] : []), ...qidiWarnings];
  const materialBlocks = [...problems.filter((p) => p.block).map((p) => p.text), ...materials.filter((row) => row.blocked).map((row) => row.message)];
  const details = useStore((s) => s.job.state === 'done' && !s.job.stale ? detailTexts(s.job.warnings?.filter((w) => !stockSetting(s, w)), s.objects.map((o) => o.name)).join('\n') : '').split('\n').filter(Boolean), [showDetails, setShowDetails] = useState(false);
  const risks = useStore((s) => s.job.state === 'done' && !s.job.stale ? riskTexts(s.job.warnings?.filter((w) => !stockSetting(s, w)), s.objects.map((o) => o.name)).join('\n') : '').split('\n').filter(Boolean);
  const ifsSlots = match && match.slots.length && match.slots.every((slot) => slot.tray) ? Object.fromEntries(match.slots.map((slot) => [slot.filament - 1, Number(slot.tray!.key)])) : {};
  const printOptions = flashforge ? { bed_leveling: leveling, ...(ad5x ? { flashforge_ifs: useIFS } : {}) } : elegoo ? { bed_leveling: leveling, timelapse }
    : bambu ? { bed_leveling: leveling, flow_cali: flowCali, vibration_cali: vibration, timelapse: capabilities.timelapse && timelapse, ...(swaps && !offline ? { external_change: externalChange } : {}) } : qidi && qidiRows.length && !qidiBlocks.length ? { qidi_slots: Object.fromEntries(qidiRows.map((row) => [row.tool, row.pick])) } : {};
  const queue = useQueue(jobId ?? null, close);
  const send = async (start: boolean) => {
    if (!jobId) return;
    const override = mismatched.flatMap((slot) => slot.slot ?? []);
    let checks = warnings;
    if (start && qidi) {
      try {
        const next = await readQidiSendPlan(jobId, printer);
        setQidiPlan(next); checks = [...warnings.filter((text) => !qidiWarnings.includes(text)), ...qidiWarningsFor(next)];
      } catch (e) { setQidiError(errorText(e)); }
    }
    if (start && checks.length && !await confirmDialog('Check printer setup', checks.join('\n'), ['Print anyway', 'Cancel'])) return;
    const options = { ...(qidi && !start ? {} : printOptions), ...(fault ? { accept: [fault.text] } : {}), ...(ad5x && start ? { ifs_slots: useIFS ? ifsSlots : {}, override } : {}),
      ...(bambu && start && match ? { trays: Object.fromEntries(match.slots.flatMap((slot) => slot.tray ? [[slot.filament, slot.tray.key]] : [])), override } : {}) };
    savePreferences({ [OPTIONS_KEY]: { ...savedOptions(), [printer]: { leveling, flowCali, vibration, timelapse, useIFS } } });
    await printerSend.submit(printer, jobId, { start, filename: exportFilename(), ...options });
  };
  const handOff = async () => {
    if (!jobId) return;
    setWorking('connect');
    try { await window.orcaDesktop!.bambuConnect!(jobId, exportFilename()); toast('opened_bambu_connect'); }
    catch (e) { toast('senddialog_failed', { detail: errorText(e) }); } finally { setWorking(''); }
  };

  const mine = transfer && transfer.printer === printer && transfer.job === jobId ? transfer : null;
  const shownTransfer = useStore((s) => (mine && s.printerConnections.transfers.find((t) => t.id === mine.id)) || mine);
  const outcome = shownTransfer ? sendOutcome(shownTransfer) : busy ? { tone: 'progress' as const, title: `Sending to ${connection.name}`, detail: 'Connecting to the printer…' } : null;
  const running = status?.online && (status.state === 'printing' || status.state === 'paused' || status.state === 'busy');
  const blocked = !jobId || !jobReady ? 'Slice your plate first before sending it to the printer.' : !fits ? `${KIND_LABEL[kind]} takes .${connectionOutput(kind)} files; this printer profile exports .${output}.` : '';
  const nozzleMap = sliced?.mapping?.filament_map;
  const unmappedNozzle = nozzleMap && [...usedSlots].filter((n) => !(nozzleMap[n - 1] > 0));
  const nozzleNote = !bambu || !multiNozzle || !jobReady ? null : !sliced ? { error: false, text: 'Checking nozzle settings from slice…' }
    : sliced.error ? { error: true, text: sliced.error }
    : !nozzleMap ? { error: true, text: "This slice doesn't say which nozzle each filament uses. Slice again." }
    : unmappedNozzle?.length ? { error: true, text: `Filament ${unmappedNozzle.join(', ')} ${unmappedNozzle.length > 1 ? "aren't" : "isn't"} assigned to a nozzle in this slice. Slice again.` } : null;
  const needsNozzleMap = !!nozzleNote;
  const needsMap = needsNozzleMap || bambu && !mapped || qidi && (!qidiPlan?.filaments?.length || qidiBlocks.length > 0);
  const facts = [`Plate ${plateIndex}`, ...(jobReady && stats.timeS ? [spacedTime(stats.timeS)] : []), ...(jobReady && stats.grams ? [`${stats.grams.toFixed(1)} g`] : [])].join(SEP);
  const file = <p className="send-file" title={exportFilename()}><span>{exportFilename()}</span><span>{facts}</span></p>;

  if (outcome && (busy || sendState.value === 'sent' || mine?.state === 'failed' || mine?.state === 'cancelled'))
    return <SendProgress outcome={outcome} transfer={shownTransfer} status={status} busy={busy} cancellable={shownTransfer?.state === 'uploading'} file={file} blocked={!!blocked || held} retry={() => void send(!!shownTransfer?.start)} edit={edit} close={close} />;
  return <>
    <ModalBody className="send-body">
      {head}
      {file}
      {risks.map((risk) => <div key={risk} className="warning-text">{risk}</div>)}
      {details.length > 0 && <div className="send-meta"><button type="button" className="link" aria-expanded={showDetails} onClick={() => setShowDetails(!showDetails)}>{showDetails ? 'Hide details' : 'Details'}</button>{showDetails && details.map((line) => <div key={line}>{line}</div>)}</div>}
      {(status?.state === 'finished' || status?.state === 'failed') && <>
        <p className="send-note">The last print may still be on the plate.</p>
        <DeviceCamera printer={printer} light={status.light} lightLabel="Light" cameraLabel={capabilities.cameraLabel} busy={!status.online}
          onLight={() => void controlDevice(printer, { control: 'light', value: status.light ? 0 : 1 }).catch((e) => toast('senddialog_failed', { detail: errorText(e) }))} />
      </>}
      {nozzleNote && <div className={nozzleNote.error ? 'warning-text' : 'send-meta'} role={nozzleNote.error ? 'alert' : 'status'}>{nozzleNote.text}</div>}
      {blocked && <div className="warning-text">{blocked}</div>}
      {note}
      {bambu && fits && <div className="send-options" role="group" aria-label="Print options">
        <label className="modal-check"><Check checked={leveling} disabled={busy} onCheckedChange={setLeveling} />Bed leveling</label>
        <label className="modal-check"><Check checked={flowCali} disabled={busy} onCheckedChange={setFlowCali} />Flow calibration</label>
        <label className="modal-check"><Check checked={vibration} disabled={busy} onCheckedChange={setVibration} />Vibration calibration</label>
        {capabilities.timelapse && <label className="modal-check"><Check checked={timelapse} disabled={busy} onCheckedChange={setTimelapse} />Timelapse</label>}
        {swaps && <label className="modal-check" title="The printer pauses at each color change so you can swap the external spool."><Check checked={externalChange && !offline} disabled={busy || offline} onCheckedChange={setExternalChange} />Multi-color with external</label>}
      </div>}
      {flashforge && fits && <div className="send-options" role="group" aria-label="Print options">
        <label className="modal-check"><Check checked={leveling} disabled={busy} onCheckedChange={setLeveling} />Bed leveling</label>
        {ad5x && <label className="modal-check"><Check checked={useIFS} disabled={busy} onCheckedChange={setUseIFS} />Use IFS</label>}
      </div>}
      {qidi && fits && !blocked && <section className="send-section" aria-label="QIDI Box">
        {qidiPlan ? <>
          <label className="modal-check"><Check checked={useQidiBox} disabled={busy || !qidiPlan.connected || !qidiPlan.slots.length} onCheckedChange={setUseQidiBox} />Use QIDI Box</label>
          {!qidiPlan.connected ? <p className="send-note">No QIDI Box connected.</p> : !qidiPlan.slots.length && <p className="send-note">The QIDI Box is empty.</p>}
          <ul className="print-map">{qidiRows.map((row) => { const spool = useQidiBox ? row.slot : qidiPlan.external, name = filaments[row.tool]?.name || row.type; return <li key={row.tool}>
            <SlotChip n={row.tool + 1} colour={row.colour} /><span className="send-filament-name" title={name}>{name}</span>
            <span className="ams-swatch" style={spool ? { background: spool.colour } : { visibility: 'hidden' }} aria-hidden />
            {useQidiBox ? <Dropdown className="combo" aria-label={`QIDI Box slot for filament ${row.tool + 1}`} disabled={busy} value={row.pick}
              onValueChange={(value) => setQidiSlots((slots) => ({ ...slots, [row.tool]: Number(value) }))}
              options={qidiPlan.slots.map((slot) => ({ value: qidiSlotNumber(slot), label: `Slot ${qidiSlotNumber(slot)} · ${slot.name || slot.type}` }))} />
              : <span>External spool{spool && ` · ${spool.name || spool.type}`}</span>}
          </li>; })}</ul>
        </> : qidiError ? <p className="warning-text">{qidiError}</p> : <p className="send-note" role="status">Reading filaments from the printer…</p>}
        {qidiBlocks.map((line) => <p key={line} className="warning-text">{line}</p>)}
        {qidiPlan?.connected && <p className="send-note">Upload only doesn't send this choice. Make it on the printer when you start the print.</p>}
      </section>}
      {elegoo && fits && <div className="send-options" role="group" aria-label="Print options">
        <label className="modal-check"><Check checked={leveling} disabled={busy} onCheckedChange={setLeveling} />Bed leveling</label>
        <label className="modal-check"><Check checked={timelapse} disabled={busy} onCheckedChange={setTimelapse} />Timelapse</label>
      </div>}
      {fits && (mapped ? !ad5x || useIFS : bambu) && <section className="send-section" aria-label="Filaments"><div className="send-section-head"><h3>Filaments</h3></div>
        {mapped ? <FilamentMap match={match!} names={filaments.map((f) => f.name)} disabled={busy} onPick={pick} />
          : matchError || amsError ? <p className="warning-text">{`Oops! Couldn't read your printer's slots: ${matchError || amsError}`}</p>
          : <ul className="print-map" role="status" aria-busy="true" aria-label="Checking your printer's slots…">{listed.map(({ f, i }) => <li key={i}><SlotChip n={i + 1} colour={f.color} /><span className="send-filament-name">{f.name || f.type}</span><span/><Skeleton width={96} height={12}/></li>)}</ul>}
      </section>}
      {match && !mapped && !bambu && !qidi && fits && !blockedMatch(match) && match.slots.length > 0 && <p className="send-note">Load {materialText(match.slots)} on {match.name}.</p>}
      {materialBlocks.map((text) => <div key={text} className="warning-text" role="alert">{text}</div>)}
      {warnings.map((warning) => <div key={warning} className="warning-text">{warning}</div>)}
      {running && <p className="send-note" role="status">{match?.name ?? connection.name} is {status!.state === 'paused' ? 'paused mid-print' : 'printing'}. Add this print to the queue, or use Upload only right now.</p>}
      {queue.failure && <div role="alert" className="warning-text">{queue.failure}</div>}
      {error && <div role="alert" className="warning-text">{sentence(error)}</div>}
    </ModalBody>
    <ModalFooter>
      {sendState.value === 'failed' && <button type="button" className="btn" onClick={() => void printerSend.retry()}>Reconnect</button>}
      {kind === 'bambu-connect' ? (window.orcaDesktop?.bambuConnect
        ? <button type="button" className="btn-primary" disabled={!!blocked || held || !!working} onClick={() => void handOff()}>Open in Bambu Connect</button>
        : <button type="button" className="btn-primary" disabled={!!blocked || held} onClick={() => void download('gcode.3mf')}>Download .gcode.3mf</button>) : <>
        <button type="button" className="btn" disabled={busy || queue.busy || !!blocked || held || !match || !canQueue(match) || qidi && needsMap} onClick={() => void queue.add(printer, setupName(printer), printOptions)}>Add to queue</button>
        <button type="button" className="btn" disabled={busy || !!blocked || held} onClick={() => void send(false)}>Upload only</button>
        <button type="button" className="btn-primary" disabled={busy || !!blocked || held || needsMap || running || !!materialBlocks.length} onClick={() => void send(true)}>Print</button>
      </>}
    </ModalFooter>
  </>;
}
