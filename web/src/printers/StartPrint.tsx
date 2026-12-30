import { useState } from 'react';
import { Modal, ModalBody, ModalFooter, ModalTitle } from '../components/Modal';
import { noticeSend } from './sendOutcome';
import { FaultNote, FilamentMap, PrinterTargets, PrintFacts, PrintThumb } from './PrintTargets';
import { blocked, canQueue, matchState, materialText, noticeQueued, queuePrint, ready, startPrint, useMatches, type PrintSummary, type QueuedPrint, type TrayPicks } from './print-queue';
import './printers.css';

export interface PrintToStart { summary: PrintSummary; item?: QueuedPrint; printer?: string }

export const printName = (file: string) => file.replace(/\.gcode(\.3mf)?$/i, '').replace(/\.3mf$/i, '');

export function StartPrint({ summary, item, printer, close }: PrintToStart & { close(): void }) {
  const [chosen, choose] = useState<string | undefined>(item?.printer || printer), [picks, setPicks] = useState<TrayPicks>({});
  const [busy, setBusy] = useState(false), [failure, setFailure] = useState('');
  const { matches: all, error } = useMatches({ print: summary.id }, chosen, picks);
  const matches = all?.filter((m) => !item?.printer || m.printer === item.printer);
  const match = matches?.find((m) => m.printer === chosen) ?? (chosen === undefined ? matches?.find(ready) ?? matches?.[0] : undefined);
  const fault = match?.problems.find((p) => p.code === 'gcode'), [accepted, accept] = useState('');
  const select = (next: string) => { choose(next); setPicks({}); setFailure(''); };
  const act = async (work: () => Promise<void>) => {
    setBusy(true); setFailure('');
    try { await work(); close(); } catch (e) { setFailure(e instanceof Error ? e.message : String(e)); setBusy(false); }
  };
  const start = () => match && void act(async () => {
    noticeSend(await startPrint(item ? { item: item.id } : { print: summary.id }, { printer: match.printer, bed_cleared: true, accept: match.problems.filter((p) => !p.block).map((p) => p.text), trays: picks }));
  });
  const queue = () => match && void act(async () => { await queuePrint({ print: summary.id }, match.printer); noticeQueued(match.name); });
  const title = item ? 'Start print' : 'Reprint', state = match && matchState(match);
  return <Modal size="m" className="send-dialog" label={title} onClose={close}>
    <ModalTitle title={title} onClose={close} />
    <ModalBody className="send-body">
      <div className="print-head"><PrintThumb summary={summary} /><div><strong title={item?.filename ?? summary.filename}>{printName(item?.filename ?? summary.filename)}</strong><PrintFacts summary={summary} /></div></div>
      {matches && (matches.length > 1 ? <section className="send-section" aria-label="Printer"><h3>Printer</h3><PrinterTargets matches={matches} value={match?.printer ?? ''} onChange={select} disabled={busy} /></section>
        : match && <div className="send-target"><span className="send-target-name">{match.name}</span><span className="send-target-state status-text" data-tone={state!.tone}>{state!.label}</span></div>)}
      {!matches && <p className="send-note" role="status">{error || 'Checking your printers…'}</p>}
      {matches && !match && <p className="warning-text">This printer isn't connected.</p>}
      {match?.reports_filament && match.slots.length > 0 && <section className="send-section" aria-label="Filaments"><h3>Filaments</h3>
        <FilamentMap match={match} disabled={busy} onPick={(filament, tray) => setPicks((was) => ({ ...was, [filament]: tray }))} /></section>}
      {match && !match.reports_filament && match.slots.length > 0 && !blocked(match) && <p className="send-note">Load {materialText(summary.materials)} on {match.name}.</p>}
      {match?.problems.filter((p) => p !== fault).map((p) => <div key={p.text} className="warning-text">{p.text}</div>)}
      {fault && <FaultNote fault={fault} accepted={accepted} disabled={busy} onAccept={accept} />}
      {match?.idle && !blocked(match) && <p className="send-note">Take the last part off {match.name} before you start.</p>}
      {failure && <div role="alert" className="warning-text">{failure}</div>}
    </ModalBody>
    <ModalFooter>
      {!item && <button type="button" className="btn" disabled={busy || !match || !canQueue(match)} onClick={queue}>Add to queue</button>}
      <button type="button" className="btn-primary" disabled={busy || !match?.idle || blocked(match) || !!fault && accepted !== fault.text} onClick={start}>Bed cleared, start</button>
    </ModalFooter>
  </Modal>;
}
