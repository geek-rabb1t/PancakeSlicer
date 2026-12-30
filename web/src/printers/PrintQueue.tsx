import { useState } from 'react';
import { Dropdown } from '../components/Dropdown';
import { Glyph } from '../components/Glyph';
import { useStore } from '../state/store';
import type { StatusTone } from './connections';
import { PrintFacts, PrintThumb } from './PrintTargets';
import { printName, StartPrint, type PrintToStart } from './StartPrint';
import { ANY_PRINTER, blocked, duration, editQueued, matchState, ready, removeQueued, targetState, type PrintQueue, type QueuedPrint } from './print-queue';
import './print-queue.css';

function itemState(item: QueuedPrint, sent: number | undefined): { label: string; tone: StatusTone } {
  if (item.transfer) return { label: sent === undefined ? 'Starting' : `Sending ${sent}%`, tone: 'printing' };
  if (!item.summary?.reprintable) return { label: 'File missing', tone: 'error' };
  if (item.printer) {
    const m = item.matches[0];
    return m ? targetState(m) : { label: 'Not connected', tone: 'offline' };
  }
  const idle = item.matches.filter(ready), fits = item.matches.filter((m) => m.compatible);
  if (idle.length) return { label: idle.length > 1 ? `${idle.length} printers ready` : `Ready on ${idle[0].name}`, tone: 'online' };
  if (!fits.length) return { label: 'No matching printer', tone: 'paused' };
  const soon = fits.find((m) => m.state === 'printing' && m.remaining_s);
  return soon ? { label: `${soon.name}, ${duration(soon.remaining_s!)} left`, tone: 'printing' } : { label: matchState(fits[0]).label, tone: matchState(fits[0]).tone };
}

const startable = (item: QueuedPrint) => !item.transfer && !!item.summary?.reprintable && item.matches.some((m) => m.idle && !blocked(m) && (item.printer || m.compatible));

export function QueuePanel({ queue, error }: { queue?: PrintQueue; error: string }) {
  const [starting, start] = useState<PrintToStart>(), [failure, setFailure] = useState(''), [pending, setPending] = useState('');
  const connections = useStore((s) => s.printerConnections.connections), transfers = useStore((s) => s.printerConnections.transfers);
  const names = useStore((s) => s.records.printers);
  const items = queue?.items ?? [];
  const act = async (id: string, work: () => Promise<unknown>) => {
    setPending(id); setFailure('');
    try { await work(); } catch (e) { setFailure(e instanceof Error ? e.message : String(e)); } finally { setPending(''); }
  };
  const options = (item: QueuedPrint) => [{ value: ANY_PRINTER, label: 'Any matching printer' }, ...connections.filter((c) => c.printer && c.kind !== 'bambu-connect').map((c) => ({ value: c.printer, label: names.find((r) => r.id === c.printer)?.name ?? c.name })),
    ...(item.printer && !connections.some((c) => c.printer === item.printer) ? [{ value: item.printer, label: 'Removed printer', disabled: true }] : [])];
  return <article className="device-panel" aria-label="Print queue"><div className="print-page">
    <h1>Print queue</h1>
    {(failure || error) && <p role="alert" className="device-error">{failure || error}</p>}
    {queue && !items.length && <p className="device-muted print-empty">Nothing queued</p>}
    <ol className="print-queue">{items.map((item, i) => {
      const t = transfers.find((x) => x.id === item.transfer), state = itemState(item, t && t.state === 'uploading' ? Math.floor(100 * t.sent / Math.max(1, t.total)) : undefined), name = printName(item.filename), held = !!item.transfer || pending === item.id;
      return <li key={item.id}>
        <PrintThumb summary={item.summary} />
        <div className="print-what"><strong title={item.filename}>{name}</strong><PrintFacts summary={item.summary} /></div>
        <Dropdown className="combo print-where" aria-label={`Printer for ${name}`} value={item.printer} disabled={held} options={options(item)} onValueChange={(printer) => void act(item.id, () => editQueued(item.id, { printer }))} />
        <span className="status-text" data-tone={state.tone} title={state.label}>{state.label}</span>
        <button type="button" className="btn" disabled={held || !startable(item)} onClick={() => item.summary && start({ summary: item.summary, item })}>Start</button>
        <span className="print-order">
          <button type="button" aria-label={`Move ${name} up`} disabled={held || i === 0} onClick={() => void act(item.id, () => editQueued(item.id, { before: items[i - 1].id }))}><Glyph name="up" /></button>
          <button type="button" aria-label={`Move ${name} down`} disabled={held || i === items.length - 1} onClick={() => void act(item.id, () => editQueued(item.id, { before: items[i + 2]?.id ?? '' }))}><Glyph name="down" /></button>
          <button type="button" aria-label={`Remove ${name}`} disabled={held} onClick={() => void act(item.id, () => removeQueued(item.id))}><Glyph name="close" /></button>
        </span>
        {item.error && <p className="device-error">{item.error}</p>}
      </li>;
    })}</ol>
    {starting && <StartPrint {...starting} close={() => start(undefined)} />}
  </div></article>;
}

export function UpNext({ queue, printer }: { queue: PrintQueue; printer: string }) {
  const [starting, start] = useState<PrintToStart>();
  const item = queue.items.find((x) => x.id === queue.next[printer]), match = item?.matches.find((m) => m.printer === printer);
  if (!item?.summary) return null;
  return <div className="print-next"><PrintThumb summary={item.summary} />
    <div className="print-what"><strong title={item.filename}>{printName(item.filename)}</strong><PrintFacts summary={item.summary} /></div>
    <button type="button" className="btn-primary" disabled={!match?.idle || !item.summary.reprintable} onClick={() => start({ summary: item.summary!, item, printer })}>Start next</button>
    {starting && <StartPrint {...starting} close={() => start(undefined)} />}
  </div>;
}
