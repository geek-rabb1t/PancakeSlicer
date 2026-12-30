import { useEffect, useState } from 'react';
import { appUrl } from '../app-url';
import { mutation, responseError } from '../api/access';
import { toast, useStore, type State } from '../state/store';
import type { Transfer } from '../flow/transfer';
import { openDevice } from '../navigation';
import type { StatusTone } from './connections';

export const QUEUE_VIEW = 'view:queue', HISTORY_VIEW = 'view:history', ANY_PRINTER = '';

export interface PrintMaterial { filament: number; type: string; color?: string; g?: number }
export interface PrintSummary { id: string; filename: string; plate: number; time_s?: number; grams?: number; model?: string; materials: PrintMaterial[]; thumbnail?: string; reprintable: boolean }
export interface FeedSlot { key: string; label: string; type: string; color: string }
export interface MatchedSlot { filament: number; type: string; color?: string; tray?: FeedSlot; matched: boolean; slot?: string }
export interface PrintProblem { code: string; text: string; block?: boolean }
export interface PrintMatch {
  printer: string; name: string; state: string; idle: boolean; compatible: boolean; problems: PrintProblem[]; slots: MatchedSlot[]; trays: FeedSlot[];
  reports_filament: boolean; fixed_slots?: boolean; remaining_s?: number;
}
export interface QueuedPrint { id: string; print: string; printer: string; filename: string; added: string; transfer?: string; error?: string; summary?: PrintSummary; matches: PrintMatch[] }
export interface PrintQueue { items: QueuedPrint[]; next: Record<string, string> }
export type TrayPicks = Record<number, string>;

const message = (e: unknown) => e instanceof Error ? e.message : String(e);
const json = (method: string, body?: object): RequestInit => ({ method, headers: { 'Content-Type': 'application/json' }, ...(body ? { body: JSON.stringify(body) } : {}) });
async function call<T>(path: string, init: RequestInit): Promise<T> {
  const r = await mutation(appUrl(path), init, false, undefined, undefined, true);
  if (!r.ok) throw await responseError(r);
  return (r.status === 204 ? undefined : await r.json()) as T;
}
const item = (id: string, rest = '') => `/api/print-queue/${encodeURIComponent(id)}${rest}`;

export const queuePrint = (source: { job: string } | { print: string }, printer: string, options: Record<string, unknown> = {}) =>
  call<QueuedPrint>('/api/print-queue', json('POST', { ...source, printer, options }));
export const editQueued = (id: string, change: { printer?: string; before?: string }) => call<QueuedPrint>(item(id), json('PATCH', change));
export const removeQueued = (id: string) => call<void>(item(id), json('DELETE'));
export interface StartRequest { printer: string; bed_cleared: true; accept: string[]; trays: TrayPicks }
export const startPrint = (source: { item: string } | { print: string }, body: StartRequest) =>
  call<Transfer>('item' in source ? item(source.item, '/start') : `/api/prints/${encodeURIComponent(source.print)}/start`, json('POST', body));

export function noticeQueued(name: string) {
  toast('added_to_queue', { name }, { action: { label: 'View', run: () => openDevice(QUEUE_VIEW) } });
}

const fleetKey = (s: State) => {
  const c = s.printerConnections;
  return JSON.stringify([c.queue, s.profileLibraryRevision, c.connections.map((x) => x.printer), Object.values(c.status).map((x) => [x.printer, x.online, x.state, x.trays, x.nozzles, x.cfs_slots]),
    c.transfers.map((t) => [t.id, t.state, t.outcome, t.job_end])]);
};
const SETTLING = ['starting', 'sending', 'connecting'];

function useFleetRead<T>(path: string | null, matches: (value: T) => PrintMatch[]): { value?: T; error: string } {
  const key = useStore(fleetKey), [tick, setTick] = useState(0);
  const [state, setState] = useState<{ path: string | null; value?: T; error: string }>({ path: null, error: '' });
  useEffect(() => {
    if (!path) return;
    const abort = new AbortController();
    let timer: ReturnType<typeof setTimeout> | undefined;
    fetch(appUrl(path), { signal: abort.signal, cache: 'no-store' }).then(async (r) => {
      if (!r.ok) throw await responseError(r);
      const value = await r.json() as T;
      if (abort.signal.aborted) return;
      setState({ path, value, error: '' });
      if (matches(value).some((m) => SETTLING.includes(m.state))) timer = setTimeout(() => setTick((n) => n + 1), 10_000);
    }).catch((e: unknown) => { if (!abort.signal.aborted) setState((was) => ({ path, value: was.path === path ? was.value : undefined, error: message(e) })); });
    return () => { abort.abort(); clearTimeout(timer); };
  }, [path, key, tick]);
  const same = !!path && state.path?.split('?')[0] === path.split('?')[0];
  return { value: same ? state.value : undefined, error: same ? state.error : '' };
}

export function usePrintQueue(on: boolean) {
  const { value, error } = useFleetRead<PrintQueue>(on ? '/api/print-queue' : null, (q) => q.items.flatMap((i) => i.matches));
  return { queue: value, error };
}

export function useMatches(source: { job: string } | { print: string } | null, printer = '', trays: TrayPicks = {}) {
  const picks = Object.entries(trays).map(([n, key]) => `${n}:${key}`).join(',');
  const path = source && `/api/${'job' in source ? `jobs/${encodeURIComponent(source.job)}` : `prints/${encodeURIComponent(source.print)}`}/printers${picks ? `?printer=${encodeURIComponent(printer)}&trays=${encodeURIComponent(picks)}` : ''}`;
  const { value, error } = useFleetRead<{ printers: PrintMatch[] }>(path, (v) => v.printers);
  return { matches: value?.printers, error };
}

export const blocked = (m: PrintMatch) => m.problems.some((p) => p.block);
export const ready = (m: PrintMatch) => m.idle && m.compatible;
export const canQueue = (m: PrintMatch) => !m.problems.some((p) => p.block && ['file', 'printer', 'bed', 'gcode'].includes(p.code));

export const duration = (seconds: number) => { const n = Math.max(1, Math.round(seconds / 60)); return n >= 60 ? `${Math.floor(n / 60)} h ${n % 60} min` : `${n} min`; };

export function matchState(m: PrintMatch): { label: string; tone: StatusTone } {
  const left = m.remaining_s ? `, ${duration(m.remaining_s)} left` : '';
  switch (m.state) {
    case 'offline': return { label: 'Offline', tone: 'offline' };
    case 'connecting': return { label: 'Connecting…', tone: 'offline' };
    case 'printing': return { label: `Printing${left}`, tone: 'printing' };
    case 'paused': return { label: `Paused${left}`, tone: 'paused' };
    case 'starting': return { label: 'Starting', tone: 'printing' };
    case 'sending': return { label: 'Receiving a file', tone: 'printing' };
    case 'busy': return { label: 'Busy', tone: 'printing' };
    case 'error': return { label: 'Error', tone: 'error' };
    case 'finished': return { label: 'Print finished', tone: 'online' };
    case 'failed': return { label: 'Print failed', tone: 'error' };
  }
  return { label: 'Ready', tone: 'online' };
}

export function targetState(m: PrintMatch): { label: string; tone: StatusTone } {
  const problem = m.problems.find((p) => p.code !== 'gcode');
  return problem && !['offline', 'connecting'].includes(m.state) ? { label: problem.text.split(':')[0], tone: problem.block ? 'error' : 'paused' } : matchState(m);
}

export function materialText(materials: readonly PrintMaterial[]): string {
  const grams = new Map<string, number>();
  for (const m of materials) grams.set(m.type || 'Unknown', (grams.get(m.type || 'Unknown') ?? 0) + (m.g ?? 0));
  return [...grams].map(([type, g]) => g ? `${type} ${g < 10 ? g.toFixed(1) : Math.round(g)} g` : type).join(', ');
}
