import { feedOf, slotPositions, unitsOf } from '../printers/feeds';
import type { PrinterRecord } from '../profiles/records';

export interface TileGroup { label: string; slots: number[] }

type Setup = Pick<PrinterRecord, 'model' | 'slots' | 'units'>;

export function tileGroups(printer: Setup | undefined, physical: number, total: number): TileGroup[] {
  const feed = feedOf(printer?.model), all = Array.from({ length: physical }, (_, i) => i);
  const mixes = Array.from({ length: Math.max(0, total - physical) }, (_, k) => physical + k);
  if (!feed || !printer) return [{ label: '', slots: [...all, ...mixes] }];
  const units = unitsOf(feed, printer), names = feed.nozzles ?? [''], order = slotPositions(feed, units).map((p) => p.tray);
  const tray = (i: number) => printer.slots[i]?.tray ?? '';
  const rank = (i: number) => { const at = order.indexOf(tray(i)); return at < 0 ? order.length : at; };
  const key = (i: number) => { const t = tray(i), u = /^ams(\d+)\./.exec(t); return u ? `ams${u[1]}` : order.includes(t) ? t : ''; };
  const label = (k: string) => {
    const u = /^ams(\d+)$/.exec(k);
    if (u) { const n = Number(u[1]), base = feed.maxUnits > 1 ? `${feed.unit} ${n + 1}` : feed.unit; return names.length > 1 ? `${names[units[n]?.nozzle ?? 0]} ${base}` : base; }
    if (k === 'ext.L' || k === 'ext.R') { const n = k === 'ext.L' ? 0 : 1; return units.some((x) => x.nozzle === n) ? 'Ext' : names[n] ?? 'Ext'; }
    return k === 'ext' ? 'Ext' : '';
  };
  const groups: TileGroup[] = [];
  let last: string | undefined;
  for (const i of [...all].sort((a, b) => rank(a) - rank(b) || a - b)) {
    const k = key(i);
    if (k !== last || !groups.length) groups.push({ label: label(k), slots: [] });
    groups[groups.length - 1].slots.push(i);
    last = k;
  }
  if (mixes.length) groups.push({ label: 'Mix', slots: mixes });
  return groups;
}

export function slotName(printer: Setup | undefined, physical: number, i: number): string {
  if (i >= physical) return `Mix ${i + 1}`;
  const feed = feedOf(printer?.model), t = printer?.slots[i]?.tray ?? '', names = feed?.nozzles ?? [''];
  if (!feed || !printer) return `Slot ${i + 1}`;
  if (t === 'ext') return printer.slots.filter((slot) => slot.tray === 'ext').length > 1 ? `Ext ${i + 1}` : 'Ext';
  if (t === 'ext.L' || t === 'ext.R') return names.length > 1 ? `Ext ${names[t === 'ext.L' ? 0 : 1].charAt(0)}` : 'Ext';
  const u = /^ams(\d+)\./.exec(t);
  return u && names.length > 1 ? `${names[unitsOf(feed, printer)[Number(u[1])]?.nozzle ?? 0]} ${i + 1}` : `Slot ${i + 1}`;
}
