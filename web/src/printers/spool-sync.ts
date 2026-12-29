import { appUrl } from '../app-url';
import { responseError } from '../api/access';
import { catalogLine, catalogList, tuningFor } from '../catalog/read';
import type { CatalogEntry } from '../catalog/types';
import { confirmDialog, messageDialog } from '../components/Ask';
import { insertFlushSlots } from '../multinozzle/flush-mapping';
import { remapAll } from '../plater/mixed';
import { availableName } from '../profiles/catalog';
import type { FilamentRecord } from '../profiles/records';
import { commitRecords } from '../profiles/transactions';
import { variantOf } from '../profiles/view';
import { randomId } from '../random-id';
import { beginStep, documentGeneration } from '../state/history';
import { getState } from '../state/store';

export interface SpoolSlot {
  box: number; slot: number; vendor: string; name: string; type: string; colour: string; external?: boolean;
}

const units = {
  cfs: { name: 'CFS', path: 'cfs', label: (slot: SpoolSlot) => `CFS ${slot.box}${'ABCD'[slot.slot - 1]}` },
  qidi: { name: 'QIDI Box', path: 'qidi-box', label: (slot: SpoolSlot) => slot.external ? 'External spool' : `QIDI Box ${slot.box}-${slot.slot}` },
  qidiSpool: { name: 'external spool', path: 'qidi-box', label: () => 'External spool' },
};
export type SpoolUnit = keyof typeof units;
const indexOf = (slot: SpoolSlot) => (slot.box - 1) * 4 + slot.slot - 1;
const normalize = (value: string) => value.trim().replace(/\s+/g, ' ').toLowerCase();
const sameImportedName = (recordName: string, spoolName: string) => {
  const match = recordName.trim().match(/^(.*) \((\d+)\)$/);
  return normalize(recordName) === normalize(spoolName)
    || !!match && Number(match[2]) >= 2 && normalize(match[1]) === normalize(spoolName);
};

async function presetFor(slot: SpoolSlot, entries: CatalogEntry[], variant: string) {
  const type = normalize(slot.type);
  if (!type) return undefined;
  const names = [slot.name, `${slot.vendor} ${slot.name}`].filter((name) => name.trim()).map(normalize);
  const matching = entries.filter((entry) => normalize(entry.type ?? '') === type);
  const candidates = [...matching.filter((entry) => names.includes(normalize(entry.id))),
    ...matching.filter((entry) => normalize(entry.id) === `generic ${type}`)];
  for (const candidate of candidates) {
    if (tuningFor(await catalogLine('filaments', candidate.id), variant)) return candidate.id;
  }
  return undefined;
}

export async function syncSpoolFilaments(printer: string, unit: SpoolUnit) {
  const { name: unitTitle, path, label } = units[unit], title = `Sync from ${unitTitle}`;
  const generation = documentGeneration();
  const current = () => generation === documentGeneration() && getState().printer === printer;
  const response = await fetch(appUrl(`/api/printer-connections/${encodeURIComponent(printer)}/${path}`), { cache: 'no-store' });
  if (!response.ok) throw await responseError(response);
  const read = await response.json() as { slots: SpoolSlot[]; external?: SpoolSlot };
  const slots = read.external ? [...read.slots, { ...read.external, external: true }] : read.slots;
  if (!current()) return;
  if (!slots.length) return messageDialog(title, `No spools loaded in the ${unitTitle}.`);

  const { id: variant } = variantOf(getState(), printer);
  const { entries } = await catalogList('filaments');
  const plan = await Promise.all(slots.map(async (slot) => ({ slot, product: await presetFor(slot, entries, variant) })));
  if (!current()) return;
  const usable = plan.flatMap(({ slot, product }) => product ? [{ slot, product }] : []);
  const summary = plan.map(({ slot, product }) => {
    const material = [slot.name || slot.type || 'Unknown material', slot.colour].filter(Boolean).join(' · ');
    return `${label(slot)} → Slot ${indexOf(slot) + 1} · ${material}\n${product ?? 'Skipped — no matching preset'}`;
  }).join('\n\n');
  if (!usable.length) return messageDialog(title, summary);
  const approved = await confirmDialog(title, `${summary}\n\nUpdates the filament and colour for each slot above.`, ['Import filaments', 'Cancel']);
  if (!approved || !current()) return;

  const state = getState();
  const record = state.records.printers.find((p) => p.id === printer && !p.archived);
  if (!record || variantOf(state, printer).id !== variant) return;
  const added: FilamentRecord[] = [];
  const library = state.records.filaments.filter((f) => !f.archived);
  const taken = new Set(library.map((f) => f.name));
  const count = Math.max(record.slots.length, ...usable.map(({ slot }) => indexOf(slot) + 1));
  const updated = Array.from({ length: count }, (_, i) => record.slots[i] ?? { id: `slot:${randomId()}`, filament: '' });
  for (const { slot, product } of usable) {
    const name = slot.name || product;
    const index = indexOf(slot);
    const existing = library.find((f) => f.id === record.slots[index]?.filament);
    let filament = !product.startsWith('Generic ') && existing?.product === product
      ? existing
      : [...library, ...added].find((f) => f.product === product && sameImportedName(f.name, name));
    if (!filament) {
      filament = { id: `profile:${randomId()}`, name: availableName(taken, name), revision: 0, product };
      taken.add(filament.name);
      added.push(filament);
    }
    updated[index] = { ...updated[index], filament: filament.id, ...(slot.colour ? { colour: slot.colour } : {}) };
  }

  const previous = record.slots.length;
  const inserted = count - previous;
  const matrix = record.flushing?.volumes;
  const order = Array.from({ length: count + (record.mixes?.length ?? 0) }, (_, i) => i < previous ? i : i < count ? -1 : i - inserted);
  const area = (previous + (record.mixes?.length ?? 0)) ** 2;
  const flushing = inserted && matrix && area && matrix.length % area === 0
    ? { ...record.flushing, volumes: insertFlushSlots(matrix, Math.sqrt(area), order) } : record.flushing;
  const next = { ...record, slots: updated, flushing };
  if (!added.length && JSON.stringify(record) === JSON.stringify(next)) return;

  let end: (() => void) | undefined;
  try {
    await commitRecords([{ kind: 'printer', record: next }, ...added.map((filament) => ({ kind: 'filament' as const, record: filament }))], {
      label: title,
      apply: (st) => {
        if (!current()) return {};
        end = beginStep(title);
        const projectPresets = st.projectPresets && { ...st.projectPresets, filaments: Array.from(
          { length: count + (record.mixes?.length ?? 0) }, (_, index) => {
            if (index < previous) {
              const changedSlot = usable.some(({ slot }) => indexOf(slot) === index
                && record.slots[index]?.filament !== updated[index]?.filament);
              return changedSlot ? {} : st.projectPresets!.filaments[index] ?? {};
            }
            if (index < count) return {};
            return st.projectPresets!.filaments[index - inserted] ?? {};
          }) };
        return { ...(inserted && record.mixes?.length ? remapAll(st, Array.from({ length: previous + record.mixes.length }, (_, i) => i + 1 + (i >= previous ? inserted : 0))) : {}),
          ...(projectPresets ? { projectPresets } : {}) };
      },
    });
  } finally { end?.(); }
}
