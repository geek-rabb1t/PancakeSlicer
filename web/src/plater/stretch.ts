import * as THREE from 'three';
import { beginBusy } from '../state/busy';
import { getState, setState, toast, type PlateObject, type Volume } from '../state/store';
import { undoable } from '../state/history';
import { loadMesh, objectHeight } from './geometry';
import { stl } from './objectOps';
import { carryPaint, PAINT_KINDS, paintOf, triangleCount, type Paintable, type Painting } from './paint';

type Span = [number, number];
type Mesh = { p: ArrayLike<number>; index?: ArrayLike<number>; flip?: boolean };
export interface Plain { spans: Span[]; room: number }

const PARALLEL = 0.002, ROUND = 0.574;

function meshes(o: PlateObject): Mesh[] {
  const main = { p: o.geometry.attributes.position.array, index: o.geometry.index?.array };
  return [main, ...(o.volumes ?? []).map((v) => {
    const m = new THREE.Matrix4().fromArray(v.matrix);
    return { p: (v.geometry.attributes.position as THREE.BufferAttribute).clone().applyMatrix4(m).array, index: v.geometry.index?.array, flip: m.determinant() < 0 };
  })];
}

function* triangles({ p, index }: Mesh): Generator<[number, number, number]> {
  const n = index ? index.length : p.length / 3;
  for (let i = 0; i < n; i += 3) yield index ? [3 * index[i], 3 * index[i + 1], 3 * index[i + 2]] : [3 * i, 3 * i + 3, 3 * i + 6];
}

function range(p: ArrayLike<number>, axis: number): Span {
  let min = Infinity, max = -Infinity;
  for (let i = axis; i < p.length; i += 3) { min = Math.min(min, p[i]); max = Math.max(max, p[i]); }
  return [min, max];
}

export function plainSpans(o: PlateObject, axis: number): Plain | null {
  const all = meshes(o), mm = 1 / Math.abs(o.scale[axis]), cell = mm / 2, u = (axis + 1) % 3, w = (axis + 2) % 3;
  const ranges = all.map(({ p }) => range(p, axis)), min = Math.min(...ranges.map((r) => r[0])), max = Math.max(...ranges.map((r) => r[1]));
  const n = Math.floor((max - min) / cell) + 1, at = (c: number) => Math.floor((c - min) / cell);
  if (!(n > 4 && n < 1e6)) return null;
  const cover = new Int32Array(n + 1), last = new Float64Array(n).fill(-Infinity), first = new Float64Array(n).fill(Infinity);
  const ends: number[] = [];
  for (const mesh of all) for (const [a, b, c] of triangles(mesh)) {
    const { p } = mesh;
    const abu = p[b + u] - p[a + u], abw = p[b + w] - p[a + w], aba = p[b + axis] - p[a + axis];
    const acu = p[c + u] - p[a + u], acw = p[c + w] - p[a + w], aca = p[c + axis] - p[a + axis];
    const along = abu * acw - abw * acu, area = Math.hypot(along, abw * aca - aba * acw, aba * acu - abu * aca);
    const slope = Math.abs(along) / area;
    if (!(slope > PARALLEL)) continue;
    const lo = Math.min(p[a + axis], p[b + axis], p[c + axis]), hi = Math.max(p[a + axis], p[b + axis], p[c + axis]);
    const i = at(lo), j = at(hi);
    cover[i]++; cover[j + 1]--;
    first[i] = Math.min(first[i], lo); last[j] = Math.max(last[j], hi);
    if (slope < ROUND && hi - lo > mm) ends.push(lo, hi);
  }
  const found: Span[] = [];
  for (let i = 0, depth = 0, from = -1; i < n; i++) {
    depth += cover[i];
    if (!depth) { if (from < 0) from = i; continue; }
    if (from > 0 && first[i] - last[from - 1] >= 2 * mm) found.push([last[from - 1], first[i]]);
    from = -1;
  }
  const facet = ([a, b]: Span) => {
    for (let i = 0; i < ends.length; i += 2) {
      const size = (ends[i + 1] - ends[i]) / (b - a);
      if (size > 0.75 && size < 1.01 && (Math.abs(ends[i + 1] - a) < 1e-3 * mm || Math.abs(ends[i] - b) < 1e-3 * mm)) return true;
    }
    return false;
  };
  found.sort((x, y) => y[1] - y[0] - (x[1] - x[0]));
  const best = found.find((s) => !facet(s));
  if (!best) return null;
  const length = best[1] - best[0], inset = Math.min(0.2 * mm, length / 20);
  const spans = found.filter((s) => s[1] - s[0] > 0.99 * length && !facet(s)).map(([a, b]): Span => [a + inset, b - inset]).sort((x, y) => x[0] - y[0]);
  return { spans, room: spans.reduce((sum, [a, b]) => sum + b - a, 0) - 0.1 * mm };
}

interface Stretched { geometry: THREE.BufferGeometry; spans: Span[]; origin: number[] }

const growth = (spans: Span[], by: number) => 1 + by / spans.reduce((sum, [a, b]) => sum + b - a, 0);
const mover = (spans: Span[], by: number) => (c: number) => spans.reduce((sum, [a, b]) => sum + Math.min(Math.max(c - a, 0), b - a) * (growth(spans, by) - 1), c);

function stretchPaint(from: Paintable, place: THREE.Matrix4, { geometry, spans, origin }: Stretched, axis: number, by: number): Paintable['paint'] {
  const move = mover(spans, by), grow = growth(spans, by), p = geometry.attributes.position.array, out: NonNullable<Paintable['paint']> = {};
  const pieces = new Map<number, number>();
  for (const t of origin) pieces.set(t, (pieces.get(t) ?? 0) + 1);
  for (const kind of PAINT_KINDS) {
    const painting = paintOf(from, kind), next: Painting = new Map(), cut: number[] = [];
    if (!painting) continue;
    origin.forEach((t, i) => {
      const node = painting.get(t) ?? 0;
      if (typeof node === 'object' && (pieces.get(t)! > 1 || place.determinant() < 0)) cut.push(i);
      else if (node) next.set(i, node);
    });
    if (cut.length) {
      const corners = Float32Array.from(cut.flatMap((i) => Array.from(p.slice(9 * i, 9 * i + 9))), (c, i) => (i % 3 !== axis ? c
        : spans.reduce((sum, [a, b]) => sum - Math.min(Math.max(c - move(a), 0), (b - a) * grow) * (1 - 1 / grow), c)));
      const old = new THREE.BufferGeometry().setAttribute('position', new THREE.BufferAttribute(corners, 3));
      carryPaint({ geometry: from.geometry, paint: { [kind]: painting } }, old, place, 0.1)?.[kind]?.forEach((node, i) => next.set(cut[i], node));
    }
    if (next.size) out[kind] = next;
  }
  return Object.keys(out).length ? out : undefined;
}

function stretched({ p, index, flip }: Mesh, axis: number, spans: Span[], by: number, cuts: number[] = []): Stretched {
  const grow = growth(spans, by), out: number[] = [], origin: number[] = [];
  let folded = false, source = 0;
  const facing = ([a, b, c]: number[][]) => {
    const u = (axis + 1) % 3, w = (axis + 2) % 3, x = (i: number, j: number) => (b[i] - a[i]) * (c[j] - a[j]) - (b[j] - a[j]) * (c[i] - a[i]);
    return [x(u, w), x(w, axis), x(axis, u)];
  };
  const move = mover(spans, by);
  const split = (t: number[][], k: number) => {
    if (cuts.length && t.some((v, i) => v.every((c, j) => c === t[(i + 1) % 3][j]))) return;
    if (k === cuts.length) {
      const moved = t.map((v) => v.map((c, i) => (i === axis ? move(c) : c))), was = facing(t), now = facing(moved);
      folded ||= Math.hypot(...was) > 1e-6 && was[0] * now[0] + was[1] * now[1] + was[2] * now[2] <= 0;
      for (const v of flip ? [moved[0], moved[2], moved[1]] : moved) out.push(...v);
      origin.push(source);
      return;
    }
    const low = t.map((v) => v[axis] <= cuts[k]), one = low.findIndex((v, i) => v !== low[(i + 1) % 3] && v !== low[(i + 2) % 3]);
    if (one < 0) return split(t, k + 1);
    const [a, b, c] = [t[one], t[(one + 1) % 3], t[(one + 2) % 3]];
    const cross = (x: number[], y: number[]) => {
      const [l, h] = x[axis] < y[axis] ? [x, y] : [y, x], f = (cuts[k] - l[axis]) / (h[axis] - l[axis]);
      return l.map((v, i) => (i === axis ? cuts[k] : Math.round((v + (h[i] - v) * f) * 1000) / 1000));
    };
    const ab = cross(a, b), ac = cross(a, c);
    split([a, ab, ac], k + 1);
    split([ab, b, c], k + 1);
    split([ab, c, ac], k + 1);
  };
  for (const t of triangles({ p, index })) {
    split(t.map((i) => [p[i], p[i + 1], p[i + 2]]), 0);
    source++;
  }
  if (folded && !cuts.length) {
    const share = Math.min(1, Math.max(0.5, 1.2 * (1 - grow)));
    const middle = spans.map(([a, b]): Span => [a + (b - a) * (1 - share) / 2, b - (b - a) * (1 - share) / 2]);
    return stretched({ p, index, flip }, axis, middle, by, middle.flat());
  }
  return { geometry: new THREE.BufferGeometry().setAttribute('position', new THREE.BufferAttribute(new Float32Array(out), 3)), spans, origin };
}

export async function stretch(id: number, axis: number, by: number, plain: Plain) {
  const o = getState().objects.find((x) => x.id === id);
  if (!o || Math.abs(by) < 1e-6) return;
  const busy = beginBusy('Resizing');
  try {
    const length = plain.spans.reduce((sum, [a, b]) => sum + b - a, 0);
    const slide = (m: Mesh) => {
      const [lo, hi] = range(m.p, axis);
      return plain.spans.some(([a, b]) => lo < b && hi > a) ? null : plain.spans.reduce((sum, [a, b]) => sum + (lo >= b ? by * (b - a) / length : 0), 0);
    };
    const all = meshes(o), slides = all.map(slide);
    const centre = (g: THREE.BufferGeometry) => new THREE.Vector3(...g.userData.sourceCentre as [number, number, number]);
    const load = async (m: Mesh, name: string, from: PlateObject | Volume, place: THREE.Matrix4) => {
      let done = stretched(m, axis, plain.spans, by);
      if (from.paint) done = stretched(m, axis, done.spans, by, done.spans.flat());
      const source = new File([stl(done.geometry)], `${name.replace(/\.\w+$/, '')} resized.stl`, { type: 'model/stl' });
      const geometry = await loadMesh(source);
      const paint = from.paint && triangleCount(geometry) === done.origin.length ? stretchPaint(from, place, done, axis, by) : undefined;
      return { source, geometry, paint, spans: done.spans };
    };
    const { source, geometry, paint, spans } = await load(all[0], o.name, o, new THREE.Matrix4());
    const parts = await Promise.all(all.slice(1).map((m, k) => (slides[k + 1] === null ? load(m, 'part', o.volumes![k], new THREE.Matrix4().fromArray(o.volumes![k].matrix).invert()) : null)));
    if (getState().objects.find((x) => x.id === id) !== o) throw new Error('The model changed while resizing. Try again.');
    const volumes = o.volumes?.map((v, k): Volume => {
      const g = parts[k]?.geometry, at = (g ? centre(g) : new THREE.Vector3().setComponent(axis, slides[k + 1] ?? 0)).sub(centre(geometry));
      const matrix = new THREE.Matrix4().makeTranslation(at);
      return g ? { ...v, geometry: g, matrix: matrix.elements, text: undefined, svg: undefined, paint: parts[k]!.paint }
        : { ...v, matrix: matrix.multiply(new THREE.Matrix4().fromArray(v.matrix)).elements };
    });
    const move = mover(spans, by);
    const brimEars = o.brimEars?.map((e) => ({ ...e, p: new THREE.Vector3(...e.p).setComponent(axis, move(e.p[axis])).sub(centre(geometry)).toArray() }));
    const next: PlateObject = { ...o, geometry, source, simplification: undefined, paint, brimEars, volumes };
    if (Math.abs(objectHeight(next) - objectHeight(o)) > 1e-3) next.layerProfile = undefined;
    undoable('Resize', () => setState((s) => ({ objects: s.objects.map((x) => (x.id === id ? next : x)) })));
  } catch (e) {
    toast('objectops_failed', { detail: e instanceof Error ? e.message : String(e) });
  } finally {
    busy.end();
  }
}
