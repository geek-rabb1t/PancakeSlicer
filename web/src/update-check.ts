import { appUrl } from './app-url';
import { useSyncExternalStore } from 'react';
import { APP_VERSION as current } from './build-info';
import { initialiseSavedPreferences, preferenceText, savePreferences } from './saved-preferences';
import { toast } from './state/store';

const REPO = 'ZimengXiong/PancakeSlicer';
const RELEASES = `https://github.com/${REPO}/releases`;
const EVERY_MS = 6 * 3600_000;
const SEEN = 'orca.update_seen', DEMO = 'pancake.update.demo';

export interface Update { version: string; url: string }
interface Release { tag_name?: string; html_url?: string; assets?: { name?: string; browser_download_url?: string }[] }

let available: Update | null = null;
const listeners = new Set<() => void>();
const publish = (next: Update | null) => {
  if (next?.version === available?.version && next?.url === available?.url) return;
  available = next;
  listeners.forEach((l) => l());
  if (next) void announce(next);
};
async function announce(update: Update) {
  await initialiseSavedPreferences().catch(() => {});
  if (available !== update || preferenceText(SEEN) === update.version) return;
  savePreferences({ [SEEN]: update.version });
  toast('new_update_available_pancakeslicer', { version: update.version }, { action: { label: 'View', run: () => openUpdate(update) } });
}

const demoUpdate = () => { try { return localStorage.getItem(DEMO) === '1'; } catch { return false; } };

function semver(tag: string): number[] | null {
  const m = /^v?(\d+)\.(\d+)\.(\d+)(-[0-9A-Za-z.-]+)?$/.exec(tag.trim());
  return m ? [Number(m[1]), Number(m[2]), Number(m[3]), m[4] ? 0 : 1] : null;
}
const newer = (tag: string, than: string) => {
  const a = semver(tag), b = semver(than);
  if (!a || !b) return false;
  for (let i = 0; i < 4; i++) if (a[i] !== b[i]) return a[i] > b[i];
  return false;
};

function target(release: Release): string {
  const page = release.html_url ?? RELEASES;
  const desktop = (window as { orcaDesktop?: { arch?: string } }).orcaDesktop;
  if (!desktop) return page;
  const ua = navigator.userAgent;
  const kind = /Mac/.test(ua) ? /^PancakeSlicer-.*\.dmg$/i : /Windows/.test(ua) ? /^PancakeSlicer-.*\.(exe|msi)$/i : null;
  const arch = desktop.arch === 'arm64' ? /[-_.](arm64|aarch64)[-_.]/i : desktop.arch === 'x64' ? /[-_.](x64|amd64|x86_64)[-_.]/i : null;
  return release.assets?.find((a) => a.name && kind?.test(a.name) && arch?.test(a.name))?.browser_download_url ?? page;
}

async function latest(): Promise<Release | null> {
  try {
    const r = await fetch(appUrl('/api/update'));
    return r.ok ? ((await r.json()) as { release: Release | null }).release : null;
  } catch { return null; }
}

let timer = 0, generation = 0;
export async function checkForUpdates() {
  const mine = ++generation;
  if (demoUpdate()) {
    const [major, minor] = semver(current) ?? [0, 0];
    return publish({ version: `${major}.${minor + 1}.0`, url: RELEASES });
  }
  const release = await latest();
  if (mine !== generation) return;
  publish(release?.tag_name && newer(release.tag_name, current) ? { version: release.tag_name.replace(/^v/, ''), url: target(release) } : null);
}

export function startUpdateChecks() {
  void checkForUpdates();
  if (!timer) timer = window.setInterval(() => void checkForUpdates(), EVERY_MS);
}

export const openUpdate = (u: Update) => void window.open(u.url, '_blank', 'noopener');
export const useUpdate = () => useSyncExternalStore((l) => { listeners.add(l); return () => { listeners.delete(l); }; }, () => available);
