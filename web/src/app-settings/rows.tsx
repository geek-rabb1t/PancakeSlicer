import type { ComponentType } from 'react';
import { DEMO } from '../demo/config';
import { ServerRow, type ServerRowProps } from './controls';
import { isDesktop, type DesktopSettings, type LocalAccess } from './desktop';
import type { SettingsCategory } from './open';
import * as panels from './panels';
import type { ServerSettings } from './server';

export interface Context { server?: ServerSettings; desktop?: DesktopSettings; access?: LocalAccess }
export interface Row { id: string; label: string; words?: string; shown?: (c: Context) => boolean; Control: ComponentType }
export interface Section { category: SettingsCategory; title: string; rows: Row[] }

export const CATEGORIES: readonly (readonly [SettingsCategory, string])[] = [
  ['general', 'General'], ['slicing', 'Slicing'], ['printers', 'Printers'], ['storage', 'Storage'], ['server', 'Server'], ['desktop', 'Desktop app'], ['about', 'About'],
];

const own = (id: string, label: string, Control: ComponentType, words = '', shown?: Row['shown']): Row => ({ id, label, Control, words, shown });
const server = (setting: string, label: string, words: string, props: Omit<ServerRowProps, 'setting' | 'label'> = {}): Row => ({
  id: setting, label, words, shown: (c) => !!c.server?.settings[setting]?.supported, Control: () => <ServerRow setting={setting} label={label} {...props} />,
});
const hosted = (row: Row): Row => ({ ...row, shown: (c) => c.server?.mode === 'server' && row.shown!(c) });
const GB = { unit: 'GB', scale: 1024, step: 0.5 };
const UPDATES = [['stable', 'Stable releases'], ['dev', 'Dev releases'], ['off', 'Off']] as const;
const updates = (category: 'server' | 'desktop'): Row => {
  const row = server('release_feed', 'Update notices', 'version upgrade new release github stable dev', { options: UPDATES });
  return { ...row, shown: (c) => (c.server?.mode === 'desktop') === (category === 'desktop') && row.shown!(c) };
};

export const SECTIONS: readonly Section[] = [
  { category: 'general', title: 'Appearance', rows: [
    own('theme', 'Theme', panels.Theme, 'dark light system colour color mode appearance'),
    own('canvas', '3D background', panels.Canvas, 'canvas viewport dark light grey gray'),
    own('units', 'Measurements', panels.UnitsChoice, 'units millimeters inches mm in metric imperial'),
  ] },
  { category: 'general', title: '3D view', rows: [
    own('gridlines', 'Gridlines', panels.Gridlines, 'bed plate grid show'),
    own('axes', 'Axes', panels.Axes, 'origin x y z show'),
    own('navigator', '3D navigator', panels.Navigator, 'cube orientation show'),
    own('edges', 'Model edges', panels.Edges, 'contours outline show'),
    own('outline', 'Selected outline', panels.Outline, 'selection highlight show'),
  ] },
  { category: 'general', title: 'Camera', rows: [
    own('mouse', 'Mouse controls', panels.MouseControls, 'camera touchpad trackpad orbit pan drag'),
    own('orbit', 'Orbit speed', panels.OrbitSpeed, 'camera rotate sensitivity'),
    own('zoom-mouse', 'Zoom to the pointer', panels.ZoomToMouse, 'camera mouse wheel scroll'),
    own('zoom-reverse', 'Reverse zoom', panels.ReverseZoom, 'camera wheel scroll direction invert'),
  ] },
  { category: 'general', title: 'Editing', rows: [
    own('detail', 'Print settings shown', panels.Detail, 'simple advanced expert mode detail'),
    own('developer', 'Developer mode', panels.Developer, 'debug develop expert hidden options'),
  ] },
  { category: 'slicing', title: 'Slicing', rows: [
    own('auto-slice', 'Slice in the background', panels.AutoSlice, 'auto automatic speculative instant preview', () => !DEMO),
    own('mixed', 'Mixed filament temperatures', panels.Mixed, 'allow high low temperature materials'),
    own('export-format', 'Export Bambu plates as', panels.ExportFormatChoice, 'output format gcode 3mf download file default'),
  ] },
  { category: 'slicing', title: 'Performance', rows: [
    server('max_jobs', 'Slices at once', 'parallel concurrent concurrency jobs cpu'),
    server('slice_threads', 'Threads per slice', 'cpu cores limit cap', { zero: 'All' }),
    server('low_memory', 'Low-memory mode', 'ram memory small server'),
    server('job_memory_mb', 'Memory limit per slice', 'ram cap oom', { ...GB, zero: 'None' }),
    server('live_engines', 'Engines kept ready', 'live preview warm instant reslice speed ram', { zero: 'Off' }),
    server('live_memory_mb', 'Memory per ready engine', 'live warm ram cap', { ...GB, zero: 'No limit', needs: 'live_engines' }),
    server('job_timeout_s', 'Time limit per slice', 'timeout stop long', { unit: 'minutes', scale: 60, zero: 'None' }),
    hosted(server('max_queue', 'Slices waiting at most', 'queue length limit')),
  ] },
  { category: 'printers', title: 'Network', rows: [
    server('printer_network', 'Printer connections', 'lan network off disable send', { on: 'lan', off: 'off' }),
    server('printer_hosts', 'Also allow these addresses', 'printer ip host name hostname cidr range public ipv6 octoprint not allowed whitelist', { placeholder: 'octoprint.local', needs: 'printer_network' }),
    server('printer_discovery', 'Find printers on the network', 'discovery search scan ssdp mdns', { needs: 'printer_network' }),
    server('discovery_subnets', 'Also search these subnets', 'discovery vlan docker cidr range ip address', { placeholder: '192.168.20.0/24', needs: 'printer_discovery' }),
    server('printer_timeout_s', 'Connection timeout', 'wait slow network', { unit: 'seconds', needs: 'printer_network' }),
  ] },
  { category: 'printers', title: 'Status and cameras', rows: [
    server('background_printers', 'Stay connected in the background', 'keep alive keepalive always on active status', { needs: 'printer_network' }),
    server('warm_cameras', 'Keep cameras running', 'warm video stream instant', { needs: ['printer_network', 'background_printers'] }),
    server('camera_timeout_s', 'Camera timeout', 'wait video stream', { unit: 'seconds', needs: 'printer_network' }),
  ] },
  { category: 'storage', title: 'Disk use', rows: [
    own('disk', 'Disk use', panels.DiskUse, 'space free storage size cache clear delete', (c) => !!c.server),
  ] },
  { category: 'storage', title: 'Finished slices', rows: [
    server('job_ttl_s', 'Keep for', 'retention age expire delete jobs history hours', { unit: 'hours', scale: 3600, zero: 'Forever' }),
    server('max_saved_jobs', 'Keep at most', 'retention count jobs number', { unit: 'slices', zero: 'All' }),
    server('disk_quota_mb', 'Use at most', 'retention disk quota size jobs', { ...GB, zero: 'No limit' }),
  ] },
  { category: 'storage', title: 'Cache limits', rows: [
    server('stage_cache_mb', 'Slicing steps', 'stage cache size engine', { ...GB, zero: 'Off' }),
    server('result_cache_mb', 'Sliced results', 'result cache size', { ...GB, zero: 'Off' }),
    server('upload_cache_mb', 'Uploaded models', 'upload blob cache size', GB),
  ] },
  { category: 'storage', title: 'Backup', rows: [
    own('backup', 'Settings and profiles', panels.Backup, 'export import restore download library preferences printers', (c) => !!c.server),
  ] },
  { category: 'server', title: 'Access', rows: [
    hosted(server('allowed_hosts', 'Allowed host names', 'domain dns reverse proxy origin cors', { placeholder: 'slicer.example.com' })),
    hosted(server('trusted_proxies', 'Trusted proxies', 'reverse proxy caddy nginx traefik cidr forwarded', { placeholder: '172.16.0.0/12' })),
    hosted(server('listen', 'Listen address', 'port bind ip')),
    hosted(server('max_upload_mb', 'Largest upload', 'file size limit', { unit: 'MB' })),
  ] },
  { category: 'server', title: 'Updates and logs', rows: [
    updates('server'),
    hosted(server('request_log', 'Log every request', 'http access log debug')),
  ] },
  { category: 'server', title: 'Command line and MCP', rows: [
    own('mcp', 'MCP client config', panels.McpConfig, 'cli agent claude copy json token', () => !isDesktop() && !DEMO),
  ] },
  { category: 'desktop', title: 'Window', rows: [
    own('tray', 'Close to the tray', panels.CloseToTray, 'keep running minimize background quit', (c) => !!c.desktop && c.desktop.platform !== 'darwin'),
    own('gpu', 'Hardware acceleration', panels.HardwareAcceleration, 'gpu graphics webgl driver', (c) => !!c.desktop),
    own('open-models', 'Open STL, 3MF, OBJ and STEP files', panels.OpenModels, 'file association default app double click', (c) => !!c.desktop && c.desktop.openModels !== null),
  ] },
  { category: 'desktop', title: 'Engine and updates', rows: [
    own('engine', 'Slicing engine', panels.EnginePath, 'custom binary path nonplanar_slice_tool executable', (c) => !!c.desktop),
    updates('desktop'),
  ] },
  { category: 'desktop', title: 'Command line and MCP', rows: [
    own('local-access', 'Allow local CLI and MCP', panels.LocalAccessToggle, 'agent claude terminal', (c) => !!c.access),
    own('local-print', 'Allow printer control', panels.LocalPrinterControl, 'agent claude print', (c) => !!c.access),
    own('local-mcp', 'MCP client config', panels.McpConfig, 'agent claude copy json', (c) => !!c.access),
  ] },
  { category: 'about', title: 'Version', rows: [
    own('version', 'Version', panels.Version, 'build engine health status revision licence license source uptime platform about'),
  ] },
  { category: 'about', title: 'Server log', rows: [
    own('log', 'Server log', panels.ServerLog, 'logs diagnostics errors download debug', (c) => !!c.server),
  ] },
];

const plain = (text: string) => text.toLowerCase().replace(/[-_]/g, ' ');
const categoryName = (id: SettingsCategory) => CATEGORIES.find(([c]) => c === id)![1];

export function visibleSections(context: Context, query = ''): Section[] {
  const words = plain(query).split(/\s+/).filter(Boolean);
  return SECTIONS.map((section) => {
    const about = plain(`${section.title} ${categoryName(section.category)}`);
    return { ...section, rows: section.rows.filter((row) => (row.shown?.(context) ?? true) && words.every((w) => plain(`${row.label} ${row.words ?? ''} ${row.id} ${context.server?.settings[row.id]?.lockedBy ?? ''}`).includes(w) || about.includes(w))) };
  }).filter((section) => section.rows.length);
}

export const sectionTitle = (section: Section, searching: boolean) => searching && section.title !== categoryName(section.category) ? `${categoryName(section.category)}: ${section.title}` : section.title;
