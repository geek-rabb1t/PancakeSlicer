
import { app, BrowserWindow, clipboard, dialog, ipcMain, Menu, nativeImage, screen, session, shell, Tray, type MenuItemConstructorOptions } from 'electron';
import { execFile, execFileSync, spawn, type ChildProcess } from 'node:child_process';
import { createHash, randomBytes } from 'node:crypto';
import fs from 'node:fs';
import http from 'node:http';
import net from 'node:net';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { pipeline } from 'node:stream/promises';
import { promisify } from 'node:util';
import { checkEngine, loadSettings, openModels, opensModels, saveSettings, type SavedSettings } from './settings';

const MAC = process.platform === 'darwin';
const WINDOWS = process.platform === 'win32';
const EXE = WINDOWS ? '.exe' : '';
const PREFERRED_PORT = 29731;
const SERVER_GUARD = 'pancakeslicer-server-guard.exe';
const LAUNCH_MODEL = /\.(stl|obj|3mf|step|stp)$/i;
const MAX_LAUNCH_MODEL_BYTES = 256 * 1024 * 1024;
const launchModels = new Map<number, Map<number, string>>();
let launchId = 0;
const OPERATING_SYSTEM = `${process.platform} ${os.release()} ${process.arch}`;
const DIAGNOSTIC_LOG_LINES = 200;

let server: ChildProcess | null = null;
let stoppingServer: Promise<void> | undefined;
let origin = '';
let serverToken = '';
let serverExecutable = '';
let cliExecutable = '';
let localTokenId = '';
let ownsLocalConnection = false;
let localSyncChain: Promise<void> = Promise.resolve();
let localAccessPrefs: { enabled: boolean; printerControl: boolean } = { enabled: true, printerControl: false };
let win: BrowserWindow | null = null;
let tray: Tray | null = null;
let runningEngine = '';
let serving: Promise<{ origin: string; session: string }>;
let quitting = false;
let quitReady = false;
let closing = false;
let relaunching = false;
let deviceUi: { origin: string; apiOrigin: string; sockets: string[] } | null = null;

interface ShellState { theme: 'dark' | 'light'; canvas?: 'dark' | 'light'; width?: string; railHidden?: boolean; layout?: unknown }
const FILL_SHELL = `const add=(tag,text)=>{const el=document.createElement(tag);el.textContent=text;document.head.append(el)};
requestAnimationFrame(()=>setTimeout(()=>{add('style',shell.style);document.body.innerHTML=shell.body;for(const script of shell.scripts)add('script',script);
setTimeout(()=>document.createElement('canvas').getContext('webgl2',{antialias:true})?.getExtension('EXT_color_buffer_float'),150)}))`;

app.commandLine.appendSwitch('enable-unsafe-swiftshader');
for (const name of [
  'disable-background-networking', 'disable-component-update', 'disable-domain-reliability',
  'disable-sync', 'disable-breakpad', 'disable-client-side-phishing-detection',
  'no-proxy-server', 'disable-quic',
]) app.commandLine.appendSwitch(name);
app.commandLine.appendSwitch('disable-features',
  'AutofillServerCommunication,CertificateTransparencyComponentUpdater,OptimizationHints,MediaRouter,SpellingServiceClient');




// Projects live in the OS app-data dir under the product's name. Data from builds that used "OrcaSlicer Web" moves
// over once, before anything opens it. Walks and scratch runs use their own profile.
function productUserData(): string {
  const appData = app.getPath('appData'), current = path.join(appData, 'PancakeSlicer'), old = path.join(appData, 'OrcaSlicer Web');
  if (!fs.existsSync(current) && fs.existsSync(old)) fs.renameSync(old, current);
  fs.rmSync(path.join(appData, 'OrcaSlicer Web Cache'), { recursive: true, force: true });
  return current;
}
app.setPath('userData', process.env.ORCA_DESKTOP_USER_DATA ?? productUserData());



const settingsFile = path.join(app.getPath('userData'), 'desktop-settings.json');
let settings = loadSettings(settingsFile);
const accelerated = settings.hardwareAcceleration;
if (!accelerated) app.disableHardwareAcceleration();

const originalUserData = app.getPath('userData');
const originalSessionData = app.getPath('sessionData');
const sessionCacheRoot = path.join(app.getPath('appData'), 'PancakeSlicer Cache');
let ownedSessionDirectory: { path: string; dev: number; ino: number } | null = null;

function cleanSessionDirectory() {
  const owned = ownedSessionDirectory;
  if (!owned) return;
  ownedSessionDirectory = null;
  try {
    const stat = fs.lstatSync(owned.path);
    if (!stat.isDirectory() || stat.isSymbolicLink() || stat.dev !== owned.dev || stat.ino !== owned.ino) return;
    fs.rmSync(owned.path, { recursive: true, force: true });
  } catch (error) {
    if ((error as NodeJS.ErrnoException).code !== 'ENOENT') console.error('Disposable Chromium cache cleanup did not finish.');
  }
}

try {
  fs.mkdirSync(sessionCacheRoot, { recursive: true, mode: 0o700 });
  const directory = fs.mkdtempSync(path.join(sessionCacheRoot, 'session-'));
  const stat = fs.lstatSync(directory);
  if ([originalUserData, originalSessionData].some((old) => path.resolve(old) === directory))
    throw new Error('Oops! The app needs a separate folder for browser session data and can\'t use your main storage folder directly.');
  ownedSessionDirectory = { path: directory, dev: stat.dev, ino: stat.ino };
  app.setPath('sessionData', directory);
} catch {
  cleanSessionDirectory();
  throw new Error('Oops! We couldn\'t set up a clean browser session, so the app window couldn\'t start.');
}
process.once('exit', cleanSessionDirectory);

if (!app.requestSingleInstanceLock()) {
  app.quit();
} else {
  queueLaunchArguments(process.argv, process.cwd());
  app.on('second-instance', (_e, argv, cwd) => {
    queueLaunchArguments(argv, cwd);
    showWindow();
  });
  if (MAC) app.on('open-file', (e, file) => {
    e.preventDefault();
    queueLaunchArguments([file], process.cwd());
    showWindow();
  });
  serving = startEngine();
  void serving.catch(() => {});
  app.whenReady().then(start).catch((e) => fail(String(e?.stack ?? e)));
}

function queueLaunchArguments(argv: readonly string[], cwd: string) {
  const paths: string[] = [];
  for (let arg of argv) {
    if (/^file:/i.test(arg)) {
      try { arg = fileURLToPath(arg); } catch { continue; }
    }
    if (LAUNCH_MODEL.test(arg)) paths.push(path.resolve(cwd, arg));
  }
  if (!paths.length) return;
  launchModels.set(++launchId, new Map(paths.entries()));
  if (win && origin && !win.webContents.isDestroyed()) win.webContents.send('orca-desktop:launch-files-available');
}

async function readLaunchModels(after: number) {
  const batch = [...launchModels].find(([id]) => id > after);
  if (!batch) return null;
  const [id, paths] = batch;
  const files: { index: number; name: string; data: Buffer; lastModified: number }[] = [];
  const errors: string[] = [];
  let total = 0;
  for (const [index, file] of paths) {
    try {
      const handle = await fs.promises.open(file, 'r');
      try {
        const stat = await handle.stat();
        if (!stat.isFile()) throw new Error('not a regular file');
        if (stat.size > MAX_LAUNCH_MODEL_BYTES - total)
          throw new Error(`model files must not exceed ${MAX_LAUNCH_MODEL_BYTES / 1024 / 1024} MiB per batch`);
        const changed = () => new Error('the file changed while it was being read');
        const data = Buffer.alloc(stat.size);
        for (let offset = 0; offset < data.length;) {
          const { bytesRead } = await handle.read(data, offset, data.length - offset, offset);
          if (!bytesRead) throw changed();
          offset += bytesRead;
        }
        if ((await handle.stat()).size !== stat.size) throw changed();
        total += data.byteLength;
        files.push({ index, name: path.basename(file), data, lastModified: stat.mtimeMs });
      } finally { await handle.close(); }
    } catch (e) {
      paths.delete(index);
      errors.push(`${file}: ${e instanceof Error ? e.message : String(e)}`);
    }
  }
  if (!paths.size) launchModels.delete(id);
  if (errors.length) dialog.showErrorBox('PancakeSlicer', `Oops! Some model files couldn\'t be opened.\n${errors.join('\n')}`);
  return { id, files };
}


function payload() {
  if (app.isPackaged) return { web: path.join(process.resourcesPath, 'web'), engine: path.join(process.resourcesPath, 'engine'), cli: path.join(process.resourcesPath, 'cli', `pancake${EXE}`) };
  const build = path.join(__dirname, '..', 'build');
  const os = MAC ? 'mac' : process.platform === 'win32' ? 'win' : 'linux';
  return { web: path.join(build, 'web'), engine: process.env.ORCA_DESKTOP_ENGINE ?? path.join(build, `engine-${os}-${process.arch}`), cli: path.join(build, `cli-${os}-${process.arch}`, `pancake${EXE}`) };
}

interface BundleIdentity {
  client_source: string;
  server_source: string;
  native_source: string;
  native_binary_sha256: string;
  native_resources_sha256: string;
  server_binary_sha256: string;
  server_guard_sha256?: string;
  native_manifest_sha256: string;
  native_qualification_sha256: string;
  support_fins_sha256: string;

  schemas: Record<string, number>;
}

async function fileHash(file: string) {
  return createHash('sha256').update(await fs.promises.readFile(file)).digest('hex');
}

async function bundleIdentity(web: string, engine: string): Promise<BundleIdentity> {
  const expected = JSON.parse(fs.readFileSync(path.join(engine, 'COMPONENTS.json'), 'utf8')) as BundleIdentity;
  const webIdentity = JSON.parse(fs.readFileSync(path.join(web, 'COMPONENTS.json'), 'utf8')) as BundleIdentity;
  for (const key of ['client_source', 'server_source', 'native_source'] as const) {
    if (!/^[a-f0-9]{40}$/.test(expected[key]) || expected[key] !== webIdentity[key]) throw new Error('Oops! This app bundle is missing some build info or looks corrupted. Try reinstalling PancakeSlicer.');
  }
  if (fs.readFileSync(path.join(web, 'REVISION.txt'), 'utf8').trim() !== expected.client_source) throw new Error('Oops! The bundled web interface doesn\'t match this app version. Try reinstalling PancakeSlicer.');
  const hashes = await Promise.all(([
    [`orca-webapp-server${EXE}`, 'server_binary_sha256'],
    ['surface-manifest.json', 'native_manifest_sha256'], ['artifact-qualification.ready', 'native_qualification_sha256'],
    ['support-fins/support-fins.mjs', 'support_fins_sha256'],
  ] as const).map(async ([name, key]) => /^[a-f0-9]{64}$/.test(expected[key]) && await fileHash(path.join(engine, name)) === expected[key]));
  if (WINDOWS) hashes.push(typeof expected.server_guard_sha256 === 'string' && /^[a-f0-9]{64}$/.test(expected.server_guard_sha256) && await fileHash(path.join(engine, SERVER_GUARD)) === expected.server_guard_sha256);
  if (!hashes.every(Boolean)) throw new Error('Oops! One of the app\'s bundled files looks modified or corrupted. Try reinstalling PancakeSlicer.');
  if (!/^[a-f0-9]{64}$/.test(expected.native_resources_sha256)) throw new Error('Oops! Required app resources are missing from this installation. Try reinstalling PancakeSlicer.');
  const schemas = JSON.parse(fs.readFileSync(path.join(engine, 'schemas.json'), 'utf8')) as Record<string, number>;
  if (!Object.keys(schemas).length || !Object.values(schemas).every((v) => Number.isInteger(v) && v > 0)) throw new Error('Oops! Bundled server configuration files are missing. Try reinstalling PancakeSlicer.');
  return { ...expected, schemas };
}

function healthy(serverOrigin: string, nonce: string, expected: BundleIdentity, custom: boolean): Promise<boolean> {
  return new Promise((resolve) => {
    const req = http.get(`${serverOrigin}/api/healthz`, { timeout: 1000, headers: { 'Cache-Control': 'no-store' } }, (res) => {
      if (res.statusCode !== 200) { res.resume(); resolve(false); return; }
      let body = '';
      res.setEncoding('utf8');
      res.on('data', (chunk: string) => {
        body += chunk;
        if (body.length > 65536) { req.destroy(); resolve(false); }
      });
      res.on('error', () => resolve(false));
      res.on('end', () => {
        try {
          const health = JSON.parse(body);
          const artifact = health.artifact_manifest;
          resolve(health.desktop_ready_nonce === nonce && health.server_revision === expected.server_source
            && Object.entries(expected.schemas).every(([key, value]) => health[key] === value)
            && artifact?.publication_main_sha === expected.server_source && artifact.source_sha === expected.native_source && (custom || artifact.binary_sha256 === expected.native_binary_sha256)
            && artifact.resources_sha256 === expected.native_resources_sha256);
        } catch { resolve(false); }
      });
    });
    req.on('error', () => resolve(false));
    req.on('timeout', () => { req.destroy(); resolve(false); });
  });
}

function systemLine() {
  const system = `${OPERATING_SYSTEM}, locale ${app.getSystemLocale()}`;
  if (process.platform === 'win32') {
    try {
      const output = execFileSync('reg', ['query', 'HKLM\\SYSTEM\\CurrentControlSet\\Control\\Nls\\CodePage', '/v', 'ACP'], {
        encoding: 'utf8', windowsHide: true,
      });
      return `${system}, ANSI code page ${/ACP\s+REG_SZ\s+(\d+)/.exec(output)?.[1] ?? '?'}`;
    } catch {}
  }
  return system;
}

function diagnostics() {
  const logs = path.join(app.getPath('userData'), 'logs');
  const tail = (name: string) => {
    try {
      const log = fs.readFileSync(path.join(logs, name), 'utf8');
      return log.trimEnd().split('\n').slice(-DIAGNOSTIC_LOG_LINES).join('\n');
    } catch { return '(missing)'; }
  };
  const text = `PancakeSlicer v${app.getVersion()}\n${systemLine()}\n\n`
    + `--- server.log (last ${DIAGNOSTIC_LOG_LINES} lines) ---\n${tail('server.log')}\n\n`
    + `--- server.prev.log (last ${DIAGNOSTIC_LOG_LINES} lines) ---\n${tail('server.prev.log')}`;
  return '```\n' + text.split(os.homedir()).join('~') + '\n```';
}

function reportProblem() {
  const query = new URLSearchParams({ template: 'bug.yml', version: `v${app.getVersion()}`, os: OPERATING_SYSTEM });
  void shell.openExternal(`https://github.com/ZimengXiong/PancakeSlicer/issues/new?${query}`);
}

function probePort(port: number): Promise<number> {
  return new Promise((resolve, reject) => {
    const probe = net.createServer((socket) => socket.destroy());
    probe.once('error', reject);
    probe.listen(port, '127.0.0.1', () => {
      const address = probe.address() as net.AddressInfo;
      probe.close((error) => error ? reject(error) : resolve(address.port));
    });
  });
}

function engineEnv(engine: string): NodeJS.ProcessEnv {
  const env = { ...process.env }, lib = path.join(engine, 'lib');
  if (process.platform === 'linux' && fs.existsSync(lib)) env.LD_LIBRARY_PATH = [lib, env.LD_LIBRARY_PATH].filter(Boolean).join(':');
  if (MAC) env.PATH = [env.PATH, '/opt/homebrew/bin', '/usr/local/bin'].filter(Boolean).join(':');
  return env;
}

async function startEngine() {
  const custom = settings.enginePath;
  if (custom) {
    try {
      await checkEngine(custom, engineEnv(payload().engine));
      return await startServer(custom);
    } catch (error) {
      if (quitting) throw error;
      settings = { ...settings, enginePath: '' };
      saveSettings(settingsFile, settings);
      await app.whenReady();
      dialog.showErrorBox('PancakeSlicer', `The engine at ${custom} didn't start, so the built-in engine is back in use.\n${error instanceof Error ? error.message : String(error)}`);
    }
  }
  return startServer('');
}

async function startServer(custom: string): Promise<{ origin: string; session: string }> {
  stoppingServer = undefined;
  runningEngine = custom;
  const { web, engine } = payload();
  const [expected, port] = await Promise.all([bundleIdentity(web, engine), probePort(PREFERRED_PORT).catch((error: NodeJS.ErrnoException) => {
    if (error.code !== 'EADDRINUSE' && error.code !== 'EACCES') throw error;
    return probePort(0);
  })]);
  if (quitting) throw new Error('The app is closing.');
  const listen = `127.0.0.1:${port}`;
  const serverOrigin = `http://${listen}`;
  const data = app.getPath('userData');
  const logs = path.join(data, 'logs');
  fs.mkdirSync(logs, { recursive: true });
  const current = path.join(logs, 'server.log');
  const details = `Details are in ${current}`;
  // The previous launch's log stays as server.prev.log, so a crash can still be reported after a restart.
  if (fs.existsSync(current)) fs.renameSync(current, path.join(logs, 'server.prev.log'));
  const log = fs.openSync(current, 'w');
  const surfaceManifest = path.join(engine, 'surface-manifest.json');
  const qualification = path.join(engine, 'artifact-qualification.ready');
  const env: NodeJS.ProcessEnv = engineEnv(engine);
  const nonce = randomBytes(32).toString('hex');
  env.ORCA_DESKTOP_READY_NONCE = nonce;
  const token = `pk_desktop_${randomBytes(32).toString('hex')}`;
  env.ORCA_WEB_BEARER_TOKEN = token;
  serverToken = token;
  delete env.ORCA_WEB_SOURCE_ARCHIVE;
  env.ORCA_WEB_SOURCE_URL = 'https://github.com/ZimengXiong/PancakeSlicer';
  delete env.ORCA_BUILD_REVISION;
  delete env.ORCA_BUILD_IMAGE;

  delete env.ORCA_WEB_SURFACE_MANIFEST;
  delete env.ORCA_WEB_ARTIFACT_MANIFEST;
  delete env.ORCA_WEB_ARTIFACT_QUALIFICATION;

  if (fs.existsSync(surfaceManifest)) env.ORCA_WEB_SURFACE_MANIFEST = surfaceManifest;
  if (fs.existsSync(qualification)) env.ORCA_WEB_ARTIFACT_QUALIFICATION = qualification;
  env.ORCA_WEB_SUPPORT_FINS_NODE = process.execPath;
  env.ORCA_WEB_SUPPORT_FINS_CLI = path.join(engine, 'support-fins', 'support-fins.mjs');
  env.ORCA_WEB_SUPPORT_FINS_ELECTRON = '1';
  if (!WINDOWS) env.ORCA_DESKTOP_PARENT_PIPE = '1';

  let lastError = '';
  const executable = path.join(engine, `orca-webapp-server${EXE}`);
  serverExecutable = executable;
  const args = [
    '--listen', listen,
    '--static', web,
    '--tool', custom || path.join(engine, `nonplanar_slice_tool${EXE}`),
    ...(custom ? ['--custom-engine'] : []),
    '--resources', path.join(engine, 'resources'),
    '--data-dir', path.join(data, 'data'),
    '--job-root', path.join(data, 'jobs'),
  ];
  const child = spawn(WINDOWS ? path.join(engine, SERVER_GUARD) : executable, WINDOWS ? [executable, ...args] : args,
    { env, stdio: ['pipe', log, log], windowsHide: true });
  fs.closeSync(log);
  server = child;
  child.stdin?.on('error', () => {});
  let exited = false, ready = false;
  child.on('exit', (code, signal) => {
    exited = true;
    lastError ||= `Bundled service exited (${signal ?? code}).\n${details}`;
    if (ready && server === child && !quitting) void fail(`Oops! The local slicing service stopped unexpectedly.\n${details}`);
  });
  child.on('error', () => {
    if (child.pid !== undefined) return;
    exited = true;
    lastError = `Oops! We couldn't start the local slicing service.\n${details}`;
  });
  // A cold start on a slow PC with on-access virus scanning can take minutes, so wait for as long as the service lives.
  while (!exited) {
    if (await healthy(serverOrigin, nonce, expected, !!custom) && !exited && !quitting) {
      const response = await fetch(`${serverOrigin}/api/access`, {
        method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ token }),
        signal: AbortSignal.timeout(5000),
      });
      const cookie = /^pancake_session=([^;]+)/.exec(response.headers.get('set-cookie') ?? '');
      if (!response.ok || !cookie) throw new Error("Oops! Couldn't sign in to the local slicing service.");
      ready = true;
      return { origin: serverOrigin, session: cookie[1] };
    }
    await new Promise((r) => setTimeout(r, 10));
  }
  await stopServer();
  if (!custom && !quitting && await fileHash(path.join(engine, `nonplanar_slice_tool${EXE}`)).catch(() => '') !== expected.native_binary_sha256)
    throw new Error('Oops! One of the app\'s bundled files looks modified or corrupted. Try reinstalling PancakeSlicer.');
  throw new Error(lastError);
}

function stopServer(): Promise<void> {
  if (stoppingServer) return stoppingServer;
  const child = server;
  server = null;
  if (!child?.pid || child.exitCode !== null || child.signalCode !== null) return Promise.resolve();
  const exited = new Promise<void>((resolve) => child.once('exit', () => resolve()));
  if (WINDOWS) child.stdin?.end();
  else child.kill('SIGTERM');
  const timer = setTimeout(() => child.kill('SIGKILL'), WINDOWS ? 6000 : 10000);
  stoppingServer = exited.finally(() => clearTimeout(timer));
  return stoppingServer;
}

async function fail(message: string) {
  if (quitting) return;
  quitting = true;
  await stopServer();
  dialog.showErrorBox('PancakeSlicer', message);
  app.exit(1);
}


function send(command: string) {
  if (!win?.isVisible()) showWindow();
  if (command === 'open' || command === 'import' || command === 'export-gcode' || command === 'export-3mf') {

    void win?.webContents.executeJavaScript(
      `window.dispatchEvent(new CustomEvent('orca-desktop-menu', { detail: ${JSON.stringify(command)} }))`, true,
    ).catch(console.error);
    return;
  }
  win?.webContents.send('orca-desktop:menu', command);
}

function menu() {


  const item = (label: string, command: string, accelerator: string): MenuItemConstructorOptions =>
    ({ label, accelerator, click: () => send(command) });
  const template: MenuItemConstructorOptions[] = [
    ...(MAC ? [{ role: 'appMenu' } as MenuItemConstructorOptions] : []),
    {
      label: 'File',
      submenu: [
        item('New project', 'new', 'CmdOrCtrl+N'),
        item('Open project…', 'open', 'CmdOrCtrl+O'),
        { label: 'Projects', click: () => send('projects') },
        item('Import…', 'import', 'CmdOrCtrl+I'),
        { type: 'separator' },
        item('Save project', 'export-3mf', 'CmdOrCtrl+S'),
        item('Export G-code', 'export-gcode', 'CmdOrCtrl+G'),
        { type: 'separator' },
        MAC ? { role: 'close' } : { role: 'quit' },
      ],
    },
    {
      label: 'Edit',
      submenu: [
        item('Undo', 'undo', 'CmdOrCtrl+Z'),
        item('Redo', 'redo', MAC ? 'Shift+Cmd+Z' : 'Ctrl+Y'),
        { type: 'separator' },
        { role: 'cut' }, { role: 'copy' }, { role: 'paste' }, { role: 'selectAll' },
      ],
    },
    {
      label: 'View',
      submenu: [
        { role: 'resetZoom' }, { role: 'zoomIn' }, { role: 'zoomOut' }, { type: 'separator' },
        { role: 'togglefullscreen' }, { role: 'toggleDevTools' },
      ],
    },
    { role: 'windowMenu' },
    {
      role: 'help',
      submenu: [
        { label: 'Report a problem…', click: reportProblem },
        { label: 'Copy diagnostics', click: () => clipboard.writeText(diagnostics()) },
        { label: 'Install command line tool…', click: () => void installCliFromMenu() },
        { label: 'Open logs folder', click: () => void shell.openPath(path.join(app.getPath('userData'), 'logs')) },
      ],
    },
  ];
  Menu.setApplicationMenu(Menu.buildFromTemplate(template));
}

function localAccessPrefsPath(): string {
  return path.join(app.getPath('userData'), 'local-access.json');
}

function sessionPath(): string {
  const dir = process.env.ORCA_DESKTOP_USER_DATA ? app.getPath('userData') : path.join(app.getPath('appData'), 'pancakeslicer');
  return path.join(dir, 'desktop-session.json');
}

function loadLocalAccessPrefs(): { enabled: boolean; printerControl: boolean } {
  try {
    const parsed = JSON.parse(fs.readFileSync(localAccessPrefsPath(), 'utf8')) as { enabled?: unknown; printerControl?: unknown };
    return {
      enabled: typeof parsed.enabled === 'boolean' ? parsed.enabled : true,
      printerControl: typeof parsed.printerControl === 'boolean' ? parsed.printerControl : false,
    };
  } catch {
    return { enabled: true, printerControl: false };
  }
}

function saveLocalAccessPrefs(next: { enabled: boolean; printerControl: boolean }) {
  localAccessPrefs = next;
  const target = localAccessPrefsPath();
  const tmp = `${target}.${process.pid}.${Date.now()}.tmp`;
  fs.mkdirSync(path.dirname(target), { recursive: true });
  fs.writeFileSync(tmp, JSON.stringify(next, null, 2) + '\n', { mode: 0o600 });
  fs.renameSync(tmp, target);
}

function clearLocalConnection() {
  if (!ownsLocalConnection) return;
  ownsLocalConnection = false;
  try { fs.rmSync(sessionPath(), { force: true }); } catch {}
}

async function syncLocalAccessNow() {
  const prevId = localTokenId;
  localTokenId = '';
  if (prevId && origin && serverToken) {
    await fetch(`${origin}/api/v1/tokens/${encodeURIComponent(prevId)}`, {
      method: 'DELETE',
      headers: { Authorization: `Bearer ${serverToken}` },
      signal: AbortSignal.timeout(3000),
    }).catch(() => {});
  }
  if (!localAccessPrefs.enabled || !origin || !serverToken || quitting) {
    clearLocalConnection();
    return;
  }
  const scopes = localAccessPrefs.printerControl ? ['read', 'slice', 'print'] : ['read', 'slice'];
  try {
    const response = await fetch(`${origin}/api/v1/tokens`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json', Authorization: `Bearer ${serverToken}` },
      body: JSON.stringify({ name: 'local-desktop', scopes, ephemeral: true }),
      signal: AbortSignal.timeout(5000),
    });
    if (!response.ok) {
      clearLocalConnection();
      return;
    }
    const created = await response.json() as { id?: string; token?: string };
    if (!created.id || !created.token) {
      clearLocalConnection();
      return;
    }
    localTokenId = created.id;
    const target = sessionPath();
    const tmp = `${target}.${process.pid}.${Date.now()}.tmp`;
    fs.mkdirSync(path.dirname(target), { recursive: true, mode: 0o700 });
    fs.rmSync(path.join(app.getPath('userData'), 'local-connection.json'), { force: true });
    fs.writeFileSync(tmp, JSON.stringify({ url: origin, token: created.token, pid: process.pid, scopes }, null, 2) + '\n', { mode: 0o600 });
    fs.renameSync(tmp, target);
    ownsLocalConnection = true;
  } catch (error) {
    console.error(error);
    clearLocalConnection();
  }
}

function syncLocalAccess(): Promise<void> {
  localSyncChain = localSyncChain.then(syncLocalAccessNow, syncLocalAccessNow);
  return localSyncChain;
}

function localAccessInfo() {
  return {
    enabled: localAccessPrefs.enabled,
    printerControl: localAccessPrefs.printerControl,
    url: origin,
    binaryPath: cliExecutable || (process.env.APPIMAGE ? 'pancakeslicer' : serverExecutable),
  };
}

const runFile = promisify(execFile);

async function cliCommand(args: string[], env = process.env) {
  const { stdout } = await runFile(payload().cli, args, { env, timeout: 15_000, windowsHide: true });
  return JSON.parse(stdout) as { path: string; installed?: boolean; on_path?: boolean };
}

async function prepareCli() {
  const { cli } = payload();
  if (!fs.existsSync(cli)) return;
  const moves = !!process.env.APPIMAGE || /\/AppTranslocation\/|^\/Volumes\//.test(cli);
  cliExecutable = moves ? (await cliCommand(['install-path', '--dir', path.join(app.getPath('userData'), 'bin'), '--copy', '--json'])).path : cli;
  if (app.isPackaged && !process.env.ORCA_DESKTOP_USER_DATA) await cliCommand(['install-path', '--refresh', '--json']);
}

async function installCli() {
  const env = { ...process.env };
  if (!WINDOWS && env.SHELL) {
    const shown = await runFile(env.SHELL, ['-lic', 'printf "\\nPATH=%s\\n" "$PATH"'], { timeout: 5000 }).catch(() => null);
    env.PATH = /^PATH=(.+)$/m.exec(shown?.stdout ?? '')?.[1] ?? env.PATH;
  }
  return cliCommand(['install-path', '--json'], env);
}

async function installCliFromMenu() {
  try {
    const { path: file, on_path } = await installCli();
    await dialog.showMessageBox({ message: `Installed ${file}`, detail: on_path ? 'Run pancake help in a new terminal.' : `Add ${path.dirname(file)} to your PATH to run pancake from a terminal.` });
  } catch (error) {
    let text = (error as { stderr?: string }).stderr ?? '';
    try { text = (JSON.parse(text) as { error: { message: string } }).error.message; } catch {}
    dialog.showErrorBox('PancakeSlicer', text || (error instanceof Error ? error.message : String(error)));
  }
}

function showWindow() {
  if (!closing) revealWindow();
}

function revealWindow() {
  if (!win) return;
  if (win.isMinimized()) win.restore();
  win.show();
  win.focus();
  tray?.destroy();
  tray = null;
}

function hideToTray() {
  win?.hide();
  if (tray) return;
  const size = WINDOWS ? 16 : 22;
  tray = new Tray(nativeImage.createFromPath(path.join(payload().web, 'apple-touch-icon.png')).resize({ width: size, height: size }));
  tray.setToolTip('PancakeSlicer');
  tray.setContextMenu(Menu.buildFromTemplate([{ label: 'Open PancakeSlicer', click: showWindow }, { type: 'separator' }, { label: 'Quit', click: () => app.quit() }]));
  tray.on('click', showWindow);
}

async function settingsInfo() {
  return { closeToTray: settings.closeToTray, hardwareAcceleration: settings.hardwareAcceleration, enginePath: settings.enginePath, platform: process.platform,
    openModels: app.isPackaged ? await opensModels() : null, restart: [...(settings.hardwareAcceleration !== accelerated ? ['hardwareAcceleration'] : []), ...(settings.enginePath !== runningEngine ? ['enginePath'] : [])] };
}

function fromApp(e: Electron.IpcMainInvokeEvent) {
  if (!origin || e.sender !== win?.webContents || !e.senderFrame || e.senderFrame !== e.sender.mainFrame || new URL(e.senderFrame.url).origin !== origin) throw new Error('not the app');
}

function settingsIpc() {
  ipcMain.handle('orca-desktop:settings', (e) => { fromApp(e); return settingsInfo(); });
  ipcMain.handle('orca-desktop:set-settings', async (e, raw: unknown) => {
    fromApp(e);
    const patch = (typeof raw === 'object' && raw !== null ? raw : {}) as Record<string, unknown>;
    const next: SavedSettings = { ...settings };
    if (typeof patch.closeToTray === 'boolean') next.closeToTray = patch.closeToTray;
    if (typeof patch.hardwareAcceleration === 'boolean') next.hardwareAcceleration = patch.hardwareAcceleration;
    if (typeof patch.enginePath === 'string') {
      if (patch.enginePath) await checkEngine(patch.enginePath, engineEnv(payload().engine));
      next.enginePath = patch.enginePath;
    }
    if (typeof patch.openModels === 'boolean' && app.isPackaged) await openModels(patch.openModels, process.env.APPIMAGE ?? process.execPath);
    saveSettings(settingsFile, next);
    settings = next;
    return settingsInfo();
  });
  ipcMain.handle('orca-desktop:install-cli', (e) => { fromApp(e); return installCli(); });
  ipcMain.handle('orca-desktop:choose-engine', async (e) => {
    fromApp(e);
    const picked = await dialog.showOpenDialog(win!, { title: 'Choose slicing engine', properties: ['openFile'], filters: WINDOWS ? [{ name: 'Programs', extensions: ['exe'] }] : [] });
    return picked.canceled ? null : picked.filePaths[0] ?? null;
  });
  ipcMain.handle('orca-desktop:restart', (e) => {
    fromApp(e);
    relaunching = true;
    app.quit();
  });
}

function ipc() {
  settingsIpc();
  ipcMain.handle('orca-desktop:local-access', (e) => {
    if (!origin || e.sender !== win?.webContents || !e.senderFrame || e.senderFrame !== e.sender.mainFrame || new URL(e.senderFrame.url).origin !== origin) throw new Error('not the app');
    return localAccessInfo();
  });
  ipcMain.handle('orca-desktop:set-local-access', async (e, raw: unknown) => {
    if (!origin || e.sender !== win?.webContents || !e.senderFrame || e.senderFrame !== e.sender.mainFrame || new URL(e.senderFrame.url).origin !== origin) throw new Error('not the app');
    const next = typeof raw === 'object' && raw !== null ? raw as { enabled?: unknown; printerControl?: unknown } : {};
    const enabled = typeof next.enabled === 'boolean' ? next.enabled : localAccessPrefs.enabled;
    const printerControl = enabled && (typeof next.printerControl === 'boolean' ? next.printerControl : localAccessPrefs.printerControl);
    saveLocalAccessPrefs({ enabled, printerControl });
    await syncLocalAccess();
    return localAccessInfo();
  });
  ipcMain.handle('orca-desktop:bambu-connect', (e, jobId: unknown, filename: unknown) => {
    const frame = e.senderFrame;
    if (!origin || e.sender !== win?.webContents || !frame || frame !== e.sender.mainFrame || new URL(frame.url).origin !== origin) throw new Error('not the app');
    return openInBambuConnect(jobId, filename);
  });
  ipcMain.handle('orca-desktop:read-launch-files', (e, after: number) => {
    if (!origin || e.sender !== win?.webContents || !e.senderFrame || e.senderFrame !== e.sender.mainFrame || new URL(e.senderFrame.url).origin !== origin) throw new Error('not the app');
    return readLaunchModels(after);
  });
  ipcMain.handle('orca-desktop:accept-launch-file', (e, id: number, index: number) => {
    if (!origin || e.sender !== win?.webContents || !e.senderFrame || e.senderFrame !== e.sender.mainFrame || new URL(e.senderFrame.url).origin !== origin) throw new Error('not the app');
    const files = launchModels.get(id);
    if (files?.delete(index) && !files.size) launchModels.delete(id);
  });
  ipcMain.handle('orca-desktop:device-ui', (e, address: unknown, apiAddress: unknown) => {
    if (!origin || e.sender !== win?.webContents || e.senderFrame !== e.sender.mainFrame || e.senderFrame.origin !== origin)
      throw new Error('not the app');
    deviceUi = null;
    if (address === null) return;
    const ui = deviceHttpUrl(address);
    const api = apiAddress === undefined ? ui : deviceHttpUrl(apiAddress);
    if (!ui || !api) throw new Error('Invalid device web UI address');
    const socket = (url: URL) => `${url.protocol === 'https:' ? 'wss:' : 'ws:'}//${url.host}`;
    deviceUi = { origin: ui.origin, apiOrigin: api.origin, sockets: [...new Set([socket(ui), socket(api)])] };
  });
}



async function openInBambuConnect(jobId: unknown, filename: unknown) {
  if (typeof jobId !== 'string' || !/^[0-9a-f]{16,64}$/.test(jobId)) throw new Error('Oops! That slice job isn\'t valid.');
  if (typeof filename !== 'string' || !/\.gcode\.3mf$/i.test(filename) || /[\\/\u0000-\u001f]/.test(filename) || filename.length > 240) throw new Error('Oops! That file name isn\'t valid.');
  const sessionDirectory = ownedSessionDirectory?.path;
  if (!sessionDirectory || closing) throw new Error('Hang on—PancakeSlicer is closing!');
  const dir = await fs.promises.mkdtemp(path.join(sessionDirectory, 'bambu-connect-'));
  const target = path.join(dir, 'plate.gcode.3mf');
  try {
    const res = await new Promise<http.IncomingMessage>((resolve, reject) => {
      const request = http.get(`${origin}/api/jobs/${jobId}/download`, { headers: { Authorization: `Bearer ${serverToken}` } }, resolve);
      request.setTimeout(30_000, () => request.destroy(new Error('Oops! Grabbing the sliced file took too long—try sending it again.')));
      request.on('error', reject);
    });
    if (res.statusCode !== 200) {
      res.destroy();
      throw new Error(`Oops! The sliced file isn't around anymore (HTTP ${res.statusCode})—slice the plate again.`);
    }
    await pipeline(res, fs.createWriteStream(target, { flags: 'wx', mode: 0o600 }));
    const name = filename.replace(/\.gcode\.3mf$/i, '');
    const url = `bambu-connect://import-file?path=${encodeURIComponent(process.platform === 'win32' ? target.replace(/\\/g, '/') : target)}&name=${encodeURIComponent(name)}&version=1.0.0`;
    try { await shell.openExternal(url); }
    catch { throw new Error('Bambu Connect isn\'t installed on this computer yet. Download it from bambulab.com, then try sending again.'); }
  } catch (error) {
    await fs.promises.rm(dir, { recursive: true, force: true }).catch(console.error);
    throw error;
  }
}


function deviceHttpUrl(address: unknown) {
  const url = typeof address === 'string' ? URL.parse(address) : null;
  if (!url || !['http:', 'https:'].includes(url.protocol) || url.username || url.password || url.port === URL.parse(origin)?.port) return null;
  const host = url.hostname.toLowerCase().replace(/^\[|\]$/g, '');
  if (host === 'localhost' || host.endsWith('.localhost') || host === '::1' || host === '::' || host === '0.0.0.0' || host.startsWith('127.') || host.startsWith('::ffff:127.') || host.startsWith('::ffff:7f') || host.startsWith('::ffff:0.0.0.0') || host.startsWith('::ffff:0:')) return null;
  // Origins are interpolated into CSP source expressions.
  if (!/^(?:[a-z0-9.-]+|\[[0-9a-f:]+\])$/.test(url.hostname)) return null;
  return url;
}

function hasParentFrame(details: Electron.OnBeforeRequestListenerDetails): boolean {
  try { return !!details.frame?.parent; } catch { return true; }
}

function restrictNetwork(target: Electron.Session, appContents?: Electron.WebContents) {
  target.setSpellCheckerEnabled(false);
  target.webRequest.onBeforeRequest((details, callback) => {
    const url = new URL(details.url);
    const { initiatorOrigin, resourceType, webContentsId } = details;
    const selected = appContents && webContentsId === appContents.id ? deviceUi : null;
    const fromPrinter = !!selected && initiatorOrigin === selected.origin;
    // Navigation requests are attributed to their initiator, including redirects.
    if (resourceType === 'subFrame') {
      callback({ cancel: !selected || deviceHttpUrl(details.url)?.origin !== selected.origin
        || (initiatorOrigin !== origin && !fromPrinter) });
      return;
    }
    if (fromPrinter) {
      const http = deviceHttpUrl(details.url);
      const allow = resourceType !== 'mainFrame' && (http?.origin === selected.origin
        || (['xhr', 'image'].includes(resourceType) && http?.origin === selected.apiOrigin)
        || (resourceType === 'webSocket' && selected.sockets.includes(url.origin))
        || url.protocol === 'data:' || (url.protocol === 'blob:' && url.origin === selected.origin));
      callback({ cancel: !allow });
      return;
    }
    const local = url.origin === origin;
    const update = url.protocol === 'https:' && url.hostname === 'api.github.com'
      && url.pathname === '/repos/ZimengXiong/PancakeSlicer/releases' && url.search === '?per_page=30';
    const embedded = ['blob:', 'data:', 'devtools:'].includes(url.protocol);
    const allow = (initiatorOrigin === undefined || initiatorOrigin === origin)
      && !hasParentFrame(details) && (local || update || embedded);
    if (!allow) console.error(`Blocked outbound request: ${url.origin}${url.pathname}`);
    callback({ cancel: !allow });
  });
  if (!appContents) return;
  target.webRequest.onHeadersReceived((details, callback) => {
    const selected = deviceUi;
    if (!selected || details.resourceType !== 'subFrame' || details.webContentsId !== appContents.id
      || deviceHttpUrl(details.url)?.origin !== selected.origin) {
      callback({});
      return;
    }
    const headers = { ...details.responseHeaders };
    const key = Object.keys(headers).find((name) => name.toLowerCase() === 'content-security-policy') ?? 'Content-Security-Policy';
    const endpoints = [...new Set([selected.origin, selected.apiOrigin, ...selected.sockets])];
    const own = (headers[key] ?? []).map((policy) => policy.replace(/frame-ancestors[^;,]*/gi, ''));
    headers[key] = [...own, `connect-src ${endpoints.join(' ')}; frame-src 'self'; form-action 'self'; object-src 'none'; frame-ancestors ${origin} 'self'`];
    callback({ responseHeaders: headers });
  });
  target.setPermissionCheckHandler((_contents, _permission, requestingOrigin, details) =>
    details.isMainFrame && URL.parse(requestingOrigin)?.origin === origin);
  target.setPermissionRequestHandler((_contents, _permission, callback, details) =>
    callback(details.isMainFrame && URL.parse(details.requestingUrl)?.origin === origin));
}

const shellStatePath = () => path.join(app.getPath('userData'), 'window-shell.json');

function loadShellState(): ShellState {
  try {
    const saved = JSON.parse(fs.readFileSync(shellStatePath(), 'utf8')) as Partial<Record<keyof ShellState, unknown>>;
    return { theme: saved.theme === 'light' ? 'light' : 'dark', canvas: saved.canvas === 'light' || saved.canvas === 'dark' ? saved.canvas : undefined, railHidden: saved.railHidden === true, layout: saved.layout,
      width: typeof saved.width === 'string' && /^\d+(\.\d+)?px$/.test(saved.width) ? saved.width : undefined };
  } catch { return { theme: 'dark' }; }
}

async function saveShellState(contents: Electron.WebContents) {
  const state = await contents.mainFrame.executeJavaScript(`document.querySelector('.app:not(.shell)') && ({ theme: document.documentElement.dataset.theme, canvas: document.documentElement.dataset.canvas, width: document.querySelector('.app')?.style.getPropertyValue('--user-rail-width') || undefined,
    railHidden: !!document.querySelector('.main.sidebar-hidden'), layout: JSON.parse(localStorage.getItem('pancake.rail-layout.v2') ?? 'null') ?? undefined })`);
  if (state) await fs.promises.writeFile(shellStatePath(), JSON.stringify(state), { mode: 0o600 });
}

const canvasColor = (state: ShellState) => (state.canvas ?? state.theme) === 'light' ? '#e0e0e0' : '#2a2a2a';

function shellPage(state: ShellState): string {
  const { web } = payload();
  const page = fs.readFileSync(path.join(web, 'index.html'), 'utf8').replaceAll('./logo.svg', `data:image/svg+xml;base64,${fs.readFileSync(path.join(web, 'logo.svg')).toString('base64')}`);
  const all = (pattern: RegExp) => [...page.matchAll(pattern)].map(([, found]) => found);
  const shell = { style: [...all(/<style>([\s\S]*?)<\/style>/g), ...all(/<link rel="stylesheet"[^>]*href="\.\/([^"]+)"/g).map((file) => fs.readFileSync(path.join(web, file), 'utf8'))].join('\n'),
    body: page.slice(page.indexOf('<div id="root">'), page.indexOf('<script>', page.indexOf('<div id="root">'))), scripts: all(/<script>([\s\S]*?)<\/script>/g) };
  const script = (value: unknown) => JSON.stringify(value ?? null).replace(/</g, '\\u003c');
  const [chrome, panel, line] = state.theme === 'light' ? ['#ebebeb', '#fff', '#c8c8c8'] : ['#1e1e1e', '#363636', '#545454'], canvas = canvasColor(state);
  return `<!doctype html><html lang="en" class="orca-parity" data-theme="${state.theme}"${state.canvas ? ` data-canvas="${state.canvas}"` : ''}${state.railHidden ? ' data-rail="hidden"' : ''}${state.width ? ` style="--user-rail-width:${state.width}"` : ''}><title>PancakeSlicer</title>
<style>body{margin:0;background:${canvas}}i{position:fixed;box-sizing:border-box}@media(max-width:899px){.rail{display:none}}</style><body><i style="inset:0 0 auto;height:40px;background:${chrome};border-bottom:1px solid ${line}"></i>
${state.railHidden ? '' : `<i class="rail" style="inset:40px auto 0 0;width:var(--user-rail-width,clamp(340px,28vw,440px));background:${panel};border-right:1px solid ${line}"></i>`}
<script>const shell=${script(shell)};window.railLayout=${script(state.layout)};${FILL_SHELL}</script></body></html>`;
}

async function start() {
  localAccessPrefs = loadLocalAccessPrefs();
  restrictNetwork(session.defaultSession);
  ipc();
  if (app.commandLine.hasSwitch('service-only')) { origin = (await serving).origin; await Promise.all([syncLocalAccess(), prepareCli().catch(console.error)]); return; }
  const rendererSession = session.fromPartition('orca-service-renderer', { cache: false });
  if (rendererSession.isPersistent() || rendererSession.getStoragePath() !== null) throw new Error('Oops! The app window needs an isolated in-memory session to run safely.');
  const look = loadShellState();
  win = new BrowserWindow({
    width: 1440,
    height: 900,
    minWidth: 800,
    minHeight: 600,
    show: false,
    title: 'PancakeSlicer',
    autoHideMenuBar: true,
    backgroundColor: canvasColor(look),
    webPreferences: { session: rendererSession, preload: path.join(__dirname, 'preload.js'), contextIsolation: true, sandbox: true, nodeIntegration: false, spellcheck: false,
      additionalArguments: [...(MAC && app.runningUnderARM64Translation ? ['--orca-arm64-translated'] : []), ...(look.layout ? [`--orca-rail-layout=${encodeURIComponent(JSON.stringify(look.layout))}`] : [])] },
  });
  win.once('ready-to-show', () => {
    win?.show();
    if (MAC && app.runningUnderARM64Translation && win) void dialog.showMessageBox(win, { type: 'warning', message: 'PancakeSlicer is running under Rosetta', detail: 'This is the Intel (mac-x64) build, which runs much slower on Apple Silicon. Download the mac-arm64 build instead.', buttons: ['Open Download Page', 'Dismiss'], defaultId: 0, cancelId: 1 }).then(({ response }) => { if (response === 0) void shell.openExternal('https://github.com/ZimengXiong/PancakeSlicer/releases/latest'); });
  });
  win.on('close', (e) => {
    if (quitReady) return;
    e.preventDefault();
    if (MAC && !closing) win?.hide();
    else if (settings.closeToTray && !closing) hideToTray();
    else void prepareQuit();
  });
  win.on('closed', () => { win = null; });
  const contents = win.webContents;
  restrictNetwork(rendererSession, contents);
  let altAt: Electron.Point | null = null;
  contents.on('before-input-event', (event, input) => {
    if (MAC || input.key !== 'Alt') return;
    if (input.type === 'keyDown') {
      if (!input.isAutoRepeat) altAt = screen.getCursorScreenPoint();
      return;
    }
    const at = screen.getCursorScreenPoint();
    if (input.type === 'keyUp' && altAt && (at.x !== altAt.x || at.y !== altAt.y)) event.preventDefault();
    altAt = null;
  });
  contents.on('console-message', (details) => {
    if (details.level === 'warning' || details.level === 'error')
      console.error(`Renderer ${details.level}: ${details.message} (${details.sourceId}:${details.lineNumber})`);
  });

  contents.on('will-prevent-unload', (e) => e.preventDefault());
  const restrictFrame = (event: Electron.Event<Electron.WebContentsWillFrameNavigateEventParams>) => {
    if (!event.isMainFrame && (!deviceUi || deviceHttpUrl(event.url)?.origin !== deviceUi.origin)) event.preventDefault();
  };
  contents.on('will-frame-navigate', restrictFrame);
  contents.on('will-redirect', (event) => {
    if (event.isMainFrame && new URL(event.url).origin !== origin) event.preventDefault();
    restrictFrame(event);
  });
  contents.on('did-start-navigation', (event) => {
    if (event.isMainFrame && !event.isSameDocument) deviceUi = null;
  });
  contents.on('render-process-gone', () => { deviceUi = null; });
  contents.on('destroyed', () => { deviceUi = null; });
  contents.on('will-navigate', (e, target) => {
    const url = new URL(target);
    if (url.origin === origin) return;
    e.preventDefault();
    if (url.protocol === 'https:' || url.protocol === 'http:') void shell.openExternal(url.href).catch(console.error);
  });
  contents.setWindowOpenHandler(({ url: target }) => {
    const url = new URL(target);
    if (url.origin === origin && (url.pathname.startsWith('/help/') || ['/licence.txt', '/third-party-licences.txt'].includes(url.pathname))) {
      const title = url.pathname.startsWith('/help/') ? 'PancakeSlicer user guide' : 'PancakeSlicer licences';
      const guide = new BrowserWindow({ width: 1000, height: 800, title,
        webPreferences: { session: rendererSession, contextIsolation: true, sandbox: true, nodeIntegration: false, spellcheck: false } });
      guide.webContents.setWindowOpenHandler(() => ({ action: 'deny' }));
      if (!url.pathname.startsWith('/help/')) guide.on('page-title-updated', (event) => event.preventDefault());
      guide.webContents.on('will-frame-navigate', (event) => { if (new URL(event.url).origin !== origin) event.preventDefault(); });
      guide.webContents.on('will-redirect', (event) => { if (new URL(event.url).origin !== origin) event.preventDefault(); });
      void guide.loadURL(target).catch(console.error);
    } else if ((url.protocol === 'https:' || url.protocol === 'http:') && url.origin !== origin) void shell.openExternal(target).catch(console.error);
    return { action: 'deny' };
  });
  let page = '<title>PancakeSlicer</title>';
  try { page = shellPage(look); } catch (error) { console.error(error); }
  void win.loadURL(`data:text/html;charset=utf-8;base64,${Buffer.from(page).toString('base64')}`).catch(() => {});
  menu();
  const service = await serving;
  origin = service.origin;
  void syncLocalAccess().catch(console.error);
  void prepareCli().catch(console.error);
  await rendererSession.cookies.set({ url: origin, name: 'pancake_session', value: service.session,
    path: '/', httpOnly: true, sameSite: 'strict' });
  if (win && !closing) await win.loadURL(origin);
}

app.on('window-all-closed', () => app.quit());
app.on('activate', showWindow);
app.on('before-quit', (e) => {
  if (quitReady) { quitting = true; return; }
  e.preventDefault();
  void prepareQuit();
});
process.on('exit', () => { clearLocalConnection(); if (!WINDOWS) server?.kill('SIGTERM'); });
process.on('SIGTERM', () => app.quit());
process.on('SIGINT', () => app.quit());


let closingSince = 0;
let stopWaiting: (() => void) | null = null;
let asking = false;

async function savePage(): Promise<string> {
  const contents = win?.webContents;
  if (!origin || !contents || contents.isDestroyed() || contents.isCrashed() || new URL(contents.getURL() || 'about:blank').origin !== origin) return '';
  let timer: ReturnType<typeof setTimeout> | undefined;
  try {
    const waited = new Promise<string>((resolve) => {
      stopWaiting = () => resolve('PancakeSlicer is still saving your latest changes.');
      timer = setTimeout(stopWaiting, 10000);
    });
    const saved = Promise.all([contents.mainFrame.executeJavaScript('window.orcaDesktop?.flushBeforeClose?.()'), saveShellState(contents).catch(console.error)]);
    return await Promise.race([saved.then(([problem]) => problem as string | undefined ?? ''), waited]);
  } catch (e) {
    return String(e);
  } finally {
    stopWaiting = null;
    clearTimeout(timer);
  }
}

async function quitAnyway(problem: string): Promise<boolean> {
  asking = true;
  win?.setEnabled(true);
  revealWindow();
  const question = { type: 'warning' as const, message: 'Quit without saving?', detail: `${problem}\n\nIf you quit now, unsaved changes are lost.`,
    buttons: ['Keep open', 'Quit anyway'], defaultId: 0, cancelId: 0 };
  const { response } = await (win ? dialog.showMessageBox(win, question) : dialog.showMessageBox(question));
  asking = false;
  return response === 1;
}

async function prepareQuit() {
  if (closing) {
    if (asking || Date.now() - closingSince < 2000) return;
    if (stopWaiting) stopWaiting();
    else { await stopServer(); app.exit(0); }
    return;
  }
  closing = true;
  closingSince = Date.now();
  quitting = true;
  win?.setEnabled(false);
  const problem = await savePage();
  if (problem) {
    quitting = false;
    if (!await quitAnyway(problem)) {
      closing = relaunching = false;
      return;
    }
    quitting = true;
  }
  win?.hide();
  if (!problem) await win?.loadURL('about:blank').catch(() => {});
  clearLocalConnection();
  await stopServer();
  if (relaunching) app.relaunch({ execPath: process.env.APPIMAGE, args: process.argv.slice(1).filter((arg) => !LAUNCH_MODEL.test(arg)) });
  if (problem) return app.exit(0);
  quitReady = true;
  app.quit();
}
