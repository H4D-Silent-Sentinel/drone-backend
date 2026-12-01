const { app, BrowserWindow, dialog, systemPreferences } = require('electron');
const { spawn } = require('node:child_process');
const fs = require('node:fs');
const path = require('node:path');
const { createInterface } = require('node:readline');

const children = new Set();
let window;

function projectRoot() {
  let folder = path.resolve(process.env.VISUAL_TRACKER_ROOT || __dirname);
  for (;;) {
    if (fs.existsSync(path.join(folder, 'dashboard', 'app.py'))) return folder;
    const parent = path.dirname(folder);
    if (parent === folder) {
      throw new Error('Open Visual Tracker from its project folder or set VISUAL_TRACKER_ROOT.');
    }
    folder = parent;
  }
}

function startService(python, root, args, env, readyLine) {
  const child = spawn(python, ['-u', ...args], {
    cwd: root, env, windowsHide: true, stdio: ['ignore', 'pipe', 'pipe'],
  });
  children.add(child);
  const log = path.join(app.getPath('logs'), path.basename(args[0]) + '.log');
  let lastError = '';
  child.stderr.setEncoding('utf8');
  child.stderr.on('data', chunk => {
    lastError = (lastError + chunk).slice(-2000);
    fs.appendFile(log, chunk, error => { if (error) console.error(error.message); });
  });
  return new Promise((resolve, reject) => {
    const timeout = setTimeout(() => {
      child.kill();
      reject(new Error(`${args[0]} timed out. See ${log}`));
    }, 30000);
    const lines = createInterface({ input: child.stdout });
    lines.on('line', line => {
      const match = readyLine.exec(line);
      if (match) {
        clearTimeout(timeout);
        resolve(Number(match[1]));
      }
    });
    child.once('error', error => {
      children.delete(child);
      clearTimeout(timeout);
      reject(error);
    });
    child.once('close', code => {
      children.delete(child);
      clearTimeout(timeout);
      reject(new Error(`${args[0]} exited with code ${code}.\n${lastError}`));
    });
  });
}

async function askForCamera(view) {
  const platform = process.platform;
  if (platform === 'darwin' || platform === 'win32') {
    const status = systemPreferences.getMediaAccessStatus('camera');
    if (status === 'denied' || status === 'restricted') {
      if (!view) {
        await dialog.showMessageBox({
          type: 'info',
          title: 'Visual Tracker camera access',
          message: 'Camera access is blocked in your system settings.',
          detail: platform === 'darwin'
            ? 'Enable Visual Tracker in System Settings → Privacy & Security → Camera, then reopen the app.'
            : 'Allow desktop apps to access the camera in Settings → Privacy & security → Camera.',
          buttons: ['Continue'],
        });
      }
      return false;
    }
    if (platform === 'darwin' && status !== 'granted') {
      return systemPreferences.askForMediaAccess('camera');
    }
  }

  const options = {
    type: 'question',
    buttons: ['Allow camera', 'Continue without camera'],
    defaultId: 0,
    cancelId: 1,
    title: 'Visual Tracker camera access',
    message: 'Allow Visual Tracker to use your camera?',
    detail: 'Allow camera starts the live preview. Frames are processed on this computer.',
  };
  const result = await (view ? dialog.showMessageBox(view, options) : dialog.showMessageBox(options));
  return result.response === 0;
}

function configureCamera(view, origin, approved) {
  const { webContents } = view;
  let permissionRequest;
  const belongsToDashboard = (contents, url, details) =>
    contents === webContents && details.isMainFrame && URL.canParse(url) && new URL(url).origin === origin;

  webContents.session.setPermissionCheckHandler((contents, permission, requestingOrigin, details) =>
    approved && permission === 'media' && details.mediaType === 'video' &&
    belongsToDashboard(contents, requestingOrigin, details));
  webContents.session.setPermissionRequestHandler((contents, permission, callback, details) => {
    if (permission !== 'media' || details.mediaTypes?.length !== 1 || details.mediaTypes[0] !== 'video' ||
        !belongsToDashboard(contents, details.requestingUrl, details)) {
      callback(false);
      return;
    }
    if (approved) {
      callback(true);
      return;
    }
    permissionRequest ??= askForCamera(view).finally(() => { permissionRequest = undefined; });
    permissionRequest.then(result => {
      approved = result;
      callback(result);
    }, () => callback(false));
  });
}

async function start() {
  fs.mkdirSync(app.getPath('logs'), { recursive: true });
  const root = projectRoot();
  const venv = path.join(root, '.venv');
  const python = process.platform === 'win32'
    ? path.join(venv, 'Scripts', 'python.exe')
    : path.join(venv, 'bin', 'python');
  if (!fs.existsSync(python)) throw new Error('Set up the project’s .venv and install requirements.txt first.');
  const cameraApproved = await askForCamera().catch(error => {
    console.error('Camera permission:', error.message);
    return false;
  });
  const env = {
    ...process.env,
    HF_HOME: path.join(venv, 'huggingface'),
    MPLCONFIGDIR: path.join(venv, 'matplotlib'),
    YOLO_CONFIG_DIR: path.join(venv, 'ultralytics'),
    PORT: '0',
  };

  try {
    const port = await startService(python, root, ['vlm_server.py', '--port', '0'], env,
      /^Verification socket: (\d+)$/);
    env.VLM_URL = `http://127.0.0.1:${port}/verify`;
  } catch (error) {
    console.error(error.message);
  }
  const port = await startService(python, root, ['dashboard/app.py'], env,
    /^Dashboard: open http:\/\/localhost:(\d+) /);
  const origin = `http://127.0.0.1:${port}`;
  if (env.VLM_URL) {
    await fetch(origin + '/live/set?verify=true', { signal: AbortSignal.timeout(15000) });
  }

  window = new BrowserWindow({
    width: 1320, height: 880, title: 'Visual Tracker',
    webPreferences: {
      sandbox: true, contextIsolation: true, nodeIntegration: false,
      preload: path.join(__dirname, 'preload.cjs'),
      additionalArguments: cameraApproved ? ['--visual-tracker-camera-approved'] : [],
    },
  });
  window.on('page-title-updated', event => event.preventDefault());
  configureCamera(window, origin, cameraApproved);
  window.webContents.setWindowOpenHandler(() => ({ action: 'deny' }));
  for (const event of ['will-navigate', 'will-redirect']) {
    window.webContents.on(event, navigation => {
      if (new URL(navigation.url).origin !== origin) navigation.preventDefault();
    });
  }
  window.on('closed', () => { window = undefined; });
  await window.loadURL(origin + '/#live');
}

app.setName('Visual Tracker');
if (app.requestSingleInstanceLock()) {
  app.on('second-instance', () => window?.focus());
  app.on('window-all-closed', () => app.quit());
  app.on('will-quit', () => {
    for (const child of children) child.kill();
  });
  app.whenReady().then(start).catch(error => {
    dialog.showErrorBox('Visual Tracker could not start', error.message);
    app.quit();
  });
} else {
  app.quit();
}
