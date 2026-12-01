const assert = require('node:assert/strict');
const fs = require('node:fs');
const test = require('node:test');
const vm = require('node:vm');

const origin = 'http://127.0.0.1:8080';
const main = fs.readFileSync('desktop/main.cjs', 'utf8');

function cameraSession(platform, { ask, choose, osStatus, approved = false, spawn } = {}) {
  let check;
  let request;
  const webContents = { session: {
    setPermissionCheckHandler: handler => { check = handler; },
    setPermissionRequestHandler: handler => { request = handler; },
  } };
  const electron = {
    app: { setName() {}, requestSingleInstanceLock: () => false, quit() {}, getPath: () => '/tracker/logs' },
    systemPreferences: { askForMediaAccess: ask, getMediaAccessStatus: () => osStatus },
    dialog: { showMessageBox: choose },
  };
  const modules = {
    electron,
    'node:fs': { mkdirSync() {}, existsSync: () => true },
    'node:child_process': { spawn },
  };
  const runtime = vm.runInNewContext(main + '\n({ start, askForCamera, configureCamera })', {
    require: name => modules[name] || require(name),
    process: { platform, env: {} }, URL, __dirname: '/tracker/desktop',
    console: { error() {} },
  });
  runtime.configureCamera({ webContents }, origin, approved);
  return {
    startupConsent: () => runtime.askForCamera(),
    start: runtime.start,
    request: (changes = {}, permission = 'media', contents = webContents) =>
      new Promise(resolve => request(contents, permission, resolve, {
        isMainFrame: true, requestingUrl: origin + '/#live', mediaTypes: ['video'], ...changes,
      })),
    check: mediaType => check(webContents, 'media', origin, { isMainFrame: true, mediaType }),
  };
}

test('macOS asks the OS once for valid local camera access', async () => {
  let prompts = 0;
  const session = cameraSession('darwin', {
    ask: async type => { assert.equal(type, 'camera'); prompts++; return true; },
  });
  assert.equal(session.check('video'), false);
  assert.equal(await session.request({ requestingUrl: 'https://example.test' }), false);
  assert.equal(await session.request({ isMainFrame: false }), false);
  assert.equal(await session.request({ mediaTypes: ['audio'] }), false);
  assert.equal(await session.request({}, 'display-capture'), false);
  assert.equal(prompts, 0);
  assert.deepEqual(await Promise.all([session.request(), session.request()]), [true, true]);
  assert.equal(prompts, 1);
  assert.equal(session.check('video'), true);
  assert.equal(session.check('audio'), false);
});

test('a Windows system denial and a Linux dialog cancellation both block capture', async () => {
  const windows = cameraSession('win32', {
    osStatus: 'denied',
    choose: () => { assert.fail('The OS has blocked the camera'); },
  });
  assert.equal(await windows.request(), false);
  const linux = cameraSession('linux', { choose: async () => ({ response: 1 }) });
  assert.equal(await linux.request(), false);
  assert.equal(linux.check('video'), false);
});

test('startup requests macOS camera permission before starting Python', async () => {
  let resolveConsent;
  let workerStarts = 0;
  const mac = cameraSession('darwin', {
    osStatus: 'not-determined',
    ask: type => {
      assert.equal(type, 'camera');
      return new Promise(resolve => { resolveConsent = resolve; });
    },
    spawn: () => { workerStarts++; throw new Error('stop before starting real workers'); },
  });
  const startup = mac.start();
  assert.equal(typeof resolveConsent, 'function');
  assert.equal(workerStarts, 0);
  resolveConsent(false);
  await assert.rejects(startup, /stop before starting real workers/);
  assert.equal(workerStarts, 2);
});

test('saved macOS permission uses the app startup choice', async () => {
  const mac = cameraSession('darwin', {
    osStatus: 'granted',
    ask: () => { assert.fail('macOS already saved the permission'); },
    choose: async options => {
      assert.deepEqual(Array.from(options.buttons), ['Allow camera', 'Continue without camera']);
      return { response: 0 };
    },
    approved: true,
  });
  assert.equal(await mac.startupConsent(), true);
  assert.equal(mac.check('video'), true);
  assert.equal(await mac.request(), true);
});

test('startup explains a saved macOS denial', async () => {
  const mac = cameraSession('darwin', {
    osStatus: 'denied',
    ask: () => { assert.fail('macOS cannot repeat the system prompt after denial'); },
    choose: async options => {
      assert.match(options.detail, /Privacy & Security → Camera/);
      return { response: 0 };
    },
  });
  assert.equal(await mac.startupConsent(), false);
});
