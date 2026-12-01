const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
let stopped = 0, getMedia, uploadResolve, disconnect, calls = [], messages = [], timers = new Map(), id = 0;
const track = {label: 'FaceTime HD Camera', getSettings: () => ({deviceId: 'mac'}),
  stop() { stopped++; }, addEventListener(event, callback) {if (event === 'ended') disconnect = callback;}};
const stream = {getTracks: () => [track], getVideoTracks: () => [track]};
const select = {value: '', options: [], replaceChildren(...options) {this.options = options;}, add(option) {this.options.push(option);}};
const context = vm.createContext({
  window: {isSecureContext: true}, navigator: {mediaDevices: {
    getUserMedia: (...args) => getMedia(...args),
    enumerateDevices: async () => [
      {kind: 'videoinput', deviceId: 'mac', label: 'FaceTime HD Camera'},
      {kind: 'videoinput', deviceId: 'phone', label: 'iPhone Camera'},
      {kind: 'videoinput', deviceId: 'unnamed', label: ''},
    ],
  }},
  Option: function(text, value) {this.text = text; this.value = value;}, AbortController,
  addEventListener() {}, setTimeout(fn) {timers.set(++id, fn); return id;}, clearTimeout(n) {timers.delete(n);},
  document: {createElement: kind => kind === 'video' ? {videoWidth: 640, videoHeight: 480, play: async () => {}, pause() {}} :
    {getContext: () => ({drawImage() {}}), toBlob: fn => fn({jpeg: true})}},
  fetch: async (url, options) => {
    calls.push([url, options]);
    if (url.endsWith('/frame')) return new Promise(resolve => {uploadResolve = resolve;});
    return {ok: true, json: async () => ({token: 'session'})};
  }
});
vm.runInContext(fs.readFileSync('dashboard/browser_camera.js', 'utf8'), context);
const camera = vm.runInContext('browserCamera', context);
const state = message => messages.push(message);
(async () => {
  // Permission resolving after Stop must never leave the camera running.
  let resolvePermission;
  getMedia = () => new Promise(resolve => {resolvePermission = resolve;});
  const pending = camera.start('live', select, state);
  camera.stop(); resolvePermission(stream);
  assert.equal(await pending, false); assert.equal(stopped, 1);
  assert.equal(calls.filter(c => c[0].endsWith('/start')).length, 0);
  // A slow upload cannot create queued frames; switching releases the old track.
  getMedia = async options => {assert.equal(options.audio, false); return stream;};
  assert.equal(await camera.start('live', select, state), true);
  await new Promise(resolve => setImmediate(resolve));
  assert.deepEqual(select.options.map(option => option.text), ['Default camera', 'FaceTime HD Camera', 'iPhone Camera']);
  assert.equal(select.value, 'mac');
  assert.equal(calls.filter(c => c[0].endsWith('/frame')).length, 1);
  camera.stop(); assert.equal(stopped, 2); assert.equal(camera.stream, null);
  uploadResolve({ok: true}); await new Promise(resolve => setImmediate(resolve));
  assert.equal(timers.size, 0);
  assert.equal(await camera.start('collect', select, state), true);
  await new Promise(resolve => setImmediate(resolve));
  disconnect();
  assert.equal(camera.owner, null); assert.equal(camera.stream, null);
  assert.match(messages.at(-1), /Camera disconnected/);
  uploadResolve({ok: true}); await new Promise(resolve => setImmediate(resolve));
  assert.equal(timers.size, 0);
  // Denied permissions are actionable and stop pending state.
  getMedia = async () => {throw Object.assign(new Error(), {name: 'NotAllowedError'});};
  assert.equal(await camera.start('collect', select, state), false);
  assert.match(messages.at(-1), /Camera access denied/); assert.equal(camera.pending, false);
  console.log('PASS browser camera permission cancellation, track release, bounded upload, disconnect, denied permissions');
})().catch(error => {console.error(error); process.exitCode = 1;});
