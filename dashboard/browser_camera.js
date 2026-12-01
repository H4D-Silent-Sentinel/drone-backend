/* One browser-owned camera, one outstanding JPEG upload, no frame queue. */
const browserCamera = {
  stream: null, token: null, generation: 0, owner: null, pending: false,
  timer: null, request: null, onstate: null,
  get label() { return this.stream?.getVideoTracks()[0]?.label || ''; },
  message(text) { if (this.onstate) this.onstate(text, !!this.stream, this.pending); },
  async devices(select, selected = select.value) {
    const devices = navigator.mediaDevices?.enumerateDevices ? await navigator.mediaDevices.enumerateDevices() : [];
    select.replaceChildren(new Option('Default camera', ''));
    for (const device of devices.filter(d => d.kind === 'videoinput' && d.deviceId && d.label)) {
      select.add(new Option(device.label, device.deviceId));
    }
    if ([...select.options].some(o => o.value === selected)) select.value = selected;
  },
  stop(message = 'Camera stopped.') {
    this.generation++;
    clearTimeout(this.timer);
    this.request?.abort(); this.request = null;
    this.stream?.getTracks().forEach(track => track.stop());
    this.stream = null;
    if (this.video) { this.video.pause(); this.video.srcObject = null; }
    const token = this.token; this.token = null;
    if (token) fetch('/api/browser-camera/stop', {method: 'POST', headers: {'X-Browser-Camera': token}, keepalive: true}).catch(() => {});
    this.pending = false;
    this.message(message);
    this.owner = null;
    this.onstate = null;
  },
  async start(owner, select, onstate) {
    this.stop(); this.owner = owner; this.onstate = onstate;
    const generation = this.generation;
    this.pending = true; this.message('Requesting camera access…');
    try {
      if (!window.isSecureContext || !navigator.mediaDevices?.getUserMedia) throw new Error('Open this dashboard using its localhost address (with the same port) in a browser with camera support.');
      const stream = await navigator.mediaDevices.getUserMedia({audio: false, video: {
        width: {ideal: 1280}, height: {ideal: 720}, frameRate: {ideal: 15, max: 15},
        ...(select.value ? {deviceId: {exact: select.value}} : {})
      }});
      if (generation !== this.generation) { stream.getTracks().forEach(t => t.stop()); return false; }
      this.stream = stream;
      stream.getVideoTracks().forEach(t => t.addEventListener('ended', () => {
        if (generation === this.generation) this.stop('Camera disconnected. Reconnect it and click Start camera.');
      }));
      this.video = document.createElement('video');
      this.video.muted = true; this.video.playsInline = true; this.video.srcObject = stream;
      await this.video.play();
      if (generation !== this.generation) return false;
      const response = await fetch('/api/browser-camera/start', {method: 'POST'});
      const data = await response.json();
      if (!response.ok) throw new Error(data.error || 'Cannot start camera upload.');
      if (generation !== this.generation) {
        fetch('/api/browser-camera/stop', {method: 'POST', headers: {'X-Browser-Camera': data.token}}).catch(() => {});
        return false;
      }
      this.token = data.token; this.pending = false;
      this.canvas = document.createElement('canvas');
      const track = stream.getVideoTracks()[0];
      this.message(this.label ? `Camera on · ${this.label}` : 'Camera on.');
      this.devices(select, track?.getSettings?.().deviceId || select.value).catch(() => {});
      this.upload(generation);
      return true;
    } catch (error) {
      if (generation !== this.generation) return false;
      const messages = {
        NotAllowedError: 'Camera access denied. Check camera permissions for Visual Tracker or your browser in your system settings, then retry.',
        NotFoundError: 'No camera found. Connect a webcam and retry.',
        NotReadableError: 'Camera is unavailable. Close other apps using it and retry.',
        OverconstrainedError: 'Selected camera is unavailable. Choose Default camera and retry.'
      };
      this.stop(messages[error.name] || error.message);
      return false;
    }
  },
  async upload(generation) {
    if (generation !== this.generation || !this.stream) return;
    const started = Date.now();
    try {
      const video = this.video, canvas = this.canvas;
      if (video.videoWidth && video.videoHeight) {
        const scale = Math.min(1, 1280 / video.videoWidth, 1280 / video.videoHeight);
        canvas.width = Math.round(video.videoWidth * scale); canvas.height = Math.round(video.videoHeight * scale);
        canvas.getContext('2d').drawImage(video, 0, 0, canvas.width, canvas.height);
        const blob = await new Promise(resolve => canvas.toBlob(resolve, 'image/jpeg', 0.8));
        if (generation !== this.generation) return;
        if (!blob) throw new Error('Browser could not capture a frame.');
        const request = new AbortController(); this.request = request;
        const timeout = setTimeout(() => request.abort(), 5000);
        let response;
        try {response = await fetch('/api/browser-camera/frame', {method: 'POST', body: blob,
          headers: {'Content-Type': 'image/jpeg', 'X-Browser-Camera': this.token}, signal: request.signal});}
        finally {clearTimeout(timeout);}
        if (!response.ok) throw new Error((await response.json()).error || 'Camera upload failed.');
      }
      if (generation === this.generation) this.timer = setTimeout(() => this.upload(generation), Math.max(0, 1000 / 15 - (Date.now() - started)));
    } catch (error) {
      if (generation !== this.generation) return;
      const detail = error.name === 'AbortError' ? 'The local server did not respond.' : error.message;
      this.stop(`Camera stopped. ${detail} Click Start camera to retry.`);
    }
  }
};
// Continuity and USB cameras can appear after the app is already open.
navigator.mediaDevices?.addEventListener?.('devicechange', () => {
  for (const id of ['lvCamera', 'camIdx']) {
    const select = document.getElementById(id);
    if (select) browserCamera.devices(select).catch(() => {});
  }
});
addEventListener('pagehide', () => browserCamera.stop());
