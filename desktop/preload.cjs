const { contextBridge } = require('electron');

contextBridge.exposeInMainWorld('visualTrackerDesktop', {
  cameraApproved: process.argv.includes('--visual-tracker-camera-approved'),
});
