import * as THREE from 'three';

const CAM_WIDTH = 640;
const CAM_HEIGHT = 480;
const CAM_ASPECT = CAM_WIDTH / CAM_HEIGHT;
const CAM_HFOV_DEG = 68;
const CAM_VFOV_DEG = THREE.MathUtils.radToDeg(
  2 * Math.atan(Math.tan(THREE.MathUtils.degToRad(CAM_HFOV_DEG) / 2) / CAM_ASPECT)
);
const CAM_NEAR = 0.02;
const CAM_FAR = 60;
const CAM_FORWARD_OFFSET = 0.02;
const CAM_HEIGHT_M = 0.20;
const JPEG_QUALITY = 0.85;
const PREVIEW_INTERVAL_MS = 500; // max 2 fps when phone camera link is not connected

// Plain light wall colour shown above the 0.5 m walls only for the robot camera
const EYE_BACKGROUND = new THREE.Color(0xc2bfb6);

/**
 * Second WebGLRenderer for the simulated robot camera.
 * Renders directly from SSE onmessage (not requestAnimationFrame) so background tabs keep streaming.
 */
export function createEyeCamera(scene, { canvasHost, statusEl } = {}) {
  const renderer = new THREE.WebGLRenderer({
    antialias: true,
    powerPreference: 'high-performance',
    preserveDrawingBuffer: false,
  });
  renderer.setPixelRatio(1);
  renderer.setSize(CAM_WIDTH, CAM_HEIGHT, false);
  renderer.shadowMap.enabled = false;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.05;
  renderer.outputColorSpace = THREE.SRGBColorSpace;

  const canvas = renderer.domElement;
  canvas.setAttribute('aria-label', 'Robot camera preview');

  if (canvasHost) {
    canvasHost.appendChild(canvas);
  }

  const camera = new THREE.PerspectiveCamera(CAM_VFOV_DEG, CAM_ASPECT, CAM_NEAR, CAM_FAR);
  camera.layers.set(0); // Only real physical world objects (no rover, trails, beams, axes, edges, belief overlay)
  camera.up.set(0, 1, 0);

  let contextLost = false;
  canvas.addEventListener('webglcontextlost', (e) => {
    e.preventDefault();
    contextLost = true;
  });
  canvas.addEventListener('webglcontextrestored', () => {
    contextLost = false;
  });

  let inFlight = false;
  let lastSentRun = null;
  let lastSentT = -Infinity;
  let lastPreviewAt = -Infinity;
  let lastStatusText = '';

  function setStatus(text) {
    if (!statusEl || text === lastStatusText) return;
    lastStatusText = text;
    statusEl.textContent = text;
  }

  function renderPose(pose) {
    const cos = Math.cos(pose.theta);
    const sin = Math.sin(pose.theta);
    const px = pose.x + cos * CAM_FORWARD_OFFSET;
    const pz = -pose.y - sin * CAM_FORWARD_OFFSET;

    // Exact horizontal optical axis: pitch = 0, roll = 0
    camera.up.set(0, 1, 0);
    camera.position.set(px, CAM_HEIGHT_M, pz);
    camera.lookAt(px + cos * 2.0, CAM_HEIGHT_M, pz - sin * 2.0);

    const prevBackground = scene.background;
    scene.background = EYE_BACKGROUND;
    try {
      renderer.render(scene, camera);
    } finally {
      scene.background = prevBackground;
    }
  }

  function onSnapshot(snap) {
    if (!snap || typeof snap !== 'object') return;

    const app = snap.app || null;
    const connected = Boolean(app && app.connected);
    if (connected) {
      const fps = Number.isFinite(app.fps) ? Math.max(0, Math.round(app.fps)) : 0;
      setStatus(`Sending to phone - ${fps} fps`);
    } else {
      setStatus('Phone camera link not connected');
    }

    if (contextLost) return;

    const pose = snap.pose;
    if (
      !pose ||
      !Number.isFinite(pose.x) ||
      !Number.isFinite(pose.y) ||
      !Number.isFinite(pose.theta)
    ) {
      return;
    }

    if (!connected) {
      const now = performance.now();
      if (now - lastPreviewAt < PREVIEW_INTERVAL_MS) return;
      lastPreviewAt = now;
      renderPose(pose);
      return;
    }

    // Connected: render and upload from raw snapshot pose; skip while busy or duplicate t
    if (inFlight) return;
    const t = snap.t;
    const run = snap.run;
    if (!Number.isInteger(t) || !Number.isInteger(run)) return;

    // Only the same snapshot is skipped: after a simulator restart `run` and `t` start again.
    if (run === lastSentRun && t === lastSentT) {
      return;
    }

    inFlight = true;
    lastSentRun = run;
    lastSentT = t;

    renderPose(pose);

    // Call toBlob synchronously right after render in the same task
    try {
      canvas.toBlob(
        async (blob) => {
          if (!blob) {
            inFlight = false;
            return;
          }
          const url = `/eye?t=${encodeURIComponent(String(t))}&run=${encodeURIComponent(String(run))}`;
          try {
            await fetch(url, {
              method: 'POST',
              headers: { 'Content-Type': 'image/jpeg' },
              body: blob,
            });
          } catch {
            // Network drop; next snapshot will retry with fresh frame
          } finally {
            inFlight = false;
          }
        },
        'image/jpeg',
        JPEG_QUALITY
      );
    } catch {
      inFlight = false;
    }
  }

  setStatus('Phone camera link not connected');

  return {
    canvas,
    onSnapshot,
  };
}
