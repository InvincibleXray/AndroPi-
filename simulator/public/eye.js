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
const CAM_AHEAD_M = 0.02;
const CAM_HEIGHT_M = 0.20;
const JPEG_QUALITY = 0.85;
// Hard conditions
const EXPOSURE_S = 0.025; // indoor light; a dark room needs twice as long
const BLUR_STEP_PX = 4; // further apart, thin things would show as separate stripes
const MAX_BLUR_STEPS = 32;
const FOCAL_PX = CAM_WIDTH / 2 / Math.tan(THREE.MathUtils.degToRad(CAM_HFOV_DEG / 2));
/** How far the floor at the lower edge of the picture moves when the camera moves one metre. */
const floorPxPerM = (heightM) => (CAM_HEIGHT / 2) ** 2 / (FOCAL_PX * heightM);
const DARK_EXPOSURE = 0.16;
const DARK_NOISE = 7; // standard deviation, in steps of 0..255

/** Opened with ?watch the page only shows the drive. Two pages sending pictures would disturb it. */
const IS_WATCHING = new URLSearchParams(location.search).has('watch');

const PREVIEW_INTERVAL_MS = 500; // max 2 fps when phone camera link is not connected

// Plain light wall colour shown above the 0.5 m walls only for the robot camera
const EYE_BACKGROUND = new THREE.Color(0xc2bfb6);
const EYE_BACKGROUND_DARK = new THREE.Color(0x3a3936);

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

  // Motion blur: many pictures added up in linear light, like a real sensor collects it.
  const moment = new THREE.WebGLRenderTarget(CAM_WIDTH, CAM_HEIGHT, { type: THREE.HalfFloatType, samples: 4 });
  const sum = new THREE.WebGLRenderTarget(CAM_WIDTH, CAM_HEIGHT, { type: THREE.HalfFloatType, depthBuffer: false });
  const quadMaterial = (texture, uniforms, fragment, extra) =>
    new THREE.ShaderMaterial({
      uniforms: { picture: { value: texture }, ...uniforms },
      vertexShader: 'varying vec2 at; void main() { at = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }',
      fragmentShader: `uniform sampler2D picture; varying vec2 at;\n${fragment}`,
      toneMapped: false,
      depthTest: false,
      depthWrite: false,
      ...extra,
    });
  // Like a picture straight from the renderer: the background keeps its colour, only the room is tone mapped.
  const addMoment = quadMaterial(
    moment.texture,
    { weight: { value: 1 }, backdrop: { value: EYE_BACKGROUND } },
    `#include <tonemapping_pars_fragment>
    uniform float weight; uniform vec3 backdrop;
    void main() {
      vec4 c = texture2D(picture, at);
      vec3 room = c.a > 0.0 ? ACESFilmicToneMapping(c.rgb / c.a) : vec3(0.0);
      gl_FragColor = vec4(mix(backdrop, room, c.a) * weight, 1.0);
    }`,
    { blending: THREE.CustomBlending, blendSrc: THREE.OneFactor, blendDst: THREE.OneFactor }
  );
  const showSum = quadMaterial(
    sum.texture,
    {},
    'void main() { gl_FragColor = vec4(texture2D(picture, at).rgb, 1.0);\n#include <colorspace_fragment>\n}'
  );
  const quad = new THREE.Mesh(new THREE.PlaneGeometry(2, 2), addMoment);
  quad.frustumCulled = false;
  const quadScene = new THREE.Scene().add(quad);

  function drawQuad(material, target) {
    quad.material = material;
    renderer.setRenderTarget(target);
    renderer.render(quadScene, camera);
  }

  /** Enough steps that nothing jumps more than a few pixels from one to the next. */
  function blurSteps(snap, cam, exposure) {
    const turn = Math.abs(snap.w) + THREE.MathUtils.degToRad(Math.abs(cam.pitchRateDps || 0) + Math.abs(cam.rollRateDps || 0));
    const px = exposure * (turn * FOCAL_PX + Math.abs(snap.v) * floorPxPerM(mount.heightM));
    return Math.min(MAX_BLUR_STEPS, 1 + Math.ceil(px / BLUR_STEP_PX));
  }

  function renderBlurred(snap, cam, exposure) {
    const { x, y, theta } = snap.pose;
    const steps = blurSteps(snap, cam, exposure);
    if (steps === 1) {
      renderPose(snap.pose, cam);
      return;
    }
    renderer.setRenderTarget(sum);
    renderer.clear();
    addMoment.uniforms.weight.value = 1 / steps;
    addMoment.uniforms.backdrop.value = background;
    background = null;
    renderer.setClearColor(0x000000, 0);
    for (let i = 0; i < steps; i++) {
      // The shutter was open from `exposure` ago until now.
      const ago = (exposure * i) / (steps - 1);
      renderer.setRenderTarget(moment);
      renderPose(
        { x: x - snap.v * Math.cos(theta) * ago, y: y - snap.v * Math.sin(theta) * ago, theta: theta - snap.w * ago },
        {
          pitchDeg: (cam.pitchDeg || 0) - (cam.pitchRateDps || 0) * ago,
          rollDeg: (cam.rollDeg || 0) - (cam.rollRateDps || 0) * ago,
          upM: cam.upM || 0,
        }
      );
      renderer.autoClear = false;
      drawQuad(addMoment, sum);
      renderer.autoClear = true;
    }
    renderer.setClearColor(0x000000, 1);
    drawQuad(showSum, null);
  }

  // Noise is added here; without it the picture comes straight from the renderer.
  const mix = document.createElement('canvas');
  mix.width = CAM_WIDTH;
  mix.height = CAM_HEIGHT;
  const mixCtx = mix.getContext('2d', { alpha: false, willReadFrequently: true });
  const noise = Float32Array.from({ length: 65536 }, () =>
    DARK_NOISE * Math.sqrt(-2 * Math.log(1 - Math.random())) * Math.cos(2 * Math.PI * Math.random())
  );

  /** Where the phone sits; the tilt is positive looking down. */
  let mount = { heightM: CAM_HEIGHT_M, pitchDeg: 0, aheadM: CAM_AHEAD_M };

  /** Draws what the camera sees in this snapshot; returns the canvas that holds the picture. */
  function renderSnapshot(snap) {
    const on = snap.conditions || {};
    mount = snap.mount || mount;
    renderer.toneMappingExposure = on.dark ? DARK_EXPOSURE : 1.05;
    background = on.dark ? EYE_BACKGROUND_DARK : EYE_BACKGROUND;
    const cam = snap.cam || {};
    if (on.blur) renderBlurred(snap, cam, EXPOSURE_S * (on.dark ? 2 : 1));
    else renderPose(snap.pose, cam);
    if (!on.dark) return canvas;
    mixCtx.drawImage(canvas, 0, 0);
    const image = mixCtx.getImageData(0, 0, CAM_WIDTH, CAM_HEIGHT);
    const px = image.data;
    let k = 0;
    for (let i = 0; i < px.length; i += 4) {
      // A new place in the table every row, so that no pattern repeats.
      if (i % (CAM_WIDTH * 4) === 0) k = (Math.random() * noise.length) | 0;
      const n = noise[k++ & 65535];
      px[i] += n;
      px[i + 1] += n;
      px[i + 2] += n;
    }
    mixCtx.putImageData(image, 0, 0);
    return mix;
  }

  let background = EYE_BACKGROUND;

  function renderPose(pose, cam) {
    const cos = Math.cos(pose.theta);
    const sin = Math.sin(pose.theta);
    const px = pose.x + cos * mount.aheadM;
    const pz = -pose.y - sin * mount.aheadM;

    // Horizontal optical axis unless the phone is mounted tilted or the rover shakes
    const height = mount.heightM + (cam?.upM || 0);
    camera.up.set(0, 1, 0);
    camera.position.set(px, height, pz);
    camera.lookAt(px + cos * 2.0, height, pz - sin * 2.0);
    const pitchDeg = mount.pitchDeg + (cam?.pitchDeg || 0);
    if (pitchDeg) camera.rotateX(-THREE.MathUtils.degToRad(pitchDeg));
    if (cam?.rollDeg) camera.rotateZ(-THREE.MathUtils.degToRad(cam.rollDeg));

    const prevBackground = scene.background;
    scene.background = background;
    try {
      renderer.render(scene, camera);
    } finally {
      scene.background = prevBackground;
    }
  }

  // The preview shows the same picture the phone gets.
  mix.setAttribute('aria-label', 'Robot camera preview');
  if (canvasHost) canvasHost.append(canvas, mix);
  let shown = null;
  function showMixed(picture) {
    if (shown === picture) return;
    shown = picture;
    canvas.style.display = picture === canvas ? '' : 'none';
    mix.style.display = picture === mix ? '' : 'none';
  }
  showMixed(canvas);

  function onSnapshot(snap) {
    if (!snap || typeof snap !== 'object') return;

    const app = snap.app || null;
    const connected = Boolean(app && app.connected);
    if (connected) {
      const fps = Number.isFinite(app.fps) ? Math.max(0, Math.round(app.fps)) : 0;
      setStatus(`${IS_WATCHING ? 'Watching only: another window sends' : 'Sending to phone'} - ${fps} fps`);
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

    if (!connected || IS_WATCHING) {
      const now = performance.now();
      if (now - lastPreviewAt < PREVIEW_INTERVAL_MS) return;
      lastPreviewAt = now;
      showMixed(renderSnapshot(snap));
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

    const picture = renderSnapshot(snap);
    showMixed(picture);

    // Call toBlob synchronously right after render in the same task
    try {
      picture.toBlob(
        async (blob) => {
          if (!blob) {
            inFlight = false;
            return;
          }
          const url = `/eye?t=${encodeURIComponent(String(t))}&run=${encodeURIComponent(String(run))}&boot=${encodeURIComponent(String(snap.boot))}`;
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
