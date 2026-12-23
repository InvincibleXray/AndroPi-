import { createScene } from './scene.js';
import { createEyeCamera } from './eye.js';

const SENSOR_META = [
  { id: 'us_front', label: 'Ultrasonic (us_front)' },
  { id: 'tof_front', label: 'ToF (tof_front)' },
  { id: 'enc', label: 'Encoder (enc)' },
  { id: 'imu_ext', label: 'IMU (imu_ext)' },
];

const VIEW_LABELS = {
  top: 'Top',
  follow: 'Follow',
  eye: 'Eye (phone view)',
  free: 'Free',
};

const els = {
  sceneContainer: document.getElementById('scene-container'),
  linkPill: document.getElementById('link-pill'),
  linkText: document.getElementById('link-text'),
  linkRemote: document.getElementById('link-remote'),
  connBanner: document.getElementById('conn-banner'),
  estopBanner: document.getElementById('estop-banner'),
  connectCard: document.getElementById('connect-card'),
  addressList: document.getElementById('address-list'),
  hudView: document.getElementById('hud-view'),
  actionError: document.getElementById('action-error'),
  viewButtons: Array.from(document.querySelectorAll('.view-btn')),
  room: document.getElementById('room'),
  btnReset: document.getElementById('btn-reset'),
  btnWifi: document.getElementById('btn-wifi'),
  btnDropBox: document.getElementById('btn-drop-box'),
  btnClearBoxes: document.getElementById('btn-clear-boxes'),
  valState: document.getElementById('val-state'),
  valCollision: document.getElementById('val-collision'),
  valSpeed: document.getElementById('val-speed'),
  valOmega: document.getElementById('val-omega'),
  valUs: document.getElementById('val-us'),
  valTof: document.getElementById('val-tof'),
  valDutyL: document.getElementById('val-duty-l'),
  valDutyR: document.getElementById('val-duty-r'),
  barDutyL: document.getElementById('bar-duty-l'),
  barDutyR: document.getElementById('bar-duty-r'),
  valSeq: document.getElementById('val-seq'),
  valTime: document.getElementById('val-time'),
  eyeCanvasHost: document.getElementById('eye-canvas-host'),
  eyePipStatus: document.getElementById('eye-pip-status'),
  btnShowBelief: document.getElementById('btn-show-belief'),
  valCamFps: document.getElementById('val-cam-fps'),
  valAppTracking: document.getElementById('val-app-tracking'),
  valAppState: document.getElementById('val-app-state'),
  valPosErr: document.getElementById('val-pos-err'),
  valYawErr: document.getElementById('val-yaw-err'),
  valTravelled: document.getElementById('val-travelled'),
  valErrPct: document.getElementById('val-err-pct'),
  valMapOcc: document.getElementById('val-map-occ'),
  valMapFree: document.getElementById('val-map-free'),
  conditionList: document.getElementById('condition-list'),
  mountHeight: document.getElementById('mount-height'),
  mountTilt: document.getElementById('mount-tilt'),
  mountAhead: document.getElementById('mount-ahead'),
  shakeStrength: document.getElementById('shake-strength'),
  sensorList: document.getElementById('sensor-list'),
  cmdList: document.getElementById('cmd-list'),
};

const simScene = createScene(els.sceneContainer);
const eyeCam = createEyeCamera(simScene.scene, {
  canvasHost: els.eyeCanvasHost,
  statusEl: els.eyePipStatus,
});

let showBelief = true;
let latestSnapshot = null;
let boot = null;
let lastAddressKey = '';
let lastCommandsKey = '';
let errorTimer = null;

// Conditions stay on over a reset, until they are switched off here
const CONDITIONS = [
  ['blur', 'Motion blur', 'The picture smears while the rover moves'],
  ['shake', 'Shaking camera', 'The phone rocks while the rover drives'],
  ['plainFloor', 'Plain floor', 'One colour without tiles or pattern'],
  ['dark', 'Dark room', 'Little light: dark and grainy picture'],
  ['person', 'Walking person', 'Walks across the way ahead and stops in front of the rover'],
  ['boMotors', 'BO motors', 'Cheap gear motors: one wheel faster, no slow driving, less speed'],
];
const conditionButtons = new Map();
for (const [id, label, title] of CONDITIONS) {
  const btn = document.createElement('button');
  btn.type = 'button';
  btn.className = 'btn';
  btn.textContent = label;
  btn.title = title;
  btn.setAttribute('aria-pressed', 'false');
  btn.addEventListener('click', () => {
    sendAction({ action: 'condition', id, value: !latestSnapshot?.conditions?.[id] }, label);
  });
  els.conditionList.appendChild(btn);
  conditionButtons.set(id, btn);
}

const allOff = document.createElement('button');
allOff.type = 'button';
allOff.className = 'btn';
allOff.textContent = 'All off';
allOff.addEventListener('click', () => {
  for (const [id] of CONDITIONS) {
    if (latestSnapshot?.conditions?.[id]) sendAction({ action: 'condition', id, value: false }, 'All off');
  }
});
els.conditionList.appendChild(allOff);

// Where the phone sits on the rover
for (const input of [els.mountHeight, els.mountTilt, els.mountAhead]) {
  input.addEventListener('change', () => {
    if (!els.mountHeight.checkValidity() || !els.mountTilt.checkValidity() || !els.mountAhead.checkValidity()) return;
    sendAction({ action: 'mount', heightM: els.mountHeight.valueAsNumber / 100, pitchDeg: els.mountTilt.valueAsNumber, aheadM: els.mountAhead.valueAsNumber / 100 }, 'Camera position');
  });
}

els.shakeStrength.addEventListener('change', () => {
  sendAction({ action: 'shakeStrength', value: Number(els.shakeStrength.value) }, 'Shaking strength');
});

// Build static sensor rows once so focus stays intact during 20 Hz updates
const sensorRows = new Map();
for (const meta of SENSOR_META) {
  const row = document.createElement('div');
  row.className = 'sensor-row';

  const info = document.createElement('div');
  info.className = 'sensor-info';

  const name = document.createElement('div');
  name.className = 'sensor-name';
  name.textContent = meta.label;

  const tags = document.createElement('div');
  tags.className = 'sensor-tags';

  const enTag = document.createElement('span');
  enTag.className = 'tag is-off';
  enTag.textContent = 'OFF';

  const stTag = document.createElement('span');
  stTag.className = 'tag';
  stTag.textContent = '--';

  const faultTag = document.createElement('span');
  faultTag.className = 'tag is-bad';
  faultTag.textContent = 'Faulty';
  faultTag.hidden = true;

  tags.append(enTag, stTag, faultTag);
  info.append(name, tags);

  const btn = document.createElement('button');
  btn.type = 'button';
  btn.className = 'btn btn-small is-danger-outline';
  btn.textContent = 'Break';
  btn.addEventListener('click', () => {
    const currentlyFaulted = Boolean(latestSnapshot?.faults?.[meta.id]);
    sendAction({ action: 'fault', id: meta.id, value: !currentlyFaulted }, `${meta.id} toggle`);
  });

  row.append(info, btn);
  els.sensorList.appendChild(row);
  sensorRows.set(meta.id, { row, enTag, stTag, faultTag, btn });
}

function showError(msg) {
  els.actionError.textContent = msg;
  els.actionError.hidden = false;
  if (errorTimer) clearTimeout(errorTimer);
  errorTimer = setTimeout(() => {
    els.actionError.hidden = true;
  }, 5000);
}

function clearError() {
  if (errorTimer) {
    clearTimeout(errorTimer);
    errorTimer = null;
  }
  els.actionError.hidden = true;
}

async function sendAction(payload, label) {
  try {
    const res = await fetch('/action', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(payload),
    });
    if (!res.ok) {
      let detail = '';
      try {
        const text = await res.text();
        if (text) detail = `: ${text.slice(0, 80)}`;
      } catch {
        // ignore body read failure
      }
      showError(`${label} failed (HTTP ${res.status})${detail}`);
      return;
    }
    clearError();
  } catch (err) {
    showError(`${label} failed: no connection to the simulator`);
  }
}

function selectView(name) {
  simScene.setView(name);
  els.hudView.textContent = `View: ${VIEW_LABELS[name] || name}`;
  for (const btn of els.viewButtons) {
    const active = btn.dataset.view === name;
    btn.classList.toggle('is-active', active);
    btn.setAttribute('aria-pressed', active ? 'true' : 'false');
  }
}

for (const btn of els.viewButtons) {
  btn.addEventListener('click', () => selectView(btn.dataset.view));
}

// Same ids as ROOMS in src/world.js
for (const [id, label] of [['living', 'Living room'], ['open', 'Open floor'], ['door', 'Door'], ['corridor', 'Corridor'], ['gap', 'Narrow gap'], ['chairs', 'Chairs'],
  ['twoboxes', 'Two boxes'], ['corner', 'Around a corner'], ['pillars', 'Pillars'], ['clutter', 'Clutter'], ['pocket', 'Dead end'], ['house', 'Whole house']]) els.room.add(new Option(label, id));
els.room.addEventListener('change', () => sendAction({ action: 'room', id: els.room.value }, 'Room'));

els.btnReset.addEventListener('click', () => {
  sendAction({ action: 'reset' }, 'Reset');
});

els.btnDropBox.addEventListener('click', () => {
  sendAction({ action: 'dropBox' }, 'Drop box');
});

els.btnClearBoxes.addEventListener('click', () => {
  sendAction({ action: 'clearBoxes' }, 'Remove boxes');
});

els.btnWifi.addEventListener('click', () => {
  const blocked = Boolean(latestSnapshot?.link?.blocked);
  sendAction({ action: 'linkBlocked', value: !blocked }, 'Wi-Fi toggle');
});

els.btnShowBelief.addEventListener('click', () => {
  showBelief = !showBelief;
  simScene.setShowBelief(showBelief);
  els.btnShowBelief.classList.toggle('is-active', showBelief);
  els.btnShowBelief.setAttribute('aria-pressed', showBelief ? 'true' : 'false');
});

function formatDist(val) {
  if (typeof val !== 'number' || !Number.isFinite(val)) return '--';
  return `${val.toFixed(2)} m`;
}

function updatePwmBar(barEl, numEl, rawValue) {
  const val = Number(rawValue);
  const safe = Number.isFinite(val) ? val : 0;
  const rounded = Math.round(safe);
  numEl.textContent = safe > 0 ? `+${rounded}` : `${rounded}`;

  // Centred signed bar scaled to 255 PWM
  const pct = Math.min(50, (Math.abs(safe) / 255) * 50);
  if (safe >= 0) {
    barEl.style.left = '50%';
    barEl.style.width = `${pct}%`;
    barEl.classList.remove('is-rev');
  } else {
    barEl.style.left = `${50 - pct}%`;
    barEl.style.width = `${pct}%`;
    barEl.classList.add('is-rev');
  }
}

function renderAddresses(addresses, tcpPort) {
  const list = Array.isArray(addresses) ? addresses : [];
  const port = tcpPort != null ? String(tcpPort) : '';
  const key = `${list.join(',')}|${port}`;
  if (key === lastAddressKey) return;
  lastAddressKey = key;

  els.addressList.textContent = '';
  if (list.length === 0) {
    const li = document.createElement('li');
    li.textContent = port ? `Port: ${port}` : 'No address available yet';
    els.addressList.appendChild(li);
    return;
  }
  for (const addr of list) {
    const li = document.createElement('li');
    li.textContent = String(addr);
    els.addressList.appendChild(li);
  }
}

function renderCommands(commands) {
  const list = Array.isArray(commands) ? commands.slice(0, 8) : [];
  let key = `${list.length}`;
  for (const c of list) {
    key += `|${c?.t ?? ''}:${c?.text ?? ''}`;
  }
  if (key === lastCommandsKey) return;
  lastCommandsKey = key;

  els.cmdList.textContent = '';
  if (list.length === 0) {
    const li = document.createElement('li');
    li.className = 'cmd-empty';
    li.textContent = 'No commands yet';
    els.cmdList.appendChild(li);
    return;
  }
  for (const cmd of list) {
    const li = document.createElement('li');
    const sec = typeof cmd?.t === 'number' && Number.isFinite(cmd.t)
      ? `[${(cmd.t / 1000).toFixed(1)}s] `
      : '';
    li.textContent = `${sec}${cmd?.text ?? ''}`;
    els.cmdList.appendChild(li);
  }
}

function renderAppView(snap) {
  const app = snap.app || null;
  const connected = Boolean(app && app.connected);
  if (connected && Number.isFinite(app.fps)) {
    els.valCamFps.textContent = `${Math.max(0, Math.round(app.fps))} fps`;
  } else {
    els.valCamFps.textContent = '--';
  }

  const belief = app?.belief || null;
  if (!belief) {
    els.valAppTracking.textContent = '--';
    els.valAppState.textContent = '--';
    els.valPosErr.textContent = '--';
    els.valYawErr.textContent = '--';
    els.valTravelled.textContent = '--';
    els.valErrPct.textContent = '--';
    els.valMapOcc.textContent = '--';
    els.valMapFree.textContent = '--';
    els.valMapFree.classList.remove('is-warn');
    return;
  }

  els.valAppTracking.textContent = belief.tracking ? String(belief.tracking) : '--';

  const navText = belief.nav ? String(belief.nav) : '';
  const reasonText = belief.reason ? String(belief.reason) : '';
  if (navText && reasonText) {
    els.valAppState.textContent = `${navText} - ${reasonText}`;
  } else {
    els.valAppState.textContent = navText || reasonText || '--';
  }

  const distM = belief.error?.distM;
  const yawDeg = belief.error?.yawDeg;
  if (typeof distM === 'number' && Number.isFinite(distM)) {
    els.valPosErr.textContent = `${(distM * 100).toFixed(1)} cm`;
  } else {
    els.valPosErr.textContent = '--';
  }

  if (typeof yawDeg === 'number' && Number.isFinite(yawDeg)) {
    els.valYawErr.textContent = `${yawDeg.toFixed(1)} deg`;
  } else {
    els.valYawErr.textContent = '--';
  }

  const travelledM = belief.travelledM;
  if (typeof travelledM === 'number' && Number.isFinite(travelledM)) {
    els.valTravelled.textContent = `${travelledM.toFixed(2)} m`;
  } else {
    els.valTravelled.textContent = '--';
  }

  if (
    typeof distM === 'number' &&
    Number.isFinite(distM) &&
    typeof travelledM === 'number' &&
    Number.isFinite(travelledM) &&
    travelledM >= 0.3
  ) {
    els.valErrPct.textContent = `${((distM / travelledM) * 100).toFixed(1)}%`;
  } else {
    els.valErrPct.textContent = '--';
  }

  const map = belief.map;
  if (map && typeof map === 'object') {
    const occCorrect = Number.isFinite(map.occCorrect) ? map.occCorrect : 0;
    const occTotal = Number.isFinite(map.occ) ? map.occ : 0;
    const freeWrong = Number.isFinite(map.freeWrong) ? map.freeWrong : 0;
    const freeTotal = Number.isFinite(map.free) ? map.free : 0;
    els.valMapOcc.textContent = `obstacle cells correct ${occCorrect}/${occTotal}`;
    els.valMapFree.textContent = `false free ${freeWrong}/${freeTotal}`;
    els.valMapFree.classList.toggle('is-warn', freeWrong > 0);
  } else {
    els.valMapOcc.textContent = '--';
    els.valMapFree.textContent = '--';
    els.valMapFree.classList.remove('is-warn');
  }
}

function renderSnapshot(snap) {
  latestSnapshot = snap;
  simScene.update(snap);
  // Render and upload robot camera directly from SSE onmessage (not rAF)
  eyeCam.onSnapshot(snap);

  for (const [id, btn] of conditionButtons) {
    const on = Boolean(snap.conditions?.[id]);
    btn.classList.toggle('is-active', on);
    btn.setAttribute('aria-pressed', on ? 'true' : 'false');
  }

  if (snap.shakeStrength && document.activeElement !== els.shakeStrength) els.shakeStrength.value = String(snap.shakeStrength);
  if (snap.world?.room && document.activeElement !== els.room) els.room.value = snap.world.room;
  if (snap.mount) {
    if (document.activeElement !== els.mountHeight) els.mountHeight.value = Math.round(snap.mount.heightM * 100);
    if (document.activeElement !== els.mountTilt) els.mountTilt.value = snap.mount.pitchDeg;
    if (document.activeElement !== els.mountAhead) els.mountAhead.value = Math.round(snap.mount.aheadM * 100);
  }

  // Link status
  const link = snap.link || {};
  const connected = Boolean(link.connected);
  const blocked = Boolean(link.blocked);

  els.linkPill.classList.remove('is-ok', 'is-warn', 'is-danger');
  if (blocked) {
    els.linkPill.classList.add('is-danger');
    els.linkText.textContent = connected
      ? 'Phone connected (Wi-Fi cut)'
      : 'Phone not connected (Wi-Fi cut)';
  } else if (connected) {
    els.linkPill.classList.add('is-ok');
    els.linkText.textContent = 'Phone connected';
  } else {
    els.linkPill.classList.add('is-warn');
    els.linkText.textContent = 'Phone not connected';
  }
  els.linkRemote.textContent = link.remote ? `(${link.remote})` : '';

  // Wi-Fi button label
  els.btnWifi.textContent = blocked ? 'Restore Wi-Fi' : 'Cut Wi-Fi';
  els.btnWifi.classList.toggle('is-ok-outline', blocked);

  // Address card when no phone connected
  if (!connected) {
    renderAddresses(snap.addresses, snap.tcpPort);
    els.connectCard.hidden = false;
  } else {
    els.connectCard.hidden = true;
  }

  // E-STOP banner
  const fw = snap.fw || {};
  els.estopBanner.hidden = !fw.estopLatched;

  // Telemetry values
  els.valState.textContent = fw.roverState || '--';
  els.valSpeed.textContent = `${(Number(snap.v) || 0).toFixed(2)} m/s`;
  els.valOmega.textContent = `${(Number(snap.w) || 0).toFixed(2)} rad/s`;

  const usVal = snap.range?.us;
  const tofVal = snap.range?.tof;
  els.valUs.textContent = formatDist(usVal);
  els.valTof.textContent = formatDist(tofVal);

  if (snap.collided) {
    els.valCollision.textContent = 'Yes';
    els.valCollision.className = 'kv-value collision-tag is-hit';
  } else {
    els.valCollision.textContent = 'No';
    els.valCollision.className = 'kv-value collision-tag is-ok';
  }

  updatePwmBar(els.barDutyL, els.valDutyL, fw.dutyL);
  updatePwmBar(els.barDutyR, els.valDutyR, fw.dutyR);

  els.valSeq.textContent = fw.lastSeq != null ? String(fw.lastSeq) : '--';
  els.valTime.textContent = typeof snap.t === 'number' ? `${(snap.t / 1000).toFixed(1)} s` : '0.0 s';

  // Sensors
  const fwSensors = Array.isArray(fw.sensors) ? fw.sensors : [];
  const faults = snap.faults || {};
  for (const meta of SENSOR_META) {
    const ui = sensorRows.get(meta.id);
    const info = fwSensors.find((s) => s.id === meta.id);
    const enabled = Boolean(info?.enabled);
    const status = info?.status ? String(info.status) : 'UNKNOWN';
    const faulted = Boolean(faults[meta.id]);

    ui.row.classList.toggle('is-fault', faulted);
    ui.enTag.textContent = enabled ? 'ON' : 'OFF';
    ui.enTag.className = enabled ? 'tag is-on' : 'tag is-off';

    ui.stTag.textContent = status;
    if (status === 'ONLINE') {
      ui.stTag.className = 'tag is-online';
    } else if (status === 'OFFLINE' || status === 'DISABLED' || status === 'UNKNOWN') {
      ui.stTag.className = 'tag is-warn';
    } else {
      ui.stTag.className = 'tag is-bad';
    }

    ui.faultTag.hidden = !faulted;

    ui.btn.textContent = faulted ? 'Fix' : 'Break';
    ui.btn.classList.toggle('is-ok-outline', faulted);
    ui.btn.classList.toggle('is-danger-outline', !faulted);
  }

  // App's view (what the phone app thinks)
  renderAppView(snap);

  // Commands (newest first, textContent only)
  renderCommands(snap.commands);
}

// SSE connection with automatic reconnect handling
let evtSource = null;
let reconnectTimer = null;

function setSimulatorOnline(online) {
  els.connBanner.hidden = online;
}

function connectEvents() {
  if (evtSource) {
    evtSource.close();
    evtSource = null;
  }
  const source = new EventSource('/events');
  evtSource = source;

  source.onopen = () => {
    setSimulatorOnline(true);
  };

  source.onmessage = (event) => {
    setSimulatorOnline(true);
    try {
      const snap = JSON.parse(event.data);
      // The simulator was started again, maybe with newer code
      if (boot !== null && snap.boot !== boot) {
        window.location.reload();
        return;
      }
      boot = snap.boot;
      renderSnapshot(snap);
    } catch {
      // Ignore malformed frame
    }
  };

  source.onerror = () => {
    setSimulatorOnline(false);
    // If browser permanently closed the stream, schedule manual reconnect
    if (source.readyState === EventSource.CLOSED && !reconnectTimer) {
      reconnectTimer = setTimeout(() => {
        reconnectTimer = null;
        connectEvents();
      }, 1500);
    }
  };
}

connectEvents();

// Resize handling
const handleResize = () => simScene.resize();
window.addEventListener('resize', handleResize);
if (typeof ResizeObserver !== 'undefined') {
  const ro = new ResizeObserver(handleResize);
  ro.observe(els.sceneContainer);
}
