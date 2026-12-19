import { createScene } from './scene.js';

const SENSOR_META = [
  { id: 'us_front', label: 'Ultrasonic (us_front)' },
  { id: 'tof_front', label: 'ToF (tof_front)' },
  { id: 'enc', label: 'Encoder (enc)' },
  { id: 'imu_ext', label: 'IMU (imu_ext)' },
];

const VIEW_LABELS = {
  top: 'Top (upar se)',
  follow: 'Follow (peeche se)',
  eye: 'Eye (phone nazar)',
  free: 'Free (azaad)',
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
  sensorList: document.getElementById('sensor-list'),
  cmdList: document.getElementById('cmd-list'),
};

const simScene = createScene(els.sceneContainer);

let latestSnapshot = null;
let lastAddressKey = '';
let lastCommandsKey = '';
let errorTimer = null;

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
  faultTag.textContent = 'Kharab';
  faultTag.hidden = true;

  tags.append(enTag, stTag, faultTag);
  info.append(name, tags);

  const btn = document.createElement('button');
  btn.type = 'button';
  btn.className = 'btn btn-small is-danger-outline';
  btn.textContent = 'Kharab karo';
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
      showError(`${label} fail hua (HTTP ${res.status})${detail}`);
      return;
    }
    clearError();
  } catch (err) {
    showError(`${label} fail hua: simulator se connection nahi`);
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

els.btnReset.addEventListener('click', () => {
  sendAction({ action: 'reset' }, 'Reset');
});

els.btnDropBox.addEventListener('click', () => {
  sendAction({ action: 'dropBox' }, 'Dabba rakhna');
});

els.btnClearBoxes.addEventListener('click', () => {
  sendAction({ action: 'clearBoxes' }, 'Dabbe hatana');
});

els.btnWifi.addEventListener('click', () => {
  const blocked = Boolean(latestSnapshot?.link?.blocked);
  sendAction({ action: 'linkBlocked', value: !blocked }, 'Wi-Fi toggle');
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
    li.textContent = port ? `Port: ${port}` : 'Address abhi available nahi';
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
    li.textContent = 'Abhi koi command nahi aayi';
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

function renderSnapshot(snap) {
  latestSnapshot = snap;
  simScene.update(snap);

  // Link status
  const link = snap.link || {};
  const connected = Boolean(link.connected);
  const blocked = Boolean(link.blocked);

  els.linkPill.classList.remove('is-ok', 'is-warn', 'is-danger');
  if (blocked) {
    els.linkPill.classList.add('is-danger');
    els.linkText.textContent = connected
      ? 'phone juda hai (Wi-Fi band)'
      : 'phone juda nahi (Wi-Fi band)';
  } else if (connected) {
    els.linkPill.classList.add('is-ok');
    els.linkText.textContent = 'phone juda hai';
  } else {
    els.linkPill.classList.add('is-warn');
    els.linkText.textContent = 'phone juda nahi';
  }
  els.linkRemote.textContent = link.remote ? `(${link.remote})` : '';

  // Wi-Fi button label
  els.btnWifi.textContent = blocked ? 'Wi-Fi jodo' : 'Wi-Fi tod do';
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
    els.valCollision.textContent = 'Takkar hui!';
    els.valCollision.className = 'kv-value collision-tag is-hit';
  } else {
    els.valCollision.textContent = 'Nahi';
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

    ui.btn.textContent = faulted ? 'Theek karo' : 'Kharab karo';
    ui.btn.classList.toggle('is-ok-outline', faulted);
    ui.btn.classList.toggle('is-danger-outline', !faulted);
  }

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
