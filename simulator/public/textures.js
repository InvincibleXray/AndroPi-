import * as THREE from 'three';

function createRng(seed) {
  let s = seed >>> 0;
  return () => {
    s = (s + 0x6d2b79f5) >>> 0;
    let t = Math.imul(s ^ (s >>> 15), 1 | s);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function hashString(str) {
  let h = 2166136261 >>> 0;
  const s = String(str || '');
  for (let i = 0; i < s.length; i += 1) {
    h ^= s.charCodeAt(i);
    h = Math.imul(h, 16777619);
  }
  return h >>> 0;
}

function clampByte(n) {
  return n < 0 ? 0 : n > 255 ? 255 : Math.round(n);
}

function makeCanvasTexture(canvas, maxAniso, clamp = false) {
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = maxAniso;
  if (clamp) {
    tex.wrapS = THREE.ClampToEdgeWrapping;
    tex.wrapT = THREE.ClampToEdgeWrapping;
  } else {
    tex.wrapS = THREE.RepeatWrapping;
    tex.wrapT = THREE.RepeatWrapping;
  }
  return tex;
}

/**
 * Generates ONE non-repeating procedural stone/tile floor texture for the whole room (up to 2048 px).
 * Tile joints align exactly every 0.5 m in world space.
 */
export function createFloorTexture(widthM, depthM, maxAniso = 4) {
  const W = Math.max(1, Number(widthM) || 5);
  const D = Math.max(1, Number(depthM) || 4);
  const pxPerM = Math.max(120, Math.min(400, Math.floor((Math.max(W, D) > 5 ? 4096 : 2048) / Math.max(W, D))));
  const cw = Math.max(256, Math.round(W * pxPerM));
  const ch = Math.max(256, Math.round(D * pxPerM));

  const canvas = document.createElement('canvas');
  canvas.width = cw;
  canvas.height = ch;
  const ctx = canvas.getContext('2d');
  const rng = createRng(918273645 ^ Math.round(W * 97) ^ Math.round(D * 31));

  const tileM = 0.5;
  const cols = Math.ceil(W / tileM);
  const rows = Math.ceil(D / tileM);

  // Per-tile stone base tone variation (medium neutral stone so dark UI & light camera both read well)
  for (let r = 0; r < rows; r += 1) {
    for (let c = 0; c < cols; c += 1) {
      const x0 = Math.round(c * tileM * pxPerM);
      const y0 = Math.round(r * tileM * pxPerM);
      const x1 = Math.round((c + 1) * tileM * pxPerM);
      const y1 = Math.round((r + 1) * tileM * pxPerM);
      const tw = x1 - x0;
      const th = y1 - y0;

      const base = 96 + (rng() - 0.5) * 20;
      const warm = (rng() - 0.5) * 10;
      const br = clampByte(base + warm);
      const bg = clampByte(base + warm * 0.35);
      const bb = clampByte(base - warm * 0.7 + (rng() - 0.5) * 8);
      ctx.fillStyle = `rgb(${br},${bg},${bb})`;
      ctx.fillRect(x0, y0, tw, th);

      // Subtle directional stone clouding inside each tile
      const gx = x0 + rng() * tw;
      const gy = y0 + rng() * th;
      const grad = ctx.createRadialGradient(gx, gy, tw * 0.05, gx, gy, tw * 0.85);
      const hi = rng() > 0.5 ? 255 : 15;
      const al = 0.03 + rng() * 0.055;
      grad.addColorStop(0, `rgba(${hi},${hi},${hi},${al.toFixed(3)})`);
      grad.addColorStop(1, 'rgba(0,0,0,0)');
      ctx.fillStyle = grad;
      ctx.fillRect(x0, y0, tw, th);

      // Occasional subtle mineral patch unique to this tile
      const patches = 2 + Math.floor(rng() * 4);
      for (let p = 0; p < patches; p += 1) {
        const px = x0 + rng() * tw;
        const py = y0 + rng() * th;
        const prx = tw * (0.07 + rng() * 0.22);
        const pry = th * (0.05 + rng() * 0.16);
        const rot = rng() * Math.PI;
        ctx.save();
        ctx.translate(px, py);
        ctx.rotate(rot);
        ctx.fillStyle = rng() > 0.45
          ? `rgba(215,212,202,${(0.03 + rng() * 0.045).toFixed(3)})`
          : `rgba(38,42,46,${(0.04 + rng() * 0.06).toFixed(3)})`;
        ctx.beginPath();
        ctx.ellipse(0, 0, prx, pry, 0, 0, Math.PI * 2);
        ctx.fill();
        ctx.restore();
      }
    }
  }

  // Room-scale irregular wear / mottling so no repeating pattern emerges
  const largeStains = Math.round(W * D * 4);
  for (let i = 0; i < largeStains; i += 1) {
    const x = rng() * cw;
    const y = rng() * ch;
    const rad = (0.18 + rng() * 0.45) * pxPerM;
    const grad = ctx.createRadialGradient(x, y, 0, x, y, rad);
    const dark = rng() > 0.4;
    const col = dark ? '28,30,34' : '220,218,208';
    const alpha = 0.025 + rng() * 0.045;
    grad.addColorStop(0, `rgba(${col},${alpha.toFixed(3)})`);
    grad.addColorStop(1, `rgba(${col},0)`);
    ctx.fillStyle = grad;
    ctx.beginPath();
    ctx.arc(x, y, rad, 0, Math.PI * 2);
    ctx.fill();
  }

  // Medium irregular stone aggregates / flecks
  const medCount = Math.min(9000, Math.round(W * D * 420));
  for (let i = 0; i < medCount; i += 1) {
    const x = rng() * cw;
    const y = rng() * ch;
    const s = 2.5 + rng() * 7.5;
    const sy = s * (0.5 + rng() * 0.8);
    const roll = rng();
    if (roll < 0.35) {
      ctx.fillStyle = `rgba(32,34,38,${(0.09 + rng() * 0.14).toFixed(3)})`;
    } else if (roll < 0.72) {
      ctx.fillStyle = `rgba(218,214,200,${(0.07 + rng() * 0.12).toFixed(3)})`;
    } else if (roll < 0.9) {
      ctx.fillStyle = `rgba(128,116,96,${(0.08 + rng() * 0.1).toFixed(3)})`;
    } else {
      ctx.fillStyle = `rgba(74,82,92,${(0.11 + rng() * 0.13).toFixed(3)})`;
    }
    ctx.fillRect(x, y, s, sy);
  }

  // Fine stone grain speckles
  const fineCount = Math.min(28000, Math.round(W * D * 1200));
  for (let i = 0; i < fineCount; i += 1) {
    const x = rng() * cw;
    const y = rng() * ch;
    const s = 1 + rng() * 2.2;
    const v = rng();
    if (v < 0.48) {
      ctx.fillStyle = `rgba(18,20,24,${(0.12 + rng() * 0.18).toFixed(3)})`;
    } else {
      ctx.fillStyle = `rgba(235,232,222,${(0.09 + rng() * 0.15).toFixed(3)})`;
    }
    ctx.fillRect(x, y, s, s);
  }

  // Occasional subtle hairline stone veins and scuffs
  const veinCount = Math.round(W * D * 3.2);
  ctx.lineCap = 'round';
  for (let i = 0; i < veinCount; i += 1) {
    let x = rng() * cw;
    let y = rng() * ch;
    const steps = 4 + Math.floor(rng() * 6);
    const angle0 = rng() * Math.PI * 2;
    const light = rng() > 0.55;
    ctx.strokeStyle = light
      ? `rgba(225,220,208,${(0.06 + rng() * 0.08).toFixed(3)})`
      : `rgba(34,36,40,${(0.07 + rng() * 0.1).toFixed(3)})`;
    ctx.lineWidth = 0.8 + rng() * 1.4;
    ctx.beginPath();
    ctx.moveTo(x, y);
    for (let st = 0; st < steps; st += 1) {
      const a = angle0 + (rng() - 0.5) * 0.9;
      const len = (0.03 + rng() * 0.08) * pxPerM;
      x += Math.cos(a) * len;
      y += Math.sin(a) * len;
      ctx.lineTo(x, y);
    }
    ctx.stroke();
  }

  // Tile joints every 0.5 m (grout + slight weathered highlight edge)
  const groutW = Math.max(2, Math.round(pxPerM * 0.01));
  for (let c = 0; c <= cols; c += 1) {
    const x = Math.round(c * tileM * pxPerM);
    ctx.fillStyle = 'rgba(42,46,50,0.68)';
    ctx.fillRect(x - groutW / 2, 0, groutW, ch);
    ctx.fillStyle = 'rgba(215,212,202,0.14)';
    ctx.fillRect(x + groutW / 2, 0, 1.5, ch);
  }
  for (let r = 0; r <= rows; r += 1) {
    const y = Math.round(r * tileM * pxPerM);
    ctx.fillStyle = 'rgba(42,46,50,0.68)';
    ctx.fillRect(0, y - groutW / 2, cw, groutW);
    ctx.fillStyle = 'rgba(215,212,202,0.14)';
    ctx.fillRect(0, y + groutW / 2, cw, 1.5);
  }

  // Subtle grime flecks along random grout joints
  const groutSpecks = Math.round(W * D * 90);
  for (let i = 0; i < groutSpecks; i += 1) {
    if (rng() > 0.5) {
      const c = Math.floor(rng() * (cols + 1));
      const x = c * tileM * pxPerM + (rng() - 0.5) * groutW * 2.5;
      const y = rng() * ch;
      ctx.fillStyle = `rgba(30,30,32,${(0.12 + rng() * 0.2).toFixed(3)})`;
      ctx.fillRect(x, y, 2 + rng() * 3, 2 + rng() * 5);
    } else {
      const r = Math.floor(rng() * (rows + 1));
      const x = rng() * cw;
      const y = r * tileM * pxPerM + (rng() - 0.5) * groutW * 2.5;
      ctx.fillStyle = `rgba(30,30,32,${(0.12 + rng() * 0.2).toFixed(3)})`;
      ctx.fillRect(x, y, 2 + rng() * 5, 2 + rng() * 3);
    }
  }

  return makeCanvasTexture(canvas, maxAniso, true);
}

/**
 * Plain plaster outer/top wall texture so non-interior faces stay consistent and opaque.
 */
export function createWallOuterTexture(maxAniso = 4) {
  const size = 256;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d');
  const rng = createRng(441122);

  ctx.fillStyle = '#9e9b93';
  ctx.fillRect(0, 0, size, size);
  for (let i = 0; i < 1800; i += 1) {
    const x = rng() * size;
    const y = rng() * size;
    const s = 1 + rng() * 3;
    ctx.fillStyle = rng() > 0.5 ? 'rgba(255,255,250,0.04)' : 'rgba(30,28,24,0.05)';
    ctx.fillRect(x, y, s, s);
  }
  return makeCanvasTexture(canvas, maxAniso, false);
}

function drawPoster(ctx, x, y, w, h, variant, rng) {
  ctx.save();
  // Subtle drop shadow
  ctx.fillStyle = 'rgba(20,22,26,0.28)';
  ctx.fillRect(x + 2, y + 3, w, h);

  if (variant === 0) {
    // Framed geometric poster
    ctx.fillStyle = '#2d3748';
    ctx.fillRect(x, y, w, h);
    const pad = Math.max(3, Math.round(Math.min(w, h) * 0.08));
    ctx.fillStyle = '#ebe6d8';
    ctx.fillRect(x + pad, y + pad, w - pad * 2, h - pad * 2);

    const ix = x + pad;
    const iy = y + pad;
    const iw = w - pad * 2;
    const ih = h - pad * 2;
    ctx.fillStyle = '#2b6cb0';
    ctx.fillRect(ix, iy, iw, ih * 0.55);
    ctx.fillStyle = '#dd6b20';
    ctx.beginPath();
    ctx.arc(ix + iw * 0.68, iy + ih * 0.3, Math.min(iw, ih) * 0.16, 0, Math.PI * 2);
    ctx.fill();
    ctx.fillStyle = '#2f855a';
    ctx.beginPath();
    ctx.moveTo(ix, iy + ih * 0.72);
    ctx.lineTo(ix + iw * 0.38, iy + ih * 0.36);
    ctx.lineTo(ix + iw * 0.72, iy + ih * 0.72);
    ctx.closePath();
    ctx.fill();
    ctx.fillStyle = '#1a365d';
    ctx.fillRect(ix, iy + ih * 0.72, iw, ih * 0.28);
    ctx.fillStyle = '#edf2f7';
    ctx.fillRect(ix + iw * 0.1, iy + ih * 0.82, iw * 0.55, Math.max(2, ih * 0.06));
  } else if (variant === 1) {
    // Workshop zone / safety sign
    ctx.fillStyle = '#e8e4da';
    ctx.fillRect(x, y, w, h);
    ctx.strokeStyle = '#334155';
    ctx.lineWidth = 2;
    ctx.strokeRect(x + 1, y + 1, w - 2, h - 2);

    const barH = Math.max(12, Math.round(h * 0.26));
    ctx.fillStyle = rng() > 0.5 ? '#b45309' : '#1e40af';
    ctx.fillRect(x + 3, y + 3, w - 6, barH);

    ctx.fillStyle = '#f8fafc';
    ctx.font = `bold ${Math.max(9, Math.round(barH * 0.62))}px sans-serif`;
    ctx.textBaseline = 'middle';
    const labels = ['ZONE A', 'BAY 02', 'LAB NOTE', 'DOCK 1', 'CAUTION'];
    const txt = labels[Math.floor(rng() * labels.length)];
    ctx.fillText(txt, x + 7, y + 3 + barH / 2, w - 14);

    // Schematic lines / bars
    ctx.fillStyle = '#475569';
    for (let i = 0; i < 4; i += 1) {
      const ly = y + barH + 10 + i * Math.max(7, (h - barH - 16) / 4.2);
      const lw = (w - 16) * (0.45 + rng() * 0.48);
      ctx.fillRect(x + 8, ly, lw, 3);
    }
    // Small warning triangle
    const tx = x + w - 18;
    const ty = y + h - 10;
    ctx.fillStyle = '#d97706';
    ctx.beginPath();
    ctx.moveTo(tx, ty - 14);
    ctx.lineTo(tx - 9, ty);
    ctx.lineTo(tx + 9, ty);
    ctx.closePath();
    ctx.fill();
  } else {
    // Taped blueprint / chart sheet
    ctx.fillStyle = '#e5e0d4';
    ctx.fillRect(x, y, w, h);
    ctx.strokeStyle = '#64748b';
    ctx.lineWidth = 1.5;
    ctx.strokeRect(x + 4, y + 4, w - 8, h - 8);

    // Grid chart
    const gx = x + 10;
    const gy = y + 12;
    const gw = w - 20;
    const gh = h - 22;
    ctx.fillStyle = '#1e293b';
    ctx.fillRect(gx, gy, gw, gh);
    ctx.strokeStyle = 'rgba(56,189,248,0.45)';
    ctx.lineWidth = 1;
    for (let i = 1; i < 4; i += 1) {
      ctx.beginPath();
      ctx.moveTo(gx, gy + (gh * i) / 4);
      ctx.lineTo(gx + gw, gy + (gh * i) / 4);
      ctx.stroke();
    }
    ctx.strokeStyle = '#fbbf24';
    ctx.lineWidth = 2;
    ctx.beginPath();
    for (let i = 0; i <= 5; i += 1) {
      const px = gx + (gw * i) / 5;
      const py = gy + gh * (0.2 + rng() * 0.65);
      if (i === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    }
    ctx.stroke();

    // Masking tape strips on top corners
    ctx.fillStyle = 'rgba(218,198,150,0.82)';
    ctx.save();
    ctx.translate(x + 6, y + 2);
    ctx.rotate(-0.35);
    ctx.fillRect(-10, -4, 20, 8);
    ctx.restore();
    ctx.save();
    ctx.translate(x + w - 6, y + 2);
    ctx.rotate(0.32);
    ctx.fillRect(-10, -4, 20, 8);
    ctx.restore();
  }
  ctx.restore();
}

function drawSocket(ctx, x, y, w, h, hasCable) {
  ctx.save();
  // Shadow
  ctx.fillStyle = 'rgba(20,22,26,0.28)';
  ctx.fillRect(x + 1, y + 2, w, h);
  // Plate
  ctx.fillStyle = '#dddad2';
  ctx.fillRect(x, y, w, h);
  ctx.strokeStyle = '#8d8a82';
  ctx.lineWidth = 1.5;
  ctx.strokeRect(x + 0.5, y + 0.5, w - 1, h - 1);

  // Twin sockets
  const centers = w > h ? [x + w * 0.3, x + w * 0.7] : [x + w * 0.5];
  const cy = y + h * 0.55;
  for (const cx of centers) {
    ctx.fillStyle = '#1f2937';
    ctx.fillRect(cx - 4, cy - 5, 3, 6);
    ctx.fillRect(cx + 1, cy - 5, 3, 6);
    ctx.fillRect(cx - 1.5, cy + 3, 3, 3);
  }
  // Tiny red power switch
  ctx.fillStyle = '#dc2626';
  ctx.fillRect(x + w * 0.5 - 3, y + 4, 6, 4);

  if (hasCable) {
    ctx.strokeStyle = '#334155';
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(x + w * 0.3, y + h);
    ctx.lineTo(x + w * 0.3, y + h + 28);
    ctx.stroke();
  }
  ctx.restore();
}

function drawVent(ctx, x, y, w, h) {
  ctx.save();
  ctx.fillStyle = '#6b7075';
  ctx.fillRect(x, y, w, h);
  ctx.strokeStyle = '#3d4247';
  ctx.lineWidth = 2;
  ctx.strokeRect(x, y, w, h);
  const slats = Math.max(4, Math.floor(h / 7));
  ctx.fillStyle = '#26292d';
  for (let i = 0; i < slats; i += 1) {
    const sy = y + 4 + i * ((h - 8) / slats);
    ctx.fillRect(x + 5, sy, w - 10, 3);
  }
  ctx.restore();
}

/**
 * Generates an opaque, unique inner-face texture for one room wall:
 * painted plaster with subtle stains, skirting board, and irregular posters/sockets/vents.
 */
export function createWallInnerTexture(wallId, lengthM, heightM = 0.5, maxAniso = 4) {
  const L = Math.max(0.5, Number(lengthM) || 4);
  const H = Math.max(0.2, Number(heightM) || 0.5);
  const pxPerM = Math.max(180, Math.min(360, Math.floor(2048 / L)));
  const cw = Math.max(256, Math.round(L * pxPerM));
  const ch = 256;

  const canvas = document.createElement('canvas');
  canvas.width = cw;
  canvas.height = ch;
  const ctx = canvas.getContext('2d');
  const rng = createRng(hashString(wallId) ^ 0x51a7e9);

  // Painted plaster base (light warm off-white / greige)
  const baseR = 178 + Math.round((rng() - 0.5) * 14);
  const baseG = 175 + Math.round((rng() - 0.5) * 12);
  const baseB = 166 + Math.round((rng() - 0.5) * 14);
  ctx.fillStyle = `rgb(${baseR},${baseG},${baseB})`;
  ctx.fillRect(0, 0, cw, ch);

  // Subtle vertical light gradient (slightly dimmer near skirting)
  const vGrad = ctx.createLinearGradient(0, 0, 0, ch);
  vGrad.addColorStop(0, 'rgba(255,252,244,0.08)');
  vGrad.addColorStop(0.65, 'rgba(0,0,0,0)');
  vGrad.addColorStop(1, 'rgba(40,36,30,0.16)');
  ctx.fillStyle = vGrad;
  ctx.fillRect(0, 0, cw, ch);

  // Subtle plaster stains & roller mottling
  const stains = Math.round(L * 5);
  for (let i = 0; i < stains; i += 1) {
    const sx = rng() * cw;
    const sy = rng() * (ch * 0.85);
    const rx = (0.14 + rng() * 0.42) * pxPerM;
    const ry = 26 + rng() * 78;
    const dark = rng() > 0.38;
    const grad = ctx.createRadialGradient(sx, sy, 2, sx, sy, Math.max(rx, ry));
    grad.addColorStop(0, dark ? `rgba(74,66,54,${(0.045 + rng() * 0.065).toFixed(3)})` : `rgba(245,242,232,${(0.04 + rng() * 0.055).toFixed(3)})`);
    grad.addColorStop(1, 'rgba(0,0,0,0)');
    ctx.fillStyle = grad;
    ctx.fillRect(sx - rx, sy - ry, rx * 2, ry * 2);
  }

  // Fine plaster grain / stipple
  const stipple = Math.min(10000, Math.round(L * 1400));
  for (let i = 0; i < stipple; i += 1) {
    const x = rng() * cw;
    const y = rng() * ch;
    const s = 1 + rng() * 2.5;
    ctx.fillStyle = rng() > 0.5
      ? `rgba(255,253,245,${(0.04 + rng() * 0.05).toFixed(3)})`
      : `rgba(48,44,38,${(0.04 + rng() * 0.06).toFixed(3)})`;
    ctx.fillRect(x, y, s, s);
  }

  // Slight scuff marks above skirting
  const skirtH = Math.round(ch * (0.075 / H));
  for (let i = 0; i < Math.round(L * 4); i += 1) {
    const x = rng() * cw;
    const y = ch - skirtH - 6 - rng() * 44;
    ctx.fillStyle = `rgba(55,50,44,${(0.06 + rng() * 0.09).toFixed(3)})`;
    ctx.fillRect(x, y, 8 + rng() * 24, 2 + rng() * 4);
  }

  // Skirting board (bottom 7.5 cm)
  ctx.fillStyle = '#5c554c';
  ctx.fillRect(0, ch - skirtH, cw, skirtH);
  ctx.fillStyle = '#7c7468';
  ctx.fillRect(0, ch - skirtH, cw, 3);
  ctx.fillStyle = 'rgba(20,18,16,0.35)';
  ctx.fillRect(0, ch - skirtH - 3, cw, 3);
  ctx.fillStyle = 'rgba(18,16,14,0.32)';
  ctx.fillRect(0, ch - 5, cw, 5);

  // Place 2-3 differently sized posters at irregular positions
  const posterCount = L >= 4.2 ? 3 : 2;
  const placed = [];
  const overlaps = (ax, aw) => placed.some((p) => ax < p.x + p.w + 45 && ax + aw + 45 > p.x);

  for (let i = 0; i < posterCount; i += 1) {
    const pw = Math.round((0.28 + rng() * 0.34) * pxPerM);
    const ph = Math.round(ch * (0.34 + rng() * 0.24));
    let px = 0;
    let found = false;
    for (let attempt = 0; attempt < 24; attempt += 1) {
      const candidate = Math.round(60 + rng() * Math.max(40, cw - pw - 120));
      if (!overlaps(candidate, pw)) {
        px = candidate;
        found = true;
        break;
      }
    }
    if (!found) continue;
    const maxPy = ch - skirtH - ph - 18;
    const py = Math.max(14, Math.round(14 + rng() * Math.max(10, maxPy - 14)));
    drawPoster(ctx, px, py, pw, ph, (i + hashString(wallId)) % 3, rng);
    placed.push({ x: px, w: pw });
  }

  // Place 1-2 wall sockets / small vent at irregular positions
  const socketCount = L >= 4.2 ? 2 : 1;
  for (let i = 0; i < socketCount; i += 1) {
    const sw = 42 + Math.round(rng() * 14);
    const sh = 26 + Math.round(rng() * 8);
    let sx = 0;
    let found = false;
    for (let attempt = 0; attempt < 20; attempt += 1) {
      const candidate = Math.round(48 + rng() * Math.max(40, cw - sw - 96));
      if (!overlaps(candidate, sw)) {
        sx = candidate;
        found = true;
        break;
      }
    }
    if (!found) continue;
    const sy = ch - skirtH - sh - 18 - Math.round(rng() * 42);
    if (i === 1 && rng() > 0.45) {
      drawVent(ctx, sx, Math.max(24, sy - 16), 72, 42);
      placed.push({ x: sx, w: 72 });
    } else {
      drawSocket(ctx, sx, sy, sw, sh, rng() > 0.6);
      placed.push({ x: sx, w: sw });
    }
  }

  // Subtle top lip shading
  ctx.fillStyle = 'rgba(42,40,36,0.22)';
  ctx.fillRect(0, 0, cw, 5);

  return makeCanvasTexture(canvas, maxAniso, true);
}

function makeWoodTexture(maxAniso) {
  const size = 512;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d');
  const rng = createRng(7001);

  const planks = 4;
  const plankH = size / planks;
  for (let p = 0; p < planks; p += 1) {
    const y0 = p * plankH;
    const tone = 186 + (rng() - 0.5) * 28;
    ctx.fillStyle = `rgb(${clampByte(tone)},${clampByte(tone * 0.78)},${clampByte(tone * 0.54)})`;
    ctx.fillRect(0, y0, size, plankH);

    // Wavy wood grain fibers
    for (let dy = 0; dy < plankH; dy += 2) {
      const y = y0 + dy;
      const alpha = 0.045 + rng() * 0.09;
      ctx.fillStyle = rng() > 0.35
        ? `rgba(74,42,18,${alpha.toFixed(3)})`
        : `rgba(235,205,165,${(alpha * 0.6).toFixed(3)})`;
      ctx.fillRect(0, y, size, 1 + (rng() > 0.7 ? 1 : 0));
    }

    // Subtle sinusoidal ring bands
    ctx.strokeStyle = 'rgba(62,34,14,0.16)';
    ctx.lineWidth = 2;
    const knotX = 60 + rng() * (size - 120);
    const knotY = y0 + 25 + rng() * (plankH - 50);
    for (let k = 0; k < 5; k += 1) {
      const ry = (k + 1) * 6;
      ctx.beginPath();
      ctx.ellipse(knotX, knotY, ry * 3.2, ry * 0.75, (rng() - 0.5) * 0.08, 0, Math.PI * 2);
      ctx.stroke();
    }
    ctx.fillStyle = 'rgba(54,28,12,0.42)';
    ctx.beginPath();
    ctx.ellipse(knotX, knotY, 10, 5, 0, 0, Math.PI * 2);
    ctx.fill();

    // Plank seam
    ctx.fillStyle = 'rgba(42,24,10,0.48)';
    ctx.fillRect(0, y0, size, 2);
  }

  return makeCanvasTexture(canvas, maxAniso, false);
}

const CARDBOARD_LABELS = [
  { code: 'PARTS #204', tag: 'FRAGILE', wt: '4.2 KG' },
  { code: 'LAB SUPPLY', tag: 'THIS SIDE UP', wt: '6.8 KG' },
  { code: 'UNIT B-11', tag: 'KEEP DRY', wt: '3.5 KG' },
  { code: 'TOOL KIT', tag: 'HANDLE CARE', wt: '9.1 KG' },
];

function makeCardboardTexture(variant, maxAniso) {
  const size = 512;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d');
  const rng = createRng(8100 + variant * 131);
  const info = CARDBOARD_LABELS[variant % CARDBOARD_LABELS.length];

  // Kraft base
  const shade = (rng() - 0.5) * 18;
  ctx.fillStyle = `rgb(${clampByte(192 + shade)},${clampByte(154 + shade * 0.85)},${clampByte(108 + shade * 0.65)})`;
  ctx.fillRect(0, 0, size, size);

  // Corrugation ribs
  for (let x = 0; x < size; x += 6) {
    ctx.fillStyle = x % 12 === 0
      ? `rgba(88,58,24,${(0.055 + rng() * 0.035).toFixed(3)})`
      : 'rgba(255,240,210,0.045)';
    ctx.fillRect(x, 0, 3, size);
  }

  // Paper fibers & speckles
  for (let i = 0; i < 3600; i += 1) {
    const x = rng() * size;
    const y = rng() * size;
    const len = 1 + rng() * 6;
    ctx.fillStyle = rng() > 0.45
      ? `rgba(92,62,28,${(0.08 + rng() * 0.14).toFixed(3)})`
      : `rgba(242,222,188,${(0.06 + rng() * 0.1).toFixed(3)})`;
    ctx.fillRect(x, y, rng() > 0.5 ? len : 2, rng() > 0.5 ? 1.5 : len * 0.7);
  }

  // Subtle crease & worn border
  ctx.strokeStyle = 'rgba(72,46,18,0.34)';
  ctx.lineWidth = 8;
  ctx.strokeRect(4, 4, size - 8, size - 8);
  ctx.fillStyle = 'rgba(60,38,16,0.22)';
  ctx.fillRect(0, size * 0.495, size, 3);

  // Packing tape strip (slightly irregular amber/tan)
  const tapeY = size * (variant % 2 === 0 ? 0.43 : 0.08);
  const tapeH = 54;
  ctx.fillStyle = 'rgba(170,132,74,0.62)';
  ctx.fillRect(0, tapeY, size, tapeH);
  ctx.fillStyle = 'rgba(255,244,218,0.16)';
  ctx.fillRect(0, tapeY + 4, size, 8);
  ctx.fillStyle = 'rgba(105,76,34,0.28)';
  ctx.fillRect(0, tapeY + tapeH - 3, size, 3);

  // Printed shipping label sticker
  const lx = 52 + (variant % 3) * 44;
  const ly = variant % 2 === 0 ? 110 : 210;
  const lw = 196;
  const lh = 132;
  ctx.fillStyle = 'rgba(40,26,12,0.22)';
  ctx.fillRect(lx + 3, ly + 4, lw, lh);
  ctx.fillStyle = '#f1ede4';
  ctx.fillRect(lx, ly, lw, lh);
  ctx.strokeStyle = '#334155';
  ctx.lineWidth = 2;
  ctx.strokeRect(lx + 4, ly + 4, lw - 8, lh - 8);

  ctx.fillStyle = '#1e293b';
  ctx.fillRect(lx + 4, ly + 4, lw - 8, 28);
  ctx.fillStyle = '#f8fafc';
  ctx.font = 'bold 16px sans-serif';
  ctx.textBaseline = 'middle';
  ctx.fillText(info.code, lx + 12, ly + 18);

  ctx.fillStyle = '#111827';
  ctx.font = 'bold 15px sans-serif';
  ctx.fillText(info.tag, lx + 12, ly + 50);
  ctx.font = '13px monospace';
  ctx.fillStyle = '#334155';
  ctx.fillText(info.wt, lx + lw - 62, ly + 50);

  // Fake barcode
  let bx = lx + 14;
  const by = ly + 70;
  while (bx < lx + lw - 18) {
    const bw = 2 + Math.floor(rng() * 4);
    if (rng() > 0.3) {
      ctx.fillStyle = '#0f172a';
      ctx.fillRect(bx, by, bw, 46);
    }
    bx += bw + 2 + Math.floor(rng() * 3);
  }

  // Printed "this side up" arrows icon in lower corner
  const ax = size - 96;
  const ay = size - 108;
  ctx.strokeStyle = '#2d2218';
  ctx.fillStyle = '#2d2218';
  ctx.lineWidth = 4;
  for (const dx of [0, 34]) {
    ctx.beginPath();
    ctx.moveTo(ax + dx + 12, ay + 4);
    ctx.lineTo(ax + dx, ay + 24);
    ctx.lineTo(ax + dx + 24, ay + 24);
    ctx.closePath();
    ctx.fill();
    ctx.fillRect(ax + dx + 8, ay + 22, 8, 28);
  }
  ctx.fillRect(ax - 2, ay + 58, 62, 6);

  return makeCanvasTexture(canvas, maxAniso, true);
}

function makeConcreteTexture(maxAniso) {
  const size = 512;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d');
  const rng = createRng(9203);

  ctx.fillStyle = '#9aa1a8';
  ctx.fillRect(0, 0, size, size);

  // Formwork blotches
  for (let i = 0; i < 40; i += 1) {
    const x = rng() * size;
    const y = rng() * size;
    const rad = 28 + rng() * 90;
    const grad = ctx.createRadialGradient(x, y, 2, x, y, rad);
    grad.addColorStop(0, rng() > 0.45 ? 'rgba(65,70,76,0.12)' : 'rgba(225,228,230,0.09)');
    grad.addColorStop(1, 'rgba(0,0,0,0)');
    ctx.fillStyle = grad;
    ctx.fillRect(x - rad, y - rad, rad * 2, rad * 2);
  }

  // Aggregate & pinholes
  for (let i = 0; i < 5200; i += 1) {
    const x = rng() * size;
    const y = rng() * size;
    const s = 1 + rng() * 3.8;
    ctx.fillStyle = rng() > 0.52
      ? `rgba(235,238,240,${(0.08 + rng() * 0.12).toFixed(3)})`
      : `rgba(34,38,44,${(0.1 + rng() * 0.18).toFixed(3)})`;
    ctx.fillRect(x, y, s, s);
  }

  // Formwork tie holes & seam
  ctx.fillStyle = 'rgba(40,44,48,0.28)';
  ctx.fillRect(0, size * 0.5, size, 3);
  for (const hy of [size * 0.25, size * 0.75]) {
    for (const hx of [size * 0.25, size * 0.75]) {
      ctx.beginPath();
      ctx.arc(hx, hy, 5, 0, Math.PI * 2);
      ctx.fill();
    }
  }

  // Subtle hazard stripe band near lower area
  const sy = size * 0.78;
  ctx.fillStyle = '#d97706';
  ctx.fillRect(0, sy, size, 36);
  ctx.fillStyle = '#1f2937';
  for (let x = -40; x < size + 40; x += 48) {
    ctx.beginPath();
    ctx.moveTo(x, sy);
    ctx.lineTo(x + 22, sy);
    ctx.lineTo(x + 4, sy + 36);
    ctx.lineTo(x - 18, sy + 36);
    ctx.closePath();
    ctx.fill();
  }

  return makeCanvasTexture(canvas, maxAniso, false);
}

function makePanelTexture(maxAniso) {
  const size = 256;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d');
  const rng = createRng(9511);

  ctx.fillStyle = '#a4b0bd';
  ctx.fillRect(0, 0, size, size);
  for (let y = 0; y < size; y += 2) {
    ctx.fillStyle = rng() > 0.5 ? 'rgba(255,255,255,0.03)' : 'rgba(15,23,42,0.04)';
    ctx.fillRect(0, y, size, 1);
  }
  ctx.strokeStyle = 'rgba(30,41,59,0.22)';
  ctx.lineWidth = 4;
  ctx.strokeRect(2, 2, size - 4, size - 4);
  return makeCanvasTexture(canvas, maxAniso, false);
}

export function createObstacleTextureSet(maxAniso = 4) {
  return {
    wood: makeWoodTexture(maxAniso),
    cardboard: [
      makeCardboardTexture(0, maxAniso),
      makeCardboardTexture(1, maxAniso),
      makeCardboardTexture(2, maxAniso),
      makeCardboardTexture(3, maxAniso),
    ],
    concrete: makeConcreteTexture(maxAniso),
    panel: makePanelTexture(maxAniso),
  };
}

export function createWheelTexture() {
  const size = 128;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d');
  ctx.fillStyle = '#1e242d';
  ctx.fillRect(0, 0, size, size);
  ctx.fillStyle = '#364152';
  for (let i = 0; i < 8; i += 1) {
    ctx.fillRect((i * size) / 8, 0, 7, size);
  }
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

export function createPhoneScreenTexture() {
  const canvas = document.createElement('canvas');
  canvas.width = 128;
  canvas.height = 256;
  const ctx = canvas.getContext('2d');
  ctx.fillStyle = '#0c1826';
  ctx.fillRect(0, 0, 128, 256);
  ctx.fillStyle = '#18334e';
  ctx.fillRect(10, 18, 108, 36);
  ctx.fillStyle = '#38bdf8';
  ctx.fillRect(18, 30, 62, 10);
  ctx.fillStyle = '#22c55e';
  ctx.beginPath();
  ctx.arc(64, 130, 34, 0, Math.PI * 2);
  ctx.fill();
  ctx.fillStyle = '#0c1826';
  ctx.beginPath();
  ctx.arc(64, 130, 18, 0, Math.PI * 2);
  ctx.fill();
  ctx.fillStyle = '#475569';
  ctx.fillRect(24, 200, 80, 10);
  ctx.fillRect(36, 222, 56, 8);
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

export function variantForId(id, count) {
  return hashString(id) % Math.max(1, count);
}
