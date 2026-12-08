'use strict';
/* Serval 高精度双图波形页：只绘制 Yaw/Pitch 的 TX（下发）与 RX（云台回传）比对。
   使用 ?lite=1 紧凑数组增量 SSE 推送 + O(log N) 二分切片 + PlotJuggler 风格主次精密网格、
   精准单位 (° / mrad / rad)、双图联动十字光标与框选缩放。
   Chromium 83（QtWebEngine 5.15）兼容：不使用 AbortSignal.timeout / replaceChildren / .at 等新 API。 */
const $ = id => document.getElementById(id);
const TX_COLOR = '#61b7ff';
const RX_COLOR = '#38d9b6';
const WINDOW_KEY = 'serval.lite.window';
const UNIT_KEY = 'serval.lite.unit';
const CAP_DEFAULT = 60000;

const UNITS = {
  deg:  { symbol: '°',    scale: 180 / Math.PI, half: 180,             full: 360,             readDigits: 3 },
  mrad: { symbol: 'mrad', scale: 1000,          half: 1000 * Math.PI,  full: 2000 * Math.PI,  readDigits: 2 },
  rad:  { symbol: 'rad',  scale: 1,             half: Math.PI,         full: 2 * Math.PI,     readDigits: 5 }
};

const timeoutSignal = ms => {
  if (typeof AbortSignal !== 'undefined' && typeof AbortSignal.timeout === 'function') {
    return AbortSignal.timeout(ms);
  }
  const controller = new AbortController();
  setTimeout(() => controller.abort(), ms);
  return controller.signal;
};

let txFrames = [];
let rxFrames = [];
let cursor = 0;
let epoch = null;
let lastAppliedSeq = 0;
let serverNow = 0;
let lastPoll = performance.now();
let lastData = null;
let paused = false;
let pausedTx = null;
let pausedRx = null;
let pausedNow = 0;
let windowSec = 1;
let unitKey = 'deg';
let errorMode = false;
let lockY = false;
let detailMode = false;
let cutoff = null;
let drawQueued = false;
let lastUiAt = 0;
let lastPushAt = null;
let pushEvents = 0;
let drawCount = 0;
let drawWindowStart = performance.now();
let drawFps = 0;
let stream = null;
let streamConnected = false;
let pollTimer = null;
let retryTimer = null;
let capacity = CAP_DEFAULT;

/* 交互缩放与十字光标状态 */
let customXRange = null; // { start, end } when zoomed/panned
let hoverState = null;   // { key, t, yVal }
let dragBox = null;      // { key, x0, y0, x1, y1, rect }

const CHARTS = [
  { key: 'yaw', title: 'Yaw 偏航角', el: null, canvas: null, ctx: null, meta: null, customY: null, lastBounds: null },
  { key: 'pitch', title: 'Pitch 俯仰角', el: null, canvas: null, ctx: null, meta: null, customY: null, lastBounds: null }
];

function unitSpec() {
  return UNITS[unitKey] || UNITS.deg;
}

function fmt(n, digits = 3) {
  return Number.isFinite(n) ? n.toFixed(digits) : '—';
}

function convertAngle(rad) {
  return Number.isFinite(rad) ? rad * unitSpec().scale : NaN;
}

function wrapAngleValue(v, isYaw) {
  if (!Number.isFinite(v)) return NaN;
  if (!isYaw) return v;
  const spec = unitSpec();
  let x = (v + spec.half) % spec.full;
  if (x < 0) x += spec.full;
  return x - spec.half;
}

function setText(id, text) {
  const el = $(id);
  if (el) el.textContent = text;
}

function txtUnit(v) {
  const spec = unitSpec();
  return Number.isFinite(v) ? fmt(v, spec.readDigits) + (spec.symbol === '°' ? '°' : ' ' + spec.symbol) : '—';
}

/* 1-2-5 规范刻度步长（保证轴刻度数值精准规整，避免出现 31.06 / 12.67 之类杂乱小数） */
function niceStep(span, targetTicks) {
  if (!Number.isFinite(span) || span <= 0) return 1;
  const raw = span / Math.max(2, targetTicks);
  const mag = Math.pow(10, Math.floor(Math.log10(raw)));
  const norm = raw / mag;
  let step;
  if (norm <= 1.2) step = 1;
  else if (norm <= 2.4) step = 2;
  else if (norm <= 5.5) step = 5;
  else step = 10;
  return step * mag;
}

function decimalsForStep(step) {
  if (!Number.isFinite(step) || step <= 0) return 2;
  if (step >= 1) return 0;
  return Math.min(6, Math.max(1, Math.ceil(-Math.log10(step) - 1e-9)));
}

/* 发送端时钟：帧 t 是发送端记录时间，不能拿本机时钟当横轴。 */
function snapshotNow(data) {
  if (data && data.mode === 'live_udp' && data.udp) {
    const latest = Math.max(
      data.latest && Number.isFinite(data.latest.rx && data.latest.rx.t) ? data.latest.rx.t : -Infinity,
      data.latest && Number.isFinite(data.latest.tx && data.latest.tx.t) ? data.latest.tx.t : -Infinity);
    if (Number.isFinite(latest) && Number.isFinite(data.udp.age)) return latest + data.udp.age;
  }
  return data ? data.now : serverNow;
}

function rangeEnd() {
  if (paused) return pausedNow;
  return snapshotNow(lastData) + (lastData && lastData.mode === 'replay' ? 0 : (performance.now() - lastPoll) / 1000);
}

function activeViewWindow(end) {
  if (customXRange) return customXRange;
  return { start: end - windowSec, end: end };
}

function binarySearchGe(list, t) {
  let lo = 0, hi = list.length;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (list[mid].t < t) lo = mid + 1;
    else hi = mid;
  }
  return lo;
}

function sliceRange(list, start, end) {
  if (!list.length) return [];
  const i0 = Math.max(0, binarySearchGe(list, start) - 1);
  const i1 = Math.min(list.length, binarySearchGe(list, end + 1e-9) + 1);
  if (i1 <= i0) return [];
  const out = [];
  for (let i = i0; i < i1; i++) {
    const f = list[i];
    if (cutoff !== null && f.t <= cutoff) continue;
    out.push(f);
  }
  return out;
}

function createCharts() {
  const host = $('charts');
  for (const chart of CHARTS) {
    const box = document.createElement('section');
    box.className = 'chart';
    box.innerHTML = '<div class="chart-head"><div><h3 style="display:inline"></h3>' +
      '<span class="chart-meta"></span></div><span class="legend">' +
      '<i class="swatch tx"></i>实际下发 <i class="swatch rx"></i>实际回传</span></div><canvas></canvas>';
    box.querySelector('h3').textContent = chart.title;
    host.appendChild(box);
    chart.el = box;
    chart.meta = box.querySelector('.chart-meta');
    chart.canvas = box.querySelector('canvas');
    chart.ctx = chart.canvas.getContext('2d');
    bindChartInteraction(chart);
  }
}

function makePoints(source, key) {
  const scale = unitSpec().scale;
  const out = [];
  for (const frame of source) {
    const raw = frame[key];
    if (!Number.isFinite(raw)) continue;
    out.push({ t: frame.t, v: raw * scale, mode: frame.mode });
  }
  return out;
}

function makeErrorPoints(txSource, rxSource, key) {
  const scale = unitSpec().scale;
  const isYaw = key === 'yaw';
  const out = [];
  let ti = 0;
  for (const r of rxSource) {
    while (ti + 1 < txSource.length && txSource[ti + 1].t <= r.t) ti++;
    const cmd = txSource[ti];
    if (!cmd || cmd.t > r.t || r.t - cmd.t > 0.05) continue;
    if (!Number.isFinite(cmd[key]) || !Number.isFinite(r[key])) continue;
    const diff = wrapAngleValue((cmd[key] - r[key]) * scale, isYaw);
    out.push({ t: r.t, v: diff, mode: cmd.mode });
  }
  return out;
}

/* 逐像素 min/max 包络只用于绘制；数据/统计仍是原始样本。 */
function envelope(points, left, right, xOf) {
  if (points.length < 4 || right - left < 8) return points;
  const buckets = new Map();
  for (const p of points) {
    const bucket = Math.floor(xOf(p.t));
    const item = buckets.get(bucket);
    if (!item) {
      buckets.set(bucket, { first: p, last: p, min: p, max: p });
      continue;
    }
    item.last = p;
    if (p.v < item.min.v) item.min = p;
    if (p.v > item.max.v) item.max = p;
  }
  const result = [];
  const keys = Array.from(buckets.keys()).sort((a, b) => a - b);
  for (const key of keys) {
    const item = buckets.get(key);
    const chosen = [item.first, item.min, item.max, item.last];
    for (const p of chosen) {
      if (!result.length || result[result.length - 1] !== p) result.push(p);
    }
  }
  return result;
}

function findPriorPoint(points, targetT, maxAge = 0.1) {
  if (!points.length) return null;
  let lo = 0, hi = points.length;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (points[mid].t <= targetT) lo = mid + 1;
    else hi = mid;
  }
  const p = points[lo - 1];
  return p && (targetT - p.t) <= maxAge ? p : null;
}

function findNearestPoint(points, targetT, maxDist = 0.05) {
  if (!points.length) return null;
  let lo = 0, hi = points.length;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (points[mid].t < targetT) lo = mid + 1;
    else hi = mid;
  }
  let best = null;
  let bestDist = Infinity;
  if (lo < points.length) {
    const d = Math.abs(points[lo].t - targetT);
    if (d < bestDist) { bestDist = d; best = points[lo]; }
  }
  if (lo > 0) {
    const d = Math.abs(points[lo - 1].t - targetT);
    if (d < bestDist) { bestDist = d; best = points[lo - 1]; }
  }
  return best && bestDist <= maxDist ? best : null;
}

function drawChart(chart, end) {
  const canvas = chart.canvas;
  if (!canvas) return;
  const rect = canvas.parentElement.getBoundingClientRect();
  const txSourceAll = paused && pausedTx ? pausedTx : txFrames;
  const rxSourceAll = paused && pausedRx ? pausedRx : rxFrames;
  const win = activeViewWindow(end);
  const start = win.start;
  const winEnd = win.end;
  const spanSec = Math.max(1e-4, winEnd - start);
  const txSlice = sliceRange(txSourceAll, start, winEnd);
  const rxSlice = sliceRange(rxSourceAll, start, winEnd);
  const tx = errorMode ? [] : makePoints(txSlice, chart.key);
  const rx = errorMode ? makeErrorPoints(txSlice, rxSlice, chart.key) : makePoints(rxSlice, chart.key);

  const ratio = window.devicePixelRatio || 1;
  const w = Math.max(1, Math.floor(rect.width));
  const h = Math.max(1, Math.floor(canvas.clientHeight || 275));
  if (canvas.width !== Math.round(w * ratio) || canvas.height !== Math.round(h * ratio)) {
    canvas.width = Math.round(w * ratio);
    canvas.height = Math.round(h * ratio);
  }
  const ctx = chart.ctx;
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  ctx.clearRect(0, 0, w, h);

  const left = 74, right = w - 16, top = 14, bottom = h - 26;
  if (right <= left || bottom <= top) return;

  if (!tx.length && !rx.length) {
    chart.lastBounds = { left, right, top, bottom, start, winEnd, lo: -1, hi: 1 };
    ctx.strokeStyle = '#1b2738';
    ctx.strokeRect(left, top, right - left, bottom - top);
    ctx.fillStyle = '#8294ac';
    ctx.font = '12px Consolas, monospace';
    ctx.textAlign = 'center';
    ctx.fillText('等待数据', (left + right) / 2, (top + bottom) / 2);
    return;
  }

  let lo = Infinity, hi = -Infinity;
  if (chart.customY) {
    lo = chart.customY.lo;
    hi = chart.customY.hi;
  } else if (lockY && chart.lastBounds) {
    lo = chart.lastBounds.lo;
    hi = chart.lastBounds.hi;
  } else {
    for (const p of tx) { if (p.v < lo) lo = p.v; if (p.v > hi) hi = p.v; }
    for (const p of rx) { if (p.v < lo) lo = p.v; if (p.v > hi) hi = p.v; }
    if (!Number.isFinite(lo)) { lo = -1; hi = 1; }
    const minPad = unitSpec().scale * 0.0005; // ~0.028° / ~0.5 mrad，支持 0.01° 精细分辨率
    const pad = Math.max((hi - lo) * 0.12, minPad);
    lo -= pad; hi += pad;
    if (errorMode) {
      lo = Math.min(lo, -minPad);
      hi = Math.max(hi, minPad);
    }
  }
  if (hi <= lo) { lo -= 0.02; hi += 0.02; }
  chart.lastBounds = { left, right, top, bottom, start, winEnd, lo, hi };

  const x = t => left + (t - start) / spanSec * (right - left);
  const y = v => bottom - (v - lo) / (hi - lo) * (bottom - top);
  const spec = unitSpec();

  /* PlotJuggler 风格：高密度 1-2-5 主刻度 + 5 等分细网格（支持 0.01° 与 0.1s 分辨） */
  const yStep = niceStep(hi - lo, 9);
  const yMinor = yStep / 5;
  const yDigits = Math.max(spec.symbol === '°' ? 2 : spec.readDigits - 1, decimalsForStep(yStep));
  const yStartMinor = Math.ceil(lo / yMinor) * yMinor;

  ctx.lineWidth = 1;
  ctx.strokeStyle = '#172233';
  ctx.beginPath();
  for (let v = yStartMinor; v <= hi + yMinor * 1e-6; v += yMinor) {
    const yy = y(v);
    if (yy >= top && yy <= bottom) { ctx.moveTo(left, yy); ctx.lineTo(right, yy); }
  }
  const xStep = niceStep(spanSec, 10);
  const xMinor = xStep / 5;
  const xStartMinor = Math.ceil(start / xMinor) * xMinor;
  for (let t = xStartMinor; t <= winEnd + xMinor * 1e-6; t += xMinor) {
    const xx = x(t);
    if (xx >= left && xx <= right) { ctx.moveTo(xx, top); ctx.lineTo(xx, bottom); }
  }
  ctx.stroke();

  /* 主网格线与精准刻度文字 */
  ctx.font = '10.5px Consolas, monospace';
  const yStartMajor = Math.ceil(lo / yStep) * yStep;
  for (let v = yStartMajor; v <= hi + yStep * 1e-6; v += yStep) {
    const yy = y(v);
    if (yy < top - 1 || yy > bottom + 1) continue;
    const isZero = Math.abs(v) < yStep * 1e-6;
    ctx.strokeStyle = isZero ? '#364d6d' : '#25354c';
    ctx.beginPath(); ctx.moveTo(left, yy); ctx.lineTo(right, yy); ctx.stroke();
    ctx.fillStyle = '#8fa6c4';
    ctx.textAlign = 'right';
    const labelVal = Math.abs(v) < 1e-12 ? 0 : v;
    ctx.fillText(labelVal.toFixed(yDigits) + (spec.symbol === '°' ? '°' : ''), left - 7, yy + 3.5);
  }
  if (spec.symbol !== '°') {
    ctx.fillStyle = '#6f87a6';
    ctx.textAlign = 'left';
    ctx.fillText(spec.symbol, 8, top + 9);
  }

  const xDigits = Math.max(xStep < 1 ? 1 : 0, decimalsForStep(xStep));
  const xStartMajor = Math.ceil(start / xStep) * xStep;
  for (let t = xStartMajor; t <= winEnd + xStep * 1e-6; t += xStep) {
    const xx = x(t);
    if (xx < left - 1 || xx > right + 1) continue;
    ctx.strokeStyle = '#223146';
    ctx.beginPath(); ctx.moveTo(xx, top); ctx.lineTo(xx, bottom); ctx.stroke();
    ctx.fillStyle = '#8fa6c4';
    ctx.textAlign = 'center';
    ctx.fillText(t.toFixed(xDigits) + 's', xx, bottom + 16);
  }

  /* 绘图区边框 */
  ctx.strokeStyle = '#2b3d57';
  ctx.strokeRect(left, top, right - left, bottom - top);

  /* 波形绘制 */
  ctx.save();
  ctx.beginPath(); ctx.rect(left, top, right - left, bottom - top); ctx.clip();
  const halfWrap = spec.half;
  const drawSeries = (points, color, step) => {
    if (!points.length) return;
    const list = detailMode ? points : envelope(points, left, right, x);
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    let prev = null;
    for (const p of list) {
      const xx = x(p.t), yy = y(p.v);
      const jumpWrap = prev && Math.abs(p.v - prev.v) > halfWrap;
      if (!prev || p.t - prev.t > .1 || jumpWrap) {
        ctx.moveTo(xx, yy);
      } else if (step) {
        ctx.lineTo(xx, y(prev.v));
        ctx.lineTo(xx, yy);
      } else {
        ctx.lineTo(xx, yy);
      }
      prev = p;
    }
    ctx.stroke();
    if (detailMode && list.length <= 4000) {
      ctx.fillStyle = color;
      for (const p of list) { ctx.beginPath(); ctx.arc(x(p.t), y(p.v), 1.8, 0, Math.PI * 2); ctx.fill(); }
    }
  };
  drawSeries(tx, TX_COLOR, true);
  drawSeries(rx, RX_COLOR, false);

  /* 联动十字光标 + 框选放大矩形 */
  if (hoverState && hoverState.t >= start && hoverState.t <= winEnd) {
    const cx = x(hoverState.t);
    ctx.strokeStyle = 'rgba(220, 232, 248, 0.55)';
    ctx.lineWidth = 1;
    ctx.setLineDash([4, 3]);
    ctx.beginPath();
    ctx.moveTo(cx, top);
    ctx.lineTo(cx, bottom);
    if (hoverState.key === chart.key && Number.isFinite(hoverState.yVal)) {
      const cy = y(hoverState.yVal);
      if (cy >= top && cy <= bottom) {
        ctx.moveTo(left, cy);
        ctx.lineTo(right, cy);
      }
    }
    ctx.stroke();
    ctx.setLineDash([]);
    if (hoverState.key === chart.key && Number.isFinite(hoverState.yVal)) {
      const cy = y(hoverState.yVal);
      if (cy >= top && cy <= bottom) {
        ctx.strokeStyle = '#ffffff';
        ctx.lineWidth = 1.2;
        ctx.beginPath();
        ctx.moveTo(cx - 6, cy); ctx.lineTo(cx + 6, cy);
        ctx.moveTo(cx, cy - 6); ctx.lineTo(cx, cy + 6);
        ctx.stroke();
      }
    }
  }
  if (dragBox && dragBox.key === chart.key) {
    const bx = Math.min(dragBox.x0, dragBox.x1);
    const by = Math.min(dragBox.y0, dragBox.y1);
    const bw = Math.abs(dragBox.x1 - dragBox.x0);
    const bh = Math.abs(dragBox.y1 - dragBox.y0);
    ctx.fillStyle = 'rgba(97, 183, 255, 0.14)';
    ctx.fillRect(bx, by, bw, bh);
    ctx.strokeStyle = '#61b7ff';
    ctx.lineWidth = 1;
    ctx.strokeRect(bx, by, bw, bh);
  }
  ctx.restore();

  if (chart.meta) {
    const yMinorDigits = Math.max(yDigits, decimalsForStep(yMinor));
    const xMinorDigits = Math.max(xDigits, decimalsForStep(xMinor));
    const modeTag = errorMode ? ' [TX−RX 偏差]' : '';
    chart.meta.textContent =
      `量程 [${lo.toFixed(yDigits)}, ${hi.toFixed(yDigits)}] ${spec.symbol} · 纵主/细 ${yStep.toFixed(yDigits)}/${yMinor.toFixed(yMinorDigits)}${spec.symbol} · 横主/细 ${xStep.toFixed(xDigits)}/${xMinor.toFixed(xMinorDigits)}s${modeTag}`;
  }
}

function updateCrosshairReadout() {
  const bar = $('crosshair-bar');
  if (!bar) return;
  if (!hoverState) {
    bar.textContent = '十字光标：悬停图表查看精确时刻 TX / RX / 误差 · 左键拖框放大微调细节';
    return;
  }
  const spec = unitSpec();
  const scale = spec.scale;
  const digits = spec.readDigits;
  const uSuffix = spec.symbol === '°' ? '°' : ' ' + spec.symbol;
  const txSource = paused && pausedTx ? pausedTx : txFrames;
  const rxSource = paused && pausedRx ? pausedRx : rxFrames;
  const tCur = hoverState.t;
  const parts = [`t = ${tCur.toFixed(4)} s`, `${hoverState.key.toUpperCase()} 指针 = ${hoverState.yVal.toFixed(digits)}${uSuffix}`];
  for (const axis of ['yaw', 'pitch']) {
    const txP = findPriorPoint(txSource, tCur, 0.1);
    const rxP = findNearestPoint(rxSource, tCur, 0.05);
    const txV = txP && Number.isFinite(txP[axis]) ? txP[axis] * scale : NaN;
    const rxV = rxP && Number.isFinite(rxP[axis]) ? rxP[axis] * scale : NaN;
    const errV = Number.isFinite(txV) && Number.isFinite(rxV) ? wrapAngleValue(txV - rxV, axis === 'yaw') : NaN;
    const errTxt = Number.isFinite(errV) ? (errV >= 0 ? '+' : '') + errV.toFixed(digits) + uSuffix : '—';
    parts.push(`${axis.toUpperCase()} TX:${fmt(txV, digits)} RX:${fmt(rxV, digits)} 误差:${errTxt}`);
  }
  bar.textContent = parts.join('  |  ');
}

function bindChartInteraction(chart) {
  const canvas = chart.canvas;
  const toLocal = event => {
    const rect = canvas.getBoundingClientRect();
    return { x: event.clientX - rect.left, y: event.clientY - rect.top, rect };
  };
  const pointToData = (bounds, px, py) => {
    const t = bounds.start + (px - bounds.left) / (bounds.right - bounds.left) * (bounds.winEnd - bounds.start);
    const yVal = bounds.hi - (py - bounds.top) / (bounds.bottom - bounds.top) * (bounds.hi - bounds.lo);
    return { t, yVal };
  };
  canvas.addEventListener('mousedown', event => {
    if (event.button !== 0 || !chart.lastBounds) return;
    const pos = toLocal(event);
    const b = chart.lastBounds;
    if (pos.x < b.left || pos.x > b.right || pos.y < b.top || pos.y > b.bottom) return;
    dragBox = { key: chart.key, x0: pos.x, y0: pos.y, x1: pos.x, y1: pos.y };
  });
  canvas.addEventListener('mousemove', event => {
    const b = chart.lastBounds;
    if (!b) return;
    const pos = toLocal(event);
    if (dragBox && dragBox.key === chart.key) {
      dragBox.x1 = Math.max(b.left, Math.min(b.right, pos.x));
      dragBox.y1 = Math.max(b.top, Math.min(b.bottom, pos.y));
    }
    if (pos.x >= b.left && pos.x <= b.right && pos.y >= b.top && pos.y <= b.bottom) {
      const data = pointToData(b, pos.x, pos.y);
      hoverState = { key: chart.key, t: data.t, yVal: data.yVal };
      updateCrosshairReadout();
    } else {
      hoverState = null;
      updateCrosshairReadout();
    }
    requestDraw();
  });
  canvas.addEventListener('mouseleave', () => {
    if (hoverState && hoverState.key === chart.key) {
      hoverState = null;
      updateCrosshairReadout();
      requestDraw();
    }
  });
  window.addEventListener('mouseup', () => {
    if (!dragBox || dragBox.key !== chart.key) return;
    const box = dragBox;
    dragBox = null;
    const b = chart.lastBounds;
    if (!b) return;
    const dx = Math.abs(box.x1 - box.x0);
    const dy = Math.abs(box.y1 - box.y0);
    if (dx >= 12 && dy >= 10) {
      const p0 = pointToData(b, Math.min(box.x0, box.x1), Math.max(box.y0, box.y1));
      const p1 = pointToData(b, Math.max(box.x0, box.x1), Math.min(box.y0, box.y1));
      if (!paused) setPaused(true);
      customXRange = { start: p0.t, end: Math.max(p0.t + 1e-4, p1.t) };
      chart.customY = { lo: p0.yVal, hi: Math.max(p0.yVal + 1e-5, p1.yVal) };
    }
    requestDraw();
  });
  canvas.addEventListener('wheel', event => {
    const b = chart.lastBounds;
    if (!b) return;
    event.preventDefault();
    const pos = toLocal(event);
    const factor = event.deltaY > 0 ? 1.25 : 0.8;
    const anchor = pointToData(b, Math.max(b.left, Math.min(b.right, pos.x)), Math.max(b.top, Math.min(b.bottom, pos.y)));
    if (!paused) setPaused(true);
    if (event.shiftKey) {
      const lo = b.lo, hi = b.hi;
      const newLo = anchor.yVal - (anchor.yVal - lo) * factor;
      const newHi = anchor.yVal + (hi - anchor.yVal) * factor;
      chart.customY = { lo: newLo, hi: newHi };
    } else {
      const start = b.start, winEnd = b.winEnd;
      const newStart = anchor.t - (anchor.t - start) * factor;
      const newEnd = anchor.t + (winEnd - anchor.t) * factor;
      if (newEnd - newStart >= 0.005 && newEnd - newStart <= 120) {
        customXRange = { start: newStart, end: newEnd };
      }
    }
    requestDraw();
  }, { passive: false });
  canvas.addEventListener('dblclick', () => {
    resetZoom();
  });
}

function resetZoom() {
  customXRange = null;
  for (const chart of CHARTS) chart.customY = null;
  if (paused) setPaused(false);
  requestDraw();
}

function computeWindowRmse(end) {
  const txSource = paused && pausedTx ? pausedTx : txFrames;
  const rxSource = paused && pausedRx ? pausedRx : rxFrames;
  const win = activeViewWindow(end);
  const txSlice = sliceRange(txSource, win.start, win.end);
  const rxSlice = sliceRange(rxSource, win.start, win.end);
  if (!txSlice.length || !rxSlice.length) return null;
  let ti = 0, yawSq = 0, pitchSq = 0, count = 0;
  const scale = unitSpec().scale;
  for (const r of rxSlice) {
    while (ti + 1 < txSlice.length && txSlice[ti + 1].t <= r.t) ti++;
    const cmd = txSlice[ti];
    if (!cmd || cmd.t > r.t || r.t - cmd.t > 0.05 || (cmd.mode !== 1 && cmd.mode !== 2)) continue;
    if (!Number.isFinite(cmd.yaw) || !Number.isFinite(r.yaw) || !Number.isFinite(cmd.pitch) || !Number.isFinite(r.pitch)) continue;
    const dy = wrapAngleValue((cmd.yaw - r.yaw) * scale, true);
    const dp = (cmd.pitch - r.pitch) * scale;
    yawSq += dy * dy;
    pitchSq += dp * dp;
    count++;
  }
  if (!count) return null;
  return { yawRmse: Math.sqrt(yawSq / count), pitchRmse: Math.sqrt(pitchSq / count), samples: count };
}

function drawAll() {
  if (!CHARTS[0] || !CHARTS[0].canvas) return;
  if (document.hidden) return;
  const end = rangeEnd();
  for (const chart of CHARTS) drawChart(chart, end);
  drawCount++;
  const now = performance.now();
  if (now - drawWindowStart >= 1000) {
    drawFps = drawCount * 1000 / (now - drawWindowStart);
    drawCount = 0; drawWindowStart = now;
  }
  updateUi(end, now);
}

function updateUi(end, now) {
  if (now - lastUiAt < 100) return;
  lastUiAt = now;
  const data = lastData;
  const spec = unitSpec();
  const latestTx = data && data.latest && data.latest.tx;
  const latestRx = data && data.latest && data.latest.rx;
  const txYaw = latestTx && latestTx.values ? convertAngle(latestTx.values.yaw) : NaN;
  const txPitch = latestTx && latestTx.values ? convertAngle(latestTx.values.pitch) : NaN;
  const rxYaw = latestRx && latestRx.values ? convertAngle(latestRx.values.yaw) : NaN;
  const rxPitch = latestRx && latestRx.values ? convertAngle(latestRx.values.pitch) : NaN;
  setText('tx-yaw', txtUnit(txYaw));
  setText('tx-pitch', txtUnit(txPitch));
  setText('rx-yaw', txtUnit(rxYaw));
  setText('rx-pitch', txtUnit(rxPitch));
  setText('err-yaw', Number.isFinite(txYaw) && Number.isFinite(rxYaw)
    ? fmt(wrapAngleValue(txYaw - rxYaw, true), spec.readDigits) + (spec.symbol === '°' ? '°' : ' ' + spec.symbol)
    : '—');
  setText('err-pitch', Number.isFinite(txPitch) && Number.isFinite(rxPitch)
    ? fmt(txPitch - rxPitch, spec.readDigits) + (spec.symbol === '°' ? '°' : ' ' + spec.symbol)
    : '—');

  const stats = computeWindowRmse(end);
  const modeVal = latestTx && latestTx.values ? latestTx.values.mode : null;
  const targetVal = latestTx && latestTx.values ? latestTx.values.target_id : null;
  const speedVal = latestRx && latestRx.values ? latestRx.values.bullet_speed : null;
  if (stats) {
    setText('yaw-value', `RMSE Yaw ${stats.yawRmse.toFixed(spec.readDigits)}${spec.symbol === '°' ? '°' : ' ' + spec.symbol} · Pitch ${stats.pitchRmse.toFixed(spec.readDigits)}${spec.symbol === '°' ? '°' : ' ' + spec.symbol}`);
  } else {
    setText('yaw-value', txtUnit(txYaw));
  }
  const metaParts = [];
  if (modeVal !== null && modeVal !== undefined) metaParts.push('mode=' + modeVal);
  if (targetVal !== null && targetVal !== undefined) metaParts.push('目标=' + targetVal);
  if (Number.isFinite(speedVal) && speedVal > 0) metaParts.push('弹速=' + speedVal.toFixed(1) + 'm/s');
  setText('pitch-value', metaParts.length ? metaParts.join(' · ') : txtUnit(txPitch));

  setText('draw-fps', drawFps.toFixed(0));
  const udp = (data && data.udp) || {};
  setText('vision-fps', Number.isFinite(udp.fps) ? udp.fps.toFixed(1) : '—');
  setText('retained', String((data && data.retained) || (txFrames.length + rxFrames.length)));
  setText('udp-missing', String(udp.missing || 0));
  setText('udp-late', String(udp.late || 0));
  setText('udp-invalid', String(udp.invalid || 0));

  const win = activeViewWindow(end);
  setText('view-range', `${win.start.toFixed(2)}~${win.end.toFixed(2)}s (${(win.end - win.start).toFixed(2)}s)`);

  let modeText = '—';
  let statusText = '等待数据';
  let sourceText = '';
  if (data) {
    if (data.mode === 'live_udp') {
      modeText = 'UDP 二进制';
      statusText = udp.age !== null && udp.age !== undefined && udp.age > 2 ? 'UDP 已中断' : 'UDP 实时接收中';
      sourceText = udp.peer ? '· UDP ' + udp.peer : '· UDP';
    } else if (data.mode === 'demo') {
      modeText = '演示数据'; statusText = '演示运行中'; sourceText = '· 演示数据';
    } else if (data.mode === 'replay') {
      modeText = '离线回放';
      statusText = data.replay && data.replay.playing ? '回放中' : '回放已暂停';
      sourceText = data.source ? '· ' + data.source : '';
    } else {
      modeText = data.mode || '—';
      statusText = data.retained ? '数据接收中' : '等待通信数据';
      sourceText = data.source ? '· ' + data.source : '';
    }
  }
  setText('status', statusText);
  setText('source', sourceText);
  setText('source-mode', modeText);
  setText('tx-rate', String(Math.round((data && data.rate && data.rate.tx) || 0)));
  setText('rx-rate', String(Math.round((data && data.rate && data.rate.rx) || 0)));
  const dot = $('status-dot');
  if (dot) dot.className = data && data.mode === 'live_udp' ? (udp.age !== null && udp.age > 2 ? 'bad' : 'good') : '';
  try { if (window.ServalNative && window.ServalNative.onSnapshot) window.ServalNative.onSnapshot(data); } catch (error) { /* ignore */ }
}

function requestDraw() {
  if (drawQueued || document.hidden) return;
  drawQueued = true;
  const raf = window.requestAnimationFrame || (cb => setTimeout(cb, 16));
  raf(flushFrame);
}

function flushFrame() {
  drawQueued = false;
  drawAll();
}

function normalizeFrame(item, isLite) {
  if (isLite || Array.isArray(item)) {
    return {
      seq: item[0],
      t: item[1],
      direction: item[2] === 0 ? 'tx' : 'rx',
      mode: item[3],
      yaw: item[4],
      pitch: item[5]
    };
  }
  const vals = item.values || {};
  return {
    seq: item.seq,
    t: item.t,
    direction: item.direction,
    mode: vals.mode,
    yaw: vals.yaw,
    pitch: vals.pitch
  };
}

function appendSorted(target, incoming) {
  if (!incoming.length) return;
  let ordered = target.length === 0 || target[target.length - 1].t <= incoming[0].t;
  if (ordered) {
    for (let i = 1; i < incoming.length; i++) {
      if (incoming[i].t < incoming[i - 1].t) { ordered = false; break; }
    }
  }
  for (const item of incoming) target.push(item);
  if (!ordered) target.sort((a, b) => a.t - b.t || a.seq - b.seq);
}

function trimRing(target, maxPerDir, limitT) {
  if (target.length > maxPerDir) {
    target.splice(0, target.length - maxPerDir);
  }
  if (target.length && target[0].t < limitT) {
    const idx = binarySearchGe(target, limitT);
    if (idx > 0) target.splice(0, idx);
  }
}

function applyData(data) {
  if (epoch !== data.epoch) {
    txFrames = [];
    rxFrames = [];
    epoch = data.epoch;
    lastAppliedSeq = 0;
    cursor = 0;
    cutoff = null;
    customXRange = null;
    for (const chart of CHARTS) chart.customY = null;
    paused = false;
    pausedTx = pausedRx = null;
    updatePauseButton();
  }
  if (Number.isFinite(data.capacity)) capacity = Math.max(10000, Math.min(500000, data.capacity));
  const isLite = !!data.lite;
  const incoming = data.frames || [];
  const newTx = [];
  const newRx = [];
  for (let i = 0; i < incoming.length; i++) {
    const raw = incoming[i];
    const seq = isLite || Array.isArray(raw) ? raw[0] : raw.seq;
    if (seq <= lastAppliedSeq) continue;
    const norm = normalizeFrame(raw, isLite);
    if (norm.direction === 'tx') newTx.push(norm);
    else newRx.push(norm);
  }
  cursor = data.cursor;
  serverNow = data.now;
  lastPoll = performance.now();
  lastData = data;
  if (newTx.length || newRx.length) {
    appendSorted(txFrames, newTx);
    appendSorted(rxFrames, newRx);
    const maxPerDir = Math.max(5000, capacity);
    const limitT = snapshotNow(data) - 130;
    trimRing(txFrames, maxPerDir, limitT);
    trimRing(rxFrames, maxPerDir, limitT);
  }
  lastAppliedSeq = data.cursor;
  requestDraw();
}

async function poll() {
  if (streamConnected) return;
  try {
    const response = await fetch('/api/data?lite=1&since=' + cursor, { signal: timeoutSignal(4000) });
    if (!response.ok) throw new Error('HTTP ' + response.status);
    const data = await response.json();
    if (!streamConnected) applyData(data);
  } catch (error) {
    setText('status', '监听服务未连接');
    setText('source', '请确认 monitor.py 正在运行');
  }
  if (!streamConnected) pollTimer = setTimeout(poll, 100);
}

function startPoll() {
  if (pollTimer || streamConnected) return;
  setText('transport', 'HTTP 轮询（回退）');
  pollTimer = setTimeout(poll, 50);
}

function startStream() {
  if (typeof EventSource === 'undefined') { startPoll(); return; }
  if (stream) return;
  setText('transport', 'SSE 紧凑推送');
  try {
    stream = new EventSource('/api/stream?lite=1&since=' + encodeURIComponent(cursor));
  } catch (error) {
    stream = null;
    startPoll();
    return;
  }
  const onSnapshot = event => {
    if (!event || typeof event.data !== 'string') return;
    if (!streamConnected) { streamConnected = true; setText('transport', 'SSE 紧凑推送'); }
    pushEvents++;
    lastPushAt = performance.now();
    let data = null;
    try { data = JSON.parse(event.data); } catch (error) { return; }
    applyData(data);
  };
  stream.onmessage = onSnapshot;
  stream.addEventListener('data', onSnapshot);
  stream.onerror = () => {
    if (stream) { stream.close(); stream = null; }
    streamConnected = false;
    startPoll();
    if (!retryTimer) {
      retryTimer = setTimeout(() => {
        retryTimer = null;
        if (pollTimer) { clearTimeout(pollTimer); pollTimer = null; }
        startStream();
      }, 2000);
    }
  };
}

async function loadInitial() {
  try {
    const response = await fetch('/api/data?lite=1&since=0', { signal: timeoutSignal(8000) });
    if (!response.ok) throw new Error('HTTP ' + response.status);
    applyData(await response.json());
  } catch (error) {
    setText('status', '监听服务未连接');
    setText('source', '请确认 monitor.py 正在运行');
  }
  startStream();
}

function updatePauseButton() {
  const button = $('pause');
  if (!button) return;
  button.textContent = paused ? '继续' : '暂停';
  button.classList.toggle('active', paused);
}

function setPaused(nextPaused) {
  paused = !!nextPaused;
  if (paused) {
    pausedTx = txFrames.slice();
    pausedRx = rxFrames.slice();
    pausedNow = rangeEnd();
  } else {
    pausedTx = pausedRx = null;
  }
  updatePauseButton();
}

function applyUnitChange(nextUnit) {
  if (!UNITS[nextUnit]) return;
  unitKey = nextUnit;
  const spec = unitSpec();
  setText('unit-label', spec.symbol);
  document.querySelectorAll('.unit-tag').forEach(el => { el.textContent = spec.symbol; });
  for (const chart of CHARTS) chart.customY = null;
  try { localStorage.setItem(UNIT_KEY, unitKey); } catch (error) { /* ignore */ }
  updateCrosshairReadout();
  lastUiAt = 0;
  requestDraw();
}

$('window').addEventListener('change', event => {
  windowSec = Number(event.target.value) || 10;
  customXRange = null;
  try { localStorage.setItem(WINDOW_KEY, String(windowSec)); } catch (error) { /* ignore */ }
  requestDraw();
});
if ($('unit-select')) {
  $('unit-select').addEventListener('change', event => {
    applyUnitChange(event.target.value);
  });
}
if ($('error-mode')) {
  $('error-mode').addEventListener('change', event => {
    errorMode = !!event.target.checked;
    for (const chart of CHARTS) chart.customY = null;
    requestDraw();
  });
}
if ($('lock-y')) {
  $('lock-y').addEventListener('change', event => {
    lockY = !!event.target.checked;
    if (!lockY) { for (const chart of CHARTS) chart.customY = null; }
    requestDraw();
  });
}
if ($('reset-view')) {
  $('reset-view').addEventListener('click', resetZoom);
}
$('detail-mode').addEventListener('change', event => {
  detailMode = !!event.target.checked;
  requestDraw();
});
$('pause').addEventListener('click', () => {
  setPaused(!paused);
  requestDraw();
});
$('clear').addEventListener('click', () => {
  cutoff = rangeEnd();
  txFrames = [];
  rxFrames = [];
  if (pausedTx) pausedTx = [];
  if (pausedRx) pausedRx = [];
  requestDraw();
});
window.addEventListener('pagehide', () => { if (stream) stream.close(); });
window.addEventListener('resize', () => requestDraw());

window.ServalDebug = () => ({
  frames: txFrames.length + rxFrames.length,
  cursor: cursor,
  serverNow: serverNow,
  displayNow: rangeEnd(),
  transport: streamConnected ? 'sse' : (pollTimer ? 'poll' : 'idle'),
  mode: lastData ? lastData.mode : null,
  epoch: epoch,
  retained: lastData ? lastData.retained : (txFrames.length + rxFrames.length),
  latestT: lastData && lastData.latest
    ? Math.max((lastData.latest.tx && lastData.latest.tx.t) || -Infinity,
               (lastData.latest.rx && lastData.latest.rx.t) || -Infinity)
    : null,
  udp: lastData ? lastData.udp : null,
  drawFps: drawFps,
  pushEvents: pushEvents,
  detailMode: detailMode,
  paused: paused,
  unit: unitKey,
  charts: CHARTS.length,
  nativeToolsVisible: !!($('native-tools') && !$('native-tools').hidden),
  status: ($('status') && $('status').textContent) || ''
});

createCharts();
try {
  const saved = Number(localStorage.getItem(WINDOW_KEY));
  if (Number.isFinite(saved) && saved > 0) {
    windowSec = saved;
    $('window').value = String(saved);
    if (!document.querySelector('#window option[value="' + saved + '"]')) windowSec = 1;
  }
  const savedUnit = localStorage.getItem(UNIT_KEY);
  if (savedUnit && UNITS[savedUnit] && $('unit-select')) {
    $('unit-select').value = savedUnit;
    applyUnitChange(savedUnit);
  }
} catch (error) { /* ignore */ }
loadInitial();
