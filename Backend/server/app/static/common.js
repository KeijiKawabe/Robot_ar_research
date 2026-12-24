// 確認ページ (/real, /rviz) の共通部品: 上から見た図 (link_base 基準) と小道具
'use strict';

const $ = (id) => document.getElementById(id);
const SVG_NS = 'http://www.w3.org/2000/svg';
function svgEl(name, attrs = {}, parent) {
  const e = document.createElementNS(SVG_NS, name);
  for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, v);
  if (parent) parent.appendChild(e);
  return e;
}

function colorOf(id) {
  const named = { red: '#e5534b', green: '#46b06a', blue: '#4d8fe0', yellow: '#d9b63a', orange: '#e08a3c',
                  purple: '#9a6fe0', pink: '#e072b0', white: '#d8dce4', black: '#555c6a' };
  const low = String(id).toLowerCase();
  for (const [k, v] of Object.entries(named)) if (low.includes(k)) return v;
  let h = 0;
  for (const c of String(id)) h = (h * 31 + c.charCodeAt(0)) % 360;
  return `hsl(${h} 55% 55%)`;
}

function yawOf(q) {
  if (!q) return 0;
  const [x, y, z, w] = q;
  return Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
}

const fmt = (v, d = 3) => (v === null || v === undefined || Number.isNaN(v)) ? '-' : Number(v).toFixed(d);
const fmtPos = (p) => p ? `${fmt(p[0])}, ${fmt(p[1])}, ${fmt(p[2])}` : '-';

function setPill(el, text, cls) {
  el.textContent = text;
  el.className = 'pill' + (cls ? ' ' + cls : '');
}

// 上から見た図。ROS (x 前, y 左) を画面 (上が +x, 左が +y) に置く: 画面 X = -y, 画面 Y = -x。単位は m。
class TopView {
  constructor(svg) {
    this.svg = svg;
    svg.classList.add('map');
    svg.setAttribute('preserveAspectRatio', 'xMidYMid meet');
    this.grid = svgEl('g', {}, svg);
    this.layer = svgEl('g', {}, svg);
    this.base = { xmin: -0.25, xmax: 0.8, ymin: -0.55, ymax: 0.55 };
    this.bounds = null;
  }

  // 描き直しの最初に呼ぶ。points: 図に入れたい点 [[x, y], ...]
  begin(points = []) {
    const b = { ...this.base };
    for (const [x, y] of points) {
      if (!Number.isFinite(x) || !Number.isFinite(y)) continue;
      b.xmin = Math.min(b.xmin, x - 0.1); b.xmax = Math.max(b.xmax, x + 0.1);
      b.ymin = Math.min(b.ymin, y - 0.1); b.ymax = Math.max(b.ymax, y + 0.1);
    }
    const key = JSON.stringify(b);
    if (key !== this.bounds) {
      this.bounds = key;
      this.svg.setAttribute('viewBox', `${-b.ymax} ${-b.xmax} ${b.ymax - b.ymin} ${b.xmax - b.xmin}`);
      this._drawGrid(b);
    }
    this.layer.replaceChildren();
  }

  _drawGrid(b) {
    const g = this.grid;
    g.replaceChildren();
    const r = (v) => Math.round(v * 10) / 10;
    for (let x = Math.ceil(b.xmin * 10) / 10; x <= b.xmax + 1e-9; x += 0.1) {
      svgEl('line', { x1: -b.ymax, x2: -b.ymin, y1: -x, y2: -x, stroke: '#252a33', 'stroke-width': 0.001 }, g);
      svgEl('text', { x: -b.ymax + 0.01, y: -x - 0.006, 'font-size': 0.02, fill: '#5d6677' }, g)
        .textContent = `x=${r(x).toFixed(1)}`;
    }
    for (let y = Math.ceil(b.ymin * 10) / 10; y <= b.ymax + 1e-9; y += 0.1) {
      svgEl('line', { x1: -y, x2: -y, y1: -b.xmax, y2: -b.xmin, stroke: '#252a33', 'stroke-width': 0.001 }, g);
      svgEl('text', { x: -y + 0.006, y: -b.xmin - 0.01, 'font-size': 0.02, fill: '#5d6677' }, g)
        .textContent = `y=${r(y).toFixed(1)}`;
    }
    // ロボットの原点 (link_base) と軸
    svgEl('circle', { cx: 0, cy: 0, r: 0.063, fill: '#2a303b', stroke: '#4b5463', 'stroke-width': 0.002 }, g);
    svgEl('line', { x1: 0, y1: 0, x2: 0, y2: -0.12, stroke: '#e5534b', 'stroke-width': 0.005 }, g);
    svgEl('line', { x1: 0, y1: 0, x2: -0.12, y2: 0, stroke: '#46b06a', 'stroke-width': 0.005 }, g);
    svgEl('text', { x: 0.008, y: -0.125, 'font-size': 0.022, fill: '#e5534b' }, g).textContent = '+x';
    svgEl('text', { x: -0.165, y: -0.008, 'font-size': 0.022, fill: '#46b06a' }, g).textContent = '+y';
    svgEl('text', { x: 0, y: 0.09, 'font-size': 0.02, fill: '#8b93a3', 'text-anchor': 'middle' }, g)
      .textContent = 'link_base (0, 0)';
  }

  // 箱 (中心 position、size、向き)。style: {fill, stroke, dash, opacity, label}
  box(o, style = {}) {
    if (!o.position || !o.size) return;
    const [x, y] = o.position;
    const [sx, sy] = o.size;
    const deg = -90 - yawOf(o.orientation) * 180 / Math.PI;
    const g = svgEl('g', { transform: `translate(${-y} ${-x}) rotate(${deg})` }, this.layer);
    const rect = svgEl('rect', {
      x: -sx / 2, y: -sy / 2, width: sx, height: sy, rx: 0.003,
      fill: style.fill || 'none', 'fill-opacity': style.opacity ?? 0.8,
      stroke: style.stroke || '#fff', 'stroke-opacity': style.stroke ? 1 : 0.35,
      'stroke-width': style.strokeWidth || 0.0015,
    }, g);
    if (style.dash) rect.setAttribute('stroke-dasharray', style.dash);
    if (style.title) svgEl('title', {}, rect).textContent = style.title;
    if (style.label !== false) {
      const t = svgEl('text', { x: -y, y: -x - Math.max(sx, sy) / 2 - 0.012, 'font-size': 0.02,
                                fill: style.labelColor || '#e6e9ef', 'text-anchor': 'middle' }, this.layer);
      t.textContent = style.label || o.id;
    }
  }

  // 十字の印 (手先など)
  cross(pos, color, label) {
    const [x, y] = pos;
    const s = 0.02;
    svgEl('line', { x1: -y - s, x2: -y + s, y1: -x, y2: -x, stroke: color, 'stroke-width': 0.004 }, this.layer);
    svgEl('line', { x1: -y, x2: -y, y1: -x - s, y2: -x + s, stroke: color, 'stroke-width': 0.004 }, this.layer);
    svgEl('circle', { cx: -y, cy: -x, r: s * 0.7, fill: 'none', stroke: color, 'stroke-width': 0.003 }, this.layer);
    if (label) svgEl('text', { x: -y + s + 0.008, y: -x + 0.007, 'font-size': 0.02, fill: color }, this.layer)
      .textContent = label;
  }

  // カメラ (位置と、光軸を机に落とした向き)
  camera(pos, forward, label) {
    const [x, y] = pos;
    const n = Math.hypot(forward[0], forward[1]) || 1;
    const fx = forward[0] / n, fy = forward[1] / n, len = 0.12, half = 0.05;
    const tip = [x + fx * len, y + fy * len];
    const l = [tip[0] - fy * half, tip[1] + fx * half], r = [tip[0] + fy * half, tip[1] - fx * half];
    const p = (q) => `${-q[1]},${-q[0]}`;
    svgEl('polygon', { points: `${p([x, y])} ${p(l)} ${p(r)}`, fill: '#f0b429', 'fill-opacity': 0.18,
                       stroke: '#f0b429', 'stroke-width': 0.002 }, this.layer);
    svgEl('circle', { cx: -y, cy: -x, r: 0.012, fill: '#f0b429' }, this.layer);
    svgEl('text', { x: -y, y: -x + 0.035, 'font-size': 0.02, fill: '#f0b429', 'text-anchor': 'middle' }, this.layer)
      .textContent = label || 'カメラ';
  }
}

async function getJSON(url) {
  const res = await fetch(url, { cache: 'no-store' });
  if (!res.ok) throw new Error(`${url}: ${res.status}`);
  return res.json();
}

// 0.5 秒ごとに url を読んで render に渡す。失敗したら onError
function poll(url, render, onError, interval = 500) {
  let stopped = false;
  (async function loop() {
    while (!stopped) {
      try { render(await getJSON(url)); } catch (e) { onError(e); }
      await new Promise((r) => setTimeout(r, interval));
    }
  })();
  return () => { stopped = true; };
}
