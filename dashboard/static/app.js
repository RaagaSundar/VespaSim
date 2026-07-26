// Live top-down view of the swarm.
//
// Everything drawn here comes from the running controller. In particular the "ghost" markers
// are each agent's actual dead-reckoned belief about a neighbour it can no longer hear — the
// gap between a ghost and the true position is the swarm's information loss, drawn to scale.

const COLORS = {
  NOMINAL:    '#34d399',
  DEGRADED:   '#fbbf24',
  LOST_LINK:  '#f87171',
  SAFE_HOVER: '#94a3b8',
};
const CLASS = {
  NOMINAL: 'nominal', DEGRADED: 'degraded', LOST_LINK: 'lost', SAFE_HOVER: 'hover',
};
const LABEL = {
  NOMINAL: 'Nominal', DEGRADED: 'Degraded', LOST_LINK: 'Lost link', SAFE_HOVER: 'Safe hover',
};

const canvas = document.getElementById('view');
const ctx = canvas.getContext('2d');

let staticData = null;
let frame = null;
let view = { scale: 1, ox: 0, oy: 0 };
const overlays = { links: true, rings: true, ghosts: true };

// --- geometry --------------------------------------------------------------------------

function fitView() {
  if (!staticData) return;
  const pad = 90;
  let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
  const grow = (x, y) => {
    minX = Math.min(minX, x); maxX = Math.max(maxX, x);
    minY = Math.min(minY, y); maxY = Math.max(maxY, y);
  };
  (staticData.waypoints || []).forEach(([x, y]) => grow(x, y));
  (staticData.zones || []).forEach(z => {
    if (z.shape === 'circle') {
      grow(z.center[0] - z.radius_m, z.center[1] - z.radius_m);
      grow(z.center[0] + z.radius_m, z.center[1] + z.radius_m);
    } else {
      grow(z.bounds[0], z.bounds[1]); grow(z.bounds[2], z.bounds[3]);
    }
  });
  if (staticData.search_area) {
    grow(staticData.search_area[0], staticData.search_area[1]);
    grow(staticData.search_area[2], staticData.search_area[3]);
  }
  if (!isFinite(minX)) { minX = -100; minY = -100; maxX = 100; maxY = 100; }
  // Keep the swarm in frame even when stragglers wander outside the briefed route.
  if (frame) frame.agents.forEach(a => grow(a.x, a.y));

  const w = canvas.width / devicePixelRatio, h = canvas.height / devicePixelRatio;
  const scale = Math.min((w - pad * 2) / (maxX - minX || 1), (h - pad * 2) / (maxY - minY || 1));
  view.scale = scale;
  view.ox = w / 2 - ((minX + maxX) / 2) * scale;
  view.oy = h / 2 + ((minY + maxY) / 2) * scale;   // +y North => screen up
}

const sx = x => x * view.scale + view.ox;
const sy = y => -y * view.scale + view.oy;
const sr = r => r * view.scale;

function resize() {
  const dpr = window.devicePixelRatio || 1;
  canvas.width = canvas.clientWidth * dpr;
  canvas.height = canvas.clientHeight * dpr;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  fitView();
}
window.addEventListener('resize', resize);

// --- drawing ---------------------------------------------------------------------------

function draw() {
  const w = canvas.width / devicePixelRatio, h = canvas.height / devicePixelRatio;
  ctx.clearRect(0, 0, w, h);
  ctx.fillStyle = '#0b1017';
  ctx.fillRect(0, 0, w, h);
  if (!staticData || !frame) return;

  fitView();
  drawGrid(w, h);
  drawSearchArea();
  drawRoute();
  drawZones();
  if (overlays.links) drawLinks();
  if (overlays.rings) drawRings();
  if (overlays.ghosts) drawGhosts();
  drawLeader();
  drawAgents();
}

function drawGrid(w, h) {
  const step = 100 * view.scale;
  if (step < 14) return;
  ctx.strokeStyle = 'rgba(148,163,184,0.055)';
  ctx.lineWidth = 1;
  ctx.beginPath();
  for (let x = view.ox % step; x < w; x += step) { ctx.moveTo(x, 0); ctx.lineTo(x, h); }
  for (let y = view.oy % step; y < h; y += step) { ctx.moveTo(0, y); ctx.lineTo(w, y); }
  ctx.stroke();
}

function drawSearchArea() {
  const a = staticData.search_area;
  if (!a) return;
  ctx.strokeStyle = 'rgba(56,189,248,0.30)';
  ctx.setLineDash([6, 5]);
  ctx.lineWidth = 1.2;
  ctx.strokeRect(sx(a[0]), sy(a[3]), sr(a[2] - a[0]), sr(a[3] - a[1]));
  ctx.setLineDash([]);
}

function drawRoute() {
  const wps = staticData.waypoints || [];
  if (wps.length < 2) return;
  ctx.strokeStyle = 'rgba(148,163,184,0.28)';
  ctx.lineWidth = 1.4;
  ctx.setLineDash([7, 6]);
  ctx.beginPath();
  wps.forEach(([x, y], i) => i ? ctx.lineTo(sx(x), sy(y)) : ctx.moveTo(sx(x), sy(y)));
  if (staticData.loop) ctx.closePath();
  ctx.stroke();
  ctx.setLineDash([]);

  ctx.fillStyle = 'rgba(148,163,184,0.5)';
  wps.forEach(([x, y]) => {
    ctx.beginPath();
    ctx.arc(sx(x), sy(y), 2.5, 0, 7);
    ctx.fill();
  });
}

function drawZones() {
  (staticData.zones || []).forEach(z => {
    ctx.fillStyle = 'rgba(239,68,68,0.11)';
    ctx.strokeStyle = 'rgba(239,68,68,0.45)';
    ctx.lineWidth = 1.4;
    ctx.setLineDash(z.blocks_transit ? [] : [5, 4]);
    ctx.beginPath();
    if (z.shape === 'circle') {
      ctx.arc(sx(z.center[0]), sy(z.center[1]), sr(z.radius_m), 0, 7);
    } else {
      ctx.rect(sx(z.bounds[0]), sy(z.bounds[3]), sr(z.bounds[2] - z.bounds[0]),
               sr(z.bounds[3] - z.bounds[1]));
    }
    ctx.fill(); ctx.stroke();
    ctx.setLineDash([]);

    const cx = z.shape === 'circle' ? z.center[0] : (z.bounds[0] + z.bounds[2]) / 2;
    const cy = z.shape === 'circle' ? z.center[1] : (z.bounds[1] + z.bounds[3]) / 2;
    ctx.fillStyle = 'rgba(248,113,113,0.85)';
    ctx.font = '600 11px ui-sans-serif, system-ui';
    ctx.textAlign = 'center';
    ctx.fillText(z.id, sx(cx), sy(cy) - 5);
    ctx.fillStyle = 'rgba(248,113,113,0.5)';
    ctx.font = '10px ui-sans-serif, system-ui';
    ctx.fillText(`range → ${z.effective_range_m} m`, sx(cx), sy(cy) + 9);
  });
}

function drawLinks() {
  const pos = {};
  frame.agents.forEach(a => { pos[a.id] = a; });
  ctx.strokeStyle = 'rgba(56,189,248,0.24)';
  ctx.lineWidth = 1;
  ctx.beginPath();
  (frame.links || []).forEach(([a, b]) => {
    const p = pos[a], q = pos[b];
    if (!p || !q) return;
    ctx.moveTo(sx(p.x), sy(p.y));
    ctx.lineTo(sx(q.x), sy(q.y));
  });
  ctx.stroke();

  // Leader broadcast reach, drawn distinctly: losing this is what breaks the formation.
  const L = frame.leader;
  ctx.strokeStyle = 'rgba(250,204,21,0.30)';
  ctx.setLineDash([3, 3]);
  ctx.beginPath();
  (frame.leader_links || []).forEach(id => {
    const p = pos[id];
    if (!p) return;
    ctx.moveTo(sx(L.x), sy(L.y));
    ctx.lineTo(sx(p.x), sy(p.y));
  });
  ctx.stroke();
  ctx.setLineDash([]);
}

function drawRings() {
  frame.agents.forEach(a => {
    // Nominal rings are drawn very faint: at 120 m they overlap into a wall of circles that
    // buries the swarm. A collapsed ring is the informative case, so that one stays bright.
    const denied = a.in_zone;
    ctx.strokeStyle = denied ? 'rgba(248,113,113,0.55)' : 'rgba(56,189,248,0.06)';
    ctx.lineWidth = denied ? 1.4 : 1;
    ctx.beginPath();
    ctx.arc(sx(a.x), sy(a.y), Math.max(sr(a.range_m), 1.5), 0, 7);
    ctx.stroke();
  });
}

function drawGhosts() {
  frame.agents.forEach(a => {
    (a.ghosts || []).forEach(g => {
      // Line from the believer to where it *thinks* the neighbour is.
      ctx.strokeStyle = 'rgba(167,139,250,0.22)';
      ctx.setLineDash([2, 3]);
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(sx(a.x), sy(a.y));
      ctx.lineTo(sx(g.x), sy(g.y));
      ctx.stroke();

      // Uncertainty disc + ghost marker.
      ctx.setLineDash([]);
      if (g.unc > 0.5) {
        ctx.strokeStyle = 'rgba(167,139,250,0.16)';
        ctx.beginPath();
        ctx.arc(sx(g.x), sy(g.y), Math.max(sr(g.unc), 1), 0, 7);
        ctx.stroke();
      }
      ctx.strokeStyle = 'rgba(167,139,250,0.65)';
      ctx.setLineDash([2, 2]);
      ctx.beginPath();
      ctx.arc(sx(g.x), sy(g.y), 4, 0, 7);
      ctx.stroke();
      ctx.setLineDash([]);
    });
  });
}

function drawLeader() {
  const L = frame.leader;
  const x = sx(L.x), y = sy(L.y);
  ctx.save();
  ctx.translate(x, y);
  ctx.rotate(-L.heading);
  ctx.fillStyle = 'rgba(250,204,21,0.9)';
  ctx.beginPath();
  ctx.moveTo(11, 0); ctx.lineTo(-7, 6); ctx.lineTo(-3, 0); ctx.lineTo(-7, -6);
  ctx.closePath();
  ctx.fill();
  ctx.restore();
  ctx.fillStyle = 'rgba(250,204,21,0.65)';
  ctx.font = '10px ui-sans-serif, system-ui';
  ctx.textAlign = 'center';
  ctx.fillText('virtual leader', x, y - 22);
}

function drawAgents() {
  frame.agents.forEach(a => {
    const x = sx(a.x), y = sy(a.y);
    const c = COLORS[a.state] || '#94a3b8';

    // Frozen-heading indicator: the direction a lost-link agent is coasting on.
    if (a.state === 'LOST_LINK' && a.frozen_heading !== null) {
      ctx.strokeStyle = 'rgba(248,113,113,0.5)';
      ctx.setLineDash([3, 3]);
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(x, y);
      ctx.lineTo(x + Math.cos(a.frozen_heading) * 34, y - Math.sin(a.frozen_heading) * 34);
      ctx.stroke();
      ctx.setLineDash([]);
    }

    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(-a.heading);
    ctx.fillStyle = c;
    ctx.beginPath();
    ctx.moveTo(8, 0); ctx.lineTo(-5.5, 4.5); ctx.lineTo(-2.5, 0); ctx.lineTo(-5.5, -4.5);
    ctx.closePath();
    ctx.fill();
    ctx.restore();

    if (a.state !== 'NOMINAL') {
      ctx.strokeStyle = c;
      ctx.globalAlpha = 0.45;
      ctx.lineWidth = 1.2;
      ctx.beginPath();
      ctx.arc(x, y, 11, 0, 7);
      ctx.stroke();
      ctx.globalAlpha = 1;
    }

    ctx.fillStyle = 'rgba(226,232,240,0.55)';
    ctx.font = '9.5px ui-sans-serif, system-ui';
    ctx.textAlign = 'center';
    ctx.fillText(a.id.replace('uav_', ''), x, y + 19);
  });
}

// --- HUD -------------------------------------------------------------------------------

function renderHud() {
  document.getElementById('clock').textContent = frame.t.toFixed(1);

  const counts = frame.counts || {};
  const order = ['NOMINAL', 'DEGRADED', 'LOST_LINK', 'SAFE_HOVER'];
  document.getElementById('tally').innerHTML =
    order.map(k => `<div class="tally-item ${CLASS[k]} ${counts[k] ? '' : 'zero'}">
        <div class="n">${counts[k] || 0}</div><div class="k">${LABEL[k]}</div></div>`).join('') +
    `<div class="tally-item links"><div class="n">${frame.link_count}</div>
       <div class="k">Links</div></div>`;

  document.getElementById('roster').innerHTML = frame.agents.map(a => `
    <div class="agent-row ${CLASS[a.state]}">
      <span class="id">${a.id.replace('uav_', 'UAV ')}</span>
      <span class="why">${a.reason || ''}</span>
      <span class="rng">${a.range_m.toFixed(0)} m</span>
    </div>`).join('');

  syncSeg('behavior-seg', frame.behavior);
  syncSeg('shape-seg', frame.shape);
  document.getElementById('pause-btn').classList.toggle('on', frame.paused);
  document.getElementById('pause-btn').textContent = frame.paused ? 'Resume' : 'Pause';
}

function syncSeg(id, value) {
  document.querySelectorAll(`#${id} button`).forEach(b =>
    b.classList.toggle('on', b.dataset.value === value));
}

// --- controls --------------------------------------------------------------------------

let ws = null;

function send(cmd, value) {
  if (ws && ws.readyState === WebSocket.OPEN) {
    ws.send(JSON.stringify({ cmd, value }));
  }
}

document.querySelectorAll('[data-cmd]').forEach(btn => {
  btn.addEventListener('click', () => send(btn.dataset.cmd, btn.dataset.value));
});
document.getElementById('pause-btn').addEventListener('click', () => {
  send('pause', !(frame && frame.paused));
});
document.querySelectorAll('[data-toggle]').forEach(btn => {
  btn.addEventListener('click', () => {
    const k = btn.dataset.toggle;
    overlays[k] = !overlays[k];
    btn.classList.toggle('on', overlays[k]);
  });
});

// --- socket ----------------------------------------------------------------------------

function connect() {
  ws = new WebSocket(`ws://${location.host}/ws`);
  ws.onmessage = ev => {
    const msg = JSON.parse(ev.data);
    if (msg.type === 'static') {
      staticData = msg;
      document.getElementById('mission-name').textContent = msg.name;
      document.getElementById('mission-desc').textContent =
        `${msg.swarm_size} agents · ${msg.nominal_range_m} m nominal range`;
      resize();
    } else if (msg.type === 'frame') {
      frame = msg;
      renderHud();
    }
  };
  ws.onclose = () => setTimeout(connect, 1000);
}

function loop() { draw(); requestAnimationFrame(loop); }

resize();
connect();
loop();
