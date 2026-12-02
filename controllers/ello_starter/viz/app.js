const cv = document.getElementById('c'), ctx = cv.getContext('2d');
const statusEl = document.getElementById('status'), info = document.getElementById('info');
const $ = id => document.getElementById(id);
const css = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
const DIRS = ['N','E','S','W'];
const WORLD_DIR = [[1,0],[0,-1],[-1,0],[0,1]];   // N,E,S,W as controller-frame vectors (N=+x, E=-y)
const STUB_LEN = 0.35;                            // metres
let data = null, truth = null;
let view = {x:0, y:0, s:60}, userMoved = false, hover = null, trailStart = 0, lastSteps = 0;
let orient = 'webots';
try { orient = localStorage.getItem('orient') || 'webots'; } catch(e){}
$('orient').value = orient;

// controller frame (x fwd, y left, start = 0,0) -> canvas metres.
// webots: +x right, +y up (matches the Webots top-down view). ctrl: N(+x) up, E(-y) right.
const P = (x, y) => orient === 'webots' ? [x, -y] : [-y, -x];
const tx = p => [cv.width/2 + (p[0]-view.x)*view.s, cv.height/2 + (p[1]-view.y)*view.s];
const T = (x, y) => tx(P(x, y));
const stubVec = d => { const a = P(0,0), b = P(...WORLD_DIR[d]); return [b[0]-a[0], b[1]-a[1]]; };

function resize(){
  const r = cv.getBoundingClientRect(), d = devicePixelRatio || 1;
  cv.width = r.width*d; cv.height = r.height*d; draw();
}
addEventListener('resize', resize);

function fit(){
  const pts = [];
  if(data) pts.push(...[...data.junctions, ...data.turns, ...(data.checkpoints||[]), data.robot].map(o => P(o.x,o.y)));
  if(!pts.length) return;
  const xs = pts.map(p=>p[0]), ys = pts.map(p=>p[1]);
  const minx=Math.min(...xs)-0.8, maxx=Math.max(...xs)+0.8, miny=Math.min(...ys)-0.8, maxy=Math.max(...ys)+0.8;
  view.x=(minx+maxx)/2; view.y=(miny+maxy)/2;
  view.s=Math.min(cv.width/(maxx-minx), cv.height/(maxy-miny), 200);
}
$('fit').onclick = () => { userMoved=false; fit(); draw(); };

function nodeColor(n){
  const v = Object.values(n.branches);
  if(v.includes('UNTRIED')) return css('--untried');
  if(v.includes('BLOCKED') && !v.includes('EXPLORED')) return css('--blocked');
  return css('--explored');
}

function line(pts){ ctx.beginPath(); pts.forEach((p,i)=>{ const q=T(p[0],p[1]); i?ctx.lineTo(...q):ctx.moveTo(...q); }); ctx.stroke(); }
function arrow(x, y, h, color, L, fill){
  const p = T(x,y), a = P(0,0), b = P(Math.cos(h), Math.sin(h));
  const ux=b[0]-a[0], uy=b[1]-a[1];
  ctx.beginPath();
  ctx.moveTo(p[0]+ux*L, p[1]+uy*L);
  ctx.lineTo(p[0]-ux*L*0.6-uy*L*0.6, p[1]-uy*L*0.6+ux*L*0.6);
  ctx.lineTo(p[0]-ux*L*0.6+uy*L*0.6, p[1]-uy*L*0.6-ux*L*0.6);
  ctx.closePath();
  if(fill){ ctx.fillStyle=color; ctx.fill(); } else { ctx.strokeStyle=color; ctx.lineWidth=2.5*(devicePixelRatio||1); ctx.stroke(); }
}

function draw(){
  ctx.clearRect(0,0,cv.width,cv.height);
  const d = devicePixelRatio || 1, S = view.s;

  if($('truth').checked && truth && truth.trail.length > 1){
    ctx.strokeStyle = css('--truth'); ctx.lineWidth = 2*d; ctx.globalAlpha = 0.7; line(truth.trail); ctx.globalAlpha = 1;
  }
  if(!data) return;
  const byId = Object.fromEntries(data.junctions.map(j=>[j.id,j]));
  const stackSet = new Set(data.stack);

  const trail = data.trail.slice(trailStart);
  if($('trail').checked && trail.length > 1){ ctx.strokeStyle = css('--trail'); ctx.lineWidth = 1.5*d; line(trail); }
  // edges (polyline through corners when known)
  ctx.strokeStyle = css('--edge'); ctx.lineWidth = 3*d; ctx.lineJoin='round';
  for(const e of data.edges){
    const a = byId[e.a], b = byId[e.b]; if(!a||!b) continue;
    line(e.path && e.path.length > 1 ? e.path : [[a.x,a.y],[b.x,b.y]]);
  }
  ctx.strokeStyle = css('--stack'); ctx.setLineDash([6*d,5*d]); ctx.lineWidth = 2*d;
  for(const [id,dir] of data.guided_route){
    const a = byId[id]; if(!a) continue;
    const l = a.links[dir]; const b = l && byId[l[0]]; if(!b) continue;
    line([[a.x,a.y],[b.x,b.y]]);
  }
  ctx.setLineDash([]);
  for(const j of data.junctions){
    for(const [dk,st] of Object.entries(j.branches)){
      if(j.links[dk]) continue;
      const v = stubVec(+dk);
      ctx.strokeStyle = st==='BLOCKED'?css('--blocked'):st==='UNTRIED'?css('--untried'):css('--explored');
      ctx.lineWidth = 3*d; ctx.setLineDash(st==='UNTRIED'?[4*d,4*d]:[]);
      const p = T(j.x,j.y), q = [p[0]+v[0]*STUB_LEN*S, p[1]+v[1]*STUB_LEN*S];
      ctx.beginPath(); ctx.moveTo(...p); ctx.lineTo(...q); ctx.stroke();
      if(st==='BLOCKED'){ ctx.beginPath(); ctx.arc(q[0],q[1],4*d,0,7); ctx.fillStyle=css('--blocked'); ctx.fill(); }
    }
  }
  ctx.setLineDash([]);
  // remembered out-of-order checkpoints (square in pad colour, ring = current goal)
  const CP = {GREEN:'#2e9e4f', RED:'#d93a3a', BLUE:'#3a6fd9', YELLOW:'#e6b800'};
  ctx.font = `bold ${10*d}px system-ui`; ctx.textAlign='center'; ctx.textBaseline='middle';
  for(const c of (data.checkpoints||[])){
    const p = T(c.x,c.y), r = 9*d;
    ctx.fillStyle = CP[c.color]||'#888'; ctx.fillRect(p[0]-r,p[1]-r,2*r,2*r);
    ctx.strokeStyle = css('--fg'); ctx.lineWidth = (c.goal?3:1.5)*d; ctx.strokeRect(p[0]-r,p[1]-r,2*r,2*r);
    if(c.goal){ ctx.beginPath(); ctx.arc(p[0],p[1],r+6*d,0,7); ctx.stroke(); }
    ctx.fillStyle = '#fff'; ctx.fillText(c.color[0], p[0], p[1]+0.5*d);
  }
  ctx.fillStyle = css('--muted');
  for(const t of data.turns){ const p = T(t.x,t.y); ctx.fillRect(p[0]-3*d,p[1]-3*d,6*d,6*d); }
  ctx.font = `${11*d}px system-ui`; ctx.textAlign='center'; ctx.textBaseline='middle';
  for(const j of data.junctions){
    const p = T(j.x,j.y), r = 11*d;
    ctx.beginPath(); ctx.arc(p[0],p[1],r,0,7); ctx.fillStyle = nodeColor(j); ctx.fill();
    if(stackSet.has(j.id)){ ctx.strokeStyle=css('--stack'); ctx.lineWidth=3*d; ctx.beginPath(); ctx.arc(p[0],p[1],r+3*d,0,7); ctx.stroke(); }
    if(hover===j.id){ ctx.strokeStyle=css('--fg'); ctx.lineWidth=2*d; ctx.beginPath(); ctx.arc(p[0],p[1],r+6*d,0,7); ctx.stroke(); }
    ctx.fillStyle='#fff'; ctx.fillText(j.id, p[0], p[1]+0.5*d);
  }
  arrow(data.robot.x, data.robot.y, data.robot.heading, css('--robot'), 14*d, true);
  if($('truth').checked && truth) arrow(truth.x, truth.y, truth.heading, css('--truth'), 17*d, false);
}

const wrap = a => Math.atan2(Math.sin(a), Math.cos(a));
function renderInfo(){
  if(!data) return;
  const r = data.robot, j = hover!==null ? data.junctions.find(x=>x.id===hover) : null;
  let h = `<h2>Robot</h2><dl><dt>state</dt><dd>${r.state}</dd><dt>pos</dt><dd>${r.x.toFixed(2)}, ${r.y.toFixed(2)}</dd>
  <dt>heading</dt><dd>${(r.heading*180/Math.PI).toFixed(1)}°</dd>
  <dt>checkpoint</dt><dd>${r.target_idx}/4</dd><dt>step</dt><dd>${r.steps}</dd></dl>`;
  if(truth){
    const pe = Math.hypot(truth.x-r.x, truth.y-r.y), he = wrap(r.heading-truth.heading)*180/Math.PI;
    h += `<h2>Odometry vs truth</h2><dl><dt>true pos</dt><dd>${truth.x.toFixed(2)}, ${truth.y.toFixed(2)}</dd>
    <dt>pos error</dt><dd>${pe.toFixed(2)} m</dd><dt>yaw error</dt><dd>${he.toFixed(1)}°</dd></dl>`;
  }
  h += `<h2>Graph</h2><dl><dt>junctions</dt><dd>${data.junctions.length}</dd><dt>edges</dt><dd>${data.edges.length}</dd>
  <dt>corners</dt><dd>${data.turns.length}</dd><dt>stack</dt><dd>${data.stack.join(' → ')||'—'}</dd>
  <dt>failed</dt><dd>${data.failed_edges.map(f=>`${f[0]}${DIRS[f[1]]}×${f[2]}`).join(', ')||'—'}</dd></dl>`;
  h += `<h2>Stored checkpoints</h2><dl>` + ((data.checkpoints||[]).map(c =>
    `<dt>${c.color}${c.goal?' ➜':''}</dt><dd>node ${c.node} ${DIRS[c.dir]} +${c.offset}m${c.goal?` · try ${c.attempts}`:''}</dd>`).join('') || '<dd style="color:var(--muted)">none</dd>') + '</dl>';
  if(j){
    h += `<h2>Node ${j.id}</h2><dl><dt>pos</dt><dd>${j.x.toFixed(2)}, ${j.y.toFixed(2)}</dd>` +
      Object.entries(j.branches).map(([d,s])=>{
        const l = j.links[d]; return `<dt>${DIRS[d]}</dt><dd>${s}${l?` → node ${l[0]}`:''}</dd>`;}).join('') + '</dl>';
  } else h += `<h2>Node</h2><dd style="color:var(--muted)">hover a junction</dd>`;
  info.innerHTML = h;
}

async function getJSON(url){ const r = await fetch(url+'?t='+Date.now(), {cache:'no-store'}); if(!r.ok) throw new Error(r.status); return r.json(); }
async function poll(){
  if(!$('live').checked) return;
  try{
    data = await getJSON('graph.json');
    if(data.robot.steps < lastSteps){ trailStart = 0; userMoved = false; }  // sim restarted
    lastSteps = data.robot.steps;
    if(trailStart > data.trail.length) trailStart = 0;
    statusEl.textContent = 'live · step '+data.robot.steps; statusEl.className='pill ok';
  }catch(e){ statusEl.textContent='no graph.json (is the sim running? use an http server)'; statusEl.className='pill err'; }
  try{ truth = await getJSON('truth.json'); }catch(e){ truth = null; }
  if(!userMoved) fit();
  renderInfo(); draw();
}
setInterval(poll, 500);

let drag = null;
cv.onmousedown = e => { drag = {x:e.clientX, y:e.clientY}; };
addEventListener('mouseup', () => drag = null);
cv.onmousemove = e => {
  const d = devicePixelRatio||1;
  if(drag){
    view.x -= (e.clientX-drag.x)*d/view.s; view.y -= (e.clientY-drag.y)*d/view.s;
    drag = {x:e.clientX, y:e.clientY}; userMoved = true; draw(); return;
  }
  if(!data) return;
  const rect = cv.getBoundingClientRect(), mx=(e.clientX-rect.left)*d, my=(e.clientY-rect.top)*d;
  let hit = null;
  for(const j of data.junctions){ const p = T(j.x,j.y); if(Math.hypot(p[0]-mx,p[1]-my) < 14*d) hit = j.id; }
  if(hit !== hover){ hover = hit; renderInfo(); draw(); }
};
cv.onwheel = e => {
  e.preventDefault(); userMoved = true;
  const d = devicePixelRatio||1, rect = cv.getBoundingClientRect();
  const mx=(e.clientX-rect.left)*d-cv.width/2, my=(e.clientY-rect.top)*d-cv.height/2;
  const k = Math.exp(-e.deltaY*0.0015), ns = Math.min(400, Math.max(5, view.s*k));
  view.x += mx/view.s - mx/ns; view.y += my/view.s - my/ns; view.s = ns; draw();
};
$('reset').onclick = () => {
  trailStart = data ? data.trail.length : 0; hover = null; userMoved = false;
  fit(); renderInfo(); draw();
};
$('trail').onchange = $('truth').onchange = draw;
$('orient').onchange = () => {
  orient = $('orient').value; try{ localStorage.setItem('orient', orient); }catch(e){}
  userMoved = false; fit(); draw();
};
resize();
