// Front page: the robot drives its auto, and Ctrl+Z rewinds it. The paths are the real ones, the timing is simplified.
{const D=window.DATA.routes, P=D.BlueNorthAuto.paths, park=Object.entries(D.BlueNorthAuto.park).find(([k])=>k.includes('south flower'))[1];
const still=matchMedia('(prefers-reduced-motion:reduce)').matches, N_AIM=[84,88], S_AIM=[84,56];
const steps=[['shoot',P.NORTH_TO_EAST[0],2,N_AIM],['go',P.NORTH_TO_EAST],['go',P.EAST_IN,0,0,1],['wait',P.EAST_IN[60],.9,0,1],['go',P.EAST_TO_SOUTH],['shoot',P.EAST_TO_SOUTH[60],2,S_AIM],['go',P.SOUTH_IN,0,0,1],['shoot',P.SOUTH_IN[60],2,S_AIM,1],['go',[...P.SOUTH_IN].reverse(),0,0,1],['go',park],['wait',park[60],1.5]];
let T=0;const tl=steps.map(([k,p,d,aim,down])=>{const n=k==='go'?Math.max(.6,p.slice(1).reduce((s,q,i)=>s+Math.hypot(q[0]-p[i][0],q[1]-p[i][1]),0)/42):d,s={k,p,aim,down,t0:T,n};T+=n;return s});
const svg=drawField(document.querySelector('#stage'),{label:'The robot drives the Blue North auto on the field'});
const trail=drawPath(svg,[[0,0]],{stroke:'var(--purple)','stroke-width':1.6}),aimLine=el('line',{stroke:'var(--gold)','stroke-width':.6,'stroke-dasharray':'1.5 1.5'},svg),bot=robotShape(svg,'var(--blue)');
const balls=[0,1,2,3].map(()=>el('circle',{r:1.7,fill:'var(--gold)'},svg));
const turned=tl[4].t0+tl[4].n*.45, ease=x=>x*x*(3-2*x);
function draw(t){const s=tl.find(s=>t<=s.t0+s.n)||tl[tl.length-1],f=Math.min(1,Math.max(0,(t-s.t0)/s.n));let p=s.p;const pts=[];
 for(const q of tl){if(q.k!=='go')continue;if(q.t0+q.n<=t)pts.push(...q.p);else if(q.t0<t){const i=ease((t-q.t0)/q.n)*60;pts.push(...q.p.slice(0,Math.floor(i)+1))}}
 if(s.k==='go'){const i=ease(f)*60,a=s.p[Math.floor(i)],b=s.p[Math.min(60,Math.floor(i)+1)],r=i%1;let d=((b[2]-a[2])%360+540)%360-180;p=[a[0]+(b[0]-a[0])*r,a[1]+(b[1]-a[1])*r,a[2]+d*r];pts.push(p)}
 trail.setAttribute('d',pts.length>1?'M'+pts.map(q=>q[0]+' '+fy(q[1])).join('L'):'');bot.set(p,!!s.down);
 const a=t<turned?N_AIM:S_AIM;for(const [k,v] of Object.entries({x1:p[0],y1:fy(p[1]),x2:a[0],y2:fy(a[1])}))aimLine.setAttribute(k,v);
 balls.forEach((b,i)=>{const g=s.k==='shoot'?(f*2-.12-i*.32)/.42:-1;b.style.display=g>0&&g<1?'':'none';if(g>0&&g<1){b.setAttribute('cx',p[0]+(s.aim[0]-p[0])*g);b.setAttribute('cy',fy(p[1]+(s.aim[1]-p[1])*g));b.setAttribute('r',1.7+1.4*Math.sin(Math.PI*g))}})}
let t=0,dir=1,last=0,seen=true;const key=document.querySelector('#undo');
function undo(){if(still){t=t>0?0:T;draw(t);return}dir=-1}
function tick(now){const dt=Math.min(.05,(now-last)/1000);last=now;if(seen){t+=dt*(dir>0?1:-5);if(t<=0){t=0;dir=1}if(t>=T+2)t=0;draw(Math.min(t,T))}requestAnimationFrame(tick)}
key.onclick=undo;addEventListener('keydown',e=>{if((e.ctrlKey||e.metaKey)&&e.key.toLowerCase()==='z'){e.preventDefault();key.classList.add('down');undo()}});addEventListener('keyup',()=>key.classList.remove('down'));
new IntersectionObserver(e=>seen=e[0].isIntersecting).observe(svg);
window.hypeDraw=draw;window.hypeState=()=>({t,dir,T});
if(still){t=T;draw(T)}else{draw(0);requestAnimationFrame(n=>{last=n;tick(n)})}

// Small pictures of the features
const box=(h,l)=>el('svg',{viewBox:'0 0 200 150',role:'img','aria-label':l},h), pl=(s,d,at)=>el('path',Object.assign({d,fill:'none','stroke-width':3,'stroke-linejoin':'round','stroke-linecap':'round'},at),s);
const crop=(h,l,v)=>{const s=drawField(h,{label:l,names:false});s.setAttribute('viewBox',v);return s};
const M={
pulse(h){const s=box(h,'Feeder pulses');let d='M14 112';for(let i=0;i<4;i++)d+=`H${26+i*44}V60H${38+i*44}V112`;pl(s,d+'H186',{stroke:'var(--purple)'});for(let i=0;i<4;i++)el('circle',{cx:32+i*44,cy:40,r:9,fill:'var(--gold)'},s)},
tip(h){const s=box(h,'The hive tips');el('g',{transform:'rotate(24 100 70)'},s).append(el('rect',{x:30,y:64,width:140,height:12,rx:3,fill:'none',stroke:'var(--soft)','stroke-width':2,'stroke-dasharray':'5 5'}));const g=el('g',{transform:'rotate(-24 100 70)'},s);el('rect',{x:30,y:64,width:140,height:12,rx:3,fill:'var(--gold)'},g);el('rect',{x:140,y:40,width:22,height:22,rx:2,fill:'#fff'},g);el('path',{d:'M145 45h6v6h-6zM153 53h5v5h-5z',fill:'#120c1e'},g);pl(s,'M100 74V132M76 132H124',{stroke:'var(--soft)'})},
trap(h){const s=crop(h,'The robot in the corner with four pollen','106 -4 42 31.5');for(const [a,o] of [[45,.35],[22,.6],[0,1]]){const r=a*Math.PI/180,g=robotShape(s,'var(--purple)');g.set([144-10*Math.cos(r)-8.625*Math.sin(r),144-10*Math.sin(r)-8.625*Math.cos(r),a],false);g.setAttribute('opacity',o)}for(let i=0;i<4;i++)el('circle',{cx:141.4-i*3.4,cy:2.6,r:1.6,fill:'var(--gold)'},s);},
guard(h){const s=crop(h,'The robot slides along the side of the hive','84 45 52 39');drawPath(s,[[128,86],[112,80],[107.5,72],[107.5,64]],{stroke:'var(--purple)','stroke-width':1.4});robotShape(s,'var(--blue)').set([107.5,70,90],false)},
ways(h){const s=crop(h,'Paths to the flowers from many places','-28 -3 200 150');for(const e of D.FieldRoute.examples)if(e.path&&e.front===10)drawPath(s,e.path,{stroke:e.to%2?'var(--blue)':'var(--purple)','stroke-width':1.3,'stroke-opacity':.75})},
sysid(h){const s=box(h,'Measured spin-ups and the formula');for(const p of LAB.spins)if(p[0]<1)el('circle',{cx:14+p[0]*172,cy:132-p[1]*.085,r:2.2,fill:'var(--blue)','fill-opacity':.7},s);pl(s,'M'+Array.from({length:41},(_,i)=>{const t=i/40;return (14+t*172).toFixed(1)+' '+(132-2155*(1-Math.exp(-t/1.01))*.085).toFixed(1)}).join('L'),{stroke:'var(--gold)'})},
shape(h){const s=box(h,'Wheel speed without and with shaping');for(const [k,c] of [['Step_4A','var(--blue)'],['Shaped_4A','var(--gold)']])pl(s,'M'+LAB.shots[k].d.filter(p=>p[0]>=0&&p[0]<=1.2).map(p=>(14+p[0]*143).toFixed(1)+' '+(130-(p[2]-1180)*.31).toFixed(1)).join('L'),{stroke:c})},
volt(h){const s=box(h,'Sketch: the predicted voltage drops before the measured one');pl(s,'M14 42H62L68 92C100 98 120 84 186 82',{stroke:'var(--purple)'});pl(s,'M14 42H84C92 42 92 90 104 92C124 92 140 84 186 82',{stroke:'var(--soft)','stroke-dasharray':'2 7'});el('text',{x:14,y:128,'font-size':15,fill:'var(--purple)'},s,'model');el('text',{x:112,y:128,'font-size':15,fill:'var(--soft)'},s,'sensor')}};
document.querySelectorAll('.mini').forEach(h=>M[h.dataset.m](h))}
