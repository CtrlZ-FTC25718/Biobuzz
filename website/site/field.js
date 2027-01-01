// The field map: draws the field, the paths and the robot. Uses window.DATA, from data.js
const NS='http://www.w3.org/2000/svg';
function el(tag,at,parent,text){const e=document.createElementNS(NS,tag);for(const k in at)e.setAttribute(k,at[k]);if(text!=null)e.textContent=text;if(parent)parent.appendChild(e);return e}
const fx=x=>x, fy=y=>144-y;
function drawField(host,opt={}){
 const s=el('svg',{viewBox:'-3 -3 150 150',role:'img','aria-label':opt.label||'Map of the field, north at the top'},host);
 el('rect',{x:0,y:0,width:144,height:144,fill:'var(--tile)'},s);
 for(let i=0;i<=6;i++){el('line',{x1:i*24,x2:i*24,y1:0,y2:144,stroke:'var(--tileline)','stroke-width':.4},s);el('line',{y1:i*24,y2:i*24,x1:0,x2:144,stroke:'var(--tileline)','stroke-width':.4},s)}
 el('rect',{x:47.3,y:fy(91.5),width:49.4,height:39,fill:'var(--gold)','fill-opacity':.16},s);
 el('line',{x1:44,x2:100,y1:72,y2:72,stroke:'var(--gold)','stroke-width':.5,'stroke-dasharray':'2 2'},s);
 for(const x of [48,96])el('line',{x1:x,x2:x,y1:fy(92),y2:fy(52),stroke:'var(--gold)','stroke-width':1.6},s);
 for(const [x,y,c] of [[60,56,'red'],[60,88,'red'],[84,56,'blue'],[84,88,'blue']]){const g=el('g',{stroke:`var(--${c})`,'stroke-width':.7,fill:'none'},s);el('circle',{cx:x,cy:fy(y),r:2.2},g);el('path',{d:`M${x-3.4} ${fy(y)}h6.8M${x} ${fy(y)-3.4}v6.8`},g)}
 for(const [x,y,c,dx,dy] of [[144,96,'blue',-1,0],[96,0,'blue',0,1],[0,48,'red',1,0],[48,144,'red',0,-1]])el('circle',{cx:x+dx*3,cy:fy(y+dy*3),r:5,fill:`var(--${c})`,'fill-opacity':.8},s);
 el('rect',{x:0,y:0,width:144,height:144,fill:'none',stroke:'var(--soft)','stroke-width':.9},s);
 if(opt.names!==false){const t=(x,y,m,a='middle',c='var(--soft)')=>el('text',{x,y:fy(y),'font-size':4.4,'text-anchor':a,fill:c},s,m);t(72,70.3,'hive');t(72,138,'north');t(72,3,'south');t(141,85.5,'flower','end','var(--blue)');t(3,37,'flower','start','var(--red)');t(105,3,'flower','start','var(--blue)');t(38.5,138,'flower','end','var(--red)')}
 return s}
function drawPath(svg,pts,at){return el('path',Object.assign({d:'M'+pts.map(p=>p[0]+' '+fy(p[1])).join('L'),fill:'none','stroke-width':1.2,'stroke-linejoin':'round','stroke-linecap':'round'},at),svg)}
function robotShape(svg,c){const g=el('g',{},svg);g.flower=el('rect',{x:10,y:-7,width:7,height:14,fill:c,'fill-opacity':.22,stroke:c,'stroke-width':.5,'stroke-dasharray':'1.4 1'},g);el('rect',{x:-8,y:-8.625,width:18,height:17.25,fill:'var(--panel)','fill-opacity':.75,stroke:c,'stroke-width':1},g);el('path',{d:'M3 -4L8 0L3 4',fill:'none',stroke:c,'stroke-width':1.4},g);el('circle',{r:1,fill:c},g);g.set=(p,down)=>{g.setAttribute('transform',`translate(${p[0]} ${fy(p[1])}) rotate(${-p[2]})`);g.flower.style.display=down?'':'none'};return g}
function near(p){return p.map((v,i)=>i<2?v.toFixed(1):Math.round(180-((180-v)%360+360)%360))}
// Path explorer. host has data-auto="BlueNorthAuto"
function explorer(host){const D=window.DATA.routes, name=host.dataset.auto, A=D[name], c=name.startsWith('Red')?'var(--red)':'var(--blue)';
 const paths=Object.entries(A.paths).concat(Object.entries(A.park||{}).map(([k,v])=>['PARK '+k,v]));
 const left=document.createElement('div'),ctl=document.createElement('div');ctl.className='ctl';host.append(left,ctl);
 const svg=drawField(left,{label:'Paths of '+name});const all=el('g',{},svg);
 const lines=paths.map(([,p])=>drawPath(all,p,{stroke:c,'stroke-opacity':.28}));
 const hot=drawPath(svg,paths[0][1],{stroke:'var(--purple)','stroke-width':2});const bot=robotShape(svg,c);
 const list=document.createElement('div');list.className='paths';const range=document.createElement('input');range.type='range';range.min=0;range.max=60;range.value=30;
 const lab=document.createElement('label');lab.textContent='Move the robot along the path';lab.append(range);const out=document.createElement('div');out.className='read';out.setAttribute('aria-live','polite');
 const down=document.createElement('label');const cb=document.createElement('input');cb.type='checkbox';down.append(cb,' Flower intake down (17 in reach)');let cur=0;
 function show(){const p=paths[cur][1][+range.value],n=near(p);hot.setAttribute('d','M'+paths[cur][1].map(q=>q[0]+' '+fy(q[1])).join('L'));bot.set(p,cb.checked);out.textContent=`x ${n[0]}  y ${n[1]}  heading ${n[2]}°`;[...list.children].forEach((b,i)=>b.setAttribute('aria-pressed',i===cur))}
 paths.forEach(([k],i)=>{const b=document.createElement('button');b.type='button';const t=document.createElement('code');t.textContent=k;b.append(t);b.onclick=()=>{cur=i;show()};list.append(b)});
 range.oninput=show;cb.onchange=show;ctl.append(list,lab,out,down);show()}
document.querySelectorAll('.field[data-auto]').forEach(explorer);
