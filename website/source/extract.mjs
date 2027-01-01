import fs from 'fs';
// Reads a Java file: its class comment, constants, methods with their comments, and inner classes
export function extract(file){ const L=fs.readFileSync(file,'utf8').replace(/\r/g,'').split('\n'); const doc=[]; const out={lines:L.length-1,opmode:'',ext:'',fields:[],methods:[],inner:[]};
  const text=a=>a.join('\n').replace(/^\s*\/\*\*?|\*\/\s*$/g,'').split('\n').map(x=>x.replace(/^\s*\* ?/,'').trim()).map(x=>x.replace(/^@param (\w+) /,(m,p)=>`${p}: `)).join(' ').replace(/\{@link ([\w.]*?)(\w+)?(?:#(\w+(?:\(\))?))?\}/g,(m,a,b,c)=>[b,c].filter(Boolean).join('.')).replace(/\{@code ([^}]*)\}/g,'$1').replace(/<\/?(ol|ul|li|p|pre)>/g,' ').replace(/ {2,}/g,' ').trim();
  let i=0, d='', name=file.split('/').pop().replace('.java',''); let depthClass=null;
  for(;i<L.length;i++){ const l=L[i]; if(/^\s*\/\*\*/.test(l)){ const a=[l]; while(!/\*\//.test(L[i])) a.push(L[++i]); d=text(a); continue; }
    const om=l.match(/^@(TeleOp|Autonomous)(\(.*name ?= ?"([^"]*)")?/); if(om){ out.opmode=(om[3]||name)+(om[1]==='TeleOp'?' (TeleOp list)':' (Autonomous list)'); continue; }
    if(/^\s*@/.test(l)) continue;
    const cm=l.match(/^(public |abstract |final )*(class|enum|interface) (\w+)(.*)\{?/); if(cm){ if(cm[3]===name){ out.ext=(cm[4].match(/extends (\w+)/)||[])[1]||''; out.kind=cm[2]; } else out.inner.push([cm[3],d]); depthClass=cm[3]; d=''; continue; }
    if(depthClass===name){
  const gm=l.match(/^    public static \w+Config (\w+) = new (\w+)\(/); if(gm){ out.fields.push([gm[1],'Tuned values for '+gm[2].replace('Config','')]); d=''; continue; }
    const im=l.match(/^    (private |static |public )*(enum|class) (\w+)/); if(im){ let b=l,j=i; while(!L[j].includes('}')&&j<i+12) b+=L[++j]; out.inner.push([im[3],d||(im[2]==='enum'?b.replace(/.*\{(.*)\}.*/s,'$1').replace(/\s+/g,' ').trim():'')]); d=''; continue; }
      const fm=l.match(/^    (?:(?:public|private|protected|static|final) )*static (?:final )?(?:double|int|boolean|String)(\[\])* ([^;]*);\s*(?:\/\/ ?(.*))?/); if(fm&&!l.includes('(HardwareMap')&&/=/.test(l)&&!/\) \{/.test(l)){ let nx=''; out.fields.push([fm[2],(fm[3]||d||nx).trim()]); d=''; continue; }
      const mm=l.match(/^    (?!return|new|else)((?:public |private |protected |static |final |synchronized )*)((?:<\w+> )?[\w<>\[\].]+ )?(\w+)\(([^{;=]*)\)(?: throws \w+)?\s*(?:\{|$)/); if(mm&&!/^    (if|for|while|switch|catch)/.test(l)){ out.methods.push({mod:mm[1].trim(),ret:(mm[2]||'').trim(),name:mm[3],args:mm[4],doc:d,line:i+1}); d=''; continue; } 
      const ml=l.match(/^    ((?:public |private |static )*)((?:[\w<>\[\]]+ )?)(\w+)\(([^{;=)]*),$/); if(ml){ const a=l+' '+L[i+1].trim(); const m2=a.match(/\((.*)\)/); if(m2){ out.methods.push({mod:ml[1].trim(),ret:ml[2].trim(),name:ml[3],args:m2[1],doc:d,line:i+1}); } d=''; continue; } }
    if(l.trim()) d=''; }
  return out; }
