import fs from 'fs';
// All Java files of the team, by class name. Files in pedro keep the folder in the name, as in pedro/Constants
export function javaFiles(SRC,dir=''){ const out={}; for(const e of fs.readdirSync(SRC+'/'+dir,{withFileTypes:true})){ if(e.isDirectory()){ for(const [n,p] of Object.entries(javaFiles(SRC,dir+e.name+'/'))){ if(out[n]) throw Error('two classes '+n); out[n]=p; } } else if(e.name.endsWith('.java')&&e.name!=='package-info.java') out[(dir.startsWith('pedro/')?dir:'')+e.name.replace('.java','')]=dir+e.name; } return out; }
