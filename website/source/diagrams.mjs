// Draws the Archify diagrams again from diagrams/*.json: node diagrams.mjs <folder with bin/archify.mjs> <empty work folder> [names]
import fs from 'fs'; import path from 'path'; import {execFileSync} from 'child_process'; import {fileURLToPath} from 'url'; import {recolor} from './recolor.mjs';
const S=path.dirname(fileURLToPath(import.meta.url)), ROOT=path.resolve(S,'../..'), [,,A,T,...names]=process.argv, X=path.resolve(A,'bin/archify.mjs'), W=path.resolve(T), O=S+'/../site/diagrams';
// Archify checks the source lines against a commit, so commit the code as it is now to a throwaway repository
const snap=W+'/snap', J='TeamCode/src/main/java'; fs.cpSync(`${ROOT}/${J}`,`${snap}/${J}`,{recursive:true}); const git=(...a)=>execFileSync('git',['-C',snap,'-c','user.name=site','-c','user.email=site@example.invalid','-c','core.autocrlf=false',...a]).toString().trim();
git('init','-q'); git('remote','add','origin','https://github.com/CtrlZ-FTC25718/Biobuzz'); git('add','-A'); git('commit','-qm','snapshot'); const rev=git('rev-parse','HEAD');
for(const l of fs.readFileSync(S+'/diagrams/index.txt','utf8').trim().split(/\r?\n/)){ const [type,id]=l.split(' '); if(names.length&&!names.includes(id)) continue;
 const d=JSON.parse(fs.readFileSync(`${S}/diagrams/${id}.json`)); d.meta.repository.revision=rev; const dir=`${W}/${id}`; fs.mkdirSync(dir,{recursive:true}); const inp=`${W}/${id}.json`; fs.writeFileSync(inp,JSON.stringify(d,null,1));
 const run=(...a)=>{try{execFileSync(process.execPath,[X,...a],{stdio:'pipe'})}catch(e){console.error(id,String(e.stdout).slice(0,1500),String(e.stderr).slice(0,1500)); process.exit(1)}};
 run('finalize',type,inp,`${dir}/${id}.html`,'--repo-root',snap,'--quality','standard','--no-update-notice','--json'); run('export-svg',type,inp,`${dir}/${id}.svg`,'--theme','both','--quality','standard','--repo-root',snap);
 const h=fs.readFileSync(`${dir}/${id}.html`,'utf8').replace(/<\/title>/,`</title>\n<meta name="claude:search" content="Interactive Archify diagram: ${d.meta.title}. Part of the documentation of an FTC robot's code.">`);
 fs.writeFileSync(`${O}/${id}.html`,recolor(h)); fs.writeFileSync(`${O}/${id}-dark.svg`,recolor(fs.readFileSync(`${dir}/${id}-dark.svg`,'utf8'))); console.log('drew',id); }
