import fs from 'fs';
const lines=f=>fs.readFileSync(f,'utf8').split('\n').length-1;
export function hype({SRC,classes}){
 const root=fs.readdirSync(SRC).filter(f=>f.endsWith('.java')), ours=[...root.filter(f=>f!=='SensorLimelight3A.java'),'pedro/Constants.java','pedro/BufferedMecanum.java'].reduce((n,f)=>n+lines(`${SRC}/${f}`),0);
 const all=[...root,...fs.readdirSync(SRC+'/pedro').filter(f=>f.endsWith('.java')).map(f=>'pedro/'+f),...fs.readdirSync(SRC+'/pedro/procedures').map(f=>'pedro/procedures/'+f)].reduce((n,f)=>n+lines(`${SRC}/${f}`),0);
 const fmt=n=>n.toLocaleString('en-US'); console.log('lines',ours,all);
 const F=[['pulse','One ball at a time','The feeder kicks for about 70 ms per ball, so the wheel is back at full speed for the next one. About 95% of our test shots went in.','math-shooting','The pulses'],
 ['tip','It notices the hive tipping','When the tags vanish from a place where they should be in view, the hive has moved. The robot needs 0.4 s to call it and changes sides.','math-tip','Tip detection'],
 ['trap','It corners the pollen','Both front corners stay on the walls while the robot turns, so four pollen have nowhere to go but in.','math-garden','The corner'],
 ['guard','It keeps off the hive','The driver can push the stick all the way. The robot slows down only toward the metal and slides along it.','math-hiveguard','Hive guard'],
 ['ways','One button, any flower','Press X. The robot tries 17 ways around the hive and drives the shortest clear one.','math-routes','Pathfinding'],
 ['volt','It feels the battery sag first','A model fitted to 81,413 loops of real driving predicts the voltage from the motor powers, before the sensor can show the drop.','math-battery','Battery model'],
 ['sysid','We turned it into a formula','Push the wheel, record it, and find the two numbers that describe it. They helped us choose how long to wait between balls.','sysid','How we measured it'],
 ['shape','The idea we threw out','We taught the wheel to speed up before the balls arrive. It cut the misses by about half. Then something simpler beat it.','shaping','Reference shaping']];
 return `<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><title>CTRL+Z 25718</title>
<meta name="claude:search" content="Front page of FTC team CTRL+Z, number 25718, for the BIOBUZZ season: lines of robot code, estimated points per match, and the most unusual features of the robot, with links to the full code documentation.">
<meta name="viewport" content="width=device-width,initial-scale=1">
<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=Chakra+Petch:wght@600;700&family=Barlow:wght@400;500;600&family=JetBrains+Mono:wght@400;500;600&display=swap">
<link rel="stylesheet" href="site.css"><link rel="stylesheet" href="hype.css"></head><body class="hype">
<main>
<section class="hero"><div class="name">
<h1><button type="button" id="undo" aria-label="CTRL+Z. Rewind the robot"><span class="key ctrl">CTRL</span><span class="plus">+</span><span class="key z">Z</span></button></h1>
<p class="num">25718</p>
<p class="say">Our robot shoots, collects and changes sides on its own. Press <b>Ctrl+Z</b> and it takes it all back.</p>
<p><a class="cta" href="start.html">New here? Start in plain words</a> <a class="cta alt" href="overview.html">See how it works</a></p></div>
<div class="stage" id="stage"></div></section>
<section class="stats"><div><p class="big">${fmt(ours)}</p><h2>lines of our own code</h2><p>In ${root.length+1} classes, comments included. With the Pedro Pathing tuners it is ${fmt(all)}. <a href="classes.html">Read every class</a></p></div>
<div><p class="big">113</p><h2>points in a match, by our estimate</h2>
<div class="bar" role="img" aria-label="Auto 28 points: leave 3, hive tip 20, park 5. TeleOp 85 points: four hive tips 80, park 5."><i style="flex:3" class="a"></i><i style="flex:20" class="a"></i><i style="flex:5" class="a"></i><i style="flex:20" class="t"></i><i style="flex:20" class="t"></i><i style="flex:20" class="t"></i><i style="flex:20" class="t"></i><i style="flex:5" class="t"></i></div>
<p><b class="ba">Auto 28</b>: leave 3, one hive tip 20, park 5.<br><b class="bt">TeleOp 85</b>: four hive tips 80, park 5.</p><p>That is what this robot should score alone in a good match. It is a goal, not a measured average.</p></div></section>
<section><h2 class="wide">What makes it different</h2><div class="feats">${F.map(([k,h,p,l,t])=>`<article><div class="mini" data-m="${k}"></div><div><h3>${h}</h3><p>${p}</p><a href="${l}.html">${t}</a></div></article>`).join('')}</div>
<p class="fine">Tip detection was checked against recordings of five real runs. The corner trap and the hive guard have only been simulated so far.</p></section>
<section class="end"><p>Go on, look inside.</p><a class="cta" href="overview.html">Explore the code</a></section>
</main><script src="data.js"></script><script src="field.js"></script><script src="lab.js"></script><script src="hype.js"></script></body></html>`; }
