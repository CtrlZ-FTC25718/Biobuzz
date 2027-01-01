// The pages of "Smart troubleshooting". The Java code in them is read from the source files at each build
import fs from 'fs';
export function robust({SRC,FILES,esc,table,f,note,cd,page}){
 const text=n=>fs.readFileSync(`${SRC}/${FILES[n]}`,'utf8').replace(/\r/g,'');
 // One method, without its comment. The build stops if it is renamed
 const method=(cls,name)=>{ const L=text(cls).split('\n'), i=L.findIndex(l=>/^    [a-zA-Z]/.test(l)&&!/;\s*(\/\/.*)?$/.test(l)&&new RegExp(`\\b${name}\\(`).test(l)); if(i<0) throw Error(`robust.mjs: no ${cls}.${name}`); let d=0,j=i; for(;;j++){ d+=(L[j].match(/{/g)||[]).length-(L[j].match(/}/g)||[]).length; if(!d) break; } return L.slice(i,j+1).map(l=>l.replace(/^    /,'')).join('\n'); };
 const val=(cls,n)=>{ const m=text(cls).match(new RegExp(`\\b${n} = (?:Math\\.toRadians\\()?(-?[\\d.]+)`)); if(!m) throw Error(`robust.mjs: no value ${cls}.${n}`); return +m[1]; };
 const code=(cls,...names)=>`<details class="src"><summary>The code: ${cls}.${names.join('(), ')}()</summary><pre tabindex="0">${esc(names.map(n=>method(cls,n)).join('\n\n'))}</pre><p><a href="classes.html#${cls}">All of ${cls}</a></p></details>`;
 const A=(n)=>val('AimBias',n), T=(n)=>val('TurretAim',n), P=(n)=>val('PositionFinder',n), W=(n)=>val('IntakeWiggle',n), Z=(n)=>val('TurretZero',n), CG=(n)=>val('ClipGuard',n), SECONDS=val('Alarm','SECONDS');
 const light=(cls,name)=>`<span class="lamp ${cls}" aria-hidden="true"></span>${name}`;

 page('robustness','Smart troubleshooting','Every check the FTC robot makes by itself, before the start, in auto and in TeleOp: what it looks for, what it does about it, which light it shows, and the code.','Things go wrong in matches. The robot looks for the usual mistakes itself, fixes those it can, and tells the drivers about the rest.',
`<h2>What the lights tell you</h2>${table(['Lights','Meaning','What to do'],[
[light('warn','Red and orange, with rumble'),'The robot needs you. Before an auto until it is fixed, in TeleOp for '+SECONDS+' s','Read the telemetry. The line in capitals says what is wrong'],
[light('blue','Flashing blue, '+SECONDS+' s'),`The camera corrected the aim by ${A('MIN_CHANGE')}° to ${A('LARGE')}°`,'Nothing. After the match, place the turret more exactly'],
[light('red','Flashing red, '+SECONDS+' s'),`The camera corrected the aim by ${A('LARGE')}° or more, or it has just found the position of the robot without an auto before`,'Keep shooting. After a correction, driving to a flower with X may miss. Set the position with PS when there is time'],
[light('ball','Steady red, green or purple'),'Balls: none, one, or one and a good place to shoot','The usual display']])}
<p>Red and orange come before blue and red if both are due.</p>
<h2>All checks at a glance</h2>${table(['When','Problem','What the robot does'],[
['After INIT of an auto','Wrong corner, wrong auto, unplugged parts, low battery','<a href="setup.html">Warns</a> until it is fixed'],
['After INIT of an auto','One to three preloads seen','<a href="#wiggle">Moves the intake</a> until it sees four'],
['Auto and TeleOp','A feeder pulse releases no ball','<a href="#pulses">Counts the fired balls</a>, and pulses again for the missing ones'],
['Auto and TeleOp','The last ball stays in the feeder','<a href="#lastball">Finds it with the wheel speed</a>, pushes longer, then backs up and pushes again'],
['Auto','Balls left after a volley','<a href="#leftover">Shoots again</a> before the next flower'],
['Auto and TeleOp','The turret points beside the hive','<a href="#aim">Measures the error with the tags and turns by that much more</a>'],
['Auto and TeleOp','The turret angle is wrong near its end','<a href="#clip">Stops at the limit switch</a>, and corrects the angle'],
['Auto and TeleOp','The robot gets too close to the hive','<a href="math-hiveguard.html">Slows down</a> only toward the metal'],
['INIT of TeleOp','TeleOp of the other alliance','<a href="#wrong">Warns</a>'],
['Start of TeleOp','Where is the robot?','<a href="#handover">Takes over the position of the auto</a>, and corrects it with the first tags'],
['Start of TeleOp','No auto before, so the position is unknown','<a href="#search">Points at the tags in view</a>, and measures the position'],
['Start of TeleOp','The turret was placed a bit wrong','<a href="#zero">Finds the real angle</a> with the limit switch'],
['TeleOp','Odometry and camera disagree','<a href="#mismatch">Warns</a>, and says how to fix it']])}

<h2 id="wiggle">Balls between two sensors</h2><p>Four preloads are in the robot, but a ball lies between two sensors and only three show up. If the sensors see one to three balls and nothing has changed for ${W('WAIT_SECONDS')} s, the intake runs in for ${W('IN_SECONDS')} s and out for ${W('OUT_SECONDS')} s, until all four are seen. It never fires, as the wheel is off and the feeder stops once a ball is in the first slot.</p><p>It only moves in the first ${W('INIT_SECONDS')} s after INIT, as the rules want a robot that stands still once init is done (G304). For another try, press INIT again. <b>Keep your fingers out of the intake after INIT.</b></p>${code('IntakeWiggle','update')}

<h2 id="pulses">A pulse without a ball</h2><p>A shot has five feeder pulses for four balls, so there is one to spare. If the feeder misses twice, a ball stays behind. The ball sensors can't tell, because it has already passed them. But the wheel can: each ball takes 80 to 180 ticks/s from it. So the robot counts these drops. A drop of ${val('BallCounter','ONE_BALL')} or more is a ball, and one of ${val('BallCounter','TWO_BALLS')} or more is two that left together.</p><p>If fewer balls were fired than the sensors saw before the shot, it goes on for up to ${val('ShooterConfig','MAX_EXTRA_PULSES')} more pulses, each about 0.4 s long. The RunLog has a line for every shot, such as "fired 4 of 4; 1 extra pulses; 0 back-ups".</p>${code('Shooter','addPulseIfNeeded')}${code('BallCounter','update')}

<h2 id="lastball">The last ball</h2><p>Between the last sensor and the wheel is a short piece that no sensor sees. A ball there is moved by the feeder, and also by the next ball that pushes from behind. The last one has nothing behind it, so a pulse of ${val('ShooterConfig','PULSE_SECONDS')} s can leave it there.</p><p><b>The wheel tells us where the ball is.</b> We looked at 429 recorded volleys. In 386 of them, the wheel lost speed as soon as the sensors were empty, because the last ball hit it. Each of these drops was 80 ticks/s or more, and noise stayed at 60 or less. So if the sensors are empty and there is no drop, a ball is between them and the wheel. A drop while a sensor still sees a ball does not count, as it comes from the ball ahead.</p><ol><li><b>Push longer.</b> Once the sensors have been empty for ${val('BallTracker','EMPTY_SECONDS')} s, at most one ball is left. So a pulse can be long without releasing two, and it lasts ${val('ShooterConfig','LAST_PULSE_SECONDS')} s.</li><li><b>Back up.</b> If the wheel still has not lost speed, the feeder and the back intake run backward until a sensor sees the ball. In every recorded case with a hidden ball, that took 0.14 s or less. Then a long pulse follows. It does this up to ${val('BallTracker','MAX_BACK_UPS')} times per shot.</li><li><b>Or stop.</b> If no sensor sees a ball within ${val('ShooterConfig','BACK_UP_SECONDS')} s, there is none, and the shot ends at once.</li></ol><p>In autos there is one more step. After every volley both intakes and the feeder run backward for ${val('ShooterConfig','CLEAR_SECONDS')} s, or until a sensor sees a ball. The next volley then shoots it.</p>${code('Shooter','updateBackUp','getPulseLength')}${code('BallTracker','isLastBall','isInDeadZone','isLastBallMissing','isMissingBalls')}

<h2 id="leftover">Balls left after a volley</h2><p>If the sensors still see balls when a volley is over, the auto shoots once more before it drives to a flower. Otherwise the robot would arrive half full. It does this once per volley, so that a stuck ball can't hold up the whole auto. If the hive has tipped, the balls go to the side that is up now.</p>${code('AutoOpMode','shootAgain')}

<h2 id="wrong">The wrong TeleOp</h2><p>Every auto leaves its color behind. If the TeleOp that is started next is for the other alliance, the lights blink and the gamepads rumble: all the time during init, and for ${SECONDS} s after the start.</p>${code('RedTeleOp','showWrongTeleOp')}

<h2 id="handover">From auto to TeleOp</h2><p>An auto writes its position into static variables in every loop. These belong to the class and not to one run, so they are still there when TeleOp starts, and TeleOp knows its place at once. No file is needed.</p><p>The first time that the camera sees enough tags, its position replaces the one from the auto without a warning, as the odometry has drifted a little by then. The saved position counts for ${val('LastAuto','MAX_AGE')/60} minutes, and it is lost if the Robot Controller app restarts. Then <a href="math-position.html">the camera</a> finds the place from nothing.</p>${code('LastAuto','save','exists')}${code('PositionFinder','start','update')}

<h2 id="zero">Where does the turret point?</h2><p>The encoder counts from where the turret was at INIT. When TeleOp starts, the turret turns to its limit switch, which always turns on at ${Z('SWITCH_ANGLE')||93}°, and corrects its angle there. It is fast on the way, at ${Z('FAST_SPEED')}° per second, and slows down to ${Z('SLOW_SPEED')}° per second shortly before the switch. That takes about 4.5 s instead of 14. <a href="teleop.html">More on this</a></p><p>The switch is right even if the encoder is not. If it turns on much too early, the turret did not face the back at INIT. The robot then takes the angle from the switch, backs off and comes again slowly to confirm it. So that it can't miss the switch, it reads it several times per loop.</p><p>If the switch never turns on, the angle stays unknown. The lights warn.</p>${code('TurretZero','update')}

<h2 id="mismatch">When odometry and camera disagree</h2><p>Every time the robot stands still in front of the tags, the camera measures the position again. If it is more than ${P('MAX_DISTANCE')} in or ${P('MAX_ANGLE')}° from the odometry, something is wrong: a pod slipped, or the robot was lifted. The lights blink for ${SECONDS} s, once, and the telemetry asks for a zero by hand:</p>${f('POSITION IS OFF by 12 in and 3 deg. Zero it by hand:\n  put the robot at x 8.6, y 10.5, heading -90 and press PS')}<p>The limits come from our logs. In 137 of 145 recorded runs, the difference always stayed below them.</p>${code('PositionFinder','compare')}

<h2 id="aim">Aim that corrects itself</h2><p>If the odometry is wrong, the turret aims beside the hive. But the camera sits on the turret and sees the tags, so it can tell by how much:</p>${f('expected direction = from where the odometry thinks we are, to the tag\nseen direction     = heading + turret angle + where the tag is in the picture\nbias               = seen direction - expected direction\n\nturret target = direction to the hive - heading + bias')}<p>This works for every cause at once: a wrong heading, a wrong position, or a wrong turret angle. One tag is enough.</p><ul><li>The middle value of ${A('PICTURES')} pictures counts, so one bad picture does nothing.</li><li>Pictures only count while the camera turns slower than ${A('MAX_TURN_SPEED')}° per second and the robot moves slower than ${A('MAX_SPEED')} in/s, as a picture is about 0.1 s old.</li><li>Errors under ${A('MIN_CHANGE')}° are left alone.</li><li>The tags of the other hive help too, if none of our own are in view.</li><li>The corrected target still goes through the <a href="math-turret.html">clip angle</a>, so the turret never crosses its end.</li></ul><p>We played 232 recorded runs through this code. While the robot stood still, the usual aim error went from 2.5° to 0.6°, and nine out of ten errors were below 2.5° instead of 12.6°.</p>${code('AimBias','update','measure')}<p>The correction only turns the turret. It does not change the position, so driving to a flower with X still needs good odometry.</p>

<h2 id="search">Finding the hive without an auto</h2><p>Without an auto before it, TeleOp does not know where the robot is, so it can't calculate where the hive is. The turret then stays at the back, and the driver turns the back of the robot to a hive. As soon as the camera sees tags, the turret points at their middle. It only turns on if none of them is within ${val('TagDirection','MAX_OFF_CENTER')}° of the middle, because the camera needs a turret that stands still to <a href="math-position.html">measure the position</a>. After that the lights flash red, and the turret aims as usual.</p><p>If the tags are out of view for ${val('TagDirection','LOST_SECONDS')} s, the turret goes to the back again, so that the robot can also shoot by hand from there.</p>${code('TurretAim','aimAtTags')}${code('TagDirection','update')}

<h2 id="clip">Guarding the end of the turret</h2><p>The software keeps the turret between -270° and 90°, but that only works if the angle is right. The limit switch does not depend on the angle. Within ${CG('MAX_ERROR')}° of the ends, the robot reads it:</p><ul><li><b>On at the counterclockwise end:</b> the turret can only turn back. If the angle is wrong by ${CG('MIN_ERROR')}° or more, it is set to the angle of the switch.</li><li><b>On too early at the clockwise end:</b> the turret stops there, and the lights warn.</li><li><b>Already on when the turret comes near:</b> the switch must be stuck, so it is ignored.</li></ul>${code('ClipGuard','update')}<p>Near the end there was one more trap. If the two aim points of the hive lie on both sides of the clip angle, each change of the target sends the turret the long way round, and there it may lose the tags and change its mind again. So the turret waits at the end for ${val('Turret','CROSSING_SECONDS')} s when the target is less than ${val('Turret','CROSSING')}° across, before it goes around.</p>${code('Turret','waitAtEnd')}

<h2>What no check can see</h2><ul><li>A loose mechanical part, or a wheel that slips on the turret gear.</li><li>A limit switch whose plug came out after the last TeleOp. It looks like one that is off, until the turret turns to it.</li><li>Motors that do not turn. They must not move before the match.</li></ul><p>For these there is the <a href="debug.html">debug routine</a>.</p>`);

 const steps=l=>`<ol class="steps">${l.map(([a,b])=>`<li><b>${a}</b> ${b}</li>`).join('')}</ol>`;
 page('debug','Debug routine','A step by step routine for the FTC team: what to check in the pit, before INIT, during init, in auto, between auto and TeleOp, in TeleOp and after the match, and a table from symptom to cause.','Seven stages, always in the same order. Stop at the first step that fails, fix that, and start the stage again.',
`<div class="go">${[['#pit','1. In the pit','After any change, and once in the morning'],['#field','2. On the field, before INIT','30 seconds'],['#init','3. After INIT','Until SETUP OK'],['#auto','4. During auto','Hands off, one person watches'],['#between','5. Auto to TeleOp','Nothing may move'],['#teleop','6. During TeleOp','What each warning needs'],['#after','7. After the match','While you still remember'],['#symptoms','Symptom to cause','Something is wrong. Where do I look?']].map(([a,b,c])=>`<a href="${a}"><b>${b}</b>${c}</a>`).join('')}</div>
<p>One person reads the list aloud, another one does it. Change only one thing at a time, or you never learn which one it was.</p>

<h2 id="pit">1. In the pit</h2>${steps([
['Power.','Battery over 12.5 V at rest, plug tight, no wire near the turret gear.'],
['Configuration.','The active one on the Driver Station has all devices. An error with a name in it, right after INIT, means that this device is missing or spelled differently.'],
['Ball sensors.',`Run ${cd('TestBreakBeamSensor')} and push one ball through all four slots. Each slot must change once, and only while the ball is in it.`],
['Limit switch.',`Run ${cd('TestTurretLimitSwitch')} and turn the turret by hand to the left end. The switch must turn on there, and be off everywhere else except near the other end.`],
['Turret and encoder.',`Run ${cd('TestRobot')}. A turret that runs away in one direction has its encoder unplugged. It is on the port of the ${cd('rightRear')} motor.`],
['Camera.','Hold a tag in front of it. The telemetry line "Tags" must show the number. If it says NOT CONNECTED: USB cable, then the power of the camera, then restart the robot.'],
['Odometry.','In TeleOp, push the robot 24 in forward along a tile edge. "Pose" must change by 24 in, within half an inch. Turn it once around. The heading must come back within 1°.'],
['Wheel and feeder.',`Run ${cd('ShooterPowerTesting')} and shoot four balls. The first and the last one must land in the same place.`],
['Size.','Measure with the flower intake down: at most 18 by 24 in from above and 29 in high, at any moment of the match (R105). The software does not count, the mechanics must stop there.'],
['A whole match.','Run one auto and then its TeleOp without restarting anything. The TeleOp telemetry must show "Position: from the end of the last auto", and then "from the camera".']])}

<h2 id="field">2. On the field, before INIT</h2>${steps([
['The right OpMode.','Read its name aloud, with the color and the side. Compare it with the wall you stand at.'],
['Place.','Against the wall, at the spot of this auto. On your own half, not in the loading zone, not touching a flower (G304).'],
['Turret to the back.','By hand, as exactly as you can. All aiming counts from there.'],
['Four balls,','pushed in.'],
['Flower intake up,','nothing sticks out of the 18 in cube.'],
['Camera window','clean, no cable in front of it.'],
['Computers off the robot Wi-Fi.','FTC Dashboard is for practice, not for matches.']])}

<h2 id="init">3. After INIT</h2>${steps([
['Hands away.','The intake may move for up to '+W('INIT_SECONDS')+' s if it does not see all four balls.'],
['Wait for "SETUP OK",','about 4 s, and until "INIT NOT FINISHED" is gone.'],
['Red and orange, or rumble?','Read the line under SETUP PROBLEMS, fix it, and look again. <a href="setup.html">What each message means</a>.'],
['"Place: NOT CHECKED"?','The camera sees too few tags. Check the corner of the field yourself.'],
['Moved the robot or the turret?','Stop, and press INIT again. The robot counts from there.'],
['Not fixed in time?','A missing camera: start anyway, as every auto but Blue South still shoots its preloads. A silent hub or odometry: don\'t start the auto, as the robot would drive blindly.']])}

<h2 id="auto">4. During auto</h2><p>Nobody touches a gamepad. One person watches the robot and remembers three things:</p>${steps([
['The first volley:','how many of the four balls went in, and where did the others go? Short, long, left or right?'],
['The flower:','did it stop straight in front of it, and how many balls came in?'],
['The lights:','blue flash, red flash or none? At which moment?']])}<p>If it does something dangerous, press stop. A stopped auto still hands its position over to TeleOp.</p>

<h2 id="between">5. Auto to TeleOp</h2>${steps([
['Pick the TeleOp of your color','and press INIT. Nothing on the robot moves during init, as it must stand still until TeleOp begins (G403).'],
['Rumble here?','It is the wrong TeleOp. Go back and pick the other one.'],
['Read "Position".','"from the end of the last auto" is right. "the camera finds it after the start" means that nothing was handed over. Then begin TeleOp with the back of the robot to a hive.'],
['Do not turn the turret by hand,','and do not press start before TeleOp begins.']])}

<h2 id="teleop">6. During TeleOp</h2><p>The turret needs about 6 s at the start to find its angle. Drive and collect meanwhile.</p>${table(['You see','What it means','What the driver does'],[
['"Position" says UNKNOWN','No tags seen yet. X and the hive guard are off','Turn the back to a hive, and stand still for a second'],
['Blue flash','Aim corrected a little','Keep playing'],
['Red flash','Aim corrected a lot. The position may be wrong too','Shoot as usual. Don\'t trust X. Watch the distance to the hive yourself'],
['Red and orange with POSITION IS OFF','Camera and odometry disagree','In a quiet moment, put the robot at the start position in the corner and press PS'],
['TURRET ANGLE WAS OFF','Corrected at the switch','Keep playing. Look at the encoder after the match'],
['TURRET ANGLE IS WRONG','The turret stopped too early on its way round','Press A to hold the turret at the back, and turn the robot to aim'],
['NOT ZEROED','The switch did not turn on, so the turret angle may be wrong','Stop aiming if the turret points the wrong way. Check the switch, and turn the turret to the back before INIT'],
['Balls stuck','','Dpad left, held: everything runs backward']])}
<p><b>If nothing helps:</b> press A, so that the turret stays at the back. Then stand in front of the raised side with your back to it and shoot. That works without camera and odometry. When the time is over, let go of the sticks and press stop (G404).</p>

<h2 id="after">7. After the match</h2>${steps([
['Before turning the robot off,','write down what you saw, with the time in the match.'],
['Copy the logs.',`They are in ${cd('FIRST/data')} on the Control Hub: ${cd('RunLog-(date).csv')} and ${cd('BatteryLog-(date).csv')}.`],
['Read the column "event" of the RunLog.','It has every warning with its time: "aim corrected by", "position off by", "turret", and "state" when the hive tips.'],
['Compare with your notes.','The first strange line is usually the cause, and the later ones follow from it.'],
['Same thing twice?','Go to the table below. Once may be bad luck, twice is a fault.'],
['Change the battery,','and do stage 1 again for the part that you repaired.']])}

<h2 id="symptoms">Symptom to cause</h2><p>Go from left to right. The first cause is the most common one.</p>${table(['Symptom','Look at','Likely causes, in this order'],[
['All balls miss to the same side','"Aim correction"','1. Turret not at the back at INIT. 2. Camera was bumped, so its angle on the turret is new. 3. Encoder cable'],
['All balls short or long','Wheel speed in the RunLog','1. Battery. 2. Worn wheel or balls. 3. '+cd('TARGET_VELOCITY')+' in '+cd('ShooterConfig')],
['Only the first or last ball misses','Wheel speed at each ball','1. Wheel had not recovered. 2. A ball was already touching the wheel'],
['The last ball stays in the robot, or two leave at once','"fired" in the RunLog, with the number of extra pulses','1. Loose set screw or hub at the feeder. 2. Worn or dirty feeder wheel. 3. Balls are squeezed more or less than before. 4. Two at once: shorter '+cd('PULSE_SECONDS')+' in '+cd('ShooterConfig')+'. Last one stays: longer '+cd('LAST_PULSE_SECONDS')],
['Turret does not move','"Turret" says HOLD, "Position" says UNKNOWN','1. A was pressed. 2. The camera is not connected or sees no hive. 3. Servo cable'],
['Turret turns without end or shakes','Turret angle in the telemetry','1. Encoder unplugged: the angle stays the same. 2. Slipping gear: the angle changes, but wrongly'],
['Wheel does not start','"Flywheel", "Intake"','1. Flower intake is down. 2. No ball in slot 1. 3. Motor cable'],
['Never shoots, "Feeder" waits','"Flywheel"','1. Wheel does not reach its speed: battery or friction. 2. A slot sensor flickers'],
['Wrong number of balls','The four ball lights','1. Dirty or bent sensor. 2. Cable. 3. Ball between two sensors'],
['Auto drives beside the flower','"Pose" and the real place','1. Placed wrong at INIT. 2. Pod does not touch the floor. 3. Slipped at the wall'],
['Auto does not see the tip','"Tags"','1. Camera off. 2. Turret points beside the hive. 3. A robot stood in between'],
['Robot is slow near the hive','"SLOWED BY THE HIVE"','1. That is the guard, as planned. 2. If it stands somewhere else, the position is wrong: PS'],
['App restarts','Log of the Robot Controller','1. Cable that moves. 2. Battery drops under load. 3. Static electricity']])}
<h2>How to find a new fault</h2>${steps([
['Make it happen again.','A fault that you can\'t repeat, you can\'t prove to be fixed.'],
['Is it the robot or the program?','Go back to the last program that worked. Still there? Then it is the robot.'],
['Cut it in half.','Test sensors alone, then motors alone, with the test programs. One half is fine, so look at the other.'],
['Measure, don\'t guess.','Every step has a number in the telemetry or in the log.'],
['Change one thing,','test it three times, and write it down.']])}`);
}
