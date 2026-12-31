// Moves the colors of the Archify output to the team colors: purple, blue, black, white and a little gold
const hsl=(r,g,b)=>{r/=255;g/=255;b/=255;const M=Math.max(r,g,b),m=Math.min(r,g,b),d=M-m,l=(M+m)/2;if(!d)return [0,0,l];const s=d/(1-Math.abs(2*l-1));let h=M==r?(g-b)/d%6:M==g?(b-r)/d+2:(r-g)/d+4;return [(h*60+360)%360,s,l]};
const rgb=(h,s,l)=>{const a=s*Math.min(l,1-l),f=n=>{const k=(n+h/30)%12;return Math.round(255*(l-a*Math.max(-1,Math.min(k-3,9-k,1))))};return [f(0),f(8),f(4)]};
const FIX={'244,245,247':[251,250,255],'2,6,23':[8,6,13],'19,44,54':[33,23,58]};
export function move(r,g,b){const x=FIX[[r,g,b]];if(x)return x;let [h,s,l]=hsl(r,g,b);if(s<.05)return [r,g,b];
 if(h>=205&&h<=240){return rgb(262,l<.13?s*.55:s*.6,l)}            // slate: neutral with a hint of purple
 if(h>=100&&h<176)return rgb(265,Math.min(s,.72),l<.4&&l>.2?l+.17:l<.6&&l>.45?.74:l);   // green: purple
 if(h>=176&&h<205)return rgb(222,Math.min(s,.8),l<.45&&l>.25?l+.1:l<.6&&l>.45?.7:l);     // cyan: blue
 if(h>240&&h<300)return rgb(262,.16,l>.9||l<.2?l:l<.7?.2:.93);        // violet: black or white
 if(l>.3&&l<.55)return rgb(43,.95,.34); if(l>=.55&&l<.8)return rgb(45,.88,.6); return rgb(44,s,l)} // red, orange: gold
const hex=a=>'#'+a.map(v=>v.toString(16).padStart(2,'0')).join('');
export const recolor=t=>t.replace(/(["':\s(,>])#([0-9a-fA-F]{6})([0-9a-fA-F]{2})?(?![0-9a-zA-Z_-])/g,(m,p,x,a='')=>p+hex(move(...[0,2,4].map(i=>parseInt(x.slice(i,i+2),16))))+a).replace(/rgba?\(\s*(\d+)\s*,\s*(\d+)\s*,\s*(\d+)/g,(m,r,g,b)=>m.slice(0,m.indexOf('(')+1)+move(+r,+g,+b).join(','));
