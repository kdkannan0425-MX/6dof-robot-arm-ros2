(()=>{
'use strict';
const pick=.45,baseZ=-3.43,scan=-3.05,inlet=-4.55,baseY=1.33;
const sequence=['Green','Red','Green','Missing','Green','Green'],offsets=[-13,16,4,-18,11,-6];
const palette={Green:[13,190,124],Red:[244,69,46],Blue:[53,127,246],Missing:[34,45,58]};
const clamp=x=>Math.min(1,Math.max(0,x)),smooth=x=>x*x*x*(10-15*x+6*x*x);
const frames=[.23,.53,.23,.55,1.13,.54,.22,.50,1.12];
const phases=['Locate','Approach','Grip','Lift','Transfer','Lower','Release','Retract','Return'];
function vision(b){
 const width=200,height=156,buf=new Uint8ClampedArray(width*height*4);
 const px=100+Math.round((b.x-scan)*100),py=78+Math.round(b.z*100);
 for(let y=0;y<height;y++)for(let x=0;x<width;x++){
  const d=(x-px)**2+(y-py)**2;
  const c=d<=((b.cap==='Missing'?12:19)**2)?palette[b.cap]:d<=28*28?[217,227,232]:[26,50,62];
  const k=(y*width+x)*4;buf[k]=c[0];buf[k+1]=c[1];buf[k+2]=c[2];buf[k+3]=255
 }
 let n=0,sx=0,sy=0;
 for(let k=0;k<buf.length;k+=4)if(buf[k]>195&&buf[k+1]>195&&buf[k+2]>195){n++;sx+=(k/4)%width;sy+=Math.floor(k/4/width)}
 if(n<500)return null;
 const x=Math.round(sx/n),y=Math.round(sy/n);
 let r=0,g=0,bv=0;
 for(let i=-6;i<=6;i++)for(let j=-6;j<=6;j++){const k=((y+i)*width+x+j)*4;r+=buf[k];g+=buf[k+1];bv+=buf[k+2]}
 const color=Math.max(r,g,bv)<16900?'Missing':g>r&&g>bv?'Green':r>bv?'Red':'Blue';
 return {id:b.id,color,ok:color==='Green',x,y,buf,offset:y-78,remaining:350-(x-100)}
}
function angles(a,r,h){
 const z=h+90,b=Math.acos((r*r+z*z-260*260-290*290)/(2*260*290));
 const shoulder=-Math.atan2(z,r)-Math.atan2(290*Math.sin(b),260+290*Math.cos(b));
 const D=180/Math.PI;
 return [a*D,shoulder*D,b*D,0,90-(shoulder+b)*D,a*D]
}
function initial(test=false){
 return {test,automatic:!test,queue:test?[...sequence]:[],speed:2.1,vel:0,run:true,done:false,clock:0,travel:0,fed:0,packed:0,fail:0,read:0,last:null,feed:null,carried:null,output:[],job:null,stage:-1,u:0,gap:64,q:angles(0,343,160),pose:[0,343,160]}
}
function pose(s){
 let a=0,r=343,h=160,gap=64;
 if(s.job){
  const side=s.job.ok?1:-1,angle=side*Math.PI/2,R=343+s.job.offset,grip=55;
  const pts=[[0,343,160,64],[0,R,160,64],[0,R,47,64],[0,R,47,grip],[0,R,160,grip],[angle,325,160,grip],[angle,325,47,grip],[angle,325,47,64],[angle,325,160,64],[0,343,160,64]];
  const f=smooth(clamp(s.u/frames[s.stage]));
  [a,r,h,gap]=pts[s.stage].map((p,i)=>p+(pts[s.stage+1][i]-p)*f)
 }
 s.q=angles(a,r,h);s.gap=gap;s.pose=[a,r,h];
 if(s.carried){const b=s.carried;b.x=pick+r*Math.sin(a)/100;b.z=baseZ+r*Math.cos(a)/100;b.y=baseY+(h-47)/100}
}
function stepCell(s,dt){
 if(!s.run||s.done)return;
 s.clock+=dt;
 for(let b of s.output){b.wait-=dt;if(b.wait<=0)b.x+=b.dir*1.75*dt}
 s.output=s.output.filter(b=>Math.abs(b.x-pick)<5.52);
 if(!s.feed&&(!s.job||s.stage>=4)&&(s.queue.length||s.automatic)){
  const cap=s.queue.shift()||sequence[s.fed%6],z=offsets[s.fed%6]/100;
  s.feed={id:++s.fed,cap,x:inlet,y:baseY,z,seen:null};
 }
 let b=s.feed;
 if(b&&!b.stopped){
  let rem=b.seen?(b.seen.stopAt-s.travel):10;
  const target=Math.min(s.speed,Math.sqrt(2*10*Math.max(0,rem)));
  s.vel=Math.max(s.vel-dt*10,Math.min(target,s.vel+dt*10));
  let dx=Math.min(rem,dt*s.vel);
  if(!b.seen&&b.x<scan&&b.x+dx>=scan)dx=scan-b.x;
  s.travel+=dx;b.x+=dx;
  if(!b.seen&&b.x>=scan-1e-7){
   b.seen=vision(b);if(!b.seen){s.run=false;s.fault=true;return}
   b.seen.stopAt=s.travel+b.seen.remaining/100;s.last=b.seen;s.read++;
  }
  if(b.seen&&s.travel>=b.seen.stopAt-1e-7){s.vel=0;b.stopped=true}
 }else s.vel=0;
 if(!s.job&&b&&b.stopped){s.stage=0;s.u=0;s.job=b.seen}
 if(s.job){
  s.u+=dt;pose(s);
  if(s.u>=frames[s.stage]){
   if(s.stage===2){s.carried=s.feed;s.feed=null}
   if(s.stage===6){
    const obj=s.carried;obj.dir=s.job.ok?1:-1;obj.wait=.33;s.output.push(obj);
    s.carried=null;if(s.job.ok)s.packed++;else s.fail++
   }
   s.u-=frames[s.stage];s.stage++;
   if(s.stage===frames.length){s.stage=-1;s.job=null;s.u=0}
  }
 }
 if(s.test&&!s.feed&&!s.job&&!s.queue.length){s.run=false;s.done=true}
}
function advanceCell(s,delta){while(delta>1e-8){const dt=Math.min(delta,.01);stepCell(s,dt);delta-=dt}}
if(typeof module!=='undefined')module.exports={initial,advanceCell,vision,angles,pose,frames,offsets};
if(typeof document==='undefined')return;
const by=id=>document.getElementById(id),panel=by('cell'),canvas=by('workcell');
let s=initial(),dirty=true,paint,top=false,previous=0,frame=null;
if(matchMedia('(prefers-reduced-motion: reduce)').matches)s.run=false;
const colors={Green:0x00b788,Blue:0x3486f6,Red:0xf4513c};

const tfPlans={"p0":[[343.0,0.0,160.0],[343.0,0.0,160.0],[343.0,0.0,160.0],[343.0,0.0,160.0],[343.0,0.0,160.0],[343.0,0.0,158.1861],[343.0,0.0,148.3027],[343.0,0.0,128.9016],[343.0,0.0,103.5],[343.0,0.0,78.0984],[343.0,0.0,58.6973],[343.0,0.0,48.8139],[343.0,0.0,47.0],[343.0,0.0,48.8139],[343.0,0.0,58.6973],[343.0,0.0,78.0984],[343.0,0.0,103.5],[343.0,0.0,128.9016],[343.0,0.0,148.3027],[343.0,0.0,158.1861],[343.0,0.0,160.0],[342.9936,0.1897,160.0],[342.9488,1.4408,160.0],[342.8149,4.6098,160.0],[342.498,10.3411,160.0],[341.8291,19.078,160.0],[340.5431,31.0686,160.0],[338.2758,46.369,160.0],[334.5809,64.8431,160.0],[328.9678,86.1632,160.0],[320.9545,109.8177,160.0],[310.1299,135.131,160.0],[296.2171,161.299,160.0],[279.1265,187.4423,160.0],[258.9908,212.6742,160.0],[236.1737,236.1737,160.0],[211.2505,257.2571,160.0],[184.9632,275.4347,160.0],[158.156,290.4451,160.0],[131.7028,302.2619,160.0],[106.4365,311.0725,160.0],[83.09,317.2345,160.0],[62.2531,321.2168,160.0],[44.3485,323.5356,160.0],[29.6226,324.6941,160.0],[18.1461,325.1329,160.0],[9.8188,325.1977,160.0],[4.3719,325.1247,160.0],[1.3656,325.0453,160.0],[0.1798,325.0063,160.0],[0.0,325.0,160.0],[0.0,325.0,158.1861],[0.0,325.0,148.3027],[0.0,325.0,128.9016],[0.0,325.0,103.5],[0.0,325.0,78.0984],[0.0,325.0,58.6973],[0.0,325.0,48.8139],[0.0,325.0,47.0]],"r0":[[343.0,0.0,160.0],[343.0,0.0,160.0],[343.0,0.0,160.0],[343.0,0.0,160.0],[343.0,0.0,160.0],[343.0,0.0,158.1861],[343.0,0.0,148.3027],[343.0,0.0,128.9016],[343.0,0.0,103.5],[343.0,0.0,78.0984],[343.0,0.0,58.6973],[343.0,0.0,48.8139],[343.0,0.0,47.0],[343.0,0.0,48.8139],[343.0,0.0,58.6973],[343.0,0.0,78.0984],[343.0,0.0,103.5],[343.0,0.0,128.9016],[343.0,0.0,148.3027],[343.0,0.0,158.1861],[343.0,0.0,160.0],[342.9936,-0.1897,160.0],[342.9488,-1.4408,160.0],[342.8149,-4.6098,160.0],[342.498,-10.3411,160.0],[341.8291,-19.078,160.0],[340.5431,-31.0686,160.0],[338.2758,-46.369,160.0],[334.5809,-64.8431,160.0],[328.9678,-86.1632,160.0],[320.9545,-109.8177,160.0],[310.1299,-135.131,160.0],[296.2171,-161.299,160.0],[279.1265,-187.4423,160.0],[258.9908,-212.6742,160.0],[236.1737,-236.1737,160.0],[211.2505,-257.2571,160.0],[184.9632,-275.4347,160.0],[158.156,-290.4451,160.0],[131.7028,-302.2619,160.0],[106.4365,-311.0725,160.0],[83.09,-317.2345,160.0],[62.2531,-321.2168,160.0],[44.3485,-323.5356,160.0],[29.6226,-324.6941,160.0],[18.1461,-325.1329,160.0],[9.8188,-325.1977,160.0],[4.3719,-325.1247,160.0],[1.3656,-325.0453,160.0],[0.1798,-325.0063,160.0],[0.0,-325.0,160.0],[0.0,-325.0,158.1861],[0.0,-325.0,148.3027],[0.0,-325.0,128.9016],[0.0,-325.0,103.5],[0.0,-325.0,78.0984],[0.0,-325.0,58.6973],[0.0,-325.0,48.8139],[0.0,-325.0,47.0]],"p-13":[[343.0,0.0,160.0],[341.6543,0.0,160.0],[336.5,0.0,160.0],[331.3457,0.0,160.0],[330.0,0.0,160.0],[330.0,0.0,158.1861],[330.0,0.0,148.3027],[330.0,0.0,128.9016],[330.0,0.0,103.5],[330.0,0.0,78.0984],[330.0,0.0,58.6973],[330.0,0.0,48.8139],[330.0,0.0,47.0],[330.0,0.0,48.8139],[330.0,0.0,58.6973],[330.0,0.0,78.0984],[330.0,0.0,103.5],[330.0,0.0,128.9016],[330.0,0.0,148.3027],[330.0,0.0,158.1861],[330.0,0.0,160.0],[329.9982,0.1825,160.0],[329.9837,1.3863,160.0],[329.9274,4.4365,160.0],[329.7536,9.9563,160.0],[329.31,18.3793,160.0],[328.3468,29.9559,160.0],[326.5132,44.7567,160.0],[323.3737,62.6711,160.0],[318.4429,83.4065,160.0],[311.236,106.4925,160.0],[301.3298,131.2966,160.0],[288.4242,157.0555,160.0],[272.3972,182.9234,160.0],[253.3414,208.0351,160.0],[231.5775,231.5775,160.0],[207.6396,252.8598,160.0],[182.2347,271.3717,160.0],[156.1825,286.8209,160.0],[130.3443,299.1442,160.0],[105.5533,308.491,160.0],[82.5528,315.1836,160.0],[61.9517,319.6614,160.0],[44.1954,322.4187,160.0],[29.5542,323.9442,160.0],[18.1204,324.6722,160.0],[9.8112,324.948,160.0],[4.3704,325.0134,160.0],[1.3654,325.0105,160.0],[0.1798,325.0017,160.0],[0.0,325.0,160.0],[0.0,325.0,158.1861],[0.0,325.0,148.3027],[0.0,325.0,128.9016],[0.0,325.0,103.5],[0.0,325.0,78.0984],[0.0,325.0,58.6973],[0.0,325.0,48.8139],[0.0,325.0,47.0]],"r-13":[[343.0,0.0,160.0],[341.6543,0.0,160.0],[336.5,0.0,160.0],[331.3457,0.0,160.0],[330.0,0.0,160.0],[330.0,0.0,158.1861],[330.0,0.0,148.3027],[330.0,0.0,128.9016],[330.0,0.0,103.5],[330.0,0.0,78.0984],[330.0,0.0,58.6973],[330.0,0.0,48.8139],[330.0,0.0,47.0],[330.0,0.0,48.8139],[330.0,0.0,58.6973],[330.0,0.0,78.0984],[330.0,0.0,103.5],[330.0,0.0,128.9016],[330.0,0.0,148.3027],[330.0,0.0,158.1861],[330.0,0.0,160.0],[329.9982,-0.1825,160.0],[329.9837,-1.3863,160.0],[329.9274,-4.4365,160.0],[329.7536,-9.9563,160.0],[329.31,-18.3793,160.0],[328.3468,-29.9559,160.0],[326.5132,-44.7567,160.0],[323.3737,-62.6711,160.0],[318.4429,-83.4065,160.0],[311.236,-106.4925,160.0],[301.3298,-131.2966,160.0],[288.4242,-157.0555,160.0],[272.3972,-182.9234,160.0],[253.3414,-208.0351,160.0],[231.5775,-231.5775,160.0],[207.6396,-252.8598,160.0],[182.2347,-271.3717,160.0],[156.1825,-286.8209,160.0],[130.3443,-299.1442,160.0],[105.5533,-308.491,160.0],[82.5528,-315.1836,160.0],[61.9517,-319.6614,160.0],[44.1954,-322.4187,160.0],[29.5542,-323.9442,160.0],[18.1204,-324.6722,160.0],[9.8112,-324.948,160.0],[4.3704,-325.0134,160.0],[1.3654,-325.0105,160.0],[0.1798,-325.0017,160.0],[0.0,-325.0,160.0],[0.0,-325.0,158.1861],[0.0,-325.0,148.3027],[0.0,-325.0,128.9016],[0.0,-325.0,103.5],[0.0,-325.0,78.0984],[0.0,-325.0,58.6973],[0.0,-325.0,48.8139],[0.0,-325.0,47.0]],"p16":[[343.0,0.0,160.0],[344.6563,0.0,160.0],[351.0,0.0,160.0],[357.3437,0.0,160.0],[359.0,0.0,160.0],[359.0,0.0,158.1861],[359.0,0.0,148.3027],[359.0,0.0,128.9016],[359.0,0.0,103.5],[359.0,0.0,78.0984],[359.0,0.0,58.6973],[359.0,0.0,48.8139],[359.0,0.0,47.0],[359.0,0.0,48.8139],[359.0,0.0,58.6973],[359.0,0.0,78.0984],[359.0,0.0,103.5],[359.0,0.0,128.9016],[359.0,0.0,148.3027],[359.0,0.0,158.1861],[359.0,0.0,160.0],[358.988,0.1985,160.0],[358.9059,1.5078,160.0],[358.6765,4.8231,160.0],[358.1834,10.8147,160.0],[357.2373,19.9379,160.0],[355.5541,32.438,160.0],[352.7528,48.3535,160.0],[348.3743,67.5163,160.0],[341.9216,89.556,160.0],[332.9157,113.9104,160.0],[320.9608,139.8503,160.0],[305.8082,166.5216,160.0],[287.4087,193.0041,160.0],[265.9439,218.3839,160.0],[241.8305,241.8305,160.0],[215.6947,262.6691,160.0],[188.3213,280.4354,160.0],[160.5849,294.9057,160.0],[133.3747,306.0991,160.0],[107.5236,314.2497,160.0],[83.7511,319.7586,160.0],[62.6241,323.1311,160.0],[44.537,324.9104,160.0],[29.7068,325.617,160.0],[18.1778,325.6999,160.0],[9.8281,325.505,160.0],[4.3737,325.2616,160.0],[1.3658,325.0881,160.0],[0.1798,325.0119,160.0],[0.0,325.0,160.0],[0.0,325.0,158.1861],[0.0,325.0,148.3027],[0.0,325.0,128.9016],[0.0,325.0,103.5],[0.0,325.0,78.0984],[0.0,325.0,58.6973],[0.0,325.0,48.8139],[0.0,325.0,47.0]],"r16":[[343.0,0.0,160.0],[344.6563,0.0,160.0],[351.0,0.0,160.0],[357.3437,0.0,160.0],[359.0,0.0,160.0],[359.0,0.0,158.1861],[359.0,0.0,148.3027],[359.0,0.0,128.9016],[359.0,0.0,103.5],[359.0,0.0,78.0984],[359.0,0.0,58.6973],[359.0,0.0,48.8139],[359.0,0.0,47.0],[359.0,0.0,48.8139],[359.0,0.0,58.6973],[359.0,0.0,78.0984],[359.0,0.0,103.5],[359.0,0.0,128.9016],[359.0,0.0,148.3027],[359.0,0.0,158.1861],[359.0,0.0,160.0],[358.988,-0.1985,160.0],[358.9059,-1.5078,160.0],[358.6765,-4.8231,160.0],[358.1834,-10.8147,160.0],[357.2373,-19.9379,160.0],[355.5541,-32.438,160.0],[352.7528,-48.3535,160.0],[348.3743,-67.5163,160.0],[341.9216,-89.556,160.0],[332.9157,-113.9104,160.0],[320.9608,-139.8503,160.0],[305.8082,-166.5216,160.0],[287.4087,-193.0041,160.0],[265.9439,-218.3839,160.0],[241.8305,-241.8305,160.0],[215.6947,-262.6691,160.0],[188.3213,-280.4354,160.0],[160.5849,-294.9057,160.0],[133.3747,-306.0991,160.0],[107.5236,-314.2497,160.0],[83.7511,-319.7586,160.0],[62.6241,-323.1311,160.0],[44.537,-324.9104,160.0],[29.7068,-325.617,160.0],[18.1778,-325.6999,160.0],[9.8281,-325.505,160.0],[4.3737,-325.2616,160.0],[1.3658,-325.0881,160.0],[0.1798,-325.0119,160.0],[0.0,-325.0,160.0],[0.0,-325.0,158.1861],[0.0,-325.0,148.3027],[0.0,-325.0,128.9016],[0.0,-325.0,103.5],[0.0,-325.0,78.0984],[0.0,-325.0,58.6973],[0.0,-325.0,48.8139],[0.0,-325.0,47.0]],"p4":[[343.0,0.0,160.0],[343.4141,0.0,160.0],[345.0,0.0,160.0],[346.5859,0.0,160.0],[347.0,0.0,160.0],[347.0,0.0,158.1861],[347.0,0.0,148.3027],[347.0,0.0,128.9016],[347.0,0.0,103.5],[347.0,0.0,78.0984],[347.0,0.0,58.6973],[347.0,0.0,48.8139],[347.0,0.0,47.0],[347.0,0.0,48.8139],[347.0,0.0,58.6973],[347.0,0.0,78.0984],[347.0,0.0,103.5],[347.0,0.0,128.9016],[347.0,0.0,148.3027],[347.0,0.0,158.1861],[347.0,0.0,160.0],[346.9922,0.1919,160.0],[346.9381,1.4576,160.0],[346.7803,4.6631,160.0],[346.4194,10.4595,160.0],[345.6812,19.293,160.0],[344.2959,31.4109,160.0],[341.895,46.8651,160.0],[338.0292,65.5114,160.0],[332.2062,87.0114,160.0],[323.9448,110.8409,160.0],[312.8376,136.3109,160.0],[298.6149,162.6046,160.0],[281.197,188.8328,160.0],[260.7291,214.1016,160.0],[237.5879,237.5879,160.0],[212.3616,258.6101,160.0],[185.8027,276.6849,160.0],[158.7632,291.5603,160.0],[132.1207,303.2212,160.0],[106.7083,311.8668,160.0],[83.2553,317.8655,160.0],[62.3458,321.6954,160.0],[44.3956,323.8793,160.0],[29.6437,324.9248,160.0],[18.154,325.2747,160.0],[9.8211,325.2745,160.0],[4.3724,325.1589,160.0],[1.3656,325.056,160.0],[0.1798,325.0077,160.0],[0.0,325.0,160.0],[0.0,325.0,158.1861],[0.0,325.0,148.3027],[0.0,325.0,128.9016],[0.0,325.0,103.5],[0.0,325.0,78.0984],[0.0,325.0,58.6973],[0.0,325.0,48.8139],[0.0,325.0,47.0]],"r4":[[343.0,0.0,160.0],[343.4141,0.0,160.0],[345.0,0.0,160.0],[346.5859,0.0,160.0],[347.0,0.0,160.0],[347.0,0.0,158.1861],[347.0,0.0,148.3027],[347.0,0.0,128.9016],[347.0,0.0,103.5],[347.0,0.0,78.0984],[347.0,0.0,58.6973],[347.0,0.0,48.8139],[347.0,0.0,47.0],[347.0,0.0,48.8139],[347.0,0.0,58.6973],[347.0,0.0,78.0984],[347.0,0.0,103.5],[347.0,0.0,128.9016],[347.0,0.0,148.3027],[347.0,0.0,158.1861],[347.0,0.0,160.0],[346.9922,-0.1919,160.0],[346.9381,-1.4576,160.0],[346.7803,-4.6631,160.0],[346.4194,-10.4595,160.0],[345.6812,-19.293,160.0],[344.2959,-31.4109,160.0],[341.895,-46.8651,160.0],[338.0292,-65.5114,160.0],[332.2062,-87.0114,160.0],[323.9448,-110.8409,160.0],[312.8376,-136.3109,160.0],[298.6149,-162.6046,160.0],[281.197,-188.8328,160.0],[260.7291,-214.1016,160.0],[237.5879,-237.5879,160.0],[212.3616,-258.6101,160.0],[185.8027,-276.6849,160.0],[158.7632,-291.5603,160.0],[132.1207,-303.2212,160.0],[106.7083,-311.8668,160.0],[83.2553,-317.8655,160.0],[62.3458,-321.6954,160.0],[44.3956,-323.8793,160.0],[29.6437,-324.9248,160.0],[18.154,-325.2747,160.0],[9.8211,-325.2745,160.0],[4.3724,-325.1589,160.0],[1.3656,-325.056,160.0],[0.1798,-325.0077,160.0],[0.0,-325.0,160.0],[0.0,-325.0,158.1861],[0.0,-325.0,148.3027],[0.0,-325.0,128.9016],[0.0,-325.0,103.5],[0.0,-325.0,78.0984],[0.0,-325.0,58.6973],[0.0,-325.0,48.8139],[0.0,-325.0,47.0]],"p-18":[[343.0,0.0,160.0],[341.1367,0.0,160.0],[334.0,0.0,160.0],[326.8633,0.0,160.0],[325.0,0.0,160.0],[325.0,0.0,158.1861],[325.0,0.0,148.3027],[325.0,0.0,128.9016],[325.0,0.0,103.5],[325.0,0.0,78.0984],[325.0,0.0,58.6973],[325.0,0.0,48.8139],[325.0,0.0,47.0],[325.0,0.0,48.8139],[325.0,0.0,58.6973],[325.0,0.0,78.0984],[325.0,0.0,103.5],[325.0,0.0,128.9016],[325.0,0.0,148.3027],[325.0,0.0,158.1861],[325.0,0.0,160.0],[325.0,0.1797,160.0],[324.9971,1.3654,160.0],[324.9706,4.3698,160.0],[324.852,9.8083,160.0],[324.495,18.1105,160.0],[323.6558,29.5279,160.0],[321.9891,44.1365,160.0],[319.0632,61.8357,160.0],[314.3948,82.3462,160.0],[307.4982,105.2135,160.0],[297.9451,129.8218,160.0],[285.427,155.4234,160.0],[269.809,181.1853,160.0],[251.1685,206.2508,160.0],[229.8097,229.8097,160.0],[206.2508,251.1685,160.0],[181.1853,269.809,160.0],[155.4234,285.427,160.0],[129.8218,297.9451,160.0],[105.2135,307.4982,160.0],[82.3462,314.3948,160.0],[61.8357,319.0632,160.0],[44.1365,321.9891,160.0],[29.5279,323.6558,160.0],[18.1105,324.495,160.0],[9.8083,324.852,160.0],[4.3698,324.9706,160.0],[1.3654,324.9971,160.0],[0.1797,325.0,160.0],[0.0,325.0,160.0],[0.0,325.0,158.1861],[0.0,325.0,148.3027],[0.0,325.0,128.9016],[0.0,325.0,103.5],[0.0,325.0,78.0984],[0.0,325.0,58.6973],[0.0,325.0,48.8139],[0.0,325.0,47.0]],"r-18":[[343.0,0.0,160.0],[341.1367,0.0,160.0],[334.0,0.0,160.0],[326.8633,0.0,160.0],[325.0,0.0,160.0],[325.0,0.0,158.1861],[325.0,0.0,148.3027],[325.0,0.0,128.9016],[325.0,0.0,103.5],[325.0,0.0,78.0984],[325.0,0.0,58.6973],[325.0,0.0,48.8139],[325.0,0.0,47.0],[325.0,0.0,48.8139],[325.0,0.0,58.6973],[325.0,0.0,78.0984],[325.0,0.0,103.5],[325.0,0.0,128.9016],[325.0,0.0,148.3027],[325.0,0.0,158.1861],[325.0,0.0,160.0],[325.0,-0.1797,160.0],[324.9971,-1.3654,160.0],[324.9706,-4.3698,160.0],[324.852,-9.8083,160.0],[324.495,-18.1105,160.0],[323.6558,-29.5279,160.0],[321.9891,-44.1365,160.0],[319.0632,-61.8357,160.0],[314.3948,-82.3462,160.0],[307.4982,-105.2135,160.0],[297.9451,-129.8218,160.0],[285.427,-155.4234,160.0],[269.809,-181.1853,160.0],[251.1685,-206.2508,160.0],[229.8097,-229.8097,160.0],[206.2508,-251.1685,160.0],[181.1853,-269.809,160.0],[155.4234,-285.427,160.0],[129.8218,-297.9451,160.0],[105.2135,-307.4982,160.0],[82.3462,-314.3948,160.0],[61.8357,-319.0632,160.0],[44.1365,-321.9891,160.0],[29.5279,-323.6558,160.0],[18.1105,-324.495,160.0],[9.8083,-324.852,160.0],[4.3698,-324.9706,160.0],[1.3654,-324.9971,160.0],[0.1797,-325.0,160.0],[0.0,-325.0,160.0],[0.0,-325.0,158.1861],[0.0,-325.0,148.3027],[0.0,-325.0,128.9016],[0.0,-325.0,103.5],[0.0,-325.0,78.0984],[0.0,-325.0,58.6973],[0.0,-325.0,48.8139],[0.0,-325.0,47.0]],"p11":[[343.0,0.0,160.0],[344.1387,0.0,160.0],[348.5,0.0,160.0],[352.8613,0.0,160.0],[354.0,0.0,160.0],[354.0,0.0,158.1861],[354.0,0.0,148.3027],[354.0,0.0,128.9016],[354.0,0.0,103.5],[354.0,0.0,78.0984],[354.0,0.0,58.6973],[354.0,0.0,48.8139],[354.0,0.0,47.0],[354.0,0.0,48.8139],[354.0,0.0,58.6973],[354.0,0.0,78.0984],[354.0,0.0,103.5],[354.0,0.0,128.9016],[354.0,0.0,148.3027],[354.0,0.0,158.1861],[354.0,0.0,160.0],[353.9897,0.1958,160.0],[353.9193,1.4869,160.0],[353.7198,4.7564,160.0],[353.2817,10.6667,160.0],[352.4222,19.6692,160.0],[350.8632,32.0101,160.0],[348.2287,47.7333,160.0],[344.0639,66.6809,160.0],[337.8735,88.4958,160.0],[329.1778,112.6314,160.0],[317.5762,138.3755,160.0],[302.811,164.8896,160.0],[284.8205,191.2661,160.0],[263.7711,216.5996,160.0],[240.0628,240.0628,160.0],[214.3059,260.9779,160.0],[187.2719,278.8727,160.0],[159.8259,293.5118,160.0],[132.8522,304.9,160.0],[107.1839,313.2568,160.0],[83.5445,318.9698,160.0],[62.5082,322.5329,160.0],[44.4781,324.4808,160.0],[29.6805,325.3286,160.0],[18.1679,325.5227,160.0],[9.8252,325.409,160.0],[4.3732,325.2188,160.0],[1.3657,325.0747,160.0],[0.1798,325.0102,160.0],[0.0,325.0,160.0],[0.0,325.0,158.1861],[0.0,325.0,148.3027],[0.0,325.0,128.9016],[0.0,325.0,103.5],[0.0,325.0,78.0984],[0.0,325.0,58.6973],[0.0,325.0,48.8139],[0.0,325.0,47.0]],"r11":[[343.0,0.0,160.0],[344.1387,0.0,160.0],[348.5,0.0,160.0],[352.8613,0.0,160.0],[354.0,0.0,160.0],[354.0,0.0,158.1861],[354.0,0.0,148.3027],[354.0,0.0,128.9016],[354.0,0.0,103.5],[354.0,0.0,78.0984],[354.0,0.0,58.6973],[354.0,0.0,48.8139],[354.0,0.0,47.0],[354.0,0.0,48.8139],[354.0,0.0,58.6973],[354.0,0.0,78.0984],[354.0,0.0,103.5],[354.0,0.0,128.9016],[354.0,0.0,148.3027],[354.0,0.0,158.1861],[354.0,0.0,160.0],[353.9897,-0.1958,160.0],[353.9193,-1.4869,160.0],[353.7198,-4.7564,160.0],[353.2817,-10.6667,160.0],[352.4222,-19.6692,160.0],[350.8632,-32.0101,160.0],[348.2287,-47.7333,160.0],[344.0639,-66.6809,160.0],[337.8735,-88.4958,160.0],[329.1778,-112.6314,160.0],[317.5762,-138.3755,160.0],[302.811,-164.8896,160.0],[284.8205,-191.2661,160.0],[263.7711,-216.5996,160.0],[240.0628,-240.0628,160.0],[214.3059,-260.9779,160.0],[187.2719,-278.8727,160.0],[159.8259,-293.5118,160.0],[132.8522,-304.9,160.0],[107.1839,-313.2568,160.0],[83.5445,-318.9698,160.0],[62.5082,-322.5329,160.0],[44.4781,-324.4808,160.0],[29.6805,-325.3286,160.0],[18.1679,-325.5227,160.0],[9.8252,-325.409,160.0],[4.3732,-325.2188,160.0],[1.3657,-325.0747,160.0],[0.1798,-325.0102,160.0],[0.0,-325.0,160.0],[0.0,-325.0,158.1861],[0.0,-325.0,148.3027],[0.0,-325.0,128.9016],[0.0,-325.0,103.5],[0.0,-325.0,78.0984],[0.0,-325.0,58.6973],[0.0,-325.0,48.8139],[0.0,-325.0,47.0]],"p-6":[[343.0,0.0,160.0],[342.3789,0.0,160.0],[340.0,0.0,160.0],[337.6211,0.0,160.0],[337.0,0.0,160.0],[337.0,0.0,158.1861],[337.0,0.0,148.3027],[337.0,0.0,128.9016],[337.0,0.0,103.5],[337.0,0.0,78.0984],[337.0,0.0,58.6973],[337.0,0.0,48.8139],[337.0,0.0,47.0],[337.0,0.0,48.8139],[337.0,0.0,58.6973],[337.0,0.0,78.0984],[337.0,0.0,103.5],[337.0,0.0,128.9016],[337.0,0.0,148.3027],[337.0,0.0,158.1861],[337.0,0.0,160.0],[336.9957,0.1864,160.0],[336.9649,1.4157,160.0],[336.8668,4.5298,160.0],[336.616,10.1635,160.0],[336.0511,18.7555,160.0],[334.914,30.555,160.0],[332.8469,45.6249,160.0],[329.4083,63.8406,160.0],[324.1101,84.8909,160.0],[316.469,108.283,160.0],[306.0683,133.3613,160.0],[292.6204,159.3404,160.0],[276.0206,185.3567,160.0],[256.3834,210.5331,160.0],[234.0523,234.0523,160.0],[209.5839,255.2275,160.0],[183.7039,273.5595,160.0],[157.2451,288.7724,160.0],[131.0758,300.823,160.0],[106.0289,309.881,160.0],[82.8421,316.2879,160.0],[62.114,320.4989,160.0],[44.2779,323.0201,160.0],[29.591,324.348,160.0],[18.1343,324.9203,160.0],[9.8153,325.0824,160.0],[4.3712,325.0733,160.0],[1.3655,325.0292,160.0],[0.1798,325.0042,160.0],[0.0,325.0,160.0],[0.0,325.0,158.1861],[0.0,325.0,148.3027],[0.0,325.0,128.9016],[0.0,325.0,103.5],[0.0,325.0,78.0984],[0.0,325.0,58.6973],[0.0,325.0,48.8139],[0.0,325.0,47.0]],"r-6":[[343.0,0.0,160.0],[342.3789,0.0,160.0],[340.0,0.0,160.0],[337.6211,0.0,160.0],[337.0,0.0,160.0],[337.0,0.0,158.1861],[337.0,0.0,148.3027],[337.0,0.0,128.9016],[337.0,0.0,103.5],[337.0,0.0,78.0984],[337.0,0.0,58.6973],[337.0,0.0,48.8139],[337.0,0.0,47.0],[337.0,0.0,48.8139],[337.0,0.0,58.6973],[337.0,0.0,78.0984],[337.0,0.0,103.5],[337.0,0.0,128.9016],[337.0,0.0,148.3027],[337.0,0.0,158.1861],[337.0,0.0,160.0],[336.9957,-0.1864,160.0],[336.9649,-1.4157,160.0],[336.8668,-4.5298,160.0],[336.616,-10.1635,160.0],[336.0511,-18.7555,160.0],[334.914,-30.555,160.0],[332.8469,-45.6249,160.0],[329.4083,-63.8406,160.0],[324.1101,-84.8909,160.0],[316.469,-108.283,160.0],[306.0683,-133.3613,160.0],[292.6204,-159.3404,160.0],[276.0206,-185.3567,160.0],[256.3834,-210.5331,160.0],[234.0523,-234.0523,160.0],[209.5839,-255.2275,160.0],[183.7039,-273.5595,160.0],[157.2451,-288.7724,160.0],[131.0758,-300.823,160.0],[106.0289,-309.881,160.0],[82.8421,-316.2879,160.0],[62.114,-320.4989,160.0],[44.2779,-323.0201,160.0],[29.591,-324.348,160.0],[18.1343,-324.9203,160.0],[9.8153,-325.0824,160.0],[4.3712,-325.0733,160.0],[1.3655,-325.0292,160.0],[0.1798,-325.0042,160.0],[0.0,-325.0,160.0],[0.0,-325.0,158.1861],[0.0,-325.0,148.3027],[0.0,-325.0,128.9016],[0.0,-325.0,103.5],[0.0,-325.0,78.0984],[0.0,-325.0,58.6973],[0.0,-325.0,48.8139],[0.0,-325.0,47.0]]};

// Browser camera and projection of robot_state_publisher samples in base_link.
const orbit={yaw:.26,pitch:.55,zoom:1};
const overlay=by('tfHUD'),hud=overlay.getContext('2d');
const layers=['showTF','showPath','showFOV','showGrid'].map(by);
const [framesOn,pathsOn,visionOn,gridOn]=layers;
layers.forEach(el=>el.onchange=()=>{dirty=true});
function changeView(yaw,pitch,zoom){
 orbit.yaw=yaw;orbit.pitch=Math.max(.11,Math.min(1.53,pitch));
 orbit.zoom=Math.min(2.65,Math.max(.7,zoom));dirty=true;
 by('closer').disabled=orbit.zoom>=2.65;by('farther').disabled=orbit.zoom<=.7;
 by('cellView').textContent=top?'3D view':'Top view'
}
function zoomBy(step){changeView(orbit.yaw,orbit.pitch,orbit.zoom*step)}
function orbitBy(x,y){top=false;changeView(orbit.yaw+x,orbit.pitch+y,orbit.zoom)}
by('camHome').onclick=()=>{top=false;changeView(.26,.55,1)};
by('closer').onclick=()=>zoomBy(1.18);by('farther').onclick=()=>zoomBy(1/1.18);
let dragPoint=null;
canvas.onpointerdown=e=>{if(e.button!==0||dragPoint)return;canvas.setPointerCapture(e.pointerId);dragPoint=[e.clientX,e.clientY,e.pointerId]};
canvas.onpointermove=e=>{
 if(!dragPoint||dragPoint[2]!==e.pointerId)return;
 const dx=e.clientX-dragPoint[0],dy=e.clientY-dragPoint[1];
 if(Math.abs(dx)+Math.abs(dy)<2)return;
 orbitBy(-dx*.008,dy*.007);dragPoint=[e.clientX,e.clientY,e.pointerId]
};
canvas.onlostpointercapture=()=>dragPoint=null;
canvas.onkeydown=e=>{
 const fn={ArrowRight:()=>orbitBy(.12,0),ArrowLeft:()=>orbitBy(-.12,0),ArrowUp:()=>orbitBy(0,.1),ArrowDown:()=>orbitBy(0,-.1),Home:()=>by('camHome').click(),'+':()=>zoomBy(1.18),'=':()=>zoomBy(1.18),'-':()=>zoomBy(1/1.18)}[e.key];
 if(fn){e.preventDefault();fn()}
};
const traces=['#56dccc','#ffa676','#72adff','#d99dfd','#f9d063','#f38bb6'];
const plot=by('qHistory').getContext('2d');
let historyRows=[],lastPlot=-1;
function chart(){
 if(s.clock===lastPlot||s.clock>lastPlot&&s.clock-lastPlot<.045)return;
 if(s.clock<lastPlot)historyRows=[];
 lastPlot=s.clock;historyRows.push([s.clock,s.q]);
 while(historyRows.length>1&&historyRows[1][0]<s.clock-6)historyRows.shift();
 const g=plot;
 g.clearRect(0,0,640,130);
 for(let y of [13,65,117]){
  g.strokeStyle=y===65?'#486574':'#203e4e';g.lineWidth=1;
  g.beginPath();g.moveTo(0,y);g.lineTo(640,y);g.stroke()
 }
 for(let x=0;x<=640;x+=640/6){
  g.strokeStyle='#203e4e';g.beginPath();g.moveTo(x,0);g.lineTo(x,130);g.stroke()
 }
 traces.forEach((color,i)=>{
  g.strokeStyle=color;g.lineWidth=2.8;g.beginPath();
  for(const [t,q] of historyRows)g.lineTo(639-(s.clock-t)*106.5,65-q[i]*.54);
  g.stroke()
 })
}
function drawFrames(T,cam,base,chain,w,h,px){
 const W=Math.floor(w*px),H=Math.floor(h*px);
 if(overlay.width!==W||overlay.height!==H){overlay.width=W;overlay.height=H}
 const g=hud;g.setTransform(px,0,0,px,0,0);g.clearRect(0,0,w,h);
 const small=w<505,scale=small?.78:1;
 const vec=(...p)=>new T.Vector3(...p);
 function screen(v){v.project(cam);return [(1+v.x)*w/2,(1-v.y)*h/2]}
 function xyz(p){return screen(vec(...p).applyMatrix4(base.matrixWorld))}
 function line(points,stroke,size,dash=[]){
  g.strokeStyle=stroke;g.lineWidth=size;g.beginPath();g.setLineDash(dash);g.lineJoin='round';
  for(const pt of points)g.lineTo(...pt);g.stroke();g.setLineDash([])
 }
 function point(p,r,color){
  g.fillStyle=color;g.beginPath();g.arc(...p,r,0,Math.PI*2);g.fill()
 }
 function tag(p,name,color,ox,oy){
  g.font='600 '+(small?10:12)+'px Consolas, monospace';
  const width=g.measureText(name).width+13;
  const x=Math.max(4,Math.min(w-width-4,p[0]+ox*scale-(ox<0?width:0)));
  const y=Math.max(8,Math.min(h-24,p[1]+oy*scale-10));
  line([p,[ox<0?x+width:x,y+10]],color,1);
  g.fillStyle='#071621ee';g.fillRect(x,y,width,20);g.fillStyle=color;g.fillText(name,x+6,y+14)
 }
 const axisColors=['#ff655f','#7bf08d','#61a8ff'];
 function axis(matrix,pt,length,label,ox,oy,origin){
  const project=v=>screen(vec(...v).applyMatrix4(matrix));
  const pos=project(pt),a=origin||pos;
  for(let j=0;j<3;j++){
   const end=[...pt];end[j]+=length;
   let [x,y]=project(end);x-=pos[0];y-=pos[1];
   if(origin){const f=22*scale/length; x*=f;y*=f}
   const b=[a[0]+x,a[1]+y],d=Math.hypot(x,y),color=axisColors[j];
   if(d<2)continue;
   line([a,b],'#071925aa',4.5*scale);line([a,b],color,2.5*scale);
   const dx=x/d,dy=y/d;
   g.fillStyle=color;g.beginPath();g.moveTo(...b);
   for(const i of [-1,1])g.lineTo(b[0]-dx*7*scale+i*dy*3.5*scale,b[1]-dy*7*scale-i*dx*3.5*scale);
   g.fill();
   if(origin){g.font='bold 11px monospace';g.fillText('XYZ'[j],b[0]+dx*8-3,b[1]+dy*8+4)}
  }
  point(a,2.5,'white');
  if(label)tag(a,label,'#d6ebff',ox,oy);
 }
 if(visionOn.checked){
  const corners=[[-1,-.78],[1,-.78],[1,.78],[-1,.78]].map(([x,z])=>screen(vec(scan+x,baseY,z)));
  const eye=screen(vec(scan,2.98,0));
  const aqua='#53dcff';
  for(let i=0;i<4;i++){
   const a=corners[i],b=corners[(i+1)%4];
   g.beginPath();g.moveTo(...eye);g.lineTo(...a);g.lineTo(...b);g.closePath();g.fillStyle='#29cdff13';g.fill();
   line([eye,a],'#70deffba',1,[4,3])
  }
  line([...corners,corners[0]],aqua,1.3);
  if(!small)tag(eye,'camera',aqua,-20,-17)
 }
 const job=s.job||s.feed?.seen||s.last,key=by('pathKey');
 key.hidden=!pathsOn.checked;
 if(pathsOn.checked){
  const ok=job?.ok??true;
  const pts=tfPlans[(ok?'p':'r')+(job?.offset??0)].map(xyz);
  const color=!job?'#a2eaff':ok?'#5affd1':'#ffb662';
  const title=!job?'Preview · Pack':(job===s.last&&!s.job&&!s.feed?.seen?'Last':'Plan')+(ok?' · Pack':' · Rework');
  if(key.textContent!==title){key.textContent=title;key.style.color=color}
  line(pts,'#041b28bd',5*scale);line(pts,color,2.6*scale,[6,3]);
  for(const i of [12,20,50,58]){point(pts[i],5*scale,'#051f2b');point(pts[i],3.4*scale,color)}
 }
 if(framesOn.checked){
  axis(base.matrixWorld,[0,0,0],67,small?'':'base_link',-24,21);
  axis(chain[6].matrixWorld,[180,0,0],68,small?'':'tool_frame',24,-24);
  const m=new T.Matrix4().makeRotationFromQuaternion(base.quaternion);
  const f=w/(cam.right-cam.left);m.scale(vec(1/f,1/f,1/f));
  axis(m,[0,0,0],1,null,0,0,[small?29:39,h-(small?27:36)])
 }
}

function model(){
 const T=THREE,renderer=new T.WebGLRenderer({canvas,antialias:true,alpha:false}),scene=new T.Scene(),cam=new T.OrthographicCamera(-6,6,4,-4,.1,80);
 renderer.setPixelRatio(Math.min(devicePixelRatio||1,1.6));scene.background=new T.Color(0xdce6ec);
 renderer.shadowMap.enabled=true;renderer.shadowMap.type=T.PCFSoftShadowMap;
 const sun=new T.DirectionalLight(0xfff6eb,2.15);sun.position.set(-4,10,6);sun.castShadow=true;Object.assign(sun.shadow.camera,{left:-8,right:8,top:7,bottom:-7,near:.1,far:30});sun.shadow.mapSize.set(1024,1024);sun.shadow.normalBias=.012;sun.shadow.bias=-.0004;scene.add(sun);
 const fill=new T.HemisphereLight(0xffffff,0xb2c4d5,1.94);scene.add(fill);
 const dark=0x203746,al=0xb6c5ce,steel=0x6e8798,black=0x122430,orange=0xf5a337,white=0xe4ecf2;
 const mats=new Map(),unit=new T.BoxGeometry(1,1,1),cyl=new T.CylinderGeometry(1,1,1,28);
 function mat(k){if(typeof k!=='number')return k;if(!mats.has(k))mats.set(k,new T.MeshStandardMaterial({color:k,metalness:k===al||k===steel?.36:.09,roughness:.5}));return mats.get(k)}
 function mesh(parent,geo,k,x,y,z){let m=new T.Mesh(geo,mat(k));m.position.set(x,y,z);parent.add(m);m.castShadow=m.receiveShadow=true;return m}
 function box(x,y,z,w,h,d,k,parent=scene){let m=mesh(parent,unit,k,x,y,z);m.scale.set(w,h,d);return m}
 function pin(x,y,z,r,l,k,axis='y',parent=scene){let m=mesh(parent,cyl,k,x,y,z);m.scale.set(r,l,r);if(axis==='z')m.rotation.x=Math.PI/2;if(axis==='x')m.rotation.z=Math.PI/2;return m}
 function textPlate(text,x,y,z,width,angle=0){
  const a=document.createElement('canvas');a.width=512;a.height=100;
  const p=a.getContext('2d');p.fillStyle='#102734';p.fillRect(0,0,512,100);p.fillStyle='#effaff';p.font='bold 62px Arial';p.textAlign='center';p.fillText(text,256,73);
  const tex=new T.CanvasTexture(a);tex.colorSpace=T.SRGBColorSpace;
  let m=mesh(scene,new T.PlaneGeometry(width,width/5.12),new T.MeshBasicMaterial({map:tex}),x,y,z);m.rotation.x=angle;m.castShadow=false
 }
 const floor=box(0,-.081,0,60,.15,60,0xd1dce4);floor.castShadow=false;
 const grid=new T.GridHelper(38,38,0x95abb9,0xb3c4cf);grid.material.opacity=.36;grid.material.transparent=true;scene.add(grid);
 for(const x of [-4.25,-.52,4.25]){
  for(let z of [-.76,.76]){box(x,.56,z,.21,1.08,.21,steel);box(x,.58,z+.11,.054,.95,.01,dark);pin(x,.07,z,.19,.14,dark);box(x,1,z,.39,.2,.32,al)}
  box(x,.36,0,.16,.12,1.55,steel)
 }
 box(0,1.055,0,9.8,.35,1.86,dark);box(0,1.27,0,9.8,.06,1.87,0x2d4756);
 const rollers=[];
 for(let i of [-1,1]){
  const drum=pin(i*4.9,1.09,0,.215,1.92,black,'z');rollers.push(drum);
  pin(i*4.9,1.09,.99,.24,.15,al,'z');pin(i*4.9,1.09,1.08,.097,.05,steel,'z');
  box(0,1.08,i*.995,9.85,.37,.14,al);box(0,1.12,i*1.068,9.73,.045,.012,steel);
  for(let x=-4.6;x<4.8;x+=.65)pin(x,1.025,1.077,.033,.026,dark,'z')
 }
 for(let z of [-.94,.94])for(const [x,w] of [[-1.91,5.68],[3.54,2.42]]){box(x,1.4,z,w,.09,.07,steel);for(let i of [-1,1])box(x+i*(w/2-.12),1.32,z,.08,.23,.12,dark)}
 const strips=[];for(let i=0;i<28;i++){const m=box(0,1.305,0,.022,.012,1.84,0x49616d);m.castShadow=false;strips.push(m)}
 // Drive motor and shaft
 pin(-4.53,1,1.32,.32,.56,steel,'z');pin(-4.53,1,1.63,.27,.39,0x276a86,'z');
 for(let i=0;i<5;i++)pin(-4.53,1,1.51+i*.062,.30,.03,dark,'z');pin(-4.53,1,1.86,.24,.1,steel,'z');
 for(let z of [-1.04,1.04]){box(-4.55,1.48,z,.18,.56,.17,dark);box(-4.55,1.7,z,.24,.22,.2,orange)}
 const beam=box(-4.55,1.53,0,.017,.022,1.95,new T.MeshBasicMaterial({color:0xff5042}));beam.castShadow=false;
 // Cantilever inspection head
 box(scan,2.3,-1.12,.23,2.66,.21,al);box(scan,3.58,-.52,.25,.19,1.44,steel);
 box(scan,3.47,0,.56,.42,.63,dark);box(scan,3.6,0,.59,.14,.65,0x137898);pin(scan,3.16,0,.21,.25,black);pin(scan,3.046,0,.23,.053,0x65eaff);
 const lens=pin(scan,3.01,0,.16,.06,black);
 const view=box(scan,1.315,0,.82,.013,1.78,new T.MeshBasicMaterial({color:0x5be1fb,transparent:true,opacity:.23,depthWrite:false}));view.castShadow=false;
 for(let dx of [-.41,.41])box(scan+dx,1.324,0,.025,.015,1.76,0x3bcee0);
  const pool=Array.from({length:7},()=>{let g=new T.Group();scene.add(g);
  const shell=new T.LatheGeometry([[0,0],[.29,0],[.33,.04],[.33,.69],[.315,.75],[.275,.81],[.18,.87],[.18,.98],[.14,.98],[.14,.84]].map(([r,y])=>new T.Vector2(r,y)),32);
  mesh(g,shell,0xe8f1f3,0,0,0);
  pin(0,.36,0,.334,.38,0x175072,'y',g);pin(0,.55,0,.335,.035,0x3edab2,'y',g);
  pin(0,.84,0,.139,.018,black,'y',g);
  const body=pin(0,1.008,0,.227,.165,colors.Green,'y',g),lip=pin(0,.905,0,.205,.029,colors.Green,'y',g);
  box(0,.375,.335,.22,.06,.009,white,g);box(0,.287,.335,.145,.03,.009,al,g);
  return {g,body,lip}
 });

// Pick station and two outfeed lanes.
 floor.material=new T.MeshStandardMaterial({color:0x1c303e,roughness:.94});
 scene.background=new T.Color(0x14232f);
 grid.material.opacity=.28;grid.position.set(pick,0,baseZ);
 const majorGrid=new T.GridHelper(40,8,0x66b6db,0x7eacca);
 majorGrid.position.set(pick,.002,baseZ);majorGrid.material.opacity=.35;majorGrid.material.transparent=true;scene.add(majorGrid);
 const rim=new T.DirectionalLight(0x9bcfff,.96);rim.position.set(4,6,-5);scene.add(rim);
 view.visible=false;
 const stand=box(pick,.61,baseZ,1.53,1.22,1.53,dark);
 box(pick,1.26,baseZ,1.76,.14,1.76,al);
 for(const i of [-1,1]){
  const x=pick+i*4.03,z=baseZ;
  for(let side of [-1,1])box(x,1.17,z+side*.67,3,.24,.09,steel);
  for(let j=-7;j<=7;j++)pin(x+j*.195,1.235,z,.091,1.31,al,'z');
  for(let a of [-1,1])for(let b of [-1,1])box(x+a*1.23,.55,z+b*.52,.12,1.1,.12,steel);
  const tone=i>0?0x00856b:0xd65236;
  box(x,1.14,z+.71,3,.28,.05,tone);
  textPlate(i>0?'PACK':'REWORK',x,1.16,z+.75,1.27);
  box(x,1.59,z-.76,2,.49,.07,tone);
  textPlate(i>0?'PACK':'REWORK',x,1.6,z-.718,1.94);
  for(const side of [-1,1])box(pick+side*.47,1.326,0,.035,.02,1.72,0xf4b02c);
 }
 textPlate('CAMERA',scan,1.09,1.09,1.33);textPlate('PICK',pick,1.09,1.09,1.02);
 const base=new T.Group();scene.add(base);base.position.set(pick,baseY,baseZ);base.scale.setScalar(.01);
 base.setRotationFromMatrix(new T.Matrix4().makeBasis(new T.Vector3(0,0,1),new T.Vector3(1,0,0),new T.Vector3(0,1,0)));
 const chain=[],names={ceramic:0xf2f5fa,coral:0xf56042,graphite:0x243542,alloy:0x96a9b6};
 [[0,0,0],[0,0,0],[0,0,140],[260,0,0],[220,0,0],[70,0,0],[50,0,0],[131,26,0],[131,-26,0]].forEach((pt,i)=>{
  const part=new T.Group();part.position.set(...pt);(i?chain[Math.min(6,i-1)]:base).add(part);chain.push(part)
 });
 const decode=b=>Uint8Array.from(atob(b),c=>c.charCodeAt(0)).buffer;
 for(const [index,material,v,f] of ARC_MODEL){
  const geom=new T.BufferGeometry();
  geom.setAttribute('position',new T.BufferAttribute(new Float32Array(decode(v)),3));
  geom.setIndex(new T.BufferAttribute(new Uint16Array(decode(f)),1));geom.computeVertexNormals();
  mesh(chain[index],geom,names[material],0,0,0)
 }
 const ring=mesh(scene,new T.RingGeometry(.39,.423,48),new T.MeshBasicMaterial({color:0x00ce91,side:T.DoubleSide}),0,1.326,0);
 ring.rotation.x=-Math.PI/2;
 const mid=new T.Vector3(.24,2.34,-1.84);
 const lampX=4.42;pin(lampX,1.8,-.92,.043,1.31,steel);
 const lamps=[0,1,2].map(i=>pin(lampX,2.25+i*.18,-.92,.118,.17,dark));
 const outRoller=pin(4.89,1.57,0,.14,1.96,orange,'z');
 for(let v of [-1,1])box(4.89,1.45,v*.91,.15,.4,.14,steel);
 return ()=>{
  const w=canvas.clientWidth,h=canvas.clientHeight;if(!w||!h)return;
  const px=renderer.getPixelRatio();if(canvas.width!==Math.floor(w*px)||canvas.height!==Math.floor(h*px))renderer.setSize(w,h,false);
  const width=Math.max(13.6,(top?8.6:9.6)*w/h)/orbit.zoom;cam.left=-width/2;cam.right=width/2;cam.top=width*h/w/2;cam.bottom=-cam.top;
  const theta=top?0:orbit.yaw,phi=top?Math.PI/2-.0001:orbit.pitch;
  cam.position.setFromSphericalCoords(21,Math.PI/2-phi,theta).add(mid);cam.lookAt(mid);cam.updateProjectionMatrix();
  grid.visible=majorGrid.visible=gridOn.checked;
  strips.forEach((m,i)=>m.position.x=((i*.35+s.travel)%9.8)-4.9);
  beam.visible=!s.feed||s.feed.x>inlet+.3;
  lens.material=mat(s.feed&&Math.abs(s.feed.x-scan)<.34?0x6ef9ec:black);
  s.q.forEach((v,i)=>chain[i+1].rotation['zyyxyx'[i]]=v*Math.PI/180);
  chain[7].position.y=s.gap/2;chain[8].position.y=-s.gap/2;
  const bottles=[s.feed,s.carried,...s.output].filter(Boolean);
  pool.forEach(({g,body,lip},i)=>{
   const b=bottles[i];g.visible=!!b;if(!b)return;
   g.scale.setScalar(.83);g.position.set(b.x,b.y,b.z);body.visible=lip.visible=b.cap!=='Missing';
   if(body.visible)body.material=lip.material=mat(colors[b.cap])
  });
  lamps.forEach((l,i)=>l.material=mat((s.fault?2:!s.run?1:0)===i?[0x03df84,0xffbf38,0xff354f][i]:steel));
  ring.visible=!!s.feed?.seen;if(ring.visible){ring.position.set(s.feed.x,1.329,s.feed.z);ring.material.color.setHex(s.feed.seen.ok?0x21ffaa:0xff744b)}
  renderer.render(scene,cam);
  drawFrames(T,cam,base,chain,w,h,px)
 }
}
function schematic(){
 document.querySelectorAll('.rvLayers,.zoomPair,#camHome,#tfHUD,#pathKey').forEach(e=>e.hidden=true);
 panel.querySelector('.cellIntro').textContent='2D view · Enable WebGL for the 3D model, coordinate frames and tool paths.';
 const cv=document.createElement('canvas');cv.width=1000;cv.height=660;cv.id='workcell';canvas.replaceWith(cv);by('cellView').hidden=true;
 const g=cv.getContext('2d');
 return ()=>{
  const x=v=>480+v*77,y=v=>480+v*77;
  g.fillStyle='#dbe7ee';g.fillRect(0,0,1000,660);g.fillStyle='#213b4b';g.fillRect(x(-5),y(-1),770,154);
  g.fillStyle='#48667a';for(let i=0;i<28;i++)g.fillRect(x(-5+(s.travel+i*.35)%9.8),y(-1),2,154);
  g.fillStyle='#00c9d3';g.fillRect(x(scan),y(-1),5,154);g.font='bold 22px Arial';g.fillText('CAMERA',x(scan)-46,387);g.fillText('PICK',x(pick)-24,387);
  for(const i of [-1,1]){g.fillStyle=i>0?'#08775f':'#b74b36';g.fillRect(x(pick+i*4.03)-116,y(baseZ)-51,232,102);g.fillText(i>0?'PACK':'REWORK',x(pick+i*4.03)-42,145)}
  for(const b of [s.feed,s.carried,...s.output].filter(Boolean)){
   g.beginPath();g.arc(x(b.x),y(b.z),21,0,Math.PI*2);g.fillStyle='rgb('+palette[b.cap].join(',')+')';g.fill();g.strokeStyle='#fff';g.lineWidth=5;g.stroke()
  }
  const pts=armFK(s.q).points;g.beginPath();for(const p of pts)g.lineTo(x(pick+p[1]/100),y(baseZ+p[0]/100));g.strokeStyle='#223d49';g.lineWidth=37;g.stroke();g.strokeStyle='#eef4f7';g.lineWidth=29;g.stroke();
  const [a,r]=s.pose;g.fillStyle='#f36c37';for(let i of [-1,1])g.fillRect(x(pick+r*Math.sin(a)/100+i*(s.gap/200+.05))-4,y(baseZ+r*Math.cos(a)/100)-24,8,48)
 }
}

const ctx=by('cellEye').getContext('2d'),jointEls=[];
for(let i=1;i<=6;i++){const e=document.createElement('span');e.innerHTML='J'+i+'<b></b>';e.style.color=traces[i-1];by('cellAxes').append(e);jointEls.push(e.lastChild)}
function display(){
 const set=(id,t)=>{const el=by(id);if(el.textContent!==String(t))el.textContent=t};
 const q=s.q,cart=armFK(q).position,job=s.job,read=s.last;
 const tenths=Math.floor(s.clock*10);
 set('simClock',String(Math.floor(tenths/600)).padStart(2,'0')+':'+String(Math.floor(tenths/10)%60).padStart(2,'0')+'.'+tenths%10);
 chart();
 set('phaseCell',s.done?'Batch complete':!s.run?'Paused':job?'#'+job.id+' · '+phases[s.stage]+(s.stage>3&&s.stage<8?(job.ok?' · Pack':' · Rework'):''):s.feed?.seen?'Tracking #'+s.feed.id:s.feed?'Feeding':'Idle');
 set('cellVelocity',Math.round(s.vel*100)+' mm/s');set('cellJaw',Math.round(s.gap)+' mm');
 set('cellXYZ',cart.map(v=>Math.round(v)).join(' / '));
 set('cellRemain',s.feed?.seen?'#'+s.feed.id+' · '+Math.max(0,Math.round(100*(s.feed.seen.stopAt-s.travel)))+' mm':'—');
 set('cellRead',s.read);set('cellPack',s.packed);set('cellFail',s.fail);set('cellSet',Math.round(s.speed*100)+' mm/s');
 set('cellPause',s.done?'Run again':s.run?'Pause':'Resume');
 set('cellNote',s.fault?'Camera could not locate the bottle. Reset to retry.':s.done?'Six bottles placed. Four packed, two sent for rework.':s.test?'Test batch · '+(s.fail+s.packed)+' of 6 placed':s.queue.length?'Next in line · '+s.queue.join(', '):'Try a missing cap or change the speed during a transfer.');
 const auto=by('cellAuto');auto.checked=s.automatic;auto.disabled=s.test;
 panel.querySelectorAll('[data-cap]').forEach(b=>b.disabled=s.test||s.queue.length>=6);
 if(frame!==read){
  frame=read;ctx.fillStyle='#172d39';ctx.fillRect(0,0,200,156);
  if(read){
   ctx.putImageData(new ImageData(read.buf,200,156),0,0);
   ctx.strokeStyle=read.ok?'#78ffc3':'#ffac81';ctx.lineWidth=2;ctx.strokeRect(read.x-34,read.y-34,68,68);
   ctx.strokeStyle='#fff';ctx.lineWidth=1;ctx.beginPath();ctx.moveTo(read.x-9,read.y);ctx.lineTo(read.x+9,read.y);ctx.moveTo(read.x,read.y-9);ctx.lineTo(read.x,read.y+9);ctx.stroke();
  }
  set('cellClass',read?'#'+read.id+' · '+(read.color==='Missing'?'No cap':read.color)+' · '+(read.ok?'Pack':'Rework'):'Waiting');
  set('cellOffset',read?'Offset '+(read.offset>0?'+':'')+read.offset+' mm':'Awaiting bottle');
  by('cellClass').style.color=read&&!read.ok?'#ffb08a':'#65f5c6'
 }
 jointEls.forEach((e,i)=>{const v=q[i].toFixed(1)+'°';if(e.textContent!==v)e.textContent=v})
}
function refresh(){dirty=true;previous=0;display()}
function restart(test){s=initial(test);s.speed=+by('cellSpeed').value/100;frame=undefined;historyRows=[];lastPlot=-1;refresh()}
by('cellPause').onclick=()=>{if(s.done)return restart(true);s.run=!s.run;refresh()};
by('cellBatch').onclick=()=>restart(true);by('cellReset').onclick=()=>restart(false);
by('cellView').onclick=()=>{top=!top;by('cellView').textContent=top?'3D view':'Top view';refresh()};
by('cellAuto').onchange=e=>{s.automatic=e.target.checked;refresh()};
by('cellSpeed').oninput=e=>{s.speed=+e.target.value/100;refresh()};
panel.querySelectorAll('[data-cap]').forEach(b=>b.onclick=()=>{if(s.queue.length<6&&!s.test)s.queue.push(b.dataset.cap);refresh()});
window.addEventListener('resize',()=>dirty=true);
document.addEventListener('visibilitychange',()=>previous=0);
document.querySelectorAll('[data-tab]').forEach(b=>b.addEventListener('click',()=>{previous=0;dirty=true}));
let inside=true;
if('IntersectionObserver' in window)new IntersectionObserver(entries=>{inside=entries[0].isIntersecting;previous=0;dirty=true}).observe(panel);
function tick(time){
 requestAnimationFrame(tick);
 if(panel.hidden||document.hidden||!inside){previous=0;return}
 if(!dirty&&!s.run||previous&&time-previous<31)return;
 if(!paint){try{paint=model()}catch(err){console.warn('Plan view enabled',err);paint=schematic()}}
 const dt=previous?Math.min(.35,(time-previous)/1000):0;previous=time;
 advanceCell(s,dt);paint();display();dirty=false
}
frame=undefined;refresh();requestAnimationFrame(tick)
})();
