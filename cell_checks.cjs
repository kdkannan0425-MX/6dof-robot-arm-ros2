const assert=require('node:assert/strict'),fs=require('fs'),vm=require('vm');
const {initial,advanceCell,vision}=require('./cell.js');
const code=fs.readFileSync('./arm.js','utf8');
const mod={module:{exports:{}}};vm.runInNewContext(code,mod);
const {armFK,ARM_LIMITS}=mod.module.exports;
let n=0,cycles=0,maxErr=0;
for(const cap of ['Missing','Red','Green','Blue'])for(let i=-18;i<=18;i++){
 const result=vision({id:42,z:i/100,x:-3.05,cap});
 assert.equal(result.color,cap);assert.equal(result.offset,i);
}
for(const speed of [0.8,1.2,2.1,3.6,'variable']){
 const s=initial(true);let grip=false,held=false;
 for(let i=0;!s.done&&i<10000;i++){
  s.speed=speed==='variable'?.8+(Math.floor(i/16)%29)/10:speed;
  if(s.carried&&!held){s.run=false;const before=JSON.stringify(s);advanceCell(s,2);assert.equal(JSON.stringify(s),before);s.run=true;held=true}
  advanceCell(s,.024);
  const fk=armFK(s.q),[a,r,h]=s.pose;
  const err=Math.hypot(fk.position[0]-r*Math.cos(a),fk.position[1]-r*Math.sin(a),fk.position[2]-h);
  maxErr=Math.max(maxErr,err);assert(err<1e-6);n++;
  assert(s.q.every((v,k)=>v>=ARM_LIMITS[k][0]&&v<=ARM_LIMITS[k][1]));
  if(s.stage===2){assert(s.feed.stopped&&Math.abs(s.feed.x-.45)<1e-6);assert(Math.abs(s.feed.z-s.job.offset/100)<1e-7);grip=true}
  if(s.carried){assert(grip);assert(Math.abs(s.carried.x-(fk.position[1]/100+.45))<1e-6);assert(Math.abs(s.carried.z-(fk.position[0]/100-3.43))<1e-6)}
  for(const b of s.output)assert.equal(b.dir,b.cap==='Green'?1:-1);
  assert.equal(s.fed,(s.feed?1:0)+(s.carried?1:0)+s.packed+s.fail)
 }
 assert(s.done&&held);assert.deepEqual([s.fed,s.read,s.packed,s.fail],[6,6,4,2]);cycles+=s.packed+s.fail;
}
console.log({n,cycles,maxErr,visionTests:148})
