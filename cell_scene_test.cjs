const fs=require('fs'),vm=require('vm'),assert=require('node:assert/strict');
const root='./';
const src=f=>fs.readFileSync(root+f,'utf8');
const T=require(root+'three.min.js');
let tick,rendered=0,lines=0;
class SceneCheck{
 constructor({canvas}){this.canvas=canvas;this.shadowMap={}}
 setPixelRatio(p){this.p=p}getPixelRatio(){return this.p}
 setSize(w,h){this.canvas.width=w*this.p;this.canvas.height=h*this.p}
 render(scene,cam){
  scene.updateMatrixWorld();cam.updateMatrixWorld();
  assert(scene.children.length>100);rendered++
 }
}
const tags=new Set();
const ctx=new Proxy({measureText:t=>({width:t.length*7}),fillText:t=>tags.add(t),lineTo:(x,y)=>{assert(Number.isFinite(x)&&Number.isFinite(y));lines++}},{get(o,k){return o[k]||(()=>{})}});
function el(){return {clientWidth:750,clientHeight:514,style:{},lastChild:{},append(){},checked:true,value:210,querySelectorAll:()=>[],getContext:()=>ctx,addEventListener(){},setPointerCapture(){}}}
const dom=Object.fromEntries([...src('index.html').matchAll(/ id="([^"]+)"/g)].map(m=>[m[1],el()]));
const document={createElement:el,getElementById:id=>dom[id],addEventListener(){},querySelectorAll:()=>[]};
const env={THREE:{...T,WebGLRenderer:SceneCheck},document,window:{addEventListener(){}},requestAnimationFrame:fn=>tick=fn,matchMedia:()=>({matches:false}),devicePixelRatio:1.5,atob,ImageData:class{},console:{warn(m,e){throw e}}};
vm.runInNewContext([src('arm.js'),src('arc-model.js'),src('cell.js')].join('\n;\n'),env);
dom.cellBatch.onclick();
let t=100;
for(let i=0;i<640;i++){
 if(i===10){dom.cellPause.onclick();tick(t+=80);const clock=dom.simClock.textContent;dom.closer.onclick();tick(t+=80);assert.equal(clock,dom.simClock.textContent);dom.cellPause.onclick()}
 if(i===70)dom.cellView.onclick();
 if(i===100){dom.camHome.onclick();dom.workcell.onpointerdown({button:0,pointerId:1,clientX:100,clientY:200});dom.workcell.onpointermove({pointerId:1,clientX:45,clientY:247});dom.workcell.onlostpointercapture()}
 if(i===160){dom.workcell.clientWidth=318;dom.workcell.clientHeight=267;dom.camHome.onclick()}
 if(i===205||i===240)for(const id of ['showPath','showGrid','showFOV','showTF']){dom[id].checked=i===240;dom[id].onchange()}
 tick(t+=80);
 if(i===205)assert(dom.pathKey.hidden);
}
for(const s of ['base_link','tool_frame','camera'])assert(tags.has(s));
assert.equal(Number(dom.cellPack.textContent),4);assert.equal(Number(dom.cellFail.textContent),2);
assert(rendered>300);console.log('Scene transforms and projections checked:',rendered,lines,dom.cellNote.textContent);
