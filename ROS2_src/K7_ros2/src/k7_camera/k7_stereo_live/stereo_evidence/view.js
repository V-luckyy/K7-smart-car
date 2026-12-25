'use strict';
const $ = id => document.getElementById(id);
const canvas = $('cloud');
let gl = canvas.getContext('webgl',{antialias:false,alpha:true,depth:true});
let ctx, program, buffer, uniforms, pixels, surface, zbuf;
let cloud = null, scheduled = false;
const view = {yaw:0, pitch:0, panX:0, panY:0, zoom:1, pivot:1};

function shader(type, source) {
  const sh=gl.createShader(type);
  gl.shaderSource(sh,source);
  gl.compileShader(sh);
  if(!gl.getShaderParameter(sh, gl.COMPILE_STATUS)) throw Error(gl.getShaderInfoLog(sh));
  return sh;
}
function setupGL(){
  if(!gl){ctx=canvas.getContext('2d');return}
  program=gl.createProgram();
  gl.attachShader(program,shader(gl.VERTEX_SHADER,`
    attribute vec3 pos, rgb;
    uniform vec4 rot, lens;
    uniform vec3 camera;
    varying vec3 color;
    void main(){
      vec3 q=pos-vec3(0.,0.,camera.x);
      float x=q.x*rot.x+q.z*rot.y;
      float v=q.z*rot.x-q.x*rot.y;
      float y=q.y*rot.z-v*rot.w;
      float z=camera.y+v*rot.z+q.y*rot.w;
      gl_Position=vec4(x*lens.x+z*lens.z,-y*lens.y+z*lens.w,1.001*z-.02,z);
      gl_PointSize=camera.z;
      color=rgb;
    }`));
  gl.attachShader(program,shader(gl.FRAGMENT_SHADER,`
    precision mediump float;
    varying vec3 color;
    void main(){ gl_FragColor=vec4(color,1.); }`));
  gl.linkProgram(program);
  if(!gl.getProgramParameter(program,gl.LINK_STATUS)) throw Error(gl.getProgramInfoLog(program));
  gl.useProgram(program);
  uniforms=['rot','lens','camera'].map(x=>gl.getUniformLocation(program,x));
  buffer=gl.createBuffer();
  gl.bindBuffer(gl.ARRAY_BUFFER,buffer);
  for(const [name,off] of [['pos',0],['rgb',12]]){
    const n=gl.getAttribLocation(program,name);
    gl.enableVertexAttribArray(n);
    gl.vertexAttribPointer(n,3,gl.FLOAT,false,24,off);
  }
  gl.enable(gl.DEPTH_TEST);
  gl.clearColor(0,0,0,0);
}
setupGL();
canvas.addEventListener('webglcontextlost',e=>{e.preventDefault();$('mode').textContent='等待显卡恢复'});
canvas.addEventListener('webglcontextrestored',()=>{setupGL();upload()});
function drawSoon(){
  if(!scheduled){scheduled=true;requestAnimationFrame(draw)}
}
function upload(){
  if(gl&&cloud) gl.bufferData(gl.ARRAY_BUFFER,cloud.array,gl.DYNAMIC_DRAW);
  drawSoon();
}
new ResizeObserver(drawSoon).observe(canvas);
function draw(){
  scheduled=false;
  const scale=Math.min(window.devicePixelRatio||1,gl?1.75:1);
  const w=Math.max(1,Math.round(canvas.clientWidth*scale)), h=Math.max(1,Math.round(canvas.clientHeight*scale));
  if(canvas.width!==w||canvas.height!==h){canvas.width=w;canvas.height=h}
  if(gl){gl.viewport(0,0,w,h);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT)}
  else ctx.clearRect(0,0,w,h);
  if(!cloud)return;
  const {yaw,pitch,panX,panY,zoom,pivot}=view;
  const cy=Math.cos(yaw), sy=Math.sin(yaw), cp=Math.cos(pitch), sp=Math.sin(pitch);
  const orbit=Math.sqrt(Math.max(0,1-cy*cp));
  const distance=pivot*(1+1.25*orbit);
  const fit=.93*Math.min(w/cloud.w,h/cloud.h)*zoom;
  const kx=2*cloud.fx*fit/w, ky=2*cloud.fy*fit/h;
  const dx=panX+2*(cloud.cx-cloud.w/2)*fit/w, dy=panY-2*(cloud.cy-cloud.h/2)*fit/h;
  const dot=Math.min(12*scale,Math.max(1.35,cloud.step*fit*.96));
  if(gl){
    gl.uniform4f(uniforms[0],cy,sy,cp,sp);
    gl.uniform4f(uniforms[1],kx,ky,dx,dy);
    gl.uniform3f(uniforms[2],pivot,distance,dot);
    gl.drawArrays(gl.POINTS,0,cloud.count);
  }else{
    // CPU fallback for browsers without WebGL, including depth testing.
    if(!surface||surface.width!==w||surface.height!==h){
      surface=ctx.createImageData(w,h);pixels=surface.data;zbuf=new Float32Array(w*h);
    }
    pixels.fill(0);zbuf.fill(Infinity);
    const a=cloud.array,d=Math.min(8,Math.max(1,Math.round(dot)));
    for(let i=0;i<a.length;i+=6){
      const x=a[i]*cy+(a[i+2]-pivot)*sy,v=(a[i+2]-pivot)*cy-a[i]*sy;
      const y=a[i+1]*cp-v*sp,z=distance+v*cp+a[i+1]*sp;
      if(z<.01)continue;
      const u=Math.round((1+dx+x*kx/z)*w/2-d/2),r=Math.round((1-dy+y*ky/z)*h/2-d/2);
      for(let j=Math.max(0,r);j<Math.min(h,r+d);j++)for(let k=Math.max(0,u);k<Math.min(w,u+d);k++){
        const p=j*w+k;
        if(z>=zbuf[p])continue;
        zbuf[p]=z;
        pixels[4*p]=255*a[i+3];pixels[4*p+1]=255*a[i+4];pixels[4*p+2]=255*a[i+5];pixels[4*p+3]=255;
      }
    }
    ctx.putImageData(surface,0,0);
  }
  $('mode').textContent=(gl?'WebGL':'Canvas')+'  ·  '+zoom.toFixed(1)+'×';
}

function reset(){
  Object.assign(view,{yaw:0,pitch:0,panX:0,panY:0,zoom:1,pivot:cloud?.center||1});
  drawSoon();
}
function zoomBy(f){view.zoom=Math.min(10,Math.max(.25,view.zoom*f));drawSoon()}
const pointers=new Map();
canvas.oncontextmenu=e=>e.preventDefault();
canvas.onpointerdown=e=>{
  canvas.setPointerCapture(e.pointerId);
  pointers.set(e.pointerId,[e.clientX,e.clientY]);
};
canvas.onpointermove=e=>{
  const p=pointers.get(e.pointerId);
  if(!p)return;
  const q=[e.clientX,e.clientY],dx=q[0]-p[0],dy=q[1]-p[1];
  if(pointers.size>1){
    const other=[...pointers.entries()].find(([id])=>id!==e.pointerId)[1];
    const dist=pt=>Math.hypot(pt[0]-other[0],pt[1]-other[1]);
    if(dist(p)>2)zoomBy(dist(q)/dist(p));
  }else if((e.buttons&6)||e.shiftKey){
    view.panX+=2*dx/canvas.clientWidth;view.panY-=2*dy/canvas.clientHeight;
  }else{
    view.yaw-=dx*.008;
    view.pitch=Math.max(-1.56,Math.min(1.56,view.pitch+dy*.008));
  }
  pointers.set(e.pointerId,q);drawSoon();
};
canvas.onlostpointercapture=canvas.onpointercancel=canvas.onpointerup=e=>pointers.delete(e.pointerId);
canvas.addEventListener('wheel',e=>{e.preventDefault();zoomBy(Math.exp(-Math.sign(e.deltaY)*.14))},{passive:false});
canvas.ondblclick=$('reset').onclick=reset;
$('expand').onclick=()=>{$('expand').textContent=$('space').classList.toggle('wide')?'还原':'放大'};
document.addEventListener('keydown',e=>{if(e.key==='Escape'&&$('space').classList.contains('wide'))$('expand').click()});

let meta=null,image=null,rectified=false,overlay=false,pausePending=false,held=null;
let lastSeq=-1,lastCloud=0,lastFrame=0,failures=0;
function paint(){
  if(!image)return;
  const {w,h}=meta;
  for(const [name,src] of [['left',rectified?2:0],['depth',1]]){
    const target=$(name);
    if(target.width!==w||target.height!==h){target.width=w;target.height=h}
    const c=target.getContext('2d');
    c.drawImage(image,src*w,0,w,h,0,0,w,h);
    if(overlay&&name==='depth'){
      c.save();c.globalAlpha=.60;c.globalCompositeOperation='multiply';c.filter='grayscale(1)';
      c.drawImage(image,w*2,0,w,h,0,0,w,h);
      c.restore();
    }
  }
}
$('rect').onclick=()=>{
  rectified=!rectified;
  $('cameraHint').textContent=rectified?'校正左图 · 与深度对齐':'物理左目 · 未校正';
  $('rect').textContent=rectified?'切换原图':'切换校正图';paint();
};
$('guide').onclick=()=>{$('box').hidden=!$('box').hidden;$('guide').setAttribute('aria-pressed',String(!$('box').hidden))};
$('texture').onclick=()=>{overlay=!overlay;$('texture').setAttribute('aria-pressed',String(overlay));paint()};
function clearCloud(reason){
  cloud=null;drawSoon();$('mode').textContent='';$('cloudInfo').textContent='无有效点';
  $('message').hidden=false;$('message').textContent=reason;lastCloud=0;
}
function updateCloud(s,buf,offset){
  const {w,h,step}=s,n=Math.ceil(w/step)*Math.ceil(h/step);
  if(buf.byteLength!==offset+n*7)throw Error('数据长度不符');
  const data=new DataView(buf,offset),color=new Uint8Array(buf,offset+n*4);
  const [fx,fy,cx,cy,tx,ty]=s.projection,a=new Float32Array(n*6);
  const sample=[];
  let i=0,j=0;
  for(let v=0;v<h;v+=step)for(let u=0;u<w;u+=step,i++){
    const z=data.getFloat32(i*4,true);
    if(!Number.isFinite(z)||z<=0)continue;
    if((j%192)===0)sample.push(z);
    a[j++]=((u-cx)*z-tx)/fx;a[j++]=((v-cy)*z-ty)/fy;a[j++]=z;
    a[j++]=color[3*i]/255;a[j++]=color[3*i+1]/255;a[j++]=color[3*i+2]/255;
  }
  if(!j){clearCloud('抽样范围内没有有效点');return}
  sample.sort((a,b)=>a-b);
  const center=s.distance??sample[Math.floor(sample.length/2)];
  if(!cloud||(view.yaw===0&&view.pitch===0))view.pivot=center;
  cloud={w,h,fx,fy,cx,cy,step,center,array:a.subarray(0,j),count:j/6};
  $('message').hidden=true;
  $('cloudInfo').textContent='预览 '+cloud.count.toLocaleString()+' 点';
  upload();
}
const fmt=(v,n=1)=>Number.isFinite(v)?v.toFixed(n):'—';
function show(s){
  const p=s?.performance;
  $('fps').textContent=fmt(p?.fps,2);$('valid').textContent=fmt(p?.valid_fps,2);
  $('cpu').textContent=fmt(p?.cpu_pct);$('compute').textContent=fmt(p?.compute_ms);
  $('latency').textContent=fmt(p?.read_to_jpeg_ms);
  $('total').textContent=s?s.points.toLocaleString():'—';
  $('distance').textContent=s?.distance!=null?fmt(s.distance*100)+' cm':'—';
  $('coverage').textContent=s?fmt(100*s.coverage)+'%':'—';
  $('quality').textContent=!s?'等待新画面':!s.points?'几何检查或匹配未通过':s.distance==null?'覆盖不足 70%，不报距离':'白框内有效像素的中位数';
  if(!s)return;
  $('size').textContent=s.w+' × '+s.h;
  $('near').textContent='近 '+s.near+' m';$('far').textContent=s.far+' m 远';
  $('source').textContent='K7  /  LRCP 2MV　·　'+s.disparities+' 档视差';
}
function setState(text,live){
  $('state').textContent=text;$('state').classList.toggle('live',live);
}
function offline(){
  if(held)return;
  document.body.classList.add('offline');setState('连接中断 · 重连中',false);
  clearCloud('等待新画面');show(null);$('pause').disabled=true;
}
function downloads(){
  for(const link of document.querySelectorAll('details a')){
    link.href=link.pathname+(held?'?hold='+held:'');
  }
  $('exportHint').textContent=held?'已锁定同一帧，可分别下载。':'每次下载取最新一帧。暂停可锁定同一帧。';
}
document.addEventListener('click',e=>{if(!$('menu').contains(e.target)||e.target.closest('a'))$('menu').open=false});
$('pause').onclick=()=>{
  if(held){
    held=null;lastCloud=0;lastFrame=performance.now();downloads();$('pause').textContent='暂停画面';
    setState('正在恢复',false);$('pause').disabled=true;
  }else{pausePending=true;$('pause').disabled=true;$('pause').textContent='锁定中…'}
};
$('stride').onchange=()=>{lastCloud=0};
setInterval(()=>{if(!held&&lastFrame&&performance.now()-lastFrame>2700)offline()},500);
const wait=ms=>new Promise(resolve=>setTimeout(resolve,ms));
async function run(){
  while(true){
    if(held||document.hidden){await wait(140);continue}
    const freeze=pausePending;
    const start=performance.now();
    const step=freeze||start-lastCloud>=390||!lastCloud?Number($('stride').value):0;
    try{
      const res=await fetch('/frame?after='+lastSeq+'&step='+step+'&pause='+(freeze?1:0),
        {cache:'no-store',signal:AbortSignal.timeout(2500)});
      if(!res.ok||res.status===204)throw Error('帧不可用');
      const buf=await res.arrayBuffer(),len=new DataView(buf).getUint32(0,true);
      const s=JSON.parse(new TextDecoder().decode(new Uint8Array(buf,4,len)));
      const offset=len+4;
      const next=await createImageBitmap(new Blob([new Uint8Array(buf,offset,s.jpeg)],{type:'image/jpeg'}));
      if(next.width!==s.w*3||next.height!==s.h){next.close();throw Error('画幅不符')}
      if(image)image.close();
      image=next;meta=s;lastSeq=s.seq;
      paint();show(s);
      if(!s.points)clearCloud('暂无有效深度 · '+s.status);
      else if(s.step){updateCloud(s,buf,offset+s.jpeg);lastCloud=start}
      lastFrame=performance.now();failures=0;
      document.body.classList.remove('offline');
      if(freeze&&s.hold){held=s.hold;pausePending=false;downloads()}
      $('stride').disabled=!!held;
      $('pause').disabled=pausePending;
      $('pause').textContent=held?'继续播放':pausePending?'锁定中…':'暂停画面';
      setState(held?'已暂停':s.points?'实时':'深度不可用',!held&&!!s.points);
    }catch(err){
      failures++;lastCloud=0;
      if(failures>=2||!lastFrame)offline();
      await wait(Math.min(1500,failures*300));
    }
  }
}
run();
