'use strict';
const $=id=>document.getElementById(id), all=s=>[...document.querySelectorAll(s)];
const cars=['car1','car2','car3'], colors=['#287ac4','#ca701d','#13816b'];
const phases={braking:'停车确认中',held:'已停车 · 监控中',rearming:'新任务准备中',idle:'未连接',connecting:'连接中',ready:'已就绪',starting:'下发中',running:'运行中',stopping:'停止中',error:'连接结束'};
let mode='sim',task='formation',feed='overview',state={},locked=false,busy=false,lastFrame='',error='',restored='';
function seg(id,value){all('#'+id+' button').forEach(b=>b.setAttribute('aria-pressed',b.dataset.v===value));}
all('[data-dialog]').forEach(b=>b.onclick=()=>$(b.dataset.dialog).showModal());
let schema={},algorithms={},pluginKey="";
const pluginDraft={};
const drafts={};
const groups={motion:'任务',circle:'圆形参考路线',triangle:'三角队形',column:'纵列队形',ring:'环形队形 · 各车相隔 120°',stanley:'Stanley 控制器',
  sim_speed:'仿真速度限制',sim_fleet:'从车速度',delay:'传输延迟',packet:'报文扰动',dynamics:'车辆动力学扰动',seed:'复现实验'};
const effects=['delay','packet','dynamics'];
function buildParams(){
  for(const [g,title] of Object.entries(groups)){
    const section=document.createElement('div'); section.className='param-group';section.id='group-'+g;
    if(effects.includes(g)){
      const label=document.createElement('label');label.className='toggle';label.textContent=title;
      const check=document.createElement('input');check.type='checkbox';check.role='switch';check.id='on-'+g;check.onchange=controls;
      label.append(check);section.append(label);
    }else{const name=document.createElement('span');name.className='param-title';name.textContent=title;section.append(name);}
    const grid=document.createElement('div');grid.className='param-grid';section.append(grid);
    for(const [key,[group,title,unit,min,max,def]] of Object.entries(schema)){
      if(group!==g)continue;
      const label=document.createElement('label');label.textContent=title+' ('+unit+')';
      const input=document.createElement('input');input.id='par-'+key;input.type='number';input.step=key==='random_seed'?'1':'any';
      input.min=min;input.max=max;input.placeholder=String(def);label.append(input);grid.append(label);
    }
    $(effects.includes(g)||g==='seed'?'effectGroups':'tuneGroups').append(section);
  }
}
function paramGroups(){
  const sim=mode==='sim',fleet=task==='formation';
  return {motion:true,circle:$('shape').value==='circle',triangle:fleet&&$('layout').value==='triangle',
    column:fleet&&$('layout').value==='column',ring:fleet&&$('layout').value==='ring',stanley:false,sim_speed:sim,sim_fleet:sim&&fleet,
    delay:sim&&fleet,packet:sim&&fleet,dynamics:sim,
    seed:sim&&effects.some(g=>(fleet||g==='dynamics')&&$('on-'+g)?.checked)};
}
function paramView(){
  $('effectsBox').hidden=mode!=='sim';
  if(!Object.keys(schema).length)return;
  for(const [group,visible] of Object.entries(paramGroups())){
    const box=$('group-'+group);box.hidden=!visible;
    box.querySelector('.param-grid').hidden=effects.includes(group)&&!$('on-'+group).checked;
  }
  for(const [key,[group,,,,,def]] of Object.entries(schema)){
    $('par-'+key).placeholder=mode==='real'&&group==='stanley'?'沿用车端':String(def);
  }
}
function tuning(){
  const out={},visible=paramGroups();
  for(const [key,[g,label,,,,def]] of Object.entries(schema)){
    if(!visible[g]||(effects.includes(g)&&!$('on-'+g).checked))continue;
    const input=$('par-'+key);
    if(!input.validity.valid)throw Error(label+'：请输入 '+input.min+' 至 '+input.max+' 范围内的数值');
    if(input.value!=='')out[key]=input.valueAsNumber;
    else if(effects.includes(g)||g==='seed')out[key]=def;
  }
  return out;
}
function switchMode(next){
  if(next===mode)return;
  // Isolate simulation tuning from values explicitly chosen for physical cars.
  drafts[mode]=Object.fromEntries(Object.keys(schema).map(k=>[k,$('par-'+k).value]).filter(([,v])=>v!==''));
  for(const g of effects)drafts[mode]['on-'+g]=$('on-'+g)?.checked;
  mode=next;
  for(const k of Object.keys(schema))$('par-'+k).value=drafts[next]?.[k]??'';
  for(const g of effects)if($('on-'+g))$('on-'+g).checked=!!drafts[next]?.['on-'+g];
}
function restoreParams(t){
  for(const [key] of Object.entries(schema))$('par-'+key).value=t[key]??'';
  for(const g of effects)$('on-'+g).checked=Object.keys(t).some(k=>schema[k]?.[0]===g);
}
$('resetTune').onclick=()=>{for(const key of Object.keys(pluginDraft))if(key.startsWith(mode+':'))delete pluginDraft[key];pluginKey='';pluginControls();for(const [k,[g]] of Object.entries(schema))if(!effects.includes(g)&&g!=='seed')$('par-'+k).value='';};
const defaults=['10.148.0.108','10.148.0.140','10.148.0.113'];
cars.forEach((k,i)=>{
  const label=document.createElement('label'),input=document.createElement('input');
  label.className='ip';label.textContent=k;input.type='text';input.id='ip-'+k;input.autocomplete='off';
  input.value=localStorage.getItem('k7.ip.'+k)||defaults[i];input.addEventListener('change',()=>localStorage.setItem('k7.ip.'+k,input.value.trim()));
  label.append(input);$('ips').append(label);
});
function pluginControls(restored){
  if(!Object.keys(algorithms).length)return;
  const leader=$('algorithm'),valid=(r)=>Object.keys(algorithms).filter(k=>algorithms[k].environments.includes(mode)&&algorithms[k].roles.includes(r)&&(!algorithms[k].inputs.includes('scan')||mode==='real'&&$('vision').checked));
  const ids=valid('leader'),old=restored?.leader.id||leader.value;
  if(leader.dataset.list!==ids.join(',')){leader.replaceChildren(...ids.map(k=>new Option(algorithms[k].label,k)));leader.dataset.list=ids.join(',');}
  leader.value=ids.includes(old)&&(!algorithms[old].inputs.includes('scan')||$('avoid').checked)?old:ids.find(k=>algorithms[k].inputs.includes('scan')===$('avoid').checked)||ids[0];
  const choices=valid('follower');
  const same=restored&&JSON.stringify(restored.leader)===JSON.stringify(restored.follower);
  let follower=restored?(same?'':restored.follower?.id||''):($('followerAlg')?.value||'');
  if(!choices.includes(follower))follower='';
  const sig=[mode,task,leader.value,follower,choices.join(',')].join('/');
  if(sig===pluginKey)return;pluginKey=sig;
  const root=$('pluginFields');root.replaceChildren();
  if(task==='formation'){
    const label=document.createElement('label');label.textContent='从车控制器 ';const sel=document.createElement('select');sel.id='followerAlg';sel.append(new Option('沿用主车算法和参数',''),...choices.map(k=>new Option(algorithms[k].label,k)));
    sel.value=follower;sel.onchange=()=>{$('avoid').checked=[leader.value,sel.value].some(k=>algorithms[k]?.inputs.includes('scan'));controls();};label.append(sel);root.append(label);
  }
  for(const [role,id] of [['leader',leader.value],['follower',task==='formation'&&follower]]){
    if(!id)continue;
    const title=document.createElement('strong');title.className='param-title';title.textContent=(role==='leader'?'主车':'从车')+' · '+algorithms[id].label;root.append(title);
    const grid=document.createElement('div');grid.className='param-grid';root.append(grid);
    const values=pluginDraft[mode+':'+role+':'+id]||={};
    for(const [key,f] of Object.entries(algorithms[id].parameters)){
      const label=document.createElement('label');label.textContent=f.label+' ('+f.unit+')';
      const input=document.createElement('input');input.type='number';input.min=f.min;input.max=f.max;input.step=f.type==='integer'?'1':'any';input.placeholder=String(f.default);input.value=values[key]??'';
      input.oninput=()=>{if(input.value==='')delete values[key];else values[key]=input.valueAsNumber;};label.append(input);grid.append(label);
    }
  }
}
function controllerSettings(){
  if(!$('pluginFields').querySelectorAll('input:invalid').length){
    const id=$('algorithm').value,f=$('followerAlg')?.value;
    const choice=(role,k)=>({id:k,params:pluginDraft[mode+':'+role+':'+k]||{}});
    const leader=choice('leader',id);
    return task==='formation'?{leader,follower:f?choice('follower',f):leader}:{leader};
  }
  throw Error('算法参数超出范围');
}
function controls(){
  const sim=mode==='sim',fleet=task==='formation';
  seg('mode',mode);seg('task',task);
  $('layoutBox').hidden=!fleet;
  $('customBox').hidden=$('shape').value!=='custom';
  if(sim)$('avoid').checked=false;
  pluginControls();
  if(Object.keys(algorithms).length)$('avoid').checked=[$('algorithm').value,task==='formation'&&$('followerAlg')?.value].some(k=>algorithms[k]?.inputs.includes('scan'));
  $('avoid').disabled=sim;
  $('capability').textContent=sim?'仿真使用单目相机；双目深度与避障在实车模式中可用。':$('avoid').checked?'双目标定生效后使用 APF 避障，深度图与彩色图均可查看。':'Stanley 使用无感知测试限速；视觉开关只控制相机预览。';
  $('sceneTitle').textContent=sim?'仿真现场':'实车现场';
  $('connect').textContent=sim?'连接仿真':'连接小车';
  $('networkBox').hidden=sim;all('.ip').forEach((e,i)=>e.hidden=!fleet&&i>0);
  [...$('car').options].forEach((o,i)=>o.disabled=!fleet&&i>0);
  if(!fleet)$('car').value='car1';
  $('car').disabled=!fleet;
  const enabled={overview:sim,rgb:$('vision').checked,depth:$('avoid').checked};
  if(!enabled[feed])feed=Object.keys(enabled).find(f=>enabled[f])||'';
  all('[data-feed]').forEach(b=>{b.disabled=!enabled[b.dataset.feed];b.setAttribute('aria-pressed',b.dataset.feed===feed);});
  $('emptyTitle').textContent={overview:'等待 Gazebo 画面',rgb:'等待相机画面',depth:'等待深度数据'}[feed]||'视觉已关闭';
  $('osd').textContent={overview:'GAZEBO / OVERVIEW',rgb:$('car').value.toUpperCase()+' / RGB',depth:'DEPTH / 0–4 m · 暖近冷远'}[feed]||'NO VIDEO';
  paramView();showFrame();
}
for(const id of ['mode','task'])all('#'+id+' button').forEach(b=>b.onclick=()=>{if(id==='mode')switchMode(b.dataset.v);else task=b.dataset.v;controls();});
$('algorithm').onchange=()=>{$('avoid').checked=[$('algorithm').value,$('followerAlg')?.value].some(k=>algorithms[k]?.inputs.includes('scan'));if($('avoid').checked)$('vision').checked=true;controls();};
$('avoid').onchange=()=>{if($('avoid').checked)$('vision').checked=true;const id=Object.keys(algorithms).find(k=>algorithms[k].inputs.includes('scan')===$('avoid').checked&&algorithms[k].roles.includes('leader')&&algorithms[k].environments.includes(mode));if(id)$('algorithm').value=id;if($('followerAlg')&&!$('avoid').checked)$('followerAlg').value='';controls();};
$('vision').onchange=()=>{if(!$('vision').checked)$('avoid').checked=false;controls();};
$('shape').onchange=$('car').onchange=$('layout').onchange=controls;
all('[data-feed]').forEach(b=>b.onclick=()=>{feed=b.dataset.feed;controls();});
function settings(){
  const c={mode,task,layout:$('layout').value,shape:$('shape').value,algorithm:$('algorithm').value,vision:$('vision').checked,avoid:$('avoid').checked,
    controllers:controllerSettings(),tuning:tuning(),ips:Object.fromEntries(cars.map(k=>[k,$('ip-'+k).value.trim()]))};
  if(c.shape==='custom'){
    c.points=$('points').value.trim().split(/\n/).map(s=>{const a=s.trim().split(/[\s,，]+/);if(a.length!==2||a.some(v=>!v||!Number.isFinite(Number(v))))throw Error('每行填写两个数值：x,y');return a.map(Number);});
  }
  return c;
}
async function api(path,data){
  if(busy)return;busy=true;error='';buttons();
  try{const r=await fetch('/'+path,{method:'POST',headers:{'Content-Type':'application/json','X-K7-Token':state.token},body:JSON.stringify(data)});
    const v=await r.json();if(!r.ok)throw Error(v.error);await poll();}
  catch(e){error=e.message;$('msg').textContent=error;}finally{busy=false;buttons();}
}
$('connect').onclick=()=>{try{api('connect',settings());}catch(e){error=e.message;$('msg').textContent=error;}};
$('start').onclick=()=>{if(mode==='sim')api('start',{generation:state.generation});else{$('confirm').dataset.generation=state.generation;$('summary').textContent=Object.entries(state.config.ips).map(([k,v])=>k+' · '+v).join(' / ');$('confirm').returnValue='';$('confirm').showModal();}};
$('confirm').onclose=()=>{if($('confirm').returnValue==='yes')api('start',{confirm:true,generation:Number($('confirm').dataset.generation)});};
$('stop').onclick=()=>api('stop',{});
function buttons(){
  const p=state.phase||'idle';locked=!['idle','error'].includes(p);
  $('effectSettings').disabled=$('parameterSettings').disabled=$('settings').disabled=locked||busy;$('connect').hidden=locked;$('connect').disabled=busy||!state.token;
  $('start').hidden=!!state.config?.step||!['ready','held'].includes(p);$('start').textContent=p==='held'?'发起新任务':'开始任务';all('[data-halt]').forEach(b=>b.disabled=!locked||!state.token||p==='stopping');$('start').disabled=busy;$('stop').hidden=!locked;$('stop').disabled=p==='stopping';
  $('phase').textContent=phases[p]||p;$('phase').classList.toggle('live',['ready','running'].includes(p));
}
function showFrame(){
  const k=feed==='overview'?'sim-overview':$('car').value+'-'+feed;
  const src=state.token&&locked&&state.frames?.[k]?'/stream/'+k:'';
  if(src===lastFrame)return;lastFrame=src;
  const img=$('frame');img.hidden=true;$('emptyFrame').hidden=false;
  if(src){img.src=src;img.hidden=false;$('emptyFrame').hidden=true;}else img.removeAttribute('src');
}
$('frame').onerror=()=>{lastFrame='';$('frame').hidden=true;$('emptyFrame').hidden=false;};
function telemetry(){
  const specs=Object.keys(state.cars||{});const list=specs.length?specs:cars.slice(0,task==='formation'?3:1);
  const div=$('cards');div.replaceChildren();
  for(const k of list){
    const d=state.cars?.[k]||{},fresh=locked&&d.age!=null&&d.age<2,unit=document.createElement('div'),b=document.createElement('b'),badge=document.createElement('em'),p=document.createElement('p');
    unit.className='unit';b.textContent=k.toUpperCase();b.style.color=colors[cars.indexOf(k)];badge.textContent=fresh?'● 在线':locked?'等待遥测':'离线';b.append(badge);
    const n=(v,f=2)=>fresh&&Number.isFinite(v)?v.toFixed(f):'—';
    p.textContent='任务 '+(fresh?d.task:'—')+'  ·  '+(fresh?d.guard:'—')+'\n速度 '+n(d.v)+' m/s  ·  '+n(d.battery,1)+' V\n位置 ('+n(d.x)+', '+n(d.y)+') m';if(state.brakes?.[k])p.textContent+='\n停车：'+state.brakes[k];unit.append(b,p);div.append(unit);
  }
}
function draw(){
  document.querySelector('.legend .dash').hidden=$('chartMode').value==='error';
  const cv=$('plot'),w=cv.clientWidth,h=cv.clientHeight,dpr=devicePixelRatio||1;
  if(!w)return;cv.width=w*dpr;cv.height=h*dpr;const g=cv.getContext('2d');g.scale(dpr,dpr);
  if($('chartMode').value==='error'){drawErrors(g,w,h);return;}
  const ref=state.ref||[],tr=cars.map(k=>state.cars?.[k]?.trail||[]),pts=[...ref,...tr.flat()];
  let xmin=0,xmax=0,ymin=0,ymax=0;for(const [x,y] of pts){xmin=Math.min(xmin,x);xmax=Math.max(xmax,x);ymin=Math.min(ymin,y);ymax=Math.max(ymax,y);}
  const s=Math.min((w-48)/Math.max(1,xmax-xmin),(h-40)/Math.max(1,ymax-ymin)),cx=(xmin+xmax)/2,cy=(ymin+ymax)/2;
  const X=x=>w/2+(x-cx)*s,Y=y=>h/2-(y-cy)*s;
  const step=10**Math.floor(Math.log10(70/s))*([1,2,5,10].find(n=>n*10**Math.floor(Math.log10(70/s))*s>=45)||10);
  g.font='10px system-ui';g.lineWidth=1;g.strokeStyle='#e3eaf0';g.fillStyle='#6a7984';g.beginPath();
  for(let x=Math.ceil((cx-w/(2*s))/step)*step;X(x)<w;x+=step){g.moveTo(X(x),0);g.lineTo(X(x),h);g.fillText(Number(x.toFixed(2))+'',X(x)+3,h-4);}
  for(let y=Math.ceil((cy-h/(2*s))/step)*step;Y(y)>0;y+=step){g.moveTo(0,Y(y));g.lineTo(w,Y(y));g.fillText(Number(y.toFixed(2))+'',4,Y(y)-3);}g.stroke();
  function line(points,col,dash){if(!points.length)return;g.strokeStyle=col;g.lineWidth=dash?1.7:2.3;g.setLineDash(dash?[5,4]:[]);g.beginPath();
    points.forEach(([x,y],i)=>i?g.lineTo(X(x),Y(y)):g.moveTo(X(x),Y(y)));g.stroke();g.setLineDash([]);
    if(!dash){const [x,y]=points.at(-1);g.beginPath();g.arc(X(x),Y(y),4,0,2*Math.PI);g.fillStyle=col;g.fill();}}
  line(ref,'#687787',true);tr.forEach((t,i)=>line(t,colors[i],false));
  if(!pts.length){g.fillStyle='#657687';g.textAlign='center';g.fillText('等待参考轨迹与里程计',w/2,h/2);}
  $('coordinates').textContent=(pts.length&&!locked?'上次实验 · ':'')+((state.config?.task||task)==='formation'?'fleet 编队坐标':'odom 里程计坐标')+' · 米  /  虚线为主车参考，实线为各车实测';
}
let pending=false;
async function poll(){
  if(pending)return;pending=true;
  try{
    const r=await fetch('/state',{cache:'no-store'});if(!r.ok)throw Error();state=await r.json();
    const activeConfig=state.config&&!['idle','error'].includes(state.phase)?JSON.stringify(state.config):'';
    if(activeConfig&&restored!==activeConfig&&!state.config.step){
      const c=state.config;mode=c.mode;task=c.task;for(const k of ['shape','algorithm','layout'])$(k).value=c[k];
      for(const k of ['vision','avoid'])$(k).checked=c[k];Object.entries(c.ips||{}).forEach(([k,v])=>$('ip-'+k).value=v);
      for(const [r,a] of Object.entries(c.controllers||{}))pluginDraft[mode+':'+r+':'+a.id]={...a.params};
      pluginKey='';pluginControls(c.controllers);
      restoreParams(c.tuning||{});
      if(c.points)$('points').value=c.points.map(p=>p.join(',')).join('\n');
    }
    restored=activeConfig;buttons();controls();telemetry();draw();
    if(typeof updateCalibration==='function')updateCalibration();
    if(typeof renderSignals==='function')renderSignals();
    $('wifi').textContent=state.wifi?'Wi-Fi · '+state.wifi:'Wi-Fi · 未获取 SSID';$('lamp').classList.toggle('on',!!state.wifi);$('msg').textContent=error||state.note;
  }catch{state.token=null;showFrame();$('phase').textContent='服务离线';$('calNote').textContent=$('msg').textContent='本地面板服务未响应';$('connect').disabled=$('start').disabled=$('calGo').disabled=$('calPrepare').disabled=true;$('frame').hidden=true;$('emptyFrame').hidden=false;lastFrame='';
    if(typeof clearGraph==='function'){clearGraph();$('graphNote').textContent='服务离线';}
  }
  finally{pending=false;}
}
controls();buttons();telemetry();new ResizeObserver(draw).observe($('plot'));
(async()=>{try{
  const r=await fetch('/parameters');if(!r.ok)throw Error();schema=await r.json();
  algorithms=await (await fetch('/algorithms')).json();
  buildParams();controls();await poll();setInterval(poll,500);
}catch{$('msg').textContent='参数表加载失败，请重启本地面板服务并刷新。';}})();
