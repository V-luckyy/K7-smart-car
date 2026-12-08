'use strict';
let view='lab', graphToken=0, graphPending=false,graphKey='',deployment=null;
const elem=(tag,text)=>{const e=document.createElement(tag);e.textContent=text;return e;};
async function request(path,data){
  const r=await fetch(path,data===undefined?{cache:'no-store'}:{method:'POST',headers:{'Content-Type':'application/json','X-K7-Token':state.token},body:JSON.stringify(data)});
  const v=await r.json();if(!r.ok||v.error)throw Error(v.error||r.status);return v;
}
all('[data-halt]').forEach(b=>b.onclick=async()=>{
  // Stop bypasses the normal start/connect busy flag, including inside modal dialogs.
  if($('confirm').open)$('confirm').close('cancel');
  try{await request('/halt',{});await poll();}catch(e){error=e.message;$('msg').textContent=error;}
});
all('[data-view]').forEach(b=>b.onclick=()=>{
  view=b.dataset.view;graphToken++;graphKey='';
  for(const k of ['lab','inspect','deploy'])$(k+'View').hidden=view!==k;
  all('[data-view]').forEach(x=>x.setAttribute('aria-pressed',x===b));
  if(view==='inspect')refreshGraph();if(view==='deploy'){
    refreshDeployment();request('/source').then(src=>{$('sourceHash').textContent='待部署快照：'+src.digest;}).catch(e=>{$('sourceHash').textContent=e.message;});
  }if(view==='lab')draw();
});
function paintGraph(nodes){
  const holder=$('graphData'),opened=new Set([...holder.querySelectorAll('details[open]')].map(e=>e.dataset.key));
  holder.replaceChildren();
  const topics={};
  function entry(parent,key,name,lines){
    const d=document.createElement('details');d.dataset.key=key;d.open=opened.has(key);
    d.append(elem('summary',name),elem('pre',lines.join('\n')));parent.append(d);
  }
  const nlist=elem('section','');nlist.append(elem('h3','节点'));holder.append(nlist);
  for(const [name,node] of Object.entries(nodes).sort()){
    const lines=[];
    for(const [key,label] of [['publishers','发布'],['subscribers','订阅'],['services','服务'],['actions','Action']]){
      for(const [topic,types] of Object.entries(node[key]).sort()){
        lines.push(label+'  '+topic+'  ·  '+types.join(', '));
        if(['publishers','subscribers'].includes(key)){
          const item=topics[topic]||={publishers:[],subscribers:[],types:new Set()};item[key].push(name);types.forEach(t=>item.types.add(t));
        }
      }
    }
    entry(nlist,'node:'+name,name+(locked&&state.config?.mode==='sim'&&state.config?.task==='formation'&&!/^\/car[123]\//.test(name)?' · 共享':''),lines);
  }
  const tlist=elem('section','');tlist.append(elem('h3','话题'));holder.append(tlist);
  for(const [name,t] of Object.entries(topics).sort())entry(tlist,'topic:'+name,name,[[...t.types].join(', '),'发布：'+(t.publishers.join(', ')||'无'),'订阅：'+(t.subscribers.join(', ')||'无')]);
}
async function refreshGraph(){
  if(view!=='inspect'||graphPending||!state.token)return;
  const k=$('inspectCar').value,token=graphToken;graphPending=true;
  $('scope').textContent=locked?'受控车辆：'+Object.keys(state.cars||{}).join('、')+' · 巡检只读':'独立只读巡检 · 当前无受控车辆';
  if(graphKey!==k){$('graphData').replaceChildren();$('graphNote').textContent='正在发现 '+k+' 的 ROS 图…';graphKey=k;}
  try{
    const g=await request('/inspect',{car:k,ip:$('ip-'+k).value.trim()});
    if(token!==graphToken||view!=='inspect')return;
    $('graphNote').textContent=k+' · '+new Date(g.stamp*1000).toLocaleTimeString()+' · '+(Object.keys(g.nodes).length+' 个节点');
    paintGraph(g.nodes);
  }catch(e){if(token===graphToken){$('graphNote').textContent=k+' · 查询失败：'+e.message;$('graphData').replaceChildren();}}
  finally{graphPending=false;if(token!==graphToken&&view==='inspect')refreshGraph();}
}
$('inspectCar').onchange=()=>{graphToken++;refreshGraph();};$('refreshGraph').onclick=refreshGraph;
for(const k of cars){
  const label=elem('label',''),check=document.createElement('input'),ip=document.createElement('input');
  check.type='checkbox';check.checked=true;check.value=k;ip.type='text';ip.value=$('ip-'+k).value;ip.setAttribute('aria-label',k+' 部署地址');
  ip.onchange=()=>{$('ip-'+k).value=ip.value.trim();$('ip-'+k).dispatchEvent(new Event('change'));};
  label.append(check,elem('span',k.toUpperCase()),ip);$('deployTargets').append(label);
}
async function refreshDeployment(){
  try{
    deployment=await request('/deployment');
    $('sourcePath').textContent='源码：'+deployment.path;
    $('deployPhase').textContent=deployment.phase+(deployment.digest?' · SHA-256 '+deployment.digest:'');
    $('deployRun').disabled=locked||deployment.active||!state.token;
    const root=$('deployLog');root.replaceChildren();
    for(const [k,d] of Object.entries(deployment.cars)){
      const sec=elem('section','');sec.append(elem('h3',k+' · '+d.ip+' · '+d.state),elem('pre',d.log.slice(-35).join('\n')));root.append(sec);
    }
    for(const el of all('#deployTargets input'))el.disabled=locked||deployment.active;
    for(const label of all('#deployTargets label')){
      const [check,ip]=label.querySelectorAll('input');if(document.activeElement!==ip)ip.value=$('ip-'+check.value).value;
    }
  }catch(e){$('deployPhase').textContent=e.message;}
}
$('deployRun').onclick=async()=>{
  $('deployRun').disabled=true;const ips={};
  for(const label of all('#deployTargets label')){const [check,ip]=label.querySelectorAll('input');if(check.checked)ips[check.value]=ip.value.trim();}
  try{await request('/deploy',{ips});await refreshDeployment();}catch(e){$('deployPhase').textContent=e.message;$('deployRun').disabled=false;}
};
setInterval(()=>{if(view==='inspect')refreshGraph();if(view==='deploy')refreshDeployment();},3000);
$('chartMode').onchange=draw;
function drawErrors(g,w,h){
  const rows=state.errors||[];const left=42,bottom=h-22,right=w-8,top=15;
  const maxT=Math.max(1,rows.at(-1)?.[0]||0),minT=rows[0]?.[0]||0;
  let maxY=1;for(const r of rows)for(const y of r.slice(1))if(y!==null)maxY=Math.max(maxY,y);
  maxY=Math.ceil(maxY);g.font='10px system-ui';g.fillStyle='#647687';g.strokeStyle='#dce3e9';
  for(let i=0;i<=4;i++){
    const y=bottom-(bottom-top)*i/4;g.beginPath();g.moveTo(left,y);g.lineTo(right,y);g.stroke();g.fillText((maxY*i/4).toFixed(1),2,y);
    g.fillText(((maxT-minT)*i/4+minT).toFixed(1),Math.min(right-15,left+(right-left)*i/4),h-6);
  }
  colors.forEach((c,j)=>{g.beginPath();g.strokeStyle=c;g.lineWidth=2;let pen=false;
    for(const r of rows){if(r[j+1]==null){pen=false;continue;}const x=left+(r[0]-minT)/Math.max(.01,maxT-minT)*(right-left),y=bottom-r[j+1]/maxY*(bottom-top);if(pen)g.lineTo(x,y);else g.moveTo(x,y);pen=true;}g.stroke();
  });
  $('coordinates').textContent=rows.length?'横轴：任务时间 (s) · 纵轴：车轴位置误差 (cm) · 缺样留空':'等待已接受的带时间轨迹与同步里程计';
}
