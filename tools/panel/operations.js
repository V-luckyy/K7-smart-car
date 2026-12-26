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
  history.replaceState(null,'',view==='cal'?'#calibration':location.pathname);
  for(const k of ['lab','cal','inspect','deploy'])$(k+'View').hidden=view!==k;
  if(view==='cal'){
    if(!locked)selectCar();
    updateCalibration();
  }
  if(view==='inspect'&&locked&&!state.cars[$('inspectCar').value])$('inspectCar').value=Object.keys(state.cars)[0];
  all('[data-view]').forEach(x=>x.setAttribute('aria-pressed',x===b));
  if(view==='inspect')refreshGraph();if(view==='deploy'){
    refreshDeployment();request('/source').then(src=>{$('sourceHash').textContent='待部署快照：'+src.digest;}).catch(e=>{$('sourceHash').textContent=e.message;});
  }if(view==='lab')draw();
});
let graphSnapshot=null, sampledAt=0;
const signalKeys={'odom':'odom','cmd_vel':'cmd','task/status':'task','control/status':'control','battery/voltage':'battery'};
function renderSignals(){
  if(view!=='inspect')return;
  const car=$('inspectCar').value;
  const d=locked?state.cars[car]:graphSnapshot?.sample;
  const age=locked?d?.age:(performance.now()-sampledAt)/1000;
  const n=v=>Number.isFinite(v)?v.toFixed(3):'—';
  const guard={'0':'空闲','1':'遥控','2':'自动控制',HOLD:'停车锁定'};
  const taskName={IDLE:'空闲',FOLLOW_PATH:'循迹',FOLLOW_LEADER:'跟随',STOPPING:'停车中',FAULT:'故障',MANUAL:'遥控'};
  const values={odom:d&&'('+n(d.x)+', '+n(d.y)+') m · '+n(d.v)+' m/s · '+n(d.w)+' rad/s',
    cmd:d?.cmd&&n(d.cmd[0])+' m/s · '+n(d.cmd[1])+' rad/s',task:taskName[d?.task]||d?.task,
    control:guard[d?.guard]||d?.guard,battery:d?.battery?.toFixed(2)+' V'};
  for(const el of all('[data-signal]')){
    const k=el.dataset.signal,t=d?.ages?.[k],fresh=age!=null&&t!=null&&age+t<(locked?2:6);
    el.textContent=fresh?values[k]||'—':t!=null?'已过期':'等待数据';
    el.classList.toggle('fresh',fresh);
  }
}
function paintGraph(nodes){
  const filter=$('graphFilter').value.trim().toLowerCase();
  const matches=str=>str.toLowerCase().includes(filter);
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
    if(matches(name)||lines.some(matches))entry(nlist,'node:'+name,name+(locked&&state.config?.mode==='sim'&&state.config?.task==='formation'&&!/^\/car[123]\//.test(name)?' · 共享':''),lines);
  }
  const tlist=elem('section','');tlist.append(elem('h3','话题'));holder.append(tlist);
  const flow=$('graphFlow');flow.replaceChildren();
  const header=elem('div','');header.append(elem('b','发布节点'),elem('b','话题与最新数据'),elem('b','订阅节点'));flow.append(header);
  const main=['control/reference','control/candidate','cmd_vel','odom','task/status','control/status','battery/voltage','perception/scan','fleet/state','fleet/leader_state'];
  const short=name=>name.replace(/^\/(car[123]\/)?/,'');
  let count=0;
  for(const [name,t] of Object.entries(topics).sort((a,b)=>main.indexOf(short(a[0]))-main.indexOf(short(b[0])))){
    const lines=[[...t.types].join(', '),'发布：'+(t.publishers.join(', ')||'无'),'订阅：'+(t.subscribers.join(', ')||'无')];
    if(!matches(name)&&!lines.some(matches))continue;
    entry(tlist,'topic:'+name,name,lines);
    const topic=short(name);
    if(!filter&&!main.includes(topic))continue;
    const row=elem('div',''),mid=elem('strong',name);
    if(signalKeys[topic]&&(!/^\/car[123]\//.test(name)||name.startsWith('/'+graphKey+'/'))){
      const data=elem('span','');data.dataset.signal=signalKeys[topic];mid.append(data);
    }
    const ends=list=>elem('span',list.map(short).join(' · ')||'未发现');
    row.append(ends(t.publishers),mid,ends(t.subscribers));flow.append(row);count++;
  }
  if(!count)flow.append(elem('p',filter?'无匹配的通信链路':'尚未发现 K7 控制与反馈话题'));
  nlist.firstChild.textContent+=' · '+(nlist.childElementCount-1);
  tlist.firstChild.textContent+=' · '+(tlist.childElementCount-1);
  renderSignals();
}
$('graphFilter').oninput=()=>{if(graphSnapshot)paintGraph(graphSnapshot.nodes);};
function clearGraph(){
  graphSnapshot=null;$('graphData').replaceChildren();$('graphFlow').replaceChildren();
}
async function refreshGraph(){
  if(view!=='inspect'||graphPending||!state.token)return;
  const k=$('inspectCar').value,token=graphToken;graphPending=true;
  $('scope').textContent=(locked?'实验遥测每 0.5 秒刷新':'独立 SSH 只读采样')+' · 每 3 秒查询拓扑，默认展示主要链路，搜索可查看全部话题';
  if(graphKey!==k){clearGraph();$('graphNote').textContent='正在发现 '+k+' 的 ROS 图…';graphKey=k;}
  try{
    const g=await request('/inspect',{car:k,ip:$('ip-'+k).value.trim()});
    if(token!==graphToken||view!=='inspect')return;
    $('graphNote').textContent=k+' · '+new Date(g.stamp*1000).toLocaleTimeString()+' · '+(Object.keys(g.nodes).length+' 个节点');
    graphSnapshot=g;sampledAt=performance.now();paintGraph(g.nodes);
  }catch(e){if(token===graphToken){$('graphNote').textContent=k+' · 查询失败：'+e.message;clearGraph();}}
  finally{graphPending=false;if(token!==graphToken&&view==='inspect')refreshGraph();}
}
$('inspectCar').onchange=()=>{graphToken++;clearGraph();refreshGraph();};$('refreshGraph').onclick=refreshGraph;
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
