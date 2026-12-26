'use strict';
let plan, step='line', report, calKey='', calMessage='', saving=false;
const target=()=>({car:$('calCar').value,ip:$('calIp').value.trim(),batch:$('calBatch').valueAsNumber});
const selectCar=()=>{
  const car=$('calCar').value;
  $('calIp').value=$('ip-'+car).value;
  $('calBatch').value=localStorage.getItem('k7.batch.'+car)||1;
};
$('calCar').value=localStorage.getItem('k7.calCar')||'car1';
selectCar();
$('calCar').onchange=()=>{
  localStorage.setItem('k7.calCar',$('calCar').value);
  selectCar();updateCalibration();
};
$('calIp').onchange=()=>{
  const {car,ip}=target();
  $('ip-'+car).value=ip;localStorage.setItem('k7.ip.'+car,ip);
  updateCalibration();
};
$('calBatch').onchange=()=>{
  if($('calBatch').value&&$('calBatch').validity.valid)localStorage.setItem('k7.batch.'+target().car,$('calBatch').value);
  updateCalibration();
};
const inputs=all('#calMeasure input');
const draft=(row,j)=>'k7.xy.'+row.id+'.'+j;
const unsaved=row=>row&&inputs.some((_,j)=>localStorage.getItem(draft(row,j))!=null);
function selectTrial(key){
  step=key;
  const [title,radius,angle]=plan[key], a=Math.abs(angle)*Math.PI/180;
  const y=angle<0?26:angle?142:90, r=radius*90;
  const dx=angle?r*Math.sin(a):180, dy=Math.sign(angle)*r*(1-Math.cos(a));
  $('calTitle').textContent=title+(angle?' · 半径 '+radius+' m':'')+'　预计终点 ('+(dx/90).toFixed(2)+', '+(dy/90).toFixed(2)+') m';
  $('calAxes').setAttribute('transform','translate(0 '+y+') scale(1 -1)');
  $('axisX').setAttribute('y',y-6);
  $('calLine').setAttribute('d','M28 0 '+(angle?'a'+r+' '+r+' 0 0 '+Number(angle>0)+' '+dx+' '+dy:'h180'));
  $('calEnd').setAttribute('cx',28+dx);$('calEnd').setAttribute('cy',dy);
  const row=report?.rows[key];
  for(const b of all('#calSteps button'))b.setAttribute('aria-pressed',b.dataset.key===key);
  $('calPrepare').textContent=row?'重新准备本轮':'准备本轮';
  $('measureTitle').textContent=title+' · 实测记录';
  $('calTime').textContent=row?new Date(Number(row.id)/1e6).toLocaleString():'';
  $('calAuto').textContent=row?'里程计　ΔX '+row.odom[0].toFixed(3)+' m　ΔY '+row.odom[1].toFixed(3)
    +' m　Δψ '+row.odom_yaw_deg.toFixed(2)+'°　行驶时长 '+(row.duration_s==null?'未记录':row.duration_s.toFixed(2)+' s')
    :'本轮结束后自动显示里程计位移、航向变化和行驶时长。';
  $('measureHelp').textContent='只测驱动轮轴心中点，沿起点坐标轴读数。'+(key==='line'
    ?'即使走直线，也要量横向偏移和车头偏角。'
    :angle<0?'右弧的 ΔY 和 Δψ 均填负值。':'左弧的 ΔY 和 Δψ 均填正值。');
  inputs.forEach((input,j)=>{
    input.value=row?localStorage.getItem(draft(row,j))??(j===2?row.yaw_deg:row.xy?.[j])??'':'';
  });
  $('calSave').textContent=row?.xy?'更新本轮':'保存本轮';
  $('calFit').textContent='';
  if(report)drawResult();
}
inputs.forEach((input,j)=>input.oninput=()=>{
  localStorage.setItem(draft(report.rows[step],j),input.value);
  calMessage='';
  drawResult();
  updateCalibration();
});
$('calForm').onsubmit=async e=>{
  e.preventDefault();
  const row=report.rows[step];
  saving=true;updateCalibration();
  await loadReport({step,id:row.id,xy:inputs.slice(0,2).map(input=>input.valueAsNumber),
    yaw_deg:inputs[2].value===''?null:inputs[2].valueAsNumber});
  saving=false;updateCalibration();
};
function drawReport(){
  $('calSteps').replaceChildren();
  Object.entries(plan).forEach(([key,[title]],i)=>{
    const b=elem('button','0'+(i+1)+'　'+title);
    b.dataset.key=key;b.append(elem('span',''));
    b.onclick=()=>{calMessage='';selectTrial(key);updateCalibration();};
    $('calSteps').append(b);
  });
  selectTrial(step);
}
function drawResult(){
  const {rows,result}=report;
  for(const b of all('#calSteps button')){
    const key=b.dataset.key,row=rows[key];
    b.lastChild.textContent=unsaved(row)?'待保存':row?.xy?'已记录':row?'待测量':key==='check'?'独立复核':'待实验';
  }
  const out=$('calResult');out.replaceChildren();
  $('calFit').textContent='';
  if(Object.values(rows).some(unsaved)){
    out.textContent='请保存标有「待保存」的实验，面板会重新计算。';
  }else if(result.params){
    const err=result.errors[step],yaw=result.yaw_errors_deg[step];
    if(err!=null)$('calFit').textContent=(step==='check'?'独立复核':'本轮拟合')+'　位置偏差 '+(err*1000).toFixed(1)+' mm'
      +(yaw==null?'':'　航向偏差 '+yaw.toFixed(2)+'°');
    const [l,r,t]=result.params;
    for(const [name,value] of [['左轮系数',l.toFixed(5)],['右轮系数',r.toFixed(5)],['有效轮距',(t*1000).toFixed(1)+' mm'],
      ['前三轮位置 RMSE',(result.rms*1000).toFixed(1)+' mm'],['独立复核偏差',result.errors.check==null?'待复核':(result.errors.check*1000).toFixed(1)+' mm']]){
      const box=elem('div',name);box.append(elem('strong',value));out.append(box);
    }
  }else out.textContent=result.warning||'保存直线和左右弧三轮实测值后自动计算。第四轮独立检验预测终点。';
}
async function loadReport(save){
  const key=calKey;
  try{
    const data=await request('/calibration',{...target(),...save});
    if(key!==calKey)return;
    report=data;
    calMessage=save?'已保存 '+plan[save.step][0]+' 的实测值。':'';
    if(save)inputs.forEach((_,j)=>localStorage.removeItem(draft(save,j)));
    else if(!locked&&state.config?.trial && state.config.car===target().car && state.config.batch===target().batch && state.config.ips[state.config.car]===target().ip)
      step=state.config.step;
    else if(!locked)step=Object.keys(plan).find(k=>unsaved(report.rows[k])||(report.rows[k]&&!report.rows[k].xy))
      ||Object.keys(plan).find(k=>!report.rows[k])||'line';
    drawReport();
  }catch(e){if(key===calKey)calMessage=e.message;}
  updateCalibration();
}
function updateCalibration(){
  if(!plan||!state.token)return;
  const c=state.config,active=locked&&c?.step;
  if(active){
    $('calCar').value=c.car;$('calIp').value=c.ips[c.car];$('calBatch').value=c.batch;
    if(step!==c.step)selectTrial(c.step);
  }
  if(view!=='cal')return;
  const key=JSON.stringify([target(),c?.trial,!!active]);
  if(key!==calKey){
    calKey=key;calMessage='';report=null;
    $('calSteps').replaceChildren();$('calResult').replaceChildren();
    selectTrial(step);
    loadReport();
  }
  const d=state.cars?.[target().car],p=state.phase;
  $('calTarget').disabled=locked||busy||saving;
  $('calMeasure').disabled=locked||saving||!report?.rows[step];
  for(const b of all('#calSteps button'))b.disabled=locked||busy||saving;
  $('calPrepare').hidden=locked;$('calPrepare').disabled=busy||saving||!report;
  $('calExport').disabled=!report||!Object.keys(report.rows).length||Object.values(report.rows).some(unsaved);
  $('calGo').hidden=!active||p!=='ready';$('calGo').disabled=busy||d?.age==null||d.age>1;
  $('calStop').hidden=!active;$('calStop').disabled=p==='stopping';
  $('calLive').textContent=active&&d?.age!=null&&d.age<1?'里程计 ('+d.x.toFixed(3)+', '+d.y.toFixed(3)+') m · '+d.v.toFixed(2)+' m/s':'';
  const note=active?(p==='held'?'已停车，请断开再重做本轮':state.brakes?.[c.car]||state.note):
    locked?'请先结束实验台任务':report?.rows[step]&&!report.rows[step].xy?'已确认停车。标出轴心中点和车头方向，测量后保存本轮。':'准备本轮只连接车辆，确认起步后才行驶。';
  const failed=p==='error'&&c?.step&&c.car===target().car&&c.batch===target().batch&&c.ips[c.car]===target().ip;
  $('calNote').textContent=error||(active?note:calMessage||(failed?state.note:note));
}
$('calPrepare').onclick=()=>{
  const {car,ip,batch}=target();calMessage='';
  api('connect',{task:'calibration',car,ips:{[car]:ip},batch,step});
};
$('calGo').onclick=()=>api('start',{confirm:true,generation:state.generation,trial:state.config.trial});
$('calStop').onclick=()=>api('stop',{});
$('calExport').onclick=()=>{
  const a=elem('a',''),{car,batch}=target();
  a.href=URL.createObjectURL(new Blob([JSON.stringify({...target(),plan,...report},null,2)],{type:'application/json'}));
  a.download='K7-'+car+'-'+batch+'.json';a.click();URL.revokeObjectURL(a.href);
};
request('/plan').then(data=>{plan=data;updateCalibration();}).catch(e=>$('calNote').textContent=e.message);
function openCalibration(){
  if(location.hash==='#calibration')document.querySelector('[data-view="cal"]').click();
}
window.addEventListener('hashchange',openCalibration);
openCalibration();
