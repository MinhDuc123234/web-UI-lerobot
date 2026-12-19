const JOINTS=[
  ['shoulder_pan','Đế · ID 1'],['shoulder_lift','Vai · ID 2'],['elbow_flex','Khuỷu · ID 3'],
  ['wrist_flex','Cổ tay gập · ID 4'],['wrist_roll','Cổ tay xoay · ID 5'],['gripper','Ngàm · ID 6'],
];
const $=id=>document.getElementById(id), refs=new Map();
const rangeRefs=new Map();
// LeLab follower visual completion thresholds (98% of expected span).
const RANGE_EXPECTED={shoulder_pan:2400,shoulder_lift:2300,elbow_flex:2150,wrist_flex:2250,wrist_roll:3700,gripper:1400};
const rangeViewId=crypto.randomUUID();
for(const [joint,label] of JOINTS){
  const row=document.createElement('tr');
  const name=document.createElement('th');name.textContent=label;
  const position=document.createElement('td'),min=document.createElement('td'),max=document.createElement('td');
  for(const cell of [position,min,max]){cell.className='mono';cell.textContent='—';}
  const done=document.createElement('td');
  const progress=document.createElement('span');progress.textContent='Chưa đo';
  done.append(progress);row.append(name,position,min,max,done);$('range-rows').append(row);rangeRefs.set(joint,{row,position,min,max,progress});
}
let rangeBusy=false;
async function rangeRequest(url,extra={}){
  const response=await fetch(url,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({view_id:rangeViewId,...extra})});const body=await response.text();
  if(!response.ok)throw new Error(body||'Không thực hiện được');
}
async function rangePoll(){
  try{
    const response=await fetch('/api/range-calibration/state',{cache:'no-store'});
    if(!response.ok)throw new Error('Không đọc được trạng thái ghi dải');
    const value=await response.json(),state=value.state;
    const oldSession=['recording','recorded'].includes(state)&&value.format_version!==3;
    let completed=0;
    for(const [joint] of JOINTS){
      const ref=rangeRefs.get(joint);
      const measuring=['recording','recorded'].includes(state)&&!oldSession;
      ref.position.textContent=measuring?(value.positions?.[joint]??'—'):'—';
      ref.min.textContent=measuring?(value.mins?.[joint]??'—'):'—';
      ref.max.textContent=measuring?(value.maxs?.[joint]??'—'):'—';
      const observedMin=value.mins?.[joint],observedMax=value.maxs?.[joint];
      const span=Number.isFinite(observedMin)&&Number.isFinite(observedMax)?observedMax-observedMin:0;
      const done=measuring&&span>=RANGE_EXPECTED[joint]*.98;
      if(done)completed++;
      ref.row.dataset.done=String(done);
      ref.row.dataset.error=String(state==='error'&&(!value.joint||value.joint===joint));
      ref.progress.textContent=done?'✓ Đạt khoảng tham khảo':!measuring||span<=0?'Chưa đo':'Đang đo';
      ref.progress.className=done?'range-done':'';
    }
    const active=['starting','recording','cancelling','applying'].includes(state);
    $('range-start').disabled=rangeBusy||active;
    $('range-stop').disabled=rangeBusy||!['starting','recording'].includes(state);
    $('range-apply').disabled=rangeBusy||state!=='recorded'||oldSession;
    $('range-release').disabled=rangeBusy||active;
    $('range-rest').disabled=rangeBusy||active||!value.active_profile;
    $('range-profile-name').disabled=rangeBusy||active||state==='recorded';
    $('range-status').dataset.tone=state==='error'?'bad':'';
    $('range-status').textContent=oldSession?'Phiên đo cũ không dùng cho UI riêng; hãy đo lại.':state==='starting'?'Đang kết nối robot…':state==='cancelling'?'Đang hủy phiên đo cũ…':state==='applying'?'Đang lưu JSON UI…':state==='recording'?`Đang ghi ${value.profile_name} · ${completed}/6 khớp đạt khoảng tham khảo.`:state==='recorded'?`Đã dừng ghi ${value.profile_name} · ${completed}/6 khớp đạt khoảng tham khảo. Kiểm tra khoảng trước khi lưu.`:state==='applied'?`Đã lưu ${value.path}. Hãy ghi lại điểm camera và kiểm tra rest pose cho tay này.`:state==='error'?`Không thực hiện được: ${value.message}`:value.saved?`Calibration đang dùng: ${value.active_profile||'bộ cũ'}. Bắt đầu đo sẽ tạo phiên mới.`:'Chưa ghi dải.';
  }catch(error){$('range-status').textContent=error.message;}
  setTimeout(rangePoll,500);
}
async function rangeAction(url,extra={}){
  rangeBusy=true;
  try{await rangeRequest(url,extra);}catch(error){$('range-status').textContent=error.message;}
  finally{rangeBusy=false;}
}
$('range-release').addEventListener('click',()=>{
  if(confirm('Bạn đã đỡ chắc tay robot? Khi thả torque tay có thể rơi.'))rangeAction('/api/camera-head-release');
});
$('range-start').addEventListener('click',()=>{
  if(!confirm('Bạn đã đỡ tay, tắt torque và đặt cả 6 khớp ở giữa hành trình? Giữ tay yên khi bắt đầu đo.'))return;
  rangeAction('/api/range-calibration/start',{profile_name:$('range-profile-name').value.trim()});
});
$('range-stop').addEventListener('click',()=>rangeAction('/api/range-calibration/stop'));
$('range-apply').addEventListener('click',()=>{
  if(confirm('Lưu calibration vào JSON riêng của UI? Sau đó cần ghi lại 5 điểm camera.'))rangeAction('/api/range-calibration/apply');
});
$('range-rest').addEventListener('click',async()=>{
  if(!confirm('Đã đặt tay ở tư thế nghỉ mong muốn và giữ yên? UI chỉ đọc và lưu tư thế hiện tại.'))return;
  rangeBusy=true;
  try{
    const response=await fetch('/api/range-calibration/rest',{method:'POST'});
    if(!response.ok)throw new Error(await response.text());
    const result=await response.json();$('range-rest-status').textContent=`Đã lưu rest pose cho ${result.profile_name}: ${result.path}`;
  }catch(error){$('range-rest-status').textContent=`Không ghi được rest pose: ${error.message}`;}
  finally{rangeBusy=false;}
});
function buildRows(){
  const body=$('rows');
  for(const [joint,label] of JOINTS){
    const row=document.createElement('tr');
    const name=document.createElement('th');name.textContent=label;
    const current=document.createElement('td');current.className='mono';
    const range=document.createElement('td');range.className='mono';
    const state=document.createElement('td');state.className='joint-state';
    const min=document.createElement('td');min.className='mono';
    const max=document.createElement('td');max.className='mono';
    const actions=document.createElement('td');
    const minButton=document.createElement('button');minButton.textContent='Ghi MIN';minButton.addEventListener('click',()=>capture(joint,'min'));
    const maxButton=document.createElement('button');maxButton.textContent='Ghi MAX';maxButton.addEventListener('click',()=>capture(joint,'max'));
    actions.append(minButton,document.createTextNode(' '),maxButton);row.append(name,current,range,state,min,max,actions);body.append(row);
    refs.set(joint,{current,range,state,min,max,minButton,maxButton});
  }
}
let latest=null;
let savedPath=null;
let stableSamples=[];
function fresh(state){return Number.isFinite(state?.timestamp_ms)&&Math.abs(Date.now()-state.timestamp_ms)<2500;}
function torqueOff(state){return state?.torque_enabled&&Object.values(state.torque_enabled).length===6&&Object.values(state.torque_enabled).every(v=>v===false);}
async function poll(){
  try{
    const response=await fetch('/api/calibration/state',{cache:'no-store'});
    if(!response.ok)throw new Error('Không đọc được trạng thái');
    latest=await response.json();
    const state=latest.joints,candidate=latest.candidate,calibration=latest.calibration;
    const live=fresh(state),off=torqueOff(state),canCapture=live&&off;
    if(live&&state.raw_positions){
      stableSamples.push({...state.raw_positions});
      if(stableSamples.length>4)stableSamples.shift();
    }else stableSamples=[];
    const allMiddle=live&&calibration&&JOINTS.every(([joint])=>{
      const c=calibration[joint],raw=state.raw_positions?.[joint],clamped=c?Math.min(c.range_max,Math.max(c.range_min,raw)):NaN,ratio=c?(clamped-c.range_min)/(c.range_max-c.range_min):-1;
      return Number.isFinite(ratio)&&ratio>=0.35&&ratio<=0.65;
    });
    const stable=stableSamples.length>=3&&JOINTS.every(([joint])=>Math.max(...stableSamples.map(p=>p[joint]??NaN))-Math.min(...stableSamples.map(p=>p[joint]??NaN))<=4);
    const canRecordPose=canCapture&&allMiddle&&stable;
    const captured=JOINTS.reduce((n,[joint])=>n+Number(Boolean(candidate?.joints?.[joint]?.min))+Number(Boolean(candidate?.joints?.[joint]?.max)),0);
    const complete=JOINTS.filter(([joint])=>candidate?.joints?.[joint]?.min&&candidate?.joints?.[joint]?.max).length;
    const savedFresh=Boolean(candidate?.saved_updated_at&&candidate.saved_updated_at===candidate.updated_at);
    if(savedFresh)savedPath='calibration/ui_follower_calibrated.json';
    $('status').dataset.tone=canCapture?'ok':(live?'warn':'bad');
    const over=live&&calibration?JOINTS.filter(([joint])=>state.raw_positions?.[joint]<calibration[joint].range_min-2||state.raw_positions?.[joint]>calibration[joint].range_max+2).map(([,label])=>label):[];
    $('status').textContent=!live?'Joint monitor mất tín hiệu hoặc dữ liệu cũ':!calibration?'Không thấy calibration/ui_follower.json':!state.torque_enabled?'Joint monitor chưa có trạng thái torque':!off?'Torque đang bật — khóa thao tác ghi':over.length?`QUÁ DẢI: ${over.join(', ')}`:allMiddle?(stable?'Cả 6 khớp ở thế trung gian · đã ổn định':'Cả 6 khớp ở vùng giữa · chờ đứng yên để ghi'): 'Đang nhận diện vị trí khớp theo calibration LeLab';
    const centerSaved=latest.centerPose?' · Đã lưu thế trung gian':'';
    $('progress').textContent=`Mốc giới hạn: ${captured}/12 · Khớp đủ MIN+MAX: ${complete}/6${centerSaved}${savedFresh?` · Đã lưu JSON dải` : ''}`;
    $('save-json').disabled=!(canCapture&&captured===12&&!savedFresh);
    $('record-pose').disabled=!canRecordPose;
    for(const [joint] of JOINTS){
      const ref=refs.get(joint),samples=candidate?.joints?.[joint]||{};
      ref.current.textContent=live?String(state.raw_positions?.[joint]??'—'):'—';
      const c=calibration?.[joint];ref.range.textContent=c?`${c.range_min}–${c.range_max}`:'—';
      if(live&&c&&Number.isFinite(state.raw_positions?.[joint])){
        const raw=state.raw_positions[joint],ratio=(Math.min(c.range_max,Math.max(c.range_min,raw))-c.range_min)/(c.range_max-c.range_min);
        if(raw<c.range_min-2||raw>c.range_max+2){ref.state.textContent='QUÁ DẢI';ref.state.dataset.state='over';}
        else if(ratio<0.1||ratio>0.9){ref.state.textContent='GẦN BIÊN';ref.state.dataset.state='edge';}
        else if(ratio>=0.35&&ratio<=0.65){ref.state.textContent='TRUNG GIAN';ref.state.dataset.state='middle';}
        else {ref.state.textContent='TRONG DẢI';ref.state.dataset.state='';}
      }else {ref.state.textContent='—';ref.state.dataset.state='';}
      ref.min.textContent=samples.min?.raw??'—';ref.max.textContent=samples.max?.raw??'—';
      ref.minButton.disabled=!canCapture;ref.maxButton.disabled=!canCapture;
      ref.min.className=samples.min?'mono saved':'mono';ref.max.className=samples.max?'mono saved':'mono';
    }
  }catch(error){$('status').dataset.tone='bad';$('status').textContent=error.message;}
  setTimeout(poll,500);
}
async function capture(joint,side){
  $('message').textContent='Đang ghi mốc…';
  try{
    const response=await fetch('/api/calibration/capture',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({joint,side})});
    const body=await response.text();let result={};try{result=JSON.parse(body);}catch{}
    if(!response.ok)throw new Error(result.error||body||'Không ghi được mốc. Kiểm tra torque và luồng khớp.');
    latest.candidate=result.candidate;$('message').textContent=`Đã ghi ${side.toUpperCase()} cho ${joint}: ${result.candidate.joints[joint][side].raw}.`;
  }catch(error){$('message').textContent=error.message;}
}
async function saveCalibration(){
  $('message').textContent='Đang lưu JSON…';
  try{
    const response=await fetch('/api/calibration/save',{method:'POST',headers:{'Content-Type':'application/json'},body:'{}'});
    const body=await response.text();let result={};try{result=JSON.parse(body);}catch{}
    if(!response.ok)throw new Error(result.error||body||'Chưa đủ 12 mốc hoặc torque đang bật.');
    savedPath=result.path;$('message').textContent=`Calibration xong 6/6 khớp. Đã lưu JSON: ${result.path}`;
    poll();
  }catch(error){$('message').textContent=error.message;}
}
async function recordPose(){
  $('message').textContent='Đang xác nhận tư thế trung gian…';
  try{
    const response=await fetch('/api/calibration/record-pose',{method:'POST',headers:{'Content-Type':'application/json'},body:'{}'});
    const body=await response.text();let result={};try{result=JSON.parse(body);}catch{}
    if(!response.ok)throw new Error(result.error||body||'Chưa thể ghi tư thế.');
    $('message').textContent=`Đã nhận diện và lưu thế trung gian đủ 6/6 khớp: ${result.path}`;
    poll();
  }catch(error){$('message').textContent=error.message;}
}
document.getElementById('save-json').addEventListener('click',saveCalibration);
document.getElementById('record-pose').addEventListener('click',recordPose);
window.addEventListener('pagehide',()=>{
  navigator.sendBeacon('/api/range-calibration/view',new Blob([JSON.stringify({view_id:rangeViewId,event:'close'})],{type:'application/json'}));
});
async function initializeRange(){
  try{
    const response=await fetch('/api/range-calibration/view',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({view_id:rangeViewId,event:'open'})});
    if(!response.ok)throw new Error(await response.text());
    rangePoll();
  }catch(error){$('range-status').textContent=`Không khởi tạo được calibration: ${error.message}`;}
}
buildRows();poll();initializeRange();
