const $ = id => document.getElementById(id);
let headStream = null;
let cameraPoint=null;
let dropPoint=null;
let dropPoints=[];
let batchActive=false;
let batchCancelled=false;
let dropPointMode=false;
let cameraPointBusy=false;
let robotMoving=false;
let halogenEnabled=true;
let headGeneration=0;
let latestHalogen=null;
let dropCandidates=null;
let dropLive=false;
let dropRun=0;
const detectionFrame=document.createElement('canvas');
const delay=ms=>new Promise(resolve=>setTimeout(resolve,ms));
const cameraGuideHints=[{name:'Trên trái',uv:[.20,.20]},{name:'Trên phải',uv:[.80,.20]},{name:'Dưới trái',uv:[.20,.80]},{name:'Dưới phải',uv:[.80,.80]},{name:'Giữa — kiểm tra',uv:[.50,.50]}];
let cameraGuide=null;
function drawCameraGuide(){
  const canvas=$('camera-guide-overlay'),ctx=canvas.getContext('2d');ctx.clearRect(0,0,canvas.width,canvas.height);
  if(!cameraGuide||!headStream)return;
  const video=$('head-video'),cr=canvas.getBoundingClientRect(),vr=video.getBoundingClientRect();
  if(!video.videoWidth||!video.videoHeight||!cr.width||!cr.height)return;
  canvas.width=Math.round(cr.width);canvas.height=Math.round(cr.height);
  const scale=Math.min(vr.width/video.videoWidth,vr.height/video.videoHeight);
  const left=vr.left-cr.left+(vr.width-video.videoWidth*scale)/2,top=vr.top-cr.top+(vr.height-video.videoHeight*scale)/2;
  for(let i=0;i<cameraGuideHints.length;i++){
    const saved=cameraGuide.points[i],hint=cameraGuideHints[i];
    const px=saved?saved.pixel[0]:hint.uv[0]*video.videoWidth,py=saved?saved.pixel[1]:hint.uv[1]*video.videoHeight;
    const x=left+px*scale,y=top+py*scale;
    ctx.strokeStyle=ctx.fillStyle=saved?'#51e681':i===cameraGuide.points.length?'#ffd36d':'#d5dde6';ctx.lineWidth=3;
    ctx.beginPath();ctx.moveTo(x-8,y-8);ctx.lineTo(x+8,y+8);ctx.moveTo(x+8,y-8);ctx.lineTo(x-8,y+8);ctx.stroke();ctx.font='bold 16px sans-serif';ctx.fillText(String(i+1),x+11,y-8);
  }
}
function updateCameraGuide(){
  if(!cameraGuide)return;
  const body=$('camera-guide-rows');body.replaceChildren();
  cameraGuideHints.forEach((hint,i)=>{const tr=document.createElement('tr'),done=i<cameraGuide.points.length,active=i===cameraGuide.points.length;tr.dataset.state=done?'done':active?'active':'pending';
    for(const value of [String(i+1),hint.name,done?'Đã ghi':active?'Tiếp theo':'Chưa ghi']){const td=document.createElement('td');td.textContent=value;tr.append(td);}body.append(tr);});
  drawCameraGuide();
}
async function openCameraGuide(){
  if(!headStream||!$('head-video').videoWidth){$('head-point-status').textContent='Kết nối camera head trước khi mở hướng dẫn.';return;}
  if(cameraPointBusy||robotMoving)return;
  try{
    const r=await fetch('/data/camera_head_samples.json',{cache:'no-store'});
    if(!r.ok&&r.status!==404)throw new Error(`Không đọc được điểm camera (${r.status})`);
    const saved=r.ok?await r.json():{points:[]};
    if(saved.points?.length&&(saved.width!==$('head-video').videoWidth||saved.height!==$('head-video').videoHeight))throw new Error('Độ phân giải camera khác bộ điểm đã lưu.');
    dropPointMode=false;$('drop-point-select').textContent='Chọn điểm thả';
    cameraGuide={points:(saved.points||[]).slice(0,5)};$('camera-guide-panel').hidden=false;updateCameraGuide();
  }catch(e){$('head-point-status').textContent=`Không mở được hướng dẫn: ${e.message}`;}
}
$('camera-guide-close').addEventListener('click',()=>{cameraGuide=null;$('camera-guide-panel').hidden=true;drawCameraGuide();});
window.addEventListener('resize',drawCameraGuide);
$('head-video').addEventListener('loadedmetadata',drawCameraGuide);
// Group close vertical centers into rows, then order each row left to right.
function orderByRows(points){
  const sorted=[...points].sort((a,b)=>a.pixel[1]-b.pixel[1]);
  const heights=sorted.map(p=>p.boxHeight).filter(v=>Number.isFinite(v)&&v>0).sort((a,b)=>a-b);
  const tolerance=heights.length?Math.max(2,heights[Math.floor(heights.length/2)]*.5):2;
  const rows=[];
  for(const point of sorted){
    let row=rows[rows.length-1];
    if(!row||point.pixel[1]-row.top>tolerance){row={top:point.pixel[1],points:[]};rows.push(row);}
    row.points.push(point);
  }
  return rows.flatMap(row=>row.points.sort((a,b)=>a.pixel[0]-b.pixel[0]));
}
function pointInPolygon(point,polygon){
  let inside=false;const [x,y]=point;
  for(let i=0,j=polygon.length-1;i<polygon.length;j=i++){
    const [xi,yi]=polygon[i],[xj,yj]=polygon[j];
    if((yi>y)!==(yj>y)&&x<(xj-xi)*(y-yi)/(yj-yi)+xi)inside=!inside;
  }
  return inside;
}
function bboxTouchesPolygon(box,polygon){
  if(!Array.isArray(box)||box.length!==4||polygon.length<3)return false;
  const [x1,y1,x2,y2]=box;
  if(polygon.some(([x,y])=>x>=x1&&x<=x2&&y>=y1&&y<=y2))return true;
  for(let a=0;a<=4;a++)for(let b=0;b<=4;b++)if(pointInPolygon([x1+(x2-x1)*a/4,y1+(y2-y1)*b/4],polygon))return true;
  return false;
}
function clearHalogenBoxes(){
  latestHalogen=null;
  $('head-yolo-grasp').disabled=true;
  const overlay=$('head-detections');
  overlay.getContext('2d').clearRect(0,0,overlay.width,overlay.height);
}
function drawHalogenBoxes(result){
  const overlay=$('head-detections'), video=$('head-video');
  const canvasRect=overlay.getBoundingClientRect(), videoRect=video.getBoundingClientRect();
  overlay.width=Math.max(1,Math.round(canvasRect.width));
  overlay.height=Math.max(1,Math.round(canvasRect.height));
  const ctx=overlay.getContext('2d');
  const scale=Math.min(videoRect.width/result.width,videoRect.height/result.height);
  const left=videoRect.left-canvasRect.left+(videoRect.width-result.width*scale)/2;
  const top=videoRect.top-canvasRect.top+(videoRect.height-result.height*scale)/2;
  ctx.strokeStyle='#40ef69';ctx.fillStyle='#40ef69';ctx.lineWidth=2;ctx.font='bold 14px sans-serif';
  for(const detection of result.detections){
    const [x1,y1,x2,y2]=detection.box;
    if(![x1,y1,x2,y2,detection.confidence].every(Number.isFinite))continue;
    const x=left+x1*scale,y=top+y1*scale;
    ctx.strokeRect(x,y,(x2-x1)*scale,(y2-y1)*scale);
    ctx.fillText(`halogen ${Math.round(detection.confidence*100)}%`,x,Math.max(15,y-5));
  }
}
async function watchHalogen(stream,generation){
  const video=$('head-video');
  while(headStream===stream&&headGeneration===generation){
    if(!halogenEnabled){
      clearHalogenBoxes();$('halogen-status').textContent='YOLO halogen: tắt';
      await delay(200);continue;
    }
    if(document.hidden||video.readyState<2||!video.videoWidth){
      clearHalogenBoxes();
      await delay(500);continue;
    }
    try{
      const scale=Math.min(1,960/video.videoWidth);
      detectionFrame.width=Math.max(1,Math.round(video.videoWidth*scale));
      detectionFrame.height=Math.max(1,Math.round(video.videoHeight*scale));
      detectionFrame.getContext('2d').drawImage(video,0,0,detectionFrame.width,detectionFrame.height);
      const capturedAt=Date.now();
      const jpeg=await new Promise(resolve=>detectionFrame.toBlob(resolve,'image/jpeg',0.8));
      if(!jpeg)throw new Error('Không lấy được hình camera');
      const response=await fetch('/api/head-halogen',{method:'POST',headers:{'Content-Type':'image/jpeg'},body:jpeg});
      if(response.status===429){await delay(500);continue;}
      if(!response.ok)throw new Error(await response.text());
      const result=await response.json();
      if(headStream!==stream||headGeneration!==generation)return;
      if(!halogenEnabled){clearHalogenBoxes();$('halogen-status').textContent='YOLO halogen: tắt';await delay(200);continue;}
      if(!result.width||!result.height||!Array.isArray(result.detections))throw new Error('Phản hồi model không hợp lệ');
      result.detections=result.detections.filter(d=>d.confidence>=0.75 && Array.isArray(d.box) && d.box.length===4 && d.box.every(Number.isFinite));
      latestHalogen={result,capturedAt,generation,videoWidth:video.videoWidth,videoHeight:video.videoHeight};
      $('head-yolo-grasp').disabled=!result.detections.length||robotMoving||cameraPointBusy;
      drawHalogenBoxes(result);
      $('halogen-status').textContent=`YOLO halogen: ${result.detections.length} vật`;
    }catch(error){
      if(headStream!==stream||headGeneration!==generation)return;
      clearHalogenBoxes();$('halogen-status').textContent=`YOLO halogen: ${error.message}`;
      await delay(1500);
    }
    await delay(350);
  }
}
$('halogen-toggle').addEventListener('click',()=>{
  halogenEnabled=!halogenEnabled;
  const button=$('halogen-toggle');
  button.textContent=halogenEnabled?'Tắt YOLO':'Bật YOLO';
  button.setAttribute('aria-pressed',String(halogenEnabled));
  if(!halogenEnabled){clearHalogenBoxes();$('halogen-status').textContent='YOLO halogen: tắt';}
  else $('halogen-status').textContent=headStream?'YOLO halogen: đang khởi động':'YOLO halogen: chờ camera';
});
$('head-video').addEventListener('click',event=>{
  if(cameraPointBusy||robotMoving||batchActive)return;
  const video=$('head-video'),rect=video.getBoundingClientRect();
  if(!video.videoWidth||!video.videoHeight)return;
  const scale=Math.min(rect.width/video.videoWidth,rect.height/video.videoHeight);
  const left=(rect.width-video.videoWidth*scale)/2,top=(rect.height-video.videoHeight*scale)/2;
  const x=(event.clientX-rect.left-left)/scale,y=(event.clientY-rect.top-top)/scale;
  if(x<0||y<0||x>=video.videoWidth||y>=video.videoHeight)return;
  const point={pixel:[x,y],width:video.videoWidth,height:video.videoHeight};
  if(dropPointMode){
    dropPoints.push(point);dropPoint=dropPoints[0];
    const count=Number($('drop-count').value);
    dropPointMode=dropPoints.length<count;
    const figure=video.parentElement.getBoundingClientRect(),marker=$('drop-marker');
    const label=document.createElement('span');label.className='drop-number';label.textContent=String(dropPoints.length);
    label.style.left=`${100*(event.clientX-figure.left)/figure.width}%`;label.style.top=`${100*(event.clientY-figure.top)/figure.height}%`;
    marker.parentElement.appendChild(label);
    $('drop-point-select').textContent=dropPointMode?'Đang chọn điểm thả':'Chọn lại điểm thả';$('drop-point-clear').disabled=false;
    $('drop-point-status').textContent=`Đã chọn ${dropPoints.length}/${count} điểm thả${dropPointMode?'; bấm điểm tiếp theo.':'.'}`;
    return;
  }
  cameraPoint={pixel:[x,y],width:video.videoWidth,height:video.videoHeight};
  const figure=video.parentElement.getBoundingClientRect(),marker=$('calibration-marker');
  marker.style.left=`${event.clientX-figure.left}px`;marker.style.top=`${event.clientY-figure.top}px`;marker.hidden=false;
  $('head-point-save').disabled=false;
  
  $('head-compare').disabled=robotMoving;
  
  $('head-compare-status').textContent='';
  $('head-point-status').textContent=`Đã chọn pixel (${Math.round(x)}, ${Math.round(y)}). Đưa TCP tới đúng điểm rồi ghi.`;
});
$('drop-point-select').addEventListener('click',()=>{
  if(cameraPointBusy||robotMoving||batchActive)return;
  if(!headStream){$('drop-point-status').textContent='Kết nối camera head trước khi chọn điểm thả.';return;}
  const count=Number($('drop-count').value);
  if(!Number.isSafeInteger(count)||count<1){$('drop-point-status').textContent='Nhập số điểm thả là số nguyên lớn hơn 0.';return;}
  dropPoints=[];dropPoint=null;document.querySelectorAll('.drop-number').forEach(e=>e.remove());
  dropPointMode=true;$('drop-point-select').textContent='Đang chọn điểm thả';
  $('drop-point-status').textContent=`Bấm lần lượt ${count} điểm thả trên ảnh.`;
});
$('drop-point-clear').addEventListener('click',()=>{
  if(cameraPointBusy||robotMoving||batchActive)return;
  dropPoints=[];dropPoint=null;dropPointMode=false;$('drop-marker').hidden=true;document.querySelectorAll('.drop-number').forEach(e=>e.remove());
  $('drop-point-select').textContent='Chọn điểm thả';$('drop-point-clear').disabled=true;
  $('drop-point-status').textContent='Đã xóa điểm thả; gắp sẽ thu về rest pose.';
});
async function showDropModel(){
  try{const r=await fetch('/api/drop-model',{cache:'no-store'});if(!r.ok)return;const model=await r.json();if(model)$('drop-model-status').textContent=`Model đang dùng: ${model.name} (${model.task}).`; }catch{}
}
showDropModel();
$('drop-model-load').addEventListener('click',async()=>{
  if(robotMoving||batchActive||cameraPointBusy)return;
  if(dropLive){dropLive=false;dropRun++;clearDropDetection();$('drop-detect').textContent='Bật nhận diện lỗ';}
  const file=$('drop-model-file').files[0];
  if(!file||!file.name.toLowerCase().endsWith('.pt')){$('drop-model-status').textContent='Chọn một tệp .pt.';return;}
  $('drop-model-load').disabled=true;$('drop-model-status').textContent='Đang nạp model…';
  try{const r=await fetch('/api/drop-model',{method:'POST',headers:{'Content-Type':'application/octet-stream','X-Model-Name':encodeURIComponent(file.name)},body:file});if(!r.ok)throw new Error(await r.text());const model=await r.json();dropCandidates=null;$('drop-model-status').textContent=`Đã nạp ${model.name}. Bấm Bật nhận diện lỗ.`;}
  catch(e){$('drop-model-status').textContent=e.message;}finally{$('drop-model-load').disabled=false;}
});
function clearDropDetection(){const c=$('drop-detections');c.getContext('2d').clearRect(0,0,c.width,c.height);dropCandidates=null;}
function drawDropDetection(result){
  const overlay=$('drop-detections'),video=$('head-video'),cr=overlay.getBoundingClientRect(),vr=video.getBoundingClientRect();
  overlay.width=Math.max(1,Math.round(cr.width));overlay.height=Math.max(1,Math.round(cr.height));
  const ctx=overlay.getContext('2d'),scale=Math.min(vr.width/result.width,vr.height/result.height);
  const left=vr.left-cr.left+(vr.width-result.width*scale)/2,top=vr.top-cr.top+(vr.height-result.height*scale)/2;
  ctx.strokeStyle='#43d9ff';ctx.fillStyle='#43d9ff';ctx.lineWidth=2;ctx.font='bold 14px sans-serif';
  for(const d of result.detections){if(!Array.isArray(d.box)||d.box.length!==4||!d.box.every(Number.isFinite)||d.confidence<0.50)continue;const [x1,y1,x2,y2]=d.box;ctx.strokeRect(left+x1*scale,top+y1*scale,(x2-x1)*scale,(y2-y1)*scale);ctx.fillText(`${d.name} ${Math.round(d.confidence*100)}%`,left+x1*scale,Math.max(15,top+y1*scale-5));}
}
async function detectDropFrame(run){
  const video=$('head-video');if(!headStream||video.readyState<2)throw new Error('Kết nối camera head trước.');
  const generation=headGeneration,width=video.videoWidth,height=video.videoHeight;
  const canvas=document.createElement('canvas');canvas.width=width;canvas.height=height;canvas.getContext('2d').drawImage(video,0,0,width,height);
  const capturedAt=Date.now();
    const jpeg=await new Promise(resolve=>canvas.toBlob(resolve,'image/jpeg',0.8));if(!jpeg)throw new Error('Không lấy được ảnh camera');
    const r=await fetch('/api/drop-detect',{method:'POST',headers:{'Content-Type':'image/jpeg'},body:jpeg});if(!r.ok)throw new Error(await r.text());const result=await r.json();
    if(run!==dropRun||!dropLive)return;
    if(generation!==headGeneration||!headStream)throw new Error('Camera đã đổi; hãy tìm lại.');
    const list=orderByRows(result.detections.filter(d=>Array.isArray(d.box)&&d.box.length===4&&d.box.every(Number.isFinite)&&d.confidence>=0.50).map(d=>({pixel:[(d.box[0]+d.box[2])*width/(2*result.width),(d.box[1]+d.box[3])*height/(2*result.height)],polygon:Array.isArray(d.polygon)?d.polygon.filter(p=>Array.isArray(p)&&p.length===2&&p.every(Number.isFinite)).map(([x,y])=>[x*width/result.width,y*height/result.height]):[],boxHeight:(d.box[3]-d.box[1])*height/result.height,width,height,name:d.name,confidence:d.confidence})).filter(p=>p.pixel[0]>=0&&p.pixel[0]<width&&p.pixel[1]>=0&&p.pixel[1]<height));
    dropCandidates={points:list,generation,capturedAt};drawDropDetection(result);
    $('drop-model-status').textContent=`Tìm được ${list.length} vị trí. Đánh số theo hàng từ trên xuống, mỗi hàng từ trái sang phải.`;
}
$('drop-detect').addEventListener('click',async()=>{
  if(dropLive){dropLive=false;dropRun++;clearDropDetection();$('drop-detect').textContent='Bật nhận diện lỗ';$('drop-model-status').textContent='Đã tắt nhận diện lỗ.';return;}
  if(!headStream){$('drop-model-status').textContent='Kết nối camera head trước.';return;}
  dropLive=true;const run=++dropRun;$('drop-detect').textContent='Tắt nhận diện lỗ';$('drop-model-status').textContent='Đang tìm lỗ thả…';
  while(dropLive&&run===dropRun){
    try{await detectDropFrame(run);}catch(e){if(run===dropRun){clearDropDetection();$('drop-model-status').textContent=`Không tìm được: ${e.message}`;dropLive=false;$('drop-detect').textContent='Bật nhận diện lỗ';}break;}
    await delay(500);
  }
});
function selectDetectedDropPoints(limit=null){
  if(robotMoving||batchActive||cameraPointBusy)return;
  if(!dropCandidates||dropCandidates.generation!==headGeneration||!headStream){$('drop-model-status').textContent='Bật camera và nhận diện lỗ trước.';return;}
  if(Date.now()-dropCandidates.capturedAt>30000){$('drop-model-status').textContent='Ảnh đã cũ; hãy tìm lại lỗ thả.';return;}
  if(limit!==null&&dropCandidates.points.length<limit){$('drop-model-status').textContent=`Cần nhận diện ít nhất ${limit} lỗ thả.`;return;}
  const video=$('head-video'),figure=video.parentElement,vr=video.getBoundingClientRect(),fr=figure.getBoundingClientRect();
  const scale=Math.min(vr.width/video.videoWidth,vr.height/video.videoHeight);
  dropPoints=dropCandidates.points.slice(0,limit??undefined).map(({pixel,width,height})=>({pixel,width,height,source:'yolo_drop'}));dropPoint=dropPoints[0];dropPointMode=false;
  document.querySelectorAll('.drop-number').forEach(e=>e.remove());
  dropPoints.forEach((p,i)=>{const label=document.createElement('span');label.className='drop-number';label.textContent=String(i+1);label.style.left=`${100*(vr.left-fr.left+(vr.width-video.videoWidth*scale)/2+p.pixel[0]*scale)/fr.width}%`;label.style.top=`${100*(vr.top-fr.top+(vr.height-video.videoHeight*scale)/2+p.pixel[1]*scale)/fr.height}%`;figure.appendChild(label);});
  $('drop-count').value=dropPoints.length;$('drop-point-clear').disabled=false;$('drop-point-status').textContent=`Đã chọn ${dropPoints.length} điểm thả YOLO theo hàng; offset thả được áp dụng khi lập đường đi.`;
}
$('head-compare').addEventListener('click',async()=>{
  if(!cameraPoint||cameraPointBusy||robotMoving)return;
  cameraPointBusy=true;
  const button=$('head-compare');button.disabled=true;
  $('head-point-save').disabled=true;$('head-point-reset').disabled=true;
  $('head-compare-status').textContent='Đang đọc servo và đối chiếu…';
  try{
    const response=await fetch('/api/camera-head-compare',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(cameraPoint)});
    if(!response.ok)throw new Error(await response.text());
    const r=await response.json();
    const fmt=values=>values.map(v=>v.toFixed(1)).join(', ');
    $('head-compare-status').textContent=`Camera XY (${fmt(r.camera_xy_mm)}) mm; FK đầu ngàm XYZ (${fmt(r.fk_tcp_xyz_mm)}) mm; chênh XY ${r.difference_mm.toFixed(1)} mm (ΔX, ΔY: ${fmt(r.delta_xy_mm)} mm); Z so với mặt phẳng FK ${r.fk_z_relative_to_plane_mm.toFixed(1)} mm. ${r.outside_calibration?'Điểm ngoài vùng calibration. ':''}Kết quả so sánh, chưa xác minh TCP thực.`;
  }catch(error){$('head-compare-status').textContent=`Không kiểm tra được: ${error.message}`;}
  finally{
    cameraPointBusy=false;button.disabled=!cameraPoint||robotMoving;
    $('head-point-save').disabled=robotMoving;$('head-point-reset').disabled=robotMoving;
  }
});
async function moveToCameraPoint(point){
  if(!point||cameraPointBusy||robotMoving||batchActive)return;
  const selectedDrop=dropPoint;
  robotMoving=true;$('head-yolo-grasp').disabled=true;
  $('head-target-status').textContent=selectedDrop?'Đang tính đường gắp, mang vật tới điểm thả và thu về…':'Đang tính đường tới điểm và thu về…';
  try{
    const request=selectedDrop?{...point,drop_point:selectedDrop}:point;
    const response=await fetch('/api/camera-head-move',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(request)});
    if(!response.ok)throw new Error(await response.text());
    $('head-target-status').textContent=selectedDrop?'Đã gửi chuỗi gắp, thả vật tại điểm đã chọn và thu về; theo dõi trạng thái robot.':'Đã gửi chuỗi gắp và thu về; theo dõi trạng thái robot.';
  }catch(error){robotMoving=false;$('head-target-status').textContent=`Không chạy được: ${error.message}`;}
}
$('head-yolo-grasp').addEventListener('click',()=>{
  const snapshot=latestHalogen, video=$('head-video');
  if(!snapshot||!headStream||!halogenEnabled||snapshot.generation!==headGeneration||Date.now()-snapshot.capturedAt>3000||snapshot.videoWidth!==video.videoWidth||snapshot.videoHeight!==video.videoHeight){
    clearHalogenBoxes();$('head-target-status').textContent='Chưa có kết quả YOLO mới; chờ camera nhận diện lại.';return;
  }
  const detection=[...snapshot.result.detections].sort((a,b)=>b.confidence-a.confidence)[0];
  if(!detection)return;
  const [x1,y1,x2,y2]=detection.box, {width,height}=snapshot.result;
  if(x1<0||y1<0||x2>width||y2>height||x2<=x1||y2<=y1){$('head-target-status').textContent='Vị trí YOLO không hợp lệ.';return;}
  const point={pixel:[(x1+x2)/2*video.videoWidth/width,(y1+y2)/2*video.videoHeight/height],width:video.videoWidth,height:video.videoHeight,source:'yolo'};
  moveToCameraPoint(point);
});
$('batch-grasp').addEventListener('click',async()=>{
  if(batchActive||robotMoving||cameraPointBusy)return;
  let count=Number($('drop-count').value);const snap=latestHalogen;
  if(!headStream||!halogenEnabled||!snap||Date.now()-snap.capturedAt>3000){$('head-target-status').textContent='Cần camera và kết quả YOLO mới.';return;}
  if(!Number.isSafeInteger(count)||count<1){$('head-target-status').textContent='Nhập số lượng điểm thả hợp lệ.';return;}
  const useLiveDrops=dropLive;
  if(useLiveDrops){
    if(!dropCandidates||dropCandidates.generation!==headGeneration||Date.now()-dropCandidates.capturedAt>10000||!dropCandidates.points.length){$('head-target-status').textContent='Cần kết quả nhận diện lỗ mới.';return;}
    count=Math.min(snap.result.detections.length,dropCandidates.points.length);
    if(count<1){$('head-target-status').textContent='Cần ít nhất một vật và một lỗ trống.';return;}
    selectDetectedDropPoints(count);
  }
  if(!Number.isSafeInteger(count)||count<1||dropPointMode||dropPoints.length!==count){$('head-target-status').textContent='Hãy nhập số lượng và chọn đủ các điểm thả.';return;}
  const video=$('head-video'), generation=headGeneration;
  if(snap.generation!==generation||snap.videoWidth!==video.videoWidth||snap.videoHeight!==video.videoHeight||dropPoints.some(p=>p.width!==video.videoWidth||p.height!==video.videoHeight)){$('head-target-status').textContent='Camera đã thay đổi; hãy chọn lại vật và điểm thả.';return;}
  const toPoints=s=>orderByRows(s.result.detections.map(d=>({pixel:[(d.box[0]+d.box[2])*s.videoWidth/(2*s.result.width),(d.box[1]+d.box[3])*s.videoHeight/(2*s.result.height)],box:[d.box[0]*s.videoWidth/s.result.width,d.box[1]*s.videoHeight/s.result.height,d.box[2]*s.videoWidth/s.result.width,d.box[3]*s.videoHeight/s.result.height],boxHeight:(d.box[3]-d.box[1])*s.videoHeight/s.result.height,width:s.videoWidth,height:s.videoHeight,source:'yolo'})));
  const originals=toPoints(snap);
  if(originals.length<count){$('head-target-status').textContent=`YOLO thấy ${originals.length} vật, ít hơn ${count} điểm thả đã chọn.`;return;}
  const drops=dropPoints.slice(), usedDrops=[];batchActive=true;batchCancelled=false;$('batch-grasp').disabled=true;
  try{
    let afterTime=0;
    for(let i=0;i<count;i++){
      if(batchCancelled||headGeneration!==generation||!headStream)throw new Error('Đã dừng chuỗi hoặc camera ngắt.');
      if(i>0){
        const deadline=Date.now()+20000;
        while(!batchCancelled&&(!latestHalogen||latestHalogen.capturedAt<=afterTime||latestHalogen.generation!==generation||(useLiveDrops&&(!dropLive||!dropCandidates||dropCandidates.capturedAt<=afterTime||dropCandidates.generation!==generation)))){
          if(!headStream||headGeneration!==generation)throw new Error('Camera đã ngắt hoặc thay đổi.');
          if(useLiveDrops&&!dropLive)throw new Error('Nhận diện lỗ thả đã tắt.');
          if(Date.now()>deadline)throw new Error('Không nhận được ảnh YOLO mới sau khi về rest pose.');
          await delay(200);
        }
      }
      if(batchCancelled)throw new Error('Đã dừng chuỗi.');
      const snapshot=i===0?snap:latestHalogen;
      if(!snapshot||Date.now()-snapshot.capturedAt>5000)throw new Error('Kết quả YOLO đã cũ.');
      const original=originals[i];
      const distance=p=>Math.hypot(p.pixel[0]-original.pixel[0],p.pixel[1]-original.pixel[1]);
      let candidate=toPoints(snapshot).sort((a,b)=>distance(a)-distance(b))[0];
      if(!candidate||distance(candidate)>25)throw new Error(`Không tìm được vật ${i+1} gần vị trí ban đầu.`);
      let destination=drops[i];
      if(useLiveDrops){
        if(!dropCandidates||Date.now()-dropCandidates.capturedAt>10000)throw new Error('Không có kết quả nhận diện lỗ mới.');
        const available=dropCandidates.points.filter(p=>!usedDrops.some(d=>Math.hypot(p.pixel[0]-d.pixel[0],p.pixel[1]-d.pixel[1])<25));
        if(!available.length)throw new Error(`Không tìm được lỗ trống cho lượt ${i+1}.`);
        const first=available[0];destination={pixel:first.pixel,width:first.width,height:first.height,source:'yolo_drop',polygon:first.polygon};
        if(!destination.polygon||destination.polygon.length<3)throw new Error('Model lỗ thả không cung cấp mask; không thể xác minh vật.');
        if(toPoints(snapshot).some(p=>bboxTouchesPolygon(p.box,destination.polygon)))throw new Error(`Lỗ ${i+1} đã có bbox vật; không thể xác minh sau khi thả.`);
        const figure=video.parentElement,vr=video.getBoundingClientRect(),fr=figure.getBoundingClientRect(),scale=Math.min(vr.width/video.videoWidth,vr.height/video.videoHeight);
        document.querySelectorAll('.drop-number').forEach(e=>e.remove());
        [...usedDrops,...available].forEach((p,index)=>{const label=document.createElement('span');label.className='drop-number';label.textContent=String(index+1);label.style.left=`${100*(vr.left-fr.left+(vr.width-video.videoWidth*scale)/2+p.pixel[0]*scale)/fr.width}%`;label.style.top=`${100*(vr.top-fr.top+(vr.height-video.videoHeight*scale)/2+p.pixel[1]*scale)/fr.height}%`;figure.appendChild(label);});
        $('drop-point-status').textContent=`Lượt ${i+1}: dùng lỗ số ${i+1}; còn ${available.length} lỗ trống nhận diện được.`;
      }
      for(let attempt=0;attempt<2;attempt++){
        const before=toPoints(attempt===0?snapshot:latestHalogen);
        $('head-target-status').textContent=`Đang tính IK cho vật ${i+1}/${count}${attempt?' (gắp lại)':''}…`;
        const targetDrop={pixel:destination.pixel,width:destination.width,height:destination.height,source:destination.source};
        const target={pixel:candidate.pixel,width:candidate.width,height:candidate.height,source:'yolo'};
        const response=await fetch('/api/camera-head-move',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({...target,drop_point:targetDrop,return_to_rest:true,retry_grasp:attempt>0})});
        if(!response.ok)throw new Error(await response.text());
        let completed=false;
        while(!batchCancelled){
          await delay(300);
          const r=await fetch('/api/camera-head-motion',{cache:'no-store'});if(!r.ok)throw new Error('Mất trạng thái robot.');
          const state=await r.json();
          if(state.state==='done'){completed=true;break;}
          if(['error','stopped','released'].includes(state.state))throw new Error(state.message||'Robot đã dừng.');
        }
        if(!completed||batchCancelled)throw new Error('Đã dừng chuỗi.');
        await delay(1000);afterTime=Date.now();
        if(!useLiveDrops)break;
        const deadline=Date.now()+20000;
        while(!batchCancelled&&(!latestHalogen||latestHalogen.capturedAt<=afterTime||latestHalogen.generation!==generation)){
          if(!headStream||headGeneration!==generation)throw new Error('Camera đã ngắt hoặc thay đổi.');
          if(Date.now()>deadline)throw new Error('Không có ảnh mới để kiểm tra sau khi thả.');
          await delay(200);
        }
        if(batchCancelled)throw new Error('Đã dừng chuỗi.');
        const after=toPoints(latestHalogen);
        if(after.some(p=>bboxTouchesPolygon(p.box,destination.polygon))){usedDrops.push(destination);break;}
        if(attempt===1)throw new Error(`Chưa thấy vật trong lỗ ${i+1} sau lần gắp lại.`);
        const otherBefore=before.filter(p=>Math.hypot(p.pixel[0]-candidate.pixel[0],p.pixel[1]-candidate.pixel[1])>25);
        const possible=after.filter(p=>!otherBefore.some(q=>Math.hypot(p.pixel[0]-q.pixel[0],p.pixel[1]-q.pixel[1])<25)&&!usedDrops.some(q=>Math.hypot(p.pixel[0]-q.pixel[0],p.pixel[1]-q.pixel[1])<25));
        if(possible.length!==1)throw new Error(`Chưa thấy vật trong lỗ ${i+1}; không xác định chắc chắn vật cần gắp lại.`);
        candidate=possible[0];$('head-target-status').textContent=`Chưa thấy vật trong lỗ ${i+1}; tìm được vật và đang gắp lại.`;
      }
    }
    $('head-target-status').textContent=`Đã hoàn tất ${count} lượt gắp và thả; hãy kiểm tra vị trí vật.`;
  }catch(error){$('head-target-status').textContent=`Chuỗi đã dừng: ${error.message}`;}
  finally{batchActive=false;$('batch-grasp').disabled=false;}
});
$('head-point-save').addEventListener('click',async()=>{
  if(cameraPointBusy||robotMoving)return;
  if(!cameraGuide){await openCameraGuide();return;}
  if(!cameraPoint){$('head-point-status').textContent='Bấm đúng vị trí đầu ngàm trên ảnh trước khi ghi.';return;}
  cameraPointBusy=true;
  const button=$('head-point-save');button.disabled=true;$('head-point-reset').disabled=true;
  try{
    const response=await fetch('/api/camera-head-capture',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(cameraPoint)});
    if(!response.ok)throw new Error(await response.text());
    const saved=await response.json();
    if(cameraGuide){cameraGuide.points=saved.points.slice(0,5);updateCameraGuide();}
    $('head-point-status').textContent=saved.candidate
      ? `Đã ghi ${saved.points.length} điểm; sai số kiểm tra ${saved.candidate.validation_error_mm.toFixed(1)} mm; chênh cao TCP ${saved.candidate.tcp_z_spread_mm.toFixed(1)} mm. Có thể ghi thêm điểm biên; kết quả đang chờ xác minh.`
      : saved.fit_error ? `Chưa tính được: ${saved.fit_error}` : `Đã ghi ${saved.points.length}/5 điểm. Chọn vị trí tiếp theo.`;
    cameraPoint=null;$('calibration-marker').hidden=true;$('head-compare').disabled=true;
  }catch(e){$('head-point-status').textContent=`Không ghi được: ${e.message}`;button.disabled=false;}
  finally {cameraPointBusy=false;$('head-point-save').disabled=false;$('head-point-reset').disabled=false;}
});
$('head-point-reset').addEventListener('click',async()=>{
  if(cameraPointBusy)return;
  if(!confirm('Lưu bản sao các điểm cũ và bắt đầu lại từ 0 điểm?'))return;
  cameraPointBusy=true;$('head-point-save').disabled=true;$('head-point-reset').disabled=true;
  try{
    const response=await fetch('/api/camera-head-reset',{method:'POST'});
    if(!response.ok)throw new Error(await response.text());
    if(cameraGuide){cameraGuide.points=[];updateCameraGuide();}
    cameraPoint=null;dropPoint=null;dropPoints=[];document.querySelectorAll('.drop-number').forEach(e=>e.remove());dropPointMode=false;$('calibration-marker').hidden=true;$('drop-marker').hidden=true;$('drop-point-select').textContent='Chọn điểm thả';$('drop-point-clear').disabled=true;$('drop-point-status').textContent='Chưa chọn điểm thả.';$('head-compare').disabled=true;$('head-compare-status').textContent='';$('head-target-status').textContent='';
    $('head-point-status').textContent='Đã reset: 0/5 điểm. Chọn đầu bút trên ảnh.';
  }catch(e){$('head-point-status').textContent=`Không reset được: ${e.message}`;}
  finally {cameraPointBusy=false;$('head-point-save').disabled=false;$('head-point-reset').disabled=false;}
});
async function startHead(deviceId) {
  const generation=++headGeneration;
  cameraGuide=null;$('camera-guide-panel').hidden=true;drawCameraGuide();
  dropLive=false;dropRun++;clearDropDetection();$('drop-detect').textContent='Bật nhận diện lỗ';
  batchCancelled=true;dropPoints=[];document.querySelectorAll('.drop-number').forEach(e=>e.remove());
  clearHalogenBoxes();$('halogen-status').textContent=halogenEnabled?'YOLO halogen: chờ camera':'YOLO halogen: tắt';
  cameraPoint=null;dropPoint=null;dropPointMode=false;$('drop-marker').hidden=true;$('drop-point-select').textContent='Chọn điểm thả';$('drop-point-clear').disabled=true;$('drop-point-status').textContent='Chưa chọn điểm thả.';$('head-point-save').disabled=false;$('head-compare').disabled=true;$('calibration-marker').hidden=true;
  if (headStream) { headStream.getTracks().forEach(track => track.stop()); headStream = null; }
  $('head-video').hidden=true;
  $('head').hidden=false;
  const stream=await navigator.mediaDevices.getUserMedia({video:deviceId ? {deviceId:{exact:deviceId}} : true,audio:false});
  if(generation!==headGeneration){stream.getTracks().forEach(track=>track.stop());return;}
  headStream=stream;
  $('head-video').srcObject=stream;
  $('head-video').hidden=false;
  $('head').hidden=true;
  stream.getVideoTracks()[0].addEventListener('ended',()=>{
    if(headStream===stream){cameraGuide=null;$('camera-guide-panel').hidden=true;drawCameraGuide();}
    if (headStream===stream) { headStream=null; headGeneration++; dropLive=false;dropRun++;clearDropDetection();$('drop-detect').textContent='Bật nhận diện lỗ';clearHalogenBoxes(); $('halogen-status').textContent=halogenEnabled?'YOLO halogen: chờ camera':'YOLO halogen: tắt'; cameraPoint=null; dropPoint=null; dropPointMode=false; $('drop-marker').hidden=true; $('drop-point-clear').disabled=true; $('drop-point-status').textContent='Camera đã ngắt; chọn lại điểm thả sau khi kết nối.';   $('head-compare').disabled=true; $('head-point-save').disabled=false; $('head-video').hidden=true; $('head').hidden=false; $('head-message').textContent='Camera đã ngắt.'; }
  });
  const devices=(await navigator.mediaDevices.enumerateDevices()).filter(d=>d.kind==='videoinput');
  const picker=$('head-device');
  picker.replaceChildren(...devices.map((d,i)=>{const o=document.createElement('option');o.value=d.deviceId;o.textContent=d.label||`Camera ${i+1}`;return o;}));
  picker.hidden=false;
  picker.value=stream.getVideoTracks()[0].getSettings().deviceId || '';
  $('head-message').textContent='Chọn Camo trong danh sách camera.';
  watchHalogen(stream,generation);
}
$('head-connect').addEventListener('click',()=>startHead().catch(e=>{$('head-message').textContent=`Không mở được camera: ${e.message}`;}));
$('head-device').addEventListener('change',event=>startHead(event.target.value).catch(e=>{$('head-message').textContent=`Không mở được camera: ${e.message}`;}));
let identifySession=null;
$('robot-identify').addEventListener('click',async()=>{
  if(identifySession){identifySession.cancelled=true;identifySession=null;$('robot-identify').textContent='Kiểm tra cổng robot';$('robot-port-status').textContent='Đã hủy kiểm tra cổng.';return;}
  const session={cancelled:false};identifySession=session;$('robot-identify').textContent='Hủy kiểm tra';
  const status=$('robot-port-status');
  const getPorts=async()=>{const response=await fetch('/api/robot-ports',{cache:'no-store'});if(!response.ok)throw new Error(await response.text());return response.json();};
  try{
    if(robotMoving)throw new Error('Robot đang chạy; hãy chờ dừng trước khi kiểm tra');
    const initial=await getPorts();
    status.textContent=`Cổng hiện tại: ${initial.current}. Hãy rút dây USB robot, rồi chờ thông báo cắm lại.`;
    let remaining=null;const deadline=Date.now()+120000;
    if(!initial.ports.length){remaining=[];status.textContent='Không thấy cổng COM nào. Hãy cắm dây USB robot vào máy.';}
    while(!remaining&&!session.cancelled&&Date.now()<deadline){
      await delay(700);const now=await getPorts();const present=new Set(now.ports.map(p=>p.device));const removed=initial.ports.filter(p=>!present.has(p.device));
      if(removed.length>1)throw new Error('Nhiều cổng biến mất cùng lúc; hãy thử lại chỉ với dây robot');
      if(removed.length===1){remaining=now.ports;status.textContent='Đã thấy cổng ngắt. Hãy cắm lại dây USB robot.';}
    }
    if(session.cancelled)return;if(!remaining)throw new Error('Hết thời gian chờ rút dây');
    let added=[];const remainingIds=new Set(remaining.map(p=>p.device));
    while(!session.cancelled&&Date.now()<deadline){await delay(700);const now=await getPorts();added=now.ports.filter(p=>!remainingIds.has(p.device));if(added.length)break;}
    if(session.cancelled)return;if(!added.length)throw new Error('Hết thời gian chờ cắm lại dây');
    if(added.length!==1)throw new Error('Có nhiều cổng xuất hiện; hãy thử lại chỉ với dây robot');
    const response=await fetch('/api/robot-port',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({port:added[0].device})});
    if(!response.ok)throw new Error(await response.text());
    status.textContent=`Đã chọn ${added[0].device} cho robot. Hãy kiểm tra kết nối servo trước khi chạy.`;
  }catch(error){if(!session.cancelled)status.textContent=`Không xác định được cổng: ${error.message}`;}
  finally{if(identifySession===session){identifySession=null;$('robot-identify').textContent='Kiểm tra cổng robot';}}
});
const fresh = state => Number.isFinite(state?.timestamp_ms) && Math.abs(Date.now()-state.timestamp_ms) < 3500;
async function readState(name) {
  try { const r=await fetch(`data/${name}-state.json`, {cache:'no-store'}); return r.ok ? await r.json() : null; }
  catch { return null; }
}
function updateImage(id, url, live) {
  const img=$(id);
  if (!live) { img.removeAttribute('src'); return; }
  if (img.dataset.busy === '1') return;
  img.dataset.busy='1';
  img.onload=() => { img.dataset.busy='0'; };
  img.onerror=() => { img.dataset.busy='0'; img.removeAttribute('src'); };
  img.src=`${url}?t=${Date.now()}`;
}
async function poll() {
  const head=await readState('head-camera');
  for (const [id,state] of [['head',head]]) {
    if (id==='head' && headStream) { $('head-status').textContent='LIVE'; continue; }
    const live=fresh(state);
    $(`${id}-status`).textContent=live ? 'LIVE' : 'OFF';
    updateImage(id,`data/${id}-camera.jpg`,live);
  }
  $('clock').textContent=new Date().toLocaleTimeString('vi-VN');
  try {
    const r=await fetch('/api/camera-head-motion',{cache:'no-store'});if(r.ok){
      const state=await r.json();robotMoving=['planning','starting','moving','stopping'].includes(state.state);
      
      $('head-compare').disabled=!cameraPoint||robotMoving||cameraPointBusy;
      $('drop-point-select').disabled=!headStream||robotMoving||cameraPointBusy||batchActive;
      $('drop-point-clear').disabled=!dropPoint||robotMoving||cameraPointBusy||batchActive;
      if(state.state!=='idle'){
        $('stop-status').textContent=state.message;
        $('stop-status').dataset.level=state.state==='error'?'error':state.state==='done'?'done':state.zone==='near_table'?'near_table':'';
      }
    }
  } catch {}
  setTimeout(poll,350);
}
$('cmd-stop').addEventListener('click', async () => {
  batchCancelled=true;
  try {
    const r=await fetch('/api/camera-head-stop',{method:'POST'});
    if (!r.ok) throw new Error();
    $('stop-status').textContent=await r.text();
  } catch { $('stop-status').textContent='Không gửi được yêu cầu dừng.'; }
});
$('cmd-release').addEventListener('click',async()=>{
  if(!confirm('Bạn đã đỡ chắc cánh tay và vật trong ngàm? Khi tắt torque tay và ngàm có thể rơi hoặc mở.'))return;
  batchCancelled=true;
  $('cmd-release').disabled=true;
  try{
    const response=await fetch('/api/camera-head-release',{method:'POST'});
    if(!response.ok)throw new Error(await response.text());
    $('stop-status').textContent=await response.text();
  }catch(error){$('stop-status').textContent=`Không xác nhận được torque đã tắt: ${error.message}`;}
  finally{$('cmd-release').disabled=false;}
});
const calibrationDialog=$('calibration-dialog');
$('calibration-open').addEventListener('click',()=>calibrationDialog.showModal());
$('calibration-close').addEventListener('click',()=>calibrationDialog.close());
calibrationDialog.addEventListener('click',event=>{if(event.target===calibrationDialog)calibrationDialog.close();});
poll();
