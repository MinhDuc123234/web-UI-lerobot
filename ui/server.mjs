// Loopback-only viewer server. Static files, plus one narrow write endpoint for the grasp station:
// POST /api/command {"cmd": one of COMMANDS, place: x_mm,y_mm,yaw_deg} -> data/command.json (grasp_app.py polls it). Nothing else is writable.
import http from 'node:http';
import {readFile,writeFile,appendFile,rename,mkdir,unlink,stat} from 'node:fs/promises';
import {fileURLToPath} from 'node:url';
import path from 'node:path';
import {execFile,spawn} from 'node:child_process';
import {promisify} from 'node:util';
import readline from 'node:readline';
import {randomUUID} from 'node:crypto';
const execFileAsync=promisify(execFile);
const root=path.dirname(fileURLToPath(import.meta.url));
const types={'.html':'text/html; charset=utf-8','.css':'text/css','.js':'text/javascript','.mjs':'text/javascript','.json':'application/json','.png':'image/png','.jpg':'image/jpeg','.svg':'image/svg+xml'};
const COMMANDS=new Set(['home','locate','grasp','place','stop','open','release','apply_offset']);
const CAL_JOINTS={shoulder_pan:1,shoulder_lift:2,elbow_flex:3,wrist_flex:4,wrist_roll:5,gripper:6};
const CAL_FILE=path.join(root,'data','ui_follower_calibration_candidate.json');
const UI_CAL_FILE=path.join(root,'..','calibration','ui_follower.json');
const SAVED_CAL_FILE=path.join(root,'..','calibration','ui_follower_calibrated.json');
const CENTER_POSE_FILE=path.join(root,'..','calibration','ui_follower_center_pose.json');
let counter=0;
const cameraSamplesFile=path.join(root,'data','camera_head_samples.json');
let cameraCaptureBusy=false;
let motion=null;
let motionState={state:'idle',message:'Chưa chạy'};
let rangeWorker=null;
let rangeState={state:'idle'};
let rangeCancelRequested=false;
let rangeViewId=null;
const rangeCandidateFile=path.join(root,'data','range_calibration_candidate.json');
const rangeStopFile=path.join(root,'data','range_calibration_stop.flag');
const cameraInvalidFile=path.join(root,'data','camera_calibration_invalidated.json');
const uiOnlyCalibrationFile=path.join(root,'..','calibration','ui_only_follower.json');
const dropModelDir=path.join(root,'..','models','vision','drop');
const dropModelConfig=path.join(dropModelDir,'active.json');
const pythonExe=path.join(root,'..','.venv',process.platform==='win32'?'Scripts/python.exe':'bin/python');
const yoloWorker=path.join(root,'..','station','halogen_yolo_worker.py');
let plannerWorker=null, plannerPending=null;
function stopPlanner(worker,message){
  if(plannerWorker===worker)plannerWorker=null;
  if(plannerPending?.worker===worker){const p=plannerPending;plannerPending=null;clearTimeout(p.timer);p.reject(new Error(message));}
}
function startPlanner(){
  if(plannerWorker)return plannerWorker;
  const worker=spawn(pythonExe,['-X','utf8','-u',path.join(root,'..','station','camera_planner_worker.py')],{cwd:path.join(root,'..'),env:{...process.env,PYTHONIOENCODING:'utf-8'}});
  plannerWorker=worker;
  readline.createInterface({input:worker.stdout}).on('line',line=>{
    if(plannerPending?.worker!==worker)return;
    const p=plannerPending;plannerPending=null;clearTimeout(p.timer);
    try{const value=JSON.parse(line);if(value.error)throw new Error(value.error);p.resolve(value);}catch(e){p.reject(e);}
  });
  worker.stderr.on('data',chunk=>console.error('Planner:',chunk.toString().trim()));
  worker.stdin.on('error',error=>stopPlanner(worker,error.message));
  worker.on('error',error=>stopPlanner(worker,error.message));
  worker.on('exit',()=>stopPlanner(worker,'Tiến trình tính IK đã dừng'));
  return worker;
}
function planWithWorker(input,batch,stopFile){
  if(plannerPending)return Promise.reject(new Error('Bộ tính IK đang bận'));
  const worker=startPlanner();
  return new Promise((resolve,reject)=>{
    const timer=setTimeout(()=>{stopPlanner(worker,'Tính IK quá thời gian');worker.kill();},batch?Math.max(120000,input.length*120000):60000);
    plannerPending={worker,resolve,reject,timer};
    worker.stdin.write(JSON.stringify({input,batch,stop_file:stopFile})+'\n');
  });
}
let dropModelBusy=false;
let dropWorker=null, dropWorkerFile=null, dropPending=null;
function stopDropWorker(message){
  const worker=dropWorker;dropWorker=null;dropWorkerFile=null;
  if(dropPending){const pending=dropPending;dropPending=null;clearTimeout(pending.timer);pending.reject(new Error(message));}
  if(worker)worker.kill();
}
function detectDropFrame(frame,file){
  if(dropPending)return Promise.reject(new Error('Model đang bận'));
  if(dropWorker&&dropWorkerFile!==file)stopDropWorker('Đổi model điểm thả');
  if(!dropWorker){
    const worker=spawn(pythonExe,['-X','utf8','-u',yoloWorker,path.join(dropModelDir,file)],{cwd:path.join(root,'..'),env:{...process.env,PYTHONIOENCODING:'utf-8'}});
    dropWorker=worker;dropWorkerFile=file;
    readline.createInterface({input:worker.stdout}).on('line',line=>{
      if(!dropPending||dropPending.worker!==worker)return;
      const pending=dropPending;dropPending=null;clearTimeout(pending.timer);
      try{const result=JSON.parse(line);if(result.error)throw new Error(result.error);pending.resolve(result);}catch(e){pending.reject(e);}
    });
    worker.stderr.on('data',chunk=>console.error('Drop detector:',chunk.toString().trim()));
    worker.on('error',error=>{if(dropWorker===worker)stopDropWorker(error.message);});
    worker.on('exit',()=>{if(dropWorker===worker)stopDropWorker('Model điểm thả đã dừng');});
    worker.stdin.on('error',error=>{if(dropWorker===worker)stopDropWorker(error.message);});
  }
  const worker=dropWorker;
  return new Promise((resolve,reject)=>{
    const timer=setTimeout(()=>{if(dropWorker===worker)stopDropWorker('Model xử lý quá thời gian');},60000);
    dropPending={worker,resolve,reject,timer};worker.stdin.write(frame.toString('base64')+'\n');
  });
}
async function dropModelUpload(req,res){
  if(!localRequest(req)){res.writeHead(403);res.end();return;}
  if(motion||dropModelBusy){res.writeHead(409);res.end('Robot hoặc model đang bận');return;}
  dropModelBusy=true;let file;
  try{
    const chunks=[];let size=0;
    for await(const chunk of req){size+=chunk.length;if(size>200*1024*1024)throw new Error('Tệp vượt quá 200 MB');chunks.push(chunk);}
    if(!size)throw new Error('Tệp rỗng');
    await mkdir(dropModelDir,{recursive:true});file=path.join(dropModelDir,randomUUID()+'.pt');
    await writeFile(file,Buffer.concat(chunks),{flag:'wx'});
    const result=await execFileAsync(pythonExe,['-X','utf8',yoloWorker,file,'--validate'],{timeout:60000,env:{...process.env,PYTHONIOENCODING:'utf-8'}});
    const metadata=JSON.parse(result.stdout.trim().split(/\r?\n/).pop());
    const name=decodeURIComponent(String(req.headers['x-model-name']||'model.pt')).slice(0,120);
    await writeFile(dropModelConfig,JSON.stringify({file:path.basename(file),name,task:metadata.task,names:metadata.names}));
    stopDropWorker('Đã đổi model điểm thả');
    res.writeHead(200,{'Content-Type':'application/json'});res.end(JSON.stringify({name,...metadata}));
  }catch(error){if(file)await unlink(file).catch(()=>{});res.writeHead(400,{'Content-Type':'text/plain; charset=utf-8'});res.end('Không nạp được model: '+String(error.stderr||error.message).slice(-900));}
  finally{dropModelBusy=false;}
}
async function dropDetect(req,res){
  if(!localRequest(req)){res.writeHead(403);res.end();return;}
  if(dropModelBusy){res.writeHead(429);res.end('Model đang bận');return;}
  dropModelBusy=true;
  try{
    const config=await readJson(dropModelConfig);if(!config||!/^[-a-f0-9]+\.pt$/.test(config.file))throw new Error('Chưa chọn model điểm thả');
    const chunks=[];let size=0;for await(const chunk of req){size+=chunk.length;if(size>2000000)throw new Error('Ảnh quá lớn');chunks.push(chunk);}
    const frame=Buffer.concat(chunks);if(frame.length<4||frame[0]!==0xff||frame[1]!==0xd8)throw new Error('Ảnh JPEG không hợp lệ');
    const result=await detectDropFrame(frame,config.file);
    res.writeHead(200,{'Content-Type':'application/json','Cache-Control':'no-store'});res.end(JSON.stringify(result));
  }catch(error){res.writeHead(400,{'Content-Type':'text/plain; charset=utf-8'});res.end(String(error.message));}
  finally{dropModelBusy=false;}
}
let detector=null;
let detectorPending=null;
function stopDetector(worker, message){
  if(detector===worker)detector=null;
  if(detectorPending?.worker===worker){
    const pending=detectorPending;detectorPending=null;clearTimeout(pending.timer);
    pending.reject(new Error(message));
  }
}
function detectHalogen(jpeg){
  if(detectorPending)return Promise.reject(new Error('busy'));
  if(!detector){
    const python=path.join(root,'..','.venv',process.platform==='win32'?'Scripts/python.exe':'bin/python');
    const worker=spawn(python,['-X','utf8','-u',path.join(root,'..','station','halogen_yolo_worker.py')],{
      cwd:path.join(root,'..'),env:{...process.env,PYTHONIOENCODING:'utf-8'}
    });
    detector=worker;
    readline.createInterface({input:worker.stdout}).on('line',line=>{
      if(detectorPending?.worker!==worker)return;
      const pending=detectorPending;detectorPending=null;clearTimeout(pending.timer);
      try{const result=JSON.parse(line);if(result.error)throw new Error(result.error);pending.resolve(result);}
      catch(error){pending.reject(error);}
    });
    worker.stderr.on('data',chunk=>console.error('Halogen detector:',chunk.toString().trim()));
    worker.stdin.on('error',()=>stopDetector(worker,'Không gửi được ảnh tới model'));
    worker.on('error',error=>stopDetector(worker,`Không mở được model: ${error.message}`));
    worker.on('exit',()=>stopDetector(worker,'Model đã dừng'));
  }
  const worker=detector;
  return new Promise((resolve,reject)=>{
    const timer=setTimeout(()=>{stopDetector(worker,'Model xử lý quá thời gian');worker.kill();},60000);
    detectorPending={worker,resolve,reject,timer};
    worker.stdin.write(jpeg.toString('base64')+'\n');
  });
}
async function halogenDetect(req,res){
  if(!localRequest(req)){res.writeHead(403);res.end();return;}
  const chunks=[];let size=0;
  for await(const chunk of req){
    size+=chunk.length;
    if(size>2000000){res.writeHead(413);res.end('Ảnh quá lớn');return;}
    chunks.push(chunk);
  }
  const frame=Buffer.concat(chunks);
  if(frame.length<4||frame[0]!==0xff||frame[1]!==0xd8){res.writeHead(400);res.end('Ảnh JPEG không hợp lệ');return;}
  try{
    const result=await detectHalogen(frame);
    res.writeHead(200,{'Content-Type':'application/json; charset=utf-8','Cache-Control':'no-store'});res.end(JSON.stringify(result));
  }catch(error){
    res.writeHead(error.message==='busy'?429:503,{'Content-Type':'text/plain; charset=utf-8'});res.end(error.message);
  }
}
async function releaseAllTorque(){
  const python=path.join(root,'..','.venv',process.platform==='win32'?'Scripts/python.exe':'bin/python');
  await execFileAsync(python,['-X','utf8',path.join(root,'..','station','disable_all_torque.py')],{timeout:15000,env:{...process.env,PYTHONIOENCODING:'utf-8'}});
}
async function returnToRestForRetry(task,python){
  motionState={state:'planning',message:'IK chưa đạt; đang chuẩn bị về rest pose'};
  const result=await execFileAsync(python,['-X','utf8',path.join(root,'..','station','camera_rest_recovery_plan.py')],{timeout:20000,env:{...process.env,PYTHONIOENCODING:'utf-8'}});
  if(task.cancelled)throw new Error('Đã dừng trước khi về rest pose');
  const plan=JSON.parse(result.stdout.trim().split(/\r?\n/).pop());
  const recoveryFile=path.join(root,'data',`camera_rest_plan_${randomUUID()}.json`);
  await writeFile(recoveryFile,JSON.stringify(plan),{flag:'wx'});
  try{
    if(task.cancelled)throw new Error('Đã dừng trước khi về rest pose');
    await new Promise((resolve,reject)=>{
      const worker=spawn(python,['-X','utf8','-u',path.join(root,'..','station','camera_target_move.py'),'@'+recoveryFile,task.stopFile],{env:{...process.env,PYTHONIOENCODING:'utf-8'}});
      task.child=worker;let last=null,stderr='';motionState={state:'moving',message:'IK chưa đạt; đang về rest pose'};
      readline.createInterface({input:worker.stdout}).on('line',line=>{try{last=JSON.parse(line);motionState=last.state==='done'?{state:'planning',message:'Đã về rest pose; chuẩn bị tính lại IK'}:last;}catch{}});
      worker.stderr.on('data',chunk=>{stderr=(stderr+chunk.toString()).slice(-1000);});
      worker.on('error',reject);
      worker.on('close',code=>{
        task.child=null;
        if(task.cancelled){reject(new Error('Đã dừng khi về rest pose'));return;}
        if(code!==0||last?.state!=='done'){reject(new Error(last?.message||stderr||'Không hoàn tất về rest pose'));return;}
        const errors=last.position_error_raw;
        if(!errors||Object.values(errors).some(x=>!Number.isFinite(x)||Math.abs(x)>15)){reject(new Error('Chưa xác nhận được tay đã về rest pose'));return;}
        resolve();
      });
    });
  }finally{await unlink(recoveryFile).catch(()=>{});}
}
async function cameraMove(req,res){
  if(!localRequest(req)){res.writeHead(403);res.end();return;}
  if(motion||cameraCaptureBusy){res.writeHead(409);res.end('Robot đang bận');return;}
  const input=await jsonBody(req,200000);
  const batch=input.batch;
  if(batch!==undefined){
    if(!Array.isArray(batch)||batch.length<1||batch.length>30||batch.some(p=>!p||!Array.isArray(p.pixel)||p.pixel.length!==2||![...p.pixel,p.width,p.height].every(Number.isFinite)||!p.drop_point||!Array.isArray(p.drop_point.pixel)||p.drop_point.pixel.length!==2||![...p.drop_point.pixel,p.drop_point.width,p.drop_point.height].every(Number.isFinite)||p.width<=0||p.height<=0||p.drop_point.width!==p.width||p.drop_point.height!==p.height||p.pixel[0]<0||p.pixel[1]<0||p.pixel[0]>=p.width||p.pixel[1]>=p.height||p.drop_point.pixel[0]<0||p.drop_point.pixel[1]<0||p.drop_point.pixel[0]>=p.width||p.drop_point.pixel[1]>=p.height)){
      res.writeHead(400);res.end('Danh sách điểm gắp hoặc thả không hợp lệ');return;
    }
    Object.assign(input,batch[0]);
  }
  if(!Array.isArray(input.pixel)||input.pixel.length!==2||![...input.pixel,input.width,input.height].every(Number.isFinite)){res.writeHead(400);res.end('Điểm ảnh không hợp lệ');return;}
  if(input.width<=0||input.height<=0||input.pixel[0]<0||input.pixel[1]<0||input.pixel[0]>=input.width||input.pixel[1]>=input.height){res.writeHead(400);res.end('Điểm gắp nằm ngoài ảnh camera');return;}
  if(input.drop_point!==undefined){
    const drop=input.drop_point;
    if(!drop||!Array.isArray(drop.pixel)||drop.pixel.length!==2||![...drop.pixel,drop.width,drop.height].every(Number.isFinite)||
       drop.width!==input.width||drop.height!==input.height||drop.pixel[0]<0||drop.pixel[1]<0||drop.pixel[0]>=drop.width||drop.pixel[1]>=drop.height){
      res.writeHead(400);res.end('Điểm thả không hợp lệ hoặc độ phân giải camera không khớp');return;
    }
  }
  if(await readJson(cameraInvalidFile)){res.writeHead(409,{'Content-Type':'text/plain; charset=utf-8'});res.end('Calibration servo đã đổi; reset và ghi lại 5 điểm camera trước khi gắp');return;}
  const task={cancelled:false,child:null,stopFile:path.join(root,'data',`camera_stop_${Date.now()}_${process.hrtime.bigint()}.flag`)};
  motion=task;motionState={state:'planning',message:'Đang tính IK'};
  const timingStart=performance.now();
  const python=path.join(root,'..','.venv',process.platform==='win32'?'Scripts/python.exe':'bin/python');
  let restRetryCompleted=false;
  try {
    motionState={state:'planning',message:'Đang kiểm tra servo và tính IK'};
    const plannerInput=batch?batch:{...input,plan_motion:true};
    let result;
    try{
      result=await planWithWorker(plannerInput,Boolean(batch),task.stopFile);
      if(!result.plan.ik_ok)throw new Error('Không tìm được IK cho điểm này');
    }catch(error){
      const reason=String(error.stderr||error.message);
      const ikFailure=/Không tìm được IK|Không đạt tư thế ngàm hướng xuống|Không xoay được ngàm theo hướng calibration/.test(reason);
      if(task.cancelled||!ikFailure)throw error;
      await returnToRestForRetry(task,python);
      restRetryCompleted=true;
      if(task.cancelled)throw new Error('Đã dừng sau khi về rest pose');
      motionState={state:'planning',message:'Đã về rest pose; đang tính lại IK lần cuối'};
      result=await planWithWorker(plannerInput,Boolean(batch),task.stopFile);
    }
    const plan=result.plan;
    await appendFile(path.join(root,'data','ik-timing.jsonl'),JSON.stringify({timestamp:new Date().toISOString(),recovery_s:result.recovery_s,planner_process_s:result.planner_s,total_s:(performance.now()-timingStart)/1000,phases:plan.timings||null})+'\n').catch(e=>console.error('Không ghi được thời gian IK:',e.message));
    if(task.cancelled){
      if(task.releaseRequested){await releaseAllTorque();motionState={state:'released',message:'Đã dừng và tắt torque cả 6 servo'};}
      else motionState={state:'stopped',message:'Đã dừng trước khi di chuyển'};
      motion=null;await unlink(task.stopFile).catch(()=>{});res.writeHead(409);res.end('Đã dừng');return;
    }
    if(input.source==='yolo' && plan.outside_calibration){
      motion=null;motionState={state:'error',message:'Điểm YOLO ngoài vùng calibration'};
      res.writeHead(422,{'Content-Type':'text/plain; charset=utf-8'});res.end(motionState.message);return;
    }
    if(!plan.ik_ok){motion=null;motionState={state:'error',message:'Không tìm được IK'};res.writeHead(422);res.end('Không tìm được IK cho điểm này');return;}
    task.planFile=path.join(root,'data',`camera_plan_${randomUUID()}.json`);
    await writeFile(task.planFile,JSON.stringify(plan),{flag:'wx'});
    if(task.cancelled){await unlink(task.planFile).catch(()=>{});await unlink(task.stopFile).catch(()=>{});if(task.releaseRequested){await releaseAllTorque();motionState={state:'released',message:'Đã dừng và tắt torque cả 6 servo'};}else motionState={state:'stopped',message:'Đã dừng trước khi di chuyển'};motion=null;res.writeHead(409);res.end('Đã dừng');return;}
    const worker=spawn(python,['-X','utf8','-u',path.join(root,'..','station','camera_target_move.py'),'@'+task.planFile,task.stopFile],{env:{...process.env,PYTHONIOENCODING:'utf-8'}});
    task.child=worker;motionState={state:'starting',message:'Đang kết nối servo'};
    readline.createInterface({input:worker.stdout}).on('line',line=>{try{const value=JSON.parse(line);motionState=value;}catch{console.log(line);}});
    let stderr='';worker.stderr.on('data',chunk=>{stderr=(stderr+chunk.toString()).slice(-1000);});
    worker.on('error',error=>{motionState={state:'error',message:error.message};if(motion===task)motion=null;});
    worker.on('exit',async code=>{
      if(task.releaseRequested && motionState.state!=='released'){
        try{await releaseAllTorque();motionState={state:'released',message:'Đã tắt torque cả 6 servo'};}
        catch(error){motionState={state:'error',message:'Không xác nhận được torque đã tắt: '+String(error.stderr||error.message).slice(-400)};}
      } else if(!['done','stopped','released','error'].includes(motionState.state))motionState={state:'error',message:`Chương trình chuyển động kết thúc (${code}): ${stderr}`};
      if(motion===task)motion=null;unlink(task.stopFile).catch(()=>{});unlink(task.planFile).catch(()=>{});
    });
    res.writeHead(202,{'Content-Type':'application/json','Cache-Control':'no-store'});res.end(JSON.stringify({state:'starting',target_xy_mm:plan.target_xy_mm}));
  } catch(error){
    await appendFile(path.join(root,'data','ik-timing.jsonl'),JSON.stringify({timestamp:new Date().toISOString(),total_before_error_s:(performance.now()-timingStart)/1000,error:String(error.stderr||error.message).slice(-1000)})+'\n').catch(()=>{});
    if(task.releaseRequested){try{await releaseAllTorque();motionState={state:'released',message:'Đã tắt torque cả 6 servo'};}catch(releaseError){motionState={state:'error',message:'Không xác nhận được torque đã tắt: '+String(releaseError.stderr||releaseError.message).slice(-400)};}}
    else motionState=task.cancelled?{state:'stopped',message:'Đã dừng trước khi di chuyển'}:{state:'error',message:(restRetryCompleted?'Đã về rest pose và tính lại nhưng vẫn lỗi: ':'')+String(error.stderr||error.message).slice(-500)};
    if(motion===task)motion=null;await unlink(task.stopFile).catch(()=>{});if(task.planFile)await unlink(task.planFile).catch(()=>{});res.writeHead(503);res.end(motionState.message);
  }
}
async function cameraStop(req,res){
  if(!localRequest(req)){res.writeHead(403);res.end();return;}
  const task=motion;
  if(!task){res.writeHead(200);res.end('Không có chuyển động đang chạy');return;}
  if(task.releaseRequested){res.writeHead(200);res.end('Đã gửi yêu cầu tắt torque');return;}
  task.cancelled=true;
  await writeFile(task.stopFile,'stop');
  motionState={state:'stopping',message:'Đã gửi lệnh dừng, chờ robot phản hồi'};
  res.writeHead(200);res.end('Đã gửi lệnh dừng');
}
async function cameraRelease(req,res){
  if(!localRequest(req)){res.writeHead(403);res.end();return;}
  if(motion){
    motion.releaseRequested=true;motion.cancelled=true;
    await writeFile(motion.stopFile,'release');
    motionState={state:'stopping',message:'Đã gửi yêu cầu dừng và tắt torque; chờ xác nhận'};
    res.writeHead(200);res.end('Đã gửi yêu cầu dừng và tắt torque');return;
  }
  if(cameraCaptureBusy){res.writeHead(409);res.end('Robot đang bận đọc dữ liệu');return;}
  cameraCaptureBusy=true;
  try{
    await releaseAllTorque();
    motionState={state:'released',message:'Đã tắt torque cả 6 servo'};
    res.writeHead(200);res.end('Đã tắt torque cả 6 servo');
  }finally{cameraCaptureBusy=false;}
}
async function cameraPreview(req,res){
  if(!localRequest(req)){res.writeHead(403);res.end();return;}
  if(cameraCaptureBusy||motion){res.writeHead(409);res.end('Camera hoặc robot đang bận');return;}
  cameraCaptureBusy=true;
  try {
    const input=await jsonBody(req,2000);
    if(!Array.isArray(input.pixel)||input.pixel.length!==2||![...input.pixel,input.width,input.height].every(Number.isFinite)){res.writeHead(400);res.end('Điểm ảnh không hợp lệ');return;}
    const python=path.join(root,'..','.venv',process.platform==='win32'?'Scripts/python.exe':'bin/python');
    const result=await execFileAsync(python,['-X','utf8',path.join(root,'..','station','camera_target_preview.py'),JSON.stringify(input)],{timeout:20000,env:{...process.env,PYTHONIOENCODING:'utf-8'}});
    res.writeHead(200,{'Content-Type':'application/json','Cache-Control':'no-store'});res.end(result.stdout.trim().split(/\r?\n/).pop());
  } finally {cameraCaptureBusy=false;}
}
async function cameraCompare(req,res){
  if(!localRequest(req)){res.writeHead(403);res.end();return;}
  if(cameraCaptureBusy||motion){res.writeHead(409);res.end('Camera hoặc robot đang bận');return;}
  cameraCaptureBusy=true;
  try{
    const input=await jsonBody(req,2000);
    if(!Array.isArray(input.pixel)||input.pixel.length!==2||![...input.pixel,input.width,input.height].every(Number.isFinite)||input.width<1||input.height<1||input.pixel[0]<0||input.pixel[1]<0||input.pixel[0]>=input.width||input.pixel[1]>=input.height){res.writeHead(400);res.end('Điểm ảnh không hợp lệ');return;}
    const python=path.join(root,'..','.venv',process.platform==='win32'?'Scripts/python.exe':'bin/python');
    const result=await execFileAsync(python,['-X','utf8',path.join(root,'..','station','camera_fk_compare.py'),JSON.stringify(input)],{timeout:20000,env:{...process.env,PYTHONIOENCODING:'utf-8'}});
    res.writeHead(200,{'Content-Type':'application/json; charset=utf-8','Cache-Control':'no-store'});res.end(result.stdout.trim().split(/\r?\n/).pop());
  } finally {cameraCaptureBusy=false;}
}
async function cameraReset(req,res){
  if(!localRequest(req)){res.writeHead(403);res.end();return;}
  if(cameraCaptureBusy||motion){res.writeHead(409);res.end('Camera hoặc robot đang bận');return;}
  cameraCaptureBusy=true;
  try {
    const existing=await readJson(cameraSamplesFile);
    if(existing && Array.isArray(existing.points) && existing.points.length){
      const backupDir=path.join(root,'..','data','calibration_backups');
      await mkdir(backupDir,{recursive:true});
      const name=`camera_head_${Date.now()}_${process.hrtime.bigint()}.json`;
      await writeFile(path.join(backupDir,name),JSON.stringify(existing,null,2)+'\n',{flag:'wx'});
    }
    const invalidation=await readJson(cameraInvalidFile);
    const resetData={points:[]};
    if(invalidation)resetData.calibration_reset_revision=invalidation.revision||'legacy';
    const tmp=cameraSamplesFile+'.tmp';await writeFile(tmp,JSON.stringify(resetData,null,2)+'\n');await rename(tmp,cameraSamplesFile);
    res.writeHead(200,{'Content-Type':'application/json','Cache-Control':'no-store'});res.end(JSON.stringify({ok:true}));
  } finally {cameraCaptureBusy=false;}
}
async function cameraPose(req,res){
  if(!localRequest(req)){res.writeHead(403);res.end();return;}
  if(cameraCaptureBusy||motion){res.writeHead(409);res.end('Camera hoặc robot đang bận');return;}
  cameraCaptureBusy=true;
  try{
    const python=path.join(root,'..','.venv',process.platform==='win32'?'Scripts/python.exe':'bin/python');
    const {stdout}=await execFileAsync(python,['-X','utf8',path.join(root,'..','station','camera_calibration_read.py')],{timeout:15000,env:{...process.env,PYTHONIOENCODING:'utf-8'}});
    res.writeHead(200,{'Content-Type':'application/json; charset=utf-8','Cache-Control':'no-store'});res.end(stdout.trim().split(/\r?\n/).pop());
  }finally{cameraCaptureBusy=false;}
}
async function cameraCapture(req,res){
  if(!localRequest(req)){res.writeHead(403);res.end();return;}
  if(cameraCaptureBusy||motion){res.writeHead(409);res.end('Camera hoặc robot đang bận');return;}
  cameraCaptureBusy=true;
  try {
  const input=await jsonBody(req,2000), {pixel,width,height}=input;
  if(!Array.isArray(pixel)||pixel.length!==2||![...pixel,width,height].every(Number.isFinite)||width<1||height<1||pixel[0]<0||pixel[1]<0||pixel[0]>=width||pixel[1]>=height){res.writeHead(400);res.end('Invalid pixel');return;}
  let existing=await readJson(cameraSamplesFile,{points:[]});
  const invalidation=await readJson(cameraInvalidFile);
  if(invalidation){
    const revision=invalidation.revision||'legacy';
    if(existing.points.length&&existing.calibration_reset_revision!==revision){res.writeHead(409);res.end('Calibration servo đã đổi; bấm Reset điểm camera rồi ghi lại từ đầu');return;}
    existing.calibration_reset_revision=revision;
  }
  const replacing=input.replace_index!==undefined;
  const index=input.replace_index;
  if(!replacing&&existing.points.length>=5){res.writeHead(409);res.end('Đã đủ điểm camera. Chọn Ghi lại ở điểm muốn thay; không tự thêm điểm mới.');return;}
  if(replacing&&(!Number.isInteger(index)||index<0||index>=existing.points.length)){res.writeHead(400);res.end('Điểm cần ghi lại không hợp lệ');return;}
  if(replacing&&(!Object.hasOwn(input,'expected_timestamp_ms')||(existing.points[index].timestamp_ms??null)!==input.expected_timestamp_ms)){res.writeHead(409);res.end('Điểm camera đã thay đổi; đóng và mở lại hướng dẫn trước khi ghi');return;}
  if(!replacing&&existing.points.length>=50){res.writeHead(409);res.end('Đã đạt tối đa 50 điểm camera');return;}
  if(existing.points.length && (existing.width!==width||existing.height!==height)){res.writeHead(409);res.end('Camera resolution changed');return;}
  const previous=replacing?JSON.stringify(existing,null,2)+'\n':null;
  const python=path.join(root,'..','.venv',process.platform==='win32'?'Scripts/python.exe':'bin/python');
  const {stdout}=await execFileAsync(python,[path.join(root,'..','station','camera_calibration_read.py')],{timeout:15000});
  const pose=JSON.parse(stdout.trim().split(/\r?\n/).pop());
  existing.width=width;existing.height=height;
  const point={pixel, ...pose, timestamp_ms:Date.now(), role:replacing?(existing.points[index].role|| (index===4?'validation':'calibration')):(existing.points.length===4?'validation':'calibration')};
  if(replacing)existing.points[index]=point;else existing.points.push(point);
  const tmp=cameraSamplesFile+'.tmp';
  if(existing.points.length>=5){
    try {
      const candidateFile=path.join(root,'data',`camera_fit_${randomUUID()}.json`);
      await writeFile(candidateFile,JSON.stringify(existing),{flag:'wx'});
      let fit;
      try{fit=await execFileAsync(python,[path.join(root,'..','station','camera_calibration_fit.py'),candidateFile],{timeout:15000});}
      finally{await unlink(candidateFile).catch(()=>{});}
      existing.candidate=JSON.parse(fit.stdout.trim().split(/\r?\n/).pop());
      delete existing.fit_error;
    } catch(error) {res.writeHead(422,{'Content-Type':'text/plain; charset=utf-8'});res.end('Không tính được calibration; điểm mới chưa được lưu: '+String(error.stderr||error.message).slice(-500));return;}
    if(replacing){const backupDir=path.join(root,'..','data','calibration_backups');await mkdir(backupDir,{recursive:true});await writeFile(path.join(backupDir,`camera_head_before_replace_${Date.now()}_${randomUUID()}.json`),previous,{flag:'wx'});}
    await writeFile(tmp,JSON.stringify(existing,null,2));await rename(tmp,cameraSamplesFile);
    if(existing.candidate)await unlink(cameraInvalidFile).catch(error=>{if(error.code!=='ENOENT')throw error;});
  } else {
    if(replacing){const backupDir=path.join(root,'..','data','calibration_backups');await mkdir(backupDir,{recursive:true});await writeFile(path.join(backupDir,`camera_head_before_replace_${Date.now()}_${randomUUID()}.json`),previous,{flag:'wx'});}
    await writeFile(tmp,JSON.stringify(existing,null,2));await rename(tmp,cameraSamplesFile);
  }
  res.writeHead(200,{'Content-Type':'application/json','Cache-Control':'no-store'});res.end(JSON.stringify(existing));
  } finally {cameraCaptureBusy=false;}
}
function localRequest(req){
  const host=req.headers.host||'',origin=req.headers.origin;
  return /^(127\.0\.0\.1|localhost)(:\d+)?$/.test(host)&&(!origin||/^http:\/\/(127\.0\.0\.1|localhost)(:\d+)?$/.test(origin));
}
async function jsonBody(req,maxBytes=2000){
  let body='';for await(const chunk of req){body+=chunk;if(body.length>maxBytes)throw new Error('too large');}
  return JSON.parse(body||'{}');
}
async function readJson(file,fallback=null){try{return JSON.parse(await readFile(file,'utf8'));}catch{return fallback;}}
async function calibrationState(res){
  const [joints,candidate,calibration,savedCalibration,centerPose]=await Promise.all([readJson(path.join(root,'data','joint-monitor.json')),readJson(CAL_FILE),readJson(UI_CAL_FILE),readJson(SAVED_CAL_FILE),readJson(CENTER_POSE_FILE)]);
  res.writeHead(200,{'Content-Type':'application/json','Cache-Control':'no-store'});
  res.end(JSON.stringify({joints,candidate,calibration:savedCalibration||calibration,savedCalibration,centerPose,calibrationSource:savedCalibration?'ui_follower_calibrated.json':'ui_follower.json'}));
}
async function captureCalibration(req,res){
  if(!localRequest(req)){res.writeHead(403);res.end();return;}
  let input;try{input=await jsonBody(req);}catch{res.writeHead(400);res.end('invalid body');return;}
  const {joint,side}=input;
  if(!(joint in CAL_JOINTS)||!['min','max'].includes(side)){res.writeHead(400);res.end('invalid capture');return;}
  const state=await readJson(path.join(root,'data','joint-monitor.json'));
  if(!state||!Number.isFinite(state.timestamp_ms)||Math.abs(Date.now()-state.timestamp_ms)>2500){res.writeHead(409);res.end('joint monitor stale');return;}
  const torque=state.torque_enabled;
  if(!torque||Object.values(torque).some(Boolean)){res.writeHead(409);res.end('turn torque off before manual range capture');return;}
  const raw=state.raw_positions?.[joint];
  if(!Number.isInteger(raw)){res.writeHead(409);res.end('joint position unavailable');return;}
  let candidate=await readJson(CAL_FILE);
  if(!candidate)candidate={schema_version:1,robot_id:'follower_com7',status:'in_progress',created_at:new Date().toISOString(),note:'Raw range captures only; not applied to servo or active LeRobot calibration.',joints:{}};
  if(!candidate.joints[joint])candidate.joints[joint]={id:CAL_JOINTS[joint],min:null,max:null};
  const values=candidate.joints[joint];
  if(side==='min'&&values.max&&raw>=values.max.raw){res.writeHead(409);res.end('min must be below captured max');return;}
  if(side==='max'&&values.min&&raw<=values.min.raw){res.writeHead(409);res.end('max must be above captured min');return;}
  values[side]={raw,timestamp_ms:state.timestamp_ms};
  candidate.updated_at=new Date().toISOString();
  const complete=Object.keys(CAL_JOINTS).every(name=>candidate.joints[name]?.min&&candidate.joints[name]?.max);
  candidate.status=complete?'range_capture_complete_not_applied':'in_progress';
  const tmp=CAL_FILE+'.tmp';await writeFile(tmp,JSON.stringify(candidate,null,2));await rename(tmp,CAL_FILE);
  res.writeHead(200,{'Content-Type':'application/json','Cache-Control':'no-store'});res.end(JSON.stringify({ok:true,candidate}));
}
async function saveCalibration(req,res){
  if(!localRequest(req)){res.writeHead(403);res.end();return;}
  const state=await readJson(path.join(root,'data','joint-monitor.json'));
  if(!state||!Number.isFinite(state.timestamp_ms)||Math.abs(Date.now()-state.timestamp_ms)>2500){res.writeHead(409);res.end('joint monitor stale');return;}
  if(!state.torque_enabled||Object.values(state.torque_enabled).length!==6||Object.values(state.torque_enabled).some(Boolean)){res.writeHead(409);res.end('torque must be off');return;}
  const candidate=await readJson(CAL_FILE),base=await readJson(UI_CAL_FILE);
  if(!candidate||!base||!Object.keys(CAL_JOINTS).every(name=>candidate.joints?.[name]?.min&&candidate.joints?.[name]?.max)){res.writeHead(409);res.end('capture min and max for all six joints first');return;}
  const result=structuredClone(base);
  for(const name of Object.keys(CAL_JOINTS)){
    const min=candidate.joints[name].min.raw,max=candidate.joints[name].max.raw;
    if(!Number.isInteger(min)||!Number.isInteger(max)||min<0||max>4095||min>=max){res.writeHead(409);res.end(`invalid captured range for ${name}`);return;}
    result[name].range_min=min;result[name].range_max=max;
  }
  const tmp=SAVED_CAL_FILE+'.tmp';await writeFile(tmp,JSON.stringify(result,null,2)+'\n');await rename(tmp,SAVED_CAL_FILE);
  candidate.saved_updated_at=candidate.updated_at;candidate.status='saved_local_json_not_applied';
  await writeFile(CAL_FILE+'.tmp',JSON.stringify(candidate,null,2));await rename(CAL_FILE+'.tmp',CAL_FILE);
  res.writeHead(200,{'Content-Type':'application/json','Cache-Control':'no-store'});
  res.end(JSON.stringify({ok:true,path:'calibration/ui_follower_calibrated.json',completed_joints:Object.keys(CAL_JOINTS),calibration:result}));
}
async function recordCenterPose(req,res){
  if(!localRequest(req)){res.writeHead(403);res.end();return;}
  const state=await readJson(path.join(root,'data','joint-monitor.json'));
  const calibration=await readJson(SAVED_CAL_FILE)||await readJson(UI_CAL_FILE);
  if(!state||!Number.isFinite(state.timestamp_ms)||Math.abs(Date.now()-state.timestamp_ms)>2500){res.writeHead(409);res.end('joint monitor stale');return;}
  if(!state.torque_enabled||Object.values(state.torque_enabled).length!==6||Object.values(state.torque_enabled).some(Boolean)){res.writeHead(409);res.end('torque must be off');return;}
  if(!calibration){res.writeHead(409);res.end('LeLab calibration unavailable');return;}
  const raw=state.raw_positions||{};
  const outside=Object.keys(CAL_JOINTS).filter(name=>!Number.isInteger(raw[name])||raw[name]<calibration[name].range_min-2||raw[name]>calibration[name].range_max+2);
  if(outside.length){res.writeHead(409);res.end(`Quá dải: ${outside.join(', ')}`);return;}
  const notMiddle=Object.keys(CAL_JOINTS).filter(name=>{
    const c=calibration[name],bounded=Math.min(c.range_max,Math.max(c.range_min,raw[name])),ratio=(bounded-c.range_min)/(c.range_max-c.range_min);
    return ratio<0.35||ratio>0.65;
  });
  if(notMiddle.length){res.writeHead(409);res.end(`Chưa ở thế trung gian: ${notMiddle.join(', ')}`);return;}
  const result={schema_version:1,robot_id:'ui_follower',source:'LeLab arm_new_v2',timestamp_ms:state.timestamp_ms,raw_positions:Object.fromEntries(Object.keys(CAL_JOINTS).map(name=>[name,raw[name]])),joint_ids:CAL_JOINTS,note:'Recorded neutral/intermediate pose only; does not alter motor calibration or EEPROM.'};
  const tmp=CENTER_POSE_FILE+'.tmp';await writeFile(tmp,JSON.stringify(result,null,2)+'\n');await rename(tmp,CENTER_POSE_FILE);
  res.writeHead(200,{'Content-Type':'application/json','Cache-Control':'no-store'});res.end(JSON.stringify({ok:true,path:'calibration/ui_follower_center_pose.json',completed_joints:Object.keys(CAL_JOINTS)}));
}
async function command(req,res){
  if(!localRequest(req)){res.writeHead(403);res.end();return;}
  let input={};try{input=await jsonBody(req,200);}catch{res.writeHead(413);res.end();return;}
  const cmd=input.cmd;
  if(!COMMANDS.has(cmd)){res.writeHead(400);res.end('unknown command');return;}
  const out={cmd,id:`${Date.now()}-${++counter}`};
  if(cmd==='place'){   // target cube pose in table mm; the station re-checks reachability
    const ok=(v,lo,hi)=>typeof v==='number'&&Number.isFinite(v)&&v>=lo&&v<=hi;
    if(!ok(input.x_mm,-300,600)||!ok(input.y_mm,-300,600)||!ok(input.yaw_deg,-360,360)){res.writeHead(400);res.end('bad target');return;}
    Object.assign(out,{x_mm:input.x_mm,y_mm:input.y_mm,yaw_deg:input.yaw_deg});
  }
  const file=path.join(root,'data','command.json'),tmp=file+'.tmp';
  await writeFile(tmp,JSON.stringify(out));await rename(tmp,file);
  res.writeHead(200,{'Content-Type':'application/json','Cache-Control':'no-store'});res.end(JSON.stringify({ok:true,cmd}));
}
async function startRangeCalibration(req,res){
  if(!localRequest(req)){res.writeHead(403);res.end();return;}
  const input=await jsonBody(req,500);
  if(!rangeViewId||input.view_id!==rangeViewId){res.writeHead(409);res.end('Phiên giao diện đã đổi; tải lại trang');return;}
  if(motion||cameraCaptureBusy||rangeWorker){res.writeHead(409);res.end('Robot đang bận');return;}
  const profileName=(typeof input.profile_name==='string'?input.profile_name.trim():'')||`tay_${Date.now()}`;
  if(!/^[A-Za-z0-9_-]{1,64}$/.test(profileName)||/^(CON|PRN|AUX|NUL|COM[1-9]|LPT[1-9])$/i.test(profileName)){res.writeHead(400);res.end('Tên calibration chỉ gồm chữ không dấu, số, _ hoặc - và không được dùng tên hệ thống Windows');return;}
  try{await stat(path.join(root,'..','calibration','profiles',profileName));res.writeHead(409);res.end('Tên calibration đã tồn tại; chọn tên khác');return;}catch(error){if(error.code!=='ENOENT')throw error;}
  await unlink(rangeStopFile).catch(error=>{if(error.code!=='ENOENT')throw error;});
  await unlink(rangeCandidateFile).catch(error=>{if(error.code!=='ENOENT')throw error;});
  if(input.view_id!==rangeViewId){res.writeHead(409);res.end('Phiên giao diện đã đóng');return;}
  const python=path.join(root,'..','.venv',process.platform==='win32'?'Scripts/python.exe':'bin/python');
  const worker=spawn(python,['-X','utf8','-u',path.join(root,'..','station','range_calibration_ui.py'),'record',rangeStopFile,rangeCandidateFile,profileName],{env:{...process.env,PYTHONIOENCODING:'utf-8'}});
  rangeWorker=worker;cameraCaptureBusy=true;rangeCancelRequested=false;rangeState={state:'starting'};
  let stderr='';worker.stderr.on('data',chunk=>{stderr=(stderr+chunk.toString()).slice(-1000);});
  readline.createInterface({input:worker.stdout}).on('line',line=>{try{const value=JSON.parse(line);if(!rangeCancelRequested||value.state==='error')rangeState=value;}catch{console.log(line);}});
  worker.on('error',error=>{rangeState={state:'error',message:error.message};});
  worker.on('close',async code=>{
    if(rangeWorker!==worker)return;
    if(rangeCancelRequested&&code===0){
      await unlink(rangeCandidateFile).catch(()=>{});
      rangeState={state:'idle'};
    }else if(!['recorded','error'].includes(rangeState.state))rangeState={state:'error',message:`Không ghi được dải (${code}): ${stderr}`};
    await unlink(rangeStopFile).catch(()=>{});
    rangeWorker=null;cameraCaptureBusy=false;
  });
  res.writeHead(202,{'Content-Type':'application/json','Cache-Control':'no-store'});res.end(JSON.stringify({state:'starting'}));
}
async function resetRangeView(req,res){
  if(!localRequest(req)){res.writeHead(403);res.end();return;}
  const input=await jsonBody(req,500);
  if(typeof input.view_id!=='string'||input.view_id.length>80||!['open','close'].includes(input.event)){res.writeHead(400);res.end('Phiên giao diện không hợp lệ');return;}
  if(input.event==='close'&&input.view_id!==rangeViewId){res.writeHead(200);res.end('Phiên cũ');return;}
  if(input.event==='open')rangeViewId=input.view_id;
  else rangeViewId=null;
  if(rangeWorker){
    rangeCancelRequested=true;rangeState={state:'cancelling'};
    await writeFile(rangeStopFile,'cancel');
  }else if(rangeState.state!=='applying'){
    await unlink(rangeCandidateFile).catch(error=>{if(error.code!=='ENOENT')throw error;});
    rangeState={state:'idle'};
  }
  res.writeHead(200,{'Content-Type':'application/json','Cache-Control':'no-store'});res.end(JSON.stringify({ok:true}));
}
async function stopRangeCalibration(req,res){
  if(!localRequest(req)){res.writeHead(403);res.end();return;}
  if(!rangeWorker){res.writeHead(409);res.end('Chưa ghi dải');return;}
  await writeFile(rangeStopFile,'stop');res.writeHead(200);res.end('Đang dừng ghi');
}
async function applyRangeCalibration(req,res){
  if(!localRequest(req)){res.writeHead(403);res.end();return;}
  if(motion||cameraCaptureBusy||rangeWorker||rangeState.state!=='recorded'){res.writeHead(409);res.end('Chưa có dải đã ghi hoặc robot đang bận');return;}
  cameraCaptureBusy=true;rangeState={state:'applying'};
  try{
    const python=path.join(root,'..','.venv',process.platform==='win32'?'Scripts/python.exe':'bin/python');
    const result=await execFileAsync(python,['-X','utf8',path.join(root,'..','station','range_calibration_ui.py'),'apply',rangeCandidateFile],{timeout:90000,env:{...process.env,PYTHONIOENCODING:'utf-8'}});
    const applied=JSON.parse(result.stdout.trim().split(/\r?\n/).pop());rangeState=applied;
    res.writeHead(200,{'Content-Type':'application/json','Cache-Control':'no-store'});res.end(JSON.stringify(applied));
  }catch(error){
    let message=String(error.stderr||error.message).slice(-900);
    try{const parsed=JSON.parse(String(error.stdout).trim().split(/\r?\n/).pop());if(parsed.message)message=parsed.message;}catch{}
    rangeState={state:'error',message};res.writeHead(503,{'Content-Type':'text/plain; charset=utf-8'});res.end(message);
  }finally{cameraCaptureBusy=false;}
}
async function recordProfileRest(req,res){
  if(!localRequest(req)){res.writeHead(403);res.end();return;}
  if(motion||cameraCaptureBusy||rangeWorker){res.writeHead(409);res.end('Robot đang bận');return;}
  cameraCaptureBusy=true;
  try{
    const result=await execFileAsync(pythonExe,['-X','utf8',path.join(root,'..','station','record_profile_rest.py')],{timeout:15000,env:{...process.env,PYTHONIOENCODING:'utf-8'}});
    res.writeHead(200,{'Content-Type':'application/json','Cache-Control':'no-store'});res.end(result.stdout.trim().split(/\r?\n/).pop());
  }finally{cameraCaptureBusy=false;}
}
const robotPortFile=path.join(root,'..','config','robot_port.json');
async function serialPorts(){
  const python=path.join(root,'..','.venv',process.platform==='win32'?'Scripts/python.exe':'bin/python');
  const code="import json; from serial.tools import list_ports; print(json.dumps([{'device': p.device.upper(), 'description': p.description} for p in list_ports.comports()]))";
  const result=await execFileAsync(python,['-c',code],{timeout:10000});
  return JSON.parse(result.stdout);
}
async function robotPorts(req,res){
  if(!localRequest(req)){res.writeHead(403);res.end();return;}
  let current='COM7';try{current=JSON.parse(await readFile(robotPortFile,'utf8')).port;}catch(error){if(error.code!=='ENOENT')throw error;}
  const ports=await serialPorts();
  res.writeHead(200,{'Content-Type':'application/json','Cache-Control':'no-store'});res.end(JSON.stringify({current,ports}));
}
async function setRobotPort(req,res){
  if(!localRequest(req)){res.writeHead(403);res.end();return;}
  if(motion||cameraCaptureBusy){res.writeHead(409);res.end('Robot đang bận');return;}
  const input=await jsonBody(req,200);const port=typeof input.port==='string'?input.port.toUpperCase():'';
  if(!/^COM[1-9][0-9]*$/.test(port)){res.writeHead(400);res.end('Cổng COM không hợp lệ');return;}
  if(!(await serialPorts()).some(p=>p.device===port)){res.writeHead(409);res.end('Cổng vừa chọn không còn kết nối');return;}
  const tmp=robotPortFile+'.tmp';await writeFile(tmp,JSON.stringify({port},null,2)+'\n');await rename(tmp,robotPortFile);
  res.writeHead(200,{'Content-Type':'application/json','Cache-Control':'no-store'});res.end(JSON.stringify({port}));
}
const server=http.createServer(async(req,res)=>{
  if(req.method==='GET'&&req.url==='/api/range-calibration/state'){if(!localRequest(req)){res.writeHead(403);res.end();return;}const active=await readJson(path.join(root,'..','calibration','active_profile.json'));const name=typeof active?.name==='string'&&/^[A-Za-z0-9_-]{1,64}$/.test(active.name)?active.name:null;const saved=Boolean(await readJson(name?path.join(root,'..','calibration','profiles',name,`ui_${name}.json`):uiOnlyCalibrationFile));res.writeHead(200,{'Content-Type':'application/json','Cache-Control':'no-store'});res.end(JSON.stringify({...rangeState,saved,active_profile:name}));return;}
  if(req.method==='POST'&&req.url==='/api/range-calibration/view'){try{await resetRangeView(req,res);}catch(e){if(!res.headersSent)res.writeHead(503);res.end(String(e.message));}return;}
  if(req.method==='POST'&&req.url==='/api/range-calibration/start'){try{await startRangeCalibration(req,res);}catch(e){if(!res.headersSent)res.writeHead(503);res.end(String(e.message));}return;}
  if(req.method==='POST'&&req.url==='/api/range-calibration/stop'){try{await stopRangeCalibration(req,res);}catch(e){if(!res.headersSent)res.writeHead(503);res.end(String(e.message));}return;}
  if(req.method==='POST'&&req.url==='/api/range-calibration/apply'){try{await applyRangeCalibration(req,res);}catch(e){if(!res.headersSent)res.writeHead(503);res.end(String(e.message));}return;}
  if(req.method==='POST'&&req.url==='/api/range-calibration/rest'){try{await recordProfileRest(req,res);}catch(e){if(!res.headersSent)res.writeHead(503,{'Content-Type':'text/plain; charset=utf-8'});res.end(String(e.stderr||e.message).slice(-900));}return;}
  if(req.method==='GET'&&req.url==='/api/robot-ports'){try{await robotPorts(req,res);}catch(e){if(!res.headersSent)res.writeHead(503);res.end(String(e.message));}return;}
  if(req.method==='POST'&&req.url==='/api/robot-port'){try{await setRobotPort(req,res);}catch(e){if(!res.headersSent)res.writeHead(503);res.end(String(e.message));}return;}
  if(req.method==='POST'&&req.url==='/api/drop-model'){await dropModelUpload(req,res);return;}
  if(req.method==='GET'&&req.url==='/api/drop-model'){const config=await readJson(dropModelConfig);res.writeHead(200,{'Content-Type':'application/json','Cache-Control':'no-store'});res.end(JSON.stringify(config||null));return;}
  if(req.method==='POST'&&req.url==='/api/drop-detect'){await dropDetect(req,res);return;}
  if(req.method==='POST'&&req.url==='/api/head-halogen'){try{await halogenDetect(req,res);}catch(error){if(!res.headersSent)res.writeHead(500);res.end();}return;}
  if(req.method==='POST'&&req.url==='/api/camera-head-compare'){try{await cameraCompare(req,res);}catch(e){if(!res.headersSent)res.writeHead(503,{'Content-Type':'text/plain; charset=utf-8'});res.end(String(e.stderr||e.message).slice(-700));}return;}
  if(req.method==='POST'&&req.url==='/api/camera-head-move'){try{await cameraMove(req,res);}catch(e){if(!res.headersSent)res.writeHead(503);res.end(String(e.message));}return;}
  if(req.method==='POST'&&req.url==='/api/camera-head-stop'){try{await cameraStop(req,res);}catch(e){if(!res.headersSent)res.writeHead(503);res.end(String(e.message));}return;}
  if(req.method==='POST'&&req.url==='/api/camera-head-release'){try{await cameraRelease(req,res);}catch(e){motionState={state:'error',message:'Không xác nhận được torque đã tắt: '+String(e.stderr||e.message).slice(-400)};if(!res.headersSent)res.writeHead(503);res.end(motionState.message);}return;}
  if(req.method==='GET'&&req.url==='/api/camera-head-motion'){res.writeHead(200,{'Content-Type':'application/json','Cache-Control':'no-store'});res.end(JSON.stringify(motionState));return;}
  if(req.method==='POST'&&req.url==='/api/camera-head-preview'){try{await cameraPreview(req,res);}catch(e){res.writeHead(503);res.end(String(e.stderr||e.message).slice(-500));}return;}
  if(req.method==='POST'&&req.url==='/api/camera-head-pose'){try{await cameraPose(req,res);}catch(e){if(!res.headersSent)res.writeHead(503,{'Content-Type':'text/plain; charset=utf-8'});res.end(String(e.stderr||e.message).slice(-500));}return;}
  if(req.method==='POST'&&req.url==='/api/camera-head-capture'){try{await cameraCapture(req,res);}catch(e){res.writeHead(503);res.end(String(e.stderr||e.message).slice(-500));}return;}
  if(req.method==='POST'&&req.url==='/api/camera-head-reset'){try{await cameraReset(req,res);}catch(e){res.writeHead(503);res.end(String(e.message).slice(-500));}return;}
  if(req.method==='POST'&&req.url==='/api/command'){try{await command(req,res);}catch{res.writeHead(500);res.end();}return;}
  if(req.method==='GET'&&req.url==='/api/calibration/state'){try{await calibrationState(res);}catch{res.writeHead(500);res.end();}return;}
  if(req.method==='POST'&&req.url==='/api/calibration/capture'){try{await captureCalibration(req,res);}catch{res.writeHead(500);res.end();}return;}
  if(req.method==='POST'&&req.url==='/api/calibration/save'){try{await saveCalibration(req,res);}catch{res.writeHead(500);res.end();}return;}
  if(req.method==='POST'&&req.url==='/api/calibration/record-pose'){try{await recordCenterPose(req,res);}catch{res.writeHead(500);res.end();}return;}
  if(!['GET','HEAD'].includes(req.method)) {res.writeHead(405);res.end();return;}
  try{
    const name=decodeURIComponent(new URL(req.url,'http://localhost').pathname);
    const requested=name==='/'?'/index.html':name;
    if(!/^\/(index\.html|calibration\.html|calibration\.mjs|app\.mjs|scene\.mjs|style\.css|data\/[\w.-]+|node_modules\/three\/(build|examples\/jsm)\/[\w/.-]+)$/.test(requested)) throw new Error('not found');
    const filename=path.resolve(root,'.'+requested);
    if(!filename.startsWith(root+path.sep)) throw new Error('not found');
    const bytes=await readFile(filename);
    res.writeHead(200,{'Content-Type':types[path.extname(filename)]||'application/octet-stream','Cache-Control':'no-store','X-Content-Type-Options':'nosniff'});
    res.end(req.method==='HEAD'?undefined:bytes);
  }catch{res.writeHead(404);res.end('Not found');}
});
server.listen(Number(process.env.PORT||4173),'127.0.0.1',()=>{console.log(`Local: http://127.0.0.1:${server.address().port}`);startPlanner();});
