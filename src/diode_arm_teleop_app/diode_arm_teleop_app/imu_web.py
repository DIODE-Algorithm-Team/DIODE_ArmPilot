"""Phone IMU control and guided, motion-free axis calibration page."""
WEB_PAGE = r'''<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Arm IMU</title>
<style>
:root{color-scheme:dark;--bg:#11151b;--panel:#1c222c;--text:#eef2f6;--muted:#a6b1bf;--accent:#83b8ff;--line:#37414f}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--text);font:16px/1.6 system-ui,sans-serif}
main{max-width:620px;margin:24px auto;padding:0 16px 32px}h1{font-size:24px;margin:0}h2{font-size:20px;margin:0 0 12px}
p{margin:8px 0}.muted,small{color:var(--muted)}.card{background:var(--panel);border:1px solid var(--line);border-radius:16px;padding:18px;margin-top:18px}
.row{display:flex;flex-wrap:wrap;gap:10px;margin-top:14px}button,select,input{font:inherit;border-radius:10px;border:1px solid var(--line);padding:11px 15px;min-height:48px;background:#303c4d;color:var(--text)}
button.primary{background:#2163ba;border-color:#559dff}button:disabled{opacity:.4}button{cursor:pointer}select{max-width:100%}#profileName{width:100%}#profileError{color:#ffb1ab;overflow-wrap:anywhere}
#status{white-space:pre-line;color:var(--accent);margin-top:14px;min-height:3em}#instruction{font-size:20px;font-weight:600}#detail,#result{white-space:pre-line}#error{color:#ffb1ab;white-space:pre-line}
[hidden]{display:none!important}.tag{display:inline-block;border:1px solid var(--line);border-radius:30px;padding:2px 10px;font-size:14px;margin-top:8px}
</style></head><body><main>
<h1>机械臂 · 手机姿态</h1><div id="arm" class="tag">正在读取控制臂…</div>
<p class="muted">转动手机控制夹爪朝向，电脑键盘 1 / 2 / 3 控制夹爪位置。</p>
<section class="card"><h2>手机朝向控制</h2><p id="controlHint">第一次用？先做下面的“手机方向设置”，再开始手机控制。</p>
<div class="row"><button id="start" class="primary">开始手机控制</button><button id="reset" disabled>重新对准</button><button id="pause">暂停手机控制</button></div>
<div id="status" role="status">手机尚未开始；键盘位置控制可以单独使用。</div></section>
<section class="card" id="motionCard"><h2>动作录制 / 重复（调试）</h2>
<p>先点“开始录制”，用键盘或手机示教，再点“停止并保存”。每只手臂保存一段动作，成功保存后替换旧动作。</p>
<p class="muted">当前只录制所选手臂的 7 个关节，不录制底座、另一只手臂和夹爪开合；录制和回放期间请保持它们不动。记录真实关节反馈，不是手机原始姿态。</p>
<div class="row"><button id="recordStart" class="primary" disabled>开始录制</button><button id="recordSave" disabled>停止并保存</button></div>
<div class="row"><button id="motionReplay" class="primary" disabled>重复一次</button><button id="motionStop" style="background:#742b32;border-color:#ff9b9b">停止执行 / 丢弃录制</button></div>
<p id="motionStatus" role="status" aria-live="polite">正在连接录制节点…</p>
<p id="motionSaved" class="muted"></p><p id="motionError" role="alert" style="color:#ffb1ab;overflow-wrap:anywhere"></p>
<p class="muted">“重复一次”先自动规划到录制起点，再回放到终点，停住后结束，不自动逆向返回、不无限循环。回放可能比示教慢。每次都重新检查碰撞并独占控制，手机保持暂停；完成后键盘从实际末端位置重新接管。</p>
<p><strong>“停止”是软件停止请求，不是硬件急停。断网或无法确认停车时，请使用硬件急停。</strong>关闭网页不会自动停止已接受的回放。</p>
</section>
<section class="card"><h2>已保存的标定</h2>
<p id="profileActive" class="muted">正在读取记录…</p>
<label for="profileHand">拿手机的手：</label><select id="profileHand"><option value="right">右手</option><option value="left">左手</option></select>
<div class="row"><label for="profileSelect">选择方案：</label><select id="profileSelect"></select><button id="useProfile">使用这套方案</button></div>
<p class="muted">左右手各保留最近 3 套。保存第 4 套时，只淘汰这只手最旧的一套。切换方案不会新增记录；选好后点“使用这套方案”，下次打开网页默认选它。</p>
<p id="profileHint" class="muted"></p><p id="profileError" role="alert"></p>
</section>
<section class="card"><h2>重新标定手机方向</h2>
<p>只做两个连贯的动作：手臂从身体侧面移到身前，再从身前放到竖直向下。</p>
<p><strong>只动肩膀带动大臂，肘部角度、手腕和握手机的姿势全程不变。</strong>小臂和手机跟着大臂一起走，不要额外弯肘或转手腕。不用把手机真的夹到机械臂上。每次先摆到位、停住，再点“记录”；倒数 3 秒时保持不动。</p>
<p class="muted">开始前，停止其他程序和电脑上的运动操作，等机械臂停稳。只有方向设置进行中，才暂时锁住手臂和底座电机输入；完成或退出设置后，键盘立即可用。平时暂停手机或退出网页，不影响键盘。这不是硬件急停，也不能阻止其他程序控制机械臂。</p>
<label for="hand">你用哪只手拿手机？</label><select id="hand"><option value="right">右手</option><option value="left">左手</option></select>
<p class="muted">选你实际拿手机的那只手，不是电脑里正在控制的机械臂。左右手都做“侧面 → 身前 → 向下”，不用判断顺、逆时针。</p>
<div class="row"><button id="calibrate">开始设置（机械臂不跟着动）</button><button id="cancel" hidden>退出设置，手机保持暂停</button></div>
<div id="wizard" hidden><p id="step" class="muted"></p><p id="instruction"></p><p id="detail" class="muted"></p>
<div id="saveOptions" hidden><label for="profileName">方案名称（可不填）：</label><input id="profileName" maxlength="40" placeholder="例如：右手常用握法" autocomplete="off"></div>
<div class="row"><button id="capture" class="primary">我抬平了，记录侧面姿势</button><button id="applySave" class="primary" hidden>保存并使用</button><button id="apply" hidden>仅本次使用</button></div></div>
<p id="result" class="muted">还没设置手机方向。</p><button id="forget">本次不用标定参数</button>
</section><p id="error" role="alert"></p>
<p class="muted"><small>请保持手机屏幕亮着，不要切换到其他页面。只读取手机方向，不打开摄像头。保存的方案在刷新网页或重启程序后仍保留；请使用同一手机、同一握法。每个新页面首次使用旧方案时，先把手臂在身体侧面抬平对齐一次；如果方向不对或换了手机、握法，请重新标定。这个功能不能消除手机传感器本身的漂移。</small></p>
</main><script>
'use strict';
const $ = id => document.getElementById(id);
const session = (crypto.randomUUID ? crypto.randomUUID() : String(Date.now())+'-'+Math.random());
let running=false, q0=null, lastQ=null, lastSample=0, samples=[], sending=false;
let lastSent=0, attached=false, busy=false, wakeLock=null, state=null;
let profilesInitialized=false, desiredProfileId=null;
let motionState=null, motionPending=false;
function qmul(a,b){const[x,y,z,w]=a,[i,j,k,s]=b;return[w*i+x*s+y*k-z*j,w*j-x*k+y*s+z*i,w*k+x*j-y*i+z*s,w*s-x*i-y*j-z*k];}
function qinv(q){return[-q[0],-q[1],-q[2],q[3]];}
function qnorm(q){const n=Math.hypot(...q);return q.map(v=>v/n);}
function deviceQuat(a,b,g){const d=Math.PI/360;return qnorm(qmul(qmul([0,0,Math.sin(a*d),Math.cos(a*d)],[Math.sin(b*d),0,0,Math.cos(b*d)]),[0,Math.sin(g*d),0,Math.cos(g*d)]));}
function dict(q){return{x:q[0],y:q[1],z:q[2],w:q[3]};}
function message(text){$('status').textContent=text;}
function fail(e){$('error').textContent=e.message||String(e);}
function fresh(){if(!lastQ||performance.now()-lastSample>250)throw new Error('还没读到手机方向。请在手机上打开 https:// 开头的地址，允许运动传感器权限，并保持本页打开，再试一次。');}
function needsReference(){return !!desiredProfileId&&(!state||state.profile_id!==desiredProfileId||state.needs_reference||state.active_session!==session);}
function renderProfiles(s){
 const saved=s.saved_profiles,all=[...saved.records.right,...saved.records.left];
 if(!profilesInitialized){$('profileHand').value=saved.selected_hand;desiredProfileId=saved.defaults[saved.selected_hand];profilesInitialized=true;}
 const hand=$('profileHand').value,rows=saved.records[hand],old=$('profileSelect').value;
 $('profileSelect').replaceChildren();
 if(!rows.length)$('profileSelect').add(new Option('这只手还没有保存记录',''));
 for(const row of rows){const tag=row.id===saved.defaults[hand]?' · 默认':'';$('profileSelect').add(new Option(row.name+' · '+new Date(row.created_at).toLocaleString('zh-CN')+tag,row.id));}
 $('profileSelect').value=rows.some(r=>r.id===old)?old:(saved.defaults[hand]||rows[0]?.id||'');
 const blocked=['origin','front','down','review'].includes(s.phase);
 $('profileHand').disabled=blocked;$('profileSelect').disabled=blocked||!rows.length;$('useProfile').disabled=blocked||!rows.length;
 const pending=all.find(r=>r.id===desiredProfileId);
 if(pending&&needsReference())$('profileActive').textContent='已选用：'+pending.name+'。首次开始时需要侧面抬平对齐，不用重做标定。';
 else if(s.profile_id)$('profileActive').textContent='当前方案：'+s.profile_name+'（已保存）';
 else $('profileActive').textContent=s.calibrated?'当前使用：仅本次标定，没有保存。':'当前没有使用标定方案。';
 $('profileHint').textContent=needsReference()?'开始前：按这套方案原来的握法拿手机，把拿手机的手臂向身体同侧伸直、抬到与肩同高，再点“侧面已抬平，开始手机控制”。这只是对齐手机，不会把机械臂移到侧面。':'手机暂停或切换方案不影响键盘。未保存的结果只在当前手机页面使用；本次停用参数不会删除历史记录。';
 $('profileError').textContent=saved.error?'标定文件读取失败：'+saved.error+' 可以重新标定后选择“仅本次使用”；原文件不会被覆盖。':'';
}
function render(s){
 if(!state)$('hand').value=s.calibrated||s.phase!=='idle'?s.hand:(s.arm==='arm0'?'left':'right');
 state=s;$('arm').textContent=s.arm_label+' · '+s.arm+' · '+s.robot_state_link;
 const phases=['origin','front','down','review'];const i=phases.indexOf(s.phase);
 $('wizard').hidden=i<0;$('cancel').hidden=i<0;$('calibrate').disabled=i>=0;
 $('hand').disabled=i>=0;if(i>=0)$('hand').value=s.hand;$('capture').hidden=s.phase==='review';$('apply').hidden=s.phase!=='review';$('applySave').hidden=s.phase!=='review';$('saveOptions').hidden=s.phase!=='review';
 $('start').disabled=i>=0||running;$('reset').disabled=!running;
 const side=s.hand==='left'?'左':'右';
 const texts={
  origin:['第 1 步 / 共 4 步 · 手臂在身体侧面抬平',
   '用'+side+'手拿好手机，把这只手臂向身体'+side+'侧伸直，抬到与肩膀同高。',
   '身体站稳、朝向不变。记住现在的肘部角度、手腕和握法，接下来都不要改变。\n只动肩膀带动大臂，小臂和手机跟着一起走。摆好停住，再点记录。',
   '我抬平了，记录侧面姿势'],
  front:['第 2 步 / 共 4 步 · 移到身体正前方',
   '只动肩膀，把拿手机的手臂从身体侧面，水平移到身体正前方。',
   '手臂仍与肩膀同高，朝前伸直，大约转过四分之一圈。身体不要跟着转，肘部角度、手腕和握法都不变。\n到了正前方就停住，点下面的按钮。不用考虑顺时针还是逆时针。',
   '已到正前方，记录第一个动作'],
  down:['第 3 步 / 共 4 步 · 直接放到竖直向下',
   '从现在的身前姿势，只动肩膀，把整条手臂直接放到竖直向下。',
   '不用回到身体侧面。大臂从向前抬平，放到竖直朝下；小臂和手机跟着一起走。\n肘部角度、手腕和握法仍然不变，不要弯肘或转手腕来代替这个动作。放好停住，再点记录。',
   '已竖直向下，记录第二个动作'],
  review:['第 4 步 / 共 4 步 · 两个动作都记好了',
   '选“保存并使用”，或“仅本次使用”。',
   '保存后下次打开网页会默认选用；仅本次使用不会改动历史记录。完成后键盘立即可用，手机仍暂停。\n想开始遥控时，先把手机拿到舒服的姿势并保持不动，再点上方“开始手机控制”。先小幅转动，确认夹爪跟随方向。',
   '']};
 if(texts[s.phase]){[$('step').textContent,$('instruction').textContent,$('detail').textContent,$('capture').textContent]=texts[s.phase];}
 const m=s.metrics||{};let result=s.calibrated?'已使用方向设置。':'还没完成方向设置。';
 if(s.calibrated&&!s.profile_id&&s.active_session!==session)result='上次结果没有保存，不能跨手机页面沿用。请选择一套已保存的方案，或重新标定。';
 if(s.phase==='review')result='两个动作已记录。保存并使用：加入历史记录并设为默认；仅本次使用：不写文件、不淘汰旧记录。';
 if(m.front_degrees!==undefined)result+='\n侧面到身前：'+m.front_degrees.toFixed(1)+'°（目标约 90°）。';
 if(m.down_degrees!==undefined)result+='\n身前到向下：'+m.down_degrees.toFixed(1)+'°（目标约 90°）。';
 $('result').textContent=result;
 $('controlHint').textContent=s.keyboard_blocked?(s.keyboard_block_reason==='automation'?'动作回放占用控制权，键盘、手机和底座电机暂不可操作；结束后手机保持暂停。':s.keyboard_block_reason==='calibration'?'方向设置进行中，键盘和手机暂时锁定；完成或退出设置后，键盘即可使用。':'当前为底座电机模式，键盘可操作底座电机，手臂位置和手机朝向暂不可用。'):(s.paused?'手机朝向控制已暂停；键盘仍可控制位置。想恢复手机控制，拿稳手机后点“开始手机控制”。':'键盘控制位置，手机控制朝向；两者可以独立使用。暂停手机或退出网页，不影响键盘。');
 renderProfiles(s);
 $('start').textContent=needsReference()?'侧面已抬平，开始手机控制':'开始手机控制';
 if(!s.keyboard_blocked&&needsReference())$('controlHint').textContent='已选用保存的方案。请先把拿手机的手臂在身体侧面抬平，再点“侧面已抬平，开始手机控制”。键盘位置控制仍可单独使用。';
}
async function api(action,extra={}){
 const response=await fetch('/imu_calibration',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({action,session,...extra})});
 const result=await response.json();if(!response.ok)throw new Error(result.error||'操作没有成功，请稍后重试。');render(result);return result;
}
function sendPose(obj){
 if(sending)return;sending=true;const ctl=new AbortController();const timer=setTimeout(()=>ctl.abort(),800);
 fetch('/pose',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(obj),signal:ctl.signal})
 .then(r=>{if(!r.ok){running=false;throw new Error('手机方向没有被接受。请先暂停，拿稳手机后点“重新对准”或重新“开始手机控制”；仍不正常就重做方向设置。');}}).catch(fail)
 .finally(()=>{clearTimeout(timer);sending=false;});
}
function onOrientation(ev){
 if(![ev.alpha,ev.beta,ev.gamma].every(v=>typeof v==='number'&&Number.isFinite(v)))return;
 lastQ=deviceQuat(ev.alpha,ev.beta,ev.gamma);lastSample=performance.now();samples.push({t:lastSample,q:lastQ});
 samples=samples.filter(s=>lastSample-s.t<=650).slice(-80);
 if(!running||!q0||document.visibilityState!=='visible'||lastSample-lastSent<30)return;
 lastSent=lastSample;sendPose({session,phone_epoch:state?.phone_epoch,qabs:dict(lastQ),qrel:dict(qmul(qinv(q0),lastQ))});
}
async function sensor(){
 if(typeof DeviceOrientationEvent==='undefined')throw new Error('这个浏览器读不到手机方向。请在手机上用支持运动传感器的浏览器，打开 https:// 开头的地址。');
 if(typeof DeviceOrientationEvent.requestPermission==='function'&&await DeviceOrientationEvent.requestPermission()!=='granted')throw new Error('还没有运动传感器权限。请在浏览器设置里允许本页读取运动与方向，再试一次。');
 if(!attached){window.addEventListener('deviceorientation',onOrientation,true);attached=true;}
 if(!lastQ||performance.now()-lastSample>250){message('正在读取手机方向，请保持本页打开…');await new Promise(r=>setTimeout(r,1200));}fresh();
 if(!wakeLock&&navigator.wakeLock){try{wakeLock=await navigator.wakeLock.request('screen');wakeLock.addEventListener('release',()=>wakeLock=null);}catch(e){/* optional */}}
}
async function guarded(fn){if(busy)return;busy=true;$('error').textContent='';try{await fn();}catch(e){fail(e);}finally{busy=false;if(state)render(state);}}
$('start').onclick=()=>guarded(async()=>{
 await sensor();
 if(desiredProfileId&&(state.profile_id!==desiredProfileId||state.active_session!==session))await api('use_profile',{profile_id:desiredProfileId});
 fresh();const reference=needsReference();await api('resume',{qabs:dict(lastQ),sample_age_ms:performance.now()-lastSample,reference_pose:reference});
 q0=lastQ.slice();running=true;message('手机控制已开始。先小幅转动手机，确认夹爪跟随方向；键盘仍独立控制位置。');
});
$('reset').onclick=()=>guarded(async()=>{running=false;await sensor();await api('resume',{qabs:dict(lastQ),sample_age_ms:performance.now()-lastSample});q0=lastQ.slice();running=true;message('已把你现在的握姿设为起点。接下来再转手机，夹爪才会跟着转。');});
$('pause').onclick=()=>guarded(async()=>{running=false;await api('pause');message('已暂停手机朝向控制；键盘可按当前模式继续操作。需要紧急停车时，请用硬件急停。');});
$('calibrate').onclick=()=>guarded(async()=>{running=false;await api('start',{hand:$('hand').value});message('开始设置。接下来只动你手里的手机，不要操作机械臂。');await sensor();});
$('cancel').onclick=()=>guarded(async()=>{running=false;await api('cancel');message('已退出设置，键盘立即可用。手机仍暂停，要恢复手机，请拿稳后点“开始手机控制”。');});
$('capture').onclick=()=>guarded(async()=>{
 $('capture').disabled=true;try{
  for(let i=3;i>0;i--){message('保持这个姿势不要动，'+i+' 秒后记录。');await new Promise(r=>setTimeout(r,1000));}
  fresh();const batch=samples.filter(s=>performance.now()-s.t<=600).map(s=>s.q);
  await api('capture',{phase:state.phase,samples:batch,sample_age_ms:performance.now()-lastSample});message(state.phase==='review'?'两个动作都记好了，请看第 4 步。':'已记录。请按下面的新提示做下一步。');
 }finally{$('capture').disabled=false;}
});
async function finishCalibration(save){
 await api('apply',{save,name:$('profileName').value});desiredProfileId=state.profile_id;
 if(save)$('profileHand').value=state.hand;render(state);if(save)$('profileSelect').value=state.profile_id;
 message(save?'已保存并设为默认。键盘立即可用；手机仍暂停，拿稳后点“开始手机控制”。':'仅本次使用，没有写入文件。键盘立即可用；手机仍暂停，拿稳后点“开始手机控制”。');
}
$('apply').onclick=()=>guarded(()=>finishCalibration(false));
$('applySave').onclick=()=>guarded(()=>finishCalibration(true));
$('profileHand').onchange=()=>{if(state)renderProfiles(state);};
$('useProfile').onclick=()=>guarded(async()=>{
 running=false;await api('use_profile',{profile_id:$('profileSelect').value});desiredProfileId=state.profile_id;$('hand').value=state.hand;render(state);
 message('已切换并设为下次默认方案。键盘不受影响；请按上方提示侧面抬平，再开始手机控制。');
});
$('forget').onclick=()=>guarded(async()=>{if(!confirm('本次停用标定参数，改用原来的方向？已保存的历史记录不会删除，键盘不受影响。'))return;running=false;await api('clear');desiredProfileId=null;render(state);message('本次已停用标定参数，历史记录保留，键盘仍可使用。');});
document.addEventListener('visibilitychange',()=>{if(document.visibilityState!=='visible'){running=false;q0=null;message('你切换了页面，已停止手机朝向输入，键盘不受影响。回来后请拿稳手机，再点“开始手机控制”。');if(state)render(state);}});
const motionPhases={idle:'等待录制',recording:'正在录制',recorded:'已保存',record_failed:'录制失败',record_cancelled:'已丢弃录制',acquiring:'获取控制权',planning:'规划到录制起点',validating:'检查碰撞',approach:'前往录制起点',playback:'正在回放',done:'回放完成',stopped:'已停止',failed:'任务未完成',locked_fault:'故障锁定，请检查停车'};
function renderMotion(s){
 motionState=s;
 const online=s.online&&s.matching_arm,active=s.busy||s.exclusive_control,blocked=state?.keyboard_blocked;
 $('recordStart').disabled=motionPending||!online||!s.feedback_ready||s.recording||active||blocked;
 $('recordSave').disabled=motionPending||!online||!s.recording;
 $('motionReplay').disabled=motionPending||!online||!s.feedback_ready||!s.ready||s.recording||active||blocked||!s.saved||!s.execute_enabled;
 $('motionStatus').textContent=(online?(motionPhases[s.phase]||s.phase)+' · '+(s.arm==='arm1'?'右臂':'左臂')+'：':'')+(s.detail||'')+(s.recording?' · '+Number(s.duration).toFixed(1)+' 秒 / '+s.samples+' 帧':'');
 $('motionSaved').textContent=s.saved?'已保存：'+Number(s.saved.duration).toFixed(1)+' 秒 / '+s.saved.samples+' 帧。'+(!s.feedback_ready?' 等待新鲜关节反馈。':!s.execute_enabled?' 回放未授权，启动录制程序时设置 execute_enabled:=true。':!s.ready?' MoveIt 服务尚未就绪。':''):'暂无可用动作。'+(s.saved_error||'');
 if(active){running=false;q0=null;$('start').disabled=true;$('reset').disabled=true;message('动作回放占用控制权，手机朝向保持暂停。');}
 else if(state){$('start').disabled=busy||running||state.keyboard_blocked;$('reset').disabled=!running;}
}
async function fetchTimed(url,options={},timeoutMs=2500){
 const controller=new AbortController(),timer=setTimeout(()=>controller.abort(),timeoutMs);
 try{return await fetch(url,{...options,signal:controller.signal});}finally{clearTimeout(timer);}
}
async function refreshMotion(){
 try{const r=await fetchTimed('/motion',{cache:'no-store'});if(!r.ok)throw Error('状态读取失败');const s=await r.json(),wasActive=motionState?.busy||motionState?.exclusive_control;renderMotion(s);
 if(wasActive&&!s.busy&&!s.exclusive_control){const ir=await fetchTimed('/imu_calibration');if(ir.ok){render(await ir.json());renderMotion(s);}}}
 catch(e){renderMotion({...motionState,online:false,detail:'录制状态连接中断；若机械臂在运动，请点停止，必要时使用硬件急停。'});}
}
async function motionCommand(action){
 const stopping=action==='stop';
 if(motionPending&&!stopping)return;
 if(action==='record_start'&&motionState?.saved&&!confirm('开始新录制？停止并保存成功后会替换旧动作；丢弃不会改动旧文件。'))return;
 if(action==='replay'&&!confirm('机械臂将自动前往录制起点，再回放一次并停在终点。请确认周围安全，且底座、另一只手臂、夹爪未改变。现在执行？'))return;
 if(!stopping)motionPending=true;
 $('motionError').textContent='';
 if(action==='replay'){running=false;q0=null;}
 if(motionState)renderMotion(motionState);
 try{
  const r=await fetchTimed('/motion',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({action})},7500);
  const result=await r.json();if(!r.ok)throw Error(result.error||'操作失败');
  $('motionError').style.color='var(--muted)';$('motionError').textContent=result.message;
  await new Promise(resolve=>setTimeout(resolve,300));
 }catch(e){$('motionError').style.color='#ffb1ab';$('motionError').textContent=(e.name==='TimeoutError'||e.name==='AbortError')?'应答超时，操作可能已生效；请看实时状态，勿重复点击，必要时点停止。':e.message;}
 finally{if(!stopping)motionPending=false;await refreshMotion();}
}
$('recordStart').onclick=()=>motionCommand('record_start');
$('recordSave').onclick=()=>motionCommand('record_stop');
$('motionReplay').onclick=()=>motionCommand('replay');
$('motionStop').onclick=()=>motionCommand('stop');
async function pollMotion(){await refreshMotion();setTimeout(pollMotion,500);}
pollMotion();
fetch('/imu_calibration').then(r=>r.json()).then(render).catch(fail);
</script></body></html>'''
