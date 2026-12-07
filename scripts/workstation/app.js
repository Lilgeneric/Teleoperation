'use strict';
const $=id=>document.getElementById(id);
const node=(tag,cls,text)=>{const e=document.createElement(tag);if(cls)e.className=cls;if(text!==undefined)e.textContent=text;return e};
const cameraIds=['camera_a','camera_b','camera_c'];
const cameraEls={},armEls={};
const sleep=ms=>new Promise(resolve=>setTimeout(resolve,ms));
const elapsed=s=>{s=Math.max(0,Math.floor(s));return [Math.floor(s/60),s%60].map(n=>String(n).padStart(2,'0')).join(':')};
let state=null,busyAction=false,lastPoll=0,historyKey='',notice='',online=false;
const mode=()=>document.querySelector('input[name=mode]:checked').value;
async function api(name,body){
  const response=await fetch('/api/'+name,body===undefined?{cache:'no-store'}:{
    method:'POST',headers:{'Content-Type':'application/json','X-Quest-UI':'1'},body:JSON.stringify(body)});
  const result=await response.json();
  if(!response.ok)throw Error(result.error||'请求失败');
  return result;
}
for(const [i,id] of cameraIds.entries()){
  const fig=node('figure','camera'), screen=node('div','screen'), img=node('img');
  img.alt='相机 '+String.fromCharCode(65+i)+' 实时画面';
  const placeholder=node('div','placeholder','等待画面'),stamp=node('span','stamp','CAM '+String.fromCharCode(65+i));
  screen.append(img,placeholder,stamp);
  const cap=node('figcaption','cam-caption'),line=node('div','cam-line');
  const live=node('b','lamp','等待相机'),hz=node('span','hz','—'),serial=node('div','serial','Orbbec Dabai DC1');
  line.append(live,hz);cap.append(line,serial);fig.append(screen,cap);$('cameras').append(fig);
  cameraEls[id]={img,placeholder,live,hz,serial};
  (async()=>{
    let seq=0,url=null;
    for(;;){
      try{
        if(document.hidden){await sleep(500);continue}
        const r=await fetch('/camera/'+id+'.jpg?after='+seq,{cache:'no-store'});
        if(r.status===204){
          const camera=state?.cameras.find(c=>c.name===id);
          if(!camera?.live||camera.seq<seq)seq=0;
          await sleep(90);continue;
        }
        if(!r.ok)throw Error('camera');
        const next=URL.createObjectURL(await r.blob()),old=url;
        img.src=next;url=next;seq=Number(r.headers.get('X-Frame-Sequence'));
        if(old)URL.revokeObjectURL(old);
        placeholder.hidden=true;
      }catch{placeholder.hidden=false;placeholder.textContent='等待画面';seq=0;await sleep(800)}
    }
  })();
}
for(const [ch,title,key] of [['can1','左臂','X'],['can0','右臂','A']]){
  const card=node('article','arm'),header=node('div','arm-heading'),name=node('h3','',title);
  name.append(node('small','',ch));const tag=node('span','tag','待会话');header.append(name,tag);
  const dl=node('dl'),items={};for(const [k,label] of Object.entries({tcp:'实测 TCP',target:'最近目标',joint:'较起点最大关节转角',width:'夹爪实测 / 目标',button:'按键 / 扳机',loop:'控制周期',planning:'IK 规划',can:'CAN 提交',commitAge:'主机收帧 → 提交'})){
    dl.append(node('dt','',label));items[k]=node('dd','','—');dl.append(items[k]);
  }
  const note=node('div','notice');card.append(header,dl,note);$('arms').append(card);armEls[ch]={tag,items,note,key};
}
function controls(){
  const active=state?.active||{},busy=!!(state?.busy||active.phase),liveMode=mode()==='live';
  $('options').disabled=busy||busyAction;
  $('clear-row').hidden=!liveMode;
  $('start').textContent=liveMode?'开始实机采集':'开始预演采集';
  $('start').disabled=!online||busy||busyAction||!state?.cameras.every(c=>c.live)||(liveMode&&!$('clear').checked);
  const recording=active.phase==='recording';
  const canRotate=online&&!busyAction&&state?.controllable&&recording&&active.episode;
  $('next').disabled=!canRotate;
  $('redo').disabled=!canRotate;
  $('stop').disabled=!online||busyAction||!state?.controllable||active.phase==='finalizing';
  $('stop').textContent=active.action==='record'?'结束并保存':'结束会话';
  $('record-bindings').hidden=!recording;
  const change=active.last_episode_action;
  const source=change?.source==='quest'?'手柄 · ':'';
  const changeNotice=change?source+(change.action==='redo'?'已标记重录':'已保存')+' '+change.previous+'，当前 '+change.current:'';
  $('message').textContent=notice||changeNotice||state?.last_result||'';
}
document.querySelectorAll('#options input').forEach(input=>input.onchange=()=>{if(input.name==='mode')$('clear').checked=false;controls()});
async function action(name){
  if(busyAction||!online)return;
  busyAction=true;notice='';controls();
  try{
    await api(name,name==='start'?{mode:mode(),rotation:$('rotation').checked,posture_window:$('posture').checked,site_clear:$('clear').checked}:
      {run_id:state.active.run_id,episode:state.active.episode});
    if(name==='stop'||name==='start')$('clear').checked=false;
    notice=name==='stop'?'正在结束会话':name==='start'?'正在启动采集':'';
    await refresh();
    notice='';
  }catch(err){notice=err.message}finally{busyAction=false;controls()}
}
for(const id of ['start','next','redo','stop'])$(id).onclick=()=>action(id);
async function openReplay(id,button){
  const tab=window.open('about:blank','_blank');
  if(tab){tab.opener=null;tab.document.title='准备回看';tab.document.body.textContent='正在生成本机回看…'}
  button.disabled=true;
  try{
    let result=await api('replay',{episode:id});
    while(result.pending){
      await sleep(900);
      const progress=(await api('state')).replays[id];
      if(progress==='building')continue;
      if(!progress?.startsWith('/media/'))throw Error(progress||'回看任务已结束');
      result={url:progress};
    }
    if(tab&&!tab.closed)tab.location.replace(result.url);
    else if(!tab)location.assign(result.url);
  }catch(error){if(tab&&!tab.closed)tab.document.body.textContent=error.message;notice=error.message;controls()}
  finally{button.disabled=false}
}
function library(list){
  const signature=JSON.stringify(list);if(historyKey===signature)return;historyKey=signature;
  const tbody=$('history');tbody.replaceChildren();$('library-count').textContent='最近 '+list.length+' 条';
  if(!list.length){const tr=node('tr'),td=node('td','','暂无录制条目');td.colSpan=6;tr.append(td);tbody.append(tr)}
  for(const e of list){
    const [session,episode]=e.id.split('/'),date=session.split('_'),tr=node('tr'),name=node('td');
    name.append(node('b','',episode),node('small','',date[1]+' · '+date[2].match(/../g).join(':')+' · '+date.slice(3).join('_')));
    const gaps=(e.missing||[]).filter(k=>!k.endsWith('/command')&&!k.endsWith('/gripper_command'));
    let quality='覆盖不完整';
    if(!e.finished)quality='等待整理';
    else if(e.inhibited)quality='含运动锁定时段';
    else if(e.overlap)quality=e.common_s.toFixed(2)+' s 共同覆盖'+(e.quest_gaps?' · 追踪有缺口':'');
    else if(e.preview)quality=e.invalid?'预演 · 图像异常':gaps.some(k=>k.includes('/quest/'))?'预演 · 手柄数据缺失':
      gaps.length?'预演 · 观测不齐':'预演 · 已记录观测';
    const discarded=e.disposition==='discarded';
    const status=node('td',!discarded&&e.overlap&&!e.inhibited&&!e.quest_gaps?'ok':'warn',discarded?'已重录':quality);
    if(discarded&&e.replaced_by)status.append(node('small','',e.replaced_by));
    status.title=[...(e.missing||[]),e.invalid?'无效图像 '+e.invalid:''].filter(Boolean).join(' / ');
    const last=node('td'),play=node('button','replay','回看');play.disabled=!e.finished;play.onclick=()=>openReplay(e.id,play);last.append(play);
    tr.append(name,node('td','',e.preview===true?'零输出':e.preview===false?'实机':'—'),
      node('td','',e.duration==null?'—':elapsed(e.duration)),node('td','',e.finished?e.frames.toLocaleString()+' 帧':'—'),status,last);
    tbody.append(tr);
  }
}
function render(s){
  const a=s.active||{},q=s.quest;
  const recording=a.phase==='recording';
  $('posture').disabled=!s.posture_window_available;
  $('phase').textContent=({waiting_xr:'等待头显',starting:'设备启动中',running:'运行中',recording:a.preview?'预演录制':'实机录制',finalizing:'正在整理'})[a.phase]||(s.busy?'启动中':'待机');
  if(recording&&(!a.xr_ready_ns||q.state!=='tracking'||q.hands?.length!==2||q.frame_age_s==null||q.frame_age_s>.1||q.link_error))
    $('phase').textContent='录制中 · 等待双手追踪';
  if(a.motion_inhibited&&a.phase!=='finalizing')$('phase').textContent=a.phase==='recording'?'运动锁定 · 继续采集':'运动锁定 · 只读观测';
  $('phase').classList.toggle('record',a.phase==='recording');
  $('episode-label').textContent=a.number?'本次第 '+a.number+' 条':'当前条目';
  $('episode-id').textContent=a.episode||a.session||'尚未开始录制';
  $('episode-id').title=[a.session,a.episode].filter(Boolean).join('/');
  $('frame-count').textContent=a.images?'已写入 '+Object.values(a.images).reduce((n,x)=>n+x,0)+' 帧 · 跳帧 '+a.skipped_frames:'';
  const hands=(q.hands||[]).map(h=>h==='left'?'左手':'右手').join('＋');
  $('quest').textContent=(q.state==='tracking'?(hands||'仅头显')+' · '+Math.round(q.frame_age_s*1000)+' ms':
    a.xr_setup_error||q.link_error||({booting:'头显正在开机',waking:'正在唤醒头显',boundary:recording?'边界窗口打开 · 录像继续':'请在头显确认空间边界',waiting_page:'正在打开追踪页',
      waiting:'请在头显点击进入追踪',starting:'头显正在启动追踪',error:'请查看头显页面上的错误提示',
      hidden_or_no_head:'房间追踪暂停',waiting_frames:'等待位姿帧',reconnecting:'正在重连',ended:'请在头显重新进入追踪'})[q.state]||'等待房间追踪');
  $('cam-summary').textContent=s.cameras.filter(c=>c.live).length+' / '+s.cameras.length+' 在线 · RGB';
  for(const c of s.cameras){
    const e=cameraEls[c.name];if(!e)continue;
    e.live.textContent=c.live?'实时':'离线';e.live.classList.toggle('online',c.live);
    e.hz.textContent=c.live&&c.hz?c.hz.toFixed(1)+' Hz':'—';
    e.serial.textContent=c.serial+' · '+c.size.join('×');
    if(!c.live){e.placeholder.textContent=c.error||'等待新帧';e.placeholder.hidden=false}
  }
  const xyz=v=>v?v.map(x=>x.toFixed(1)).join(' / '):'—';
  for(const [ch,e] of Object.entries(armEls)){
    const v=s.arms[ch]||{},fresh=v.feedback_ns&&(s.now_ns-v.feedback_ns)<1e9;
    const recentTarget=fresh&&v.target_ns&&s.now_ns-v.target_ns<1e9&&!v.quest_timing_paused&&!a.motion_inhibited;
    const ms=x=>recentTarget&&Number.isFinite(x)?x.toFixed(1)+' ms':'—';
    e.tag.textContent=!a.phase?'待会话':!fresh?'等待反馈':v.quest_timing_paused?'输入重同步':v.pressed?(a.preview?'预演跟随':'跟随中'):v.enabled?'使能保持':'已失能';
    e.items.loop.textContent=ms(v.loop_ms);
    e.items.planning.textContent=ms(v.planning_ms);
    e.items.can.textContent=ms(v.can_ms);
    e.items.commitAge.textContent=ms(v.commit_age_ms);
    e.items.tcp.textContent=fresh?xyz(v.tcp):'—';
    const j=v.largest_joint_change;
    e.items.joint.textContent=fresh&&j?'J'+j.joint+' '+(j.degrees>=0?'+':'')+j.degrees.toFixed(1)+'°':'—';
    e.items.target.textContent=fresh&&v.target&&!a.motion_inhibited?xyz(v.target)+(v.proposed?'（预演）':''):'—';
    e.items.width.textContent=fresh?[(v.width??null),v.grip_target].map(x=>x==null?'—':x.toFixed(1)).join(' / ')+' mm':'—';
    const side=ch==='can1'?'left':'right',trig=v.buttons?.[side+'Trig']?.[0];
    e.items.button.textContent=fresh&&v.hands?.includes(side[0])?e.key+' '+(v.buttons[e.key]?'按下':'松开')+' / '+(trig==null?'—':Math.round(trig*100)+'%'):'—';
    if(a.motion_inhibited)e.tag.textContent='运动锁定';
    else if(v.fault)e.tag.textContent='执行故障';
    e.note.textContent=a.motion_inhibited?a.motion_inhibited.channel+' · '+a.motion_inhibited.reason:
      v.fault||(fresh&&v.limited_joints?.length?'关节边界 '+v.limited_joints.join('、'):a.phase?(v.notice||''):'');
  }
  library(s.episodes);controls();clock();
}
let pending=null;
function refresh(){
  if(pending)return pending;
  pending=(async()=>{
    try{state=await api('state');lastPoll=performance.now();online=true;render(state);$('connection').textContent='本机已连接'}
    catch{online=false;$('connection').textContent='主机连接中断';for(const e of Object.values(cameraEls)){e.placeholder.hidden=false;e.placeholder.textContent='主机连接中断'}controls()}
    $('connection').classList.toggle('online',online);
  })().finally(()=>{pending=null});
  return pending;
}
function clock(){
  $('clock').textContent=new Date().toLocaleTimeString('zh-CN',{hour12:false});
  const a=state?.active;
  $('elapsed').textContent=online&&a?.episode_ns?elapsed((state.now_ns-a.episode_ns)/1e9+(a.phase==='recording'?(performance.now()-lastPoll)/1000:0)):'00:00';
}
setInterval(clock,250);setInterval(refresh,700);refresh();
