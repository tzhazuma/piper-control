import {draw} from './sim.js';
import {CameraGrid} from './cameras.js';

const $ = id => document.getElementById(id);
const protocol = 3;
const steps = {};
const metrics = [0,1,2,4,6];
const arrow = 'M12 20V4m-7 7 7-7 7 7';
const vertical = 'M5 10l7-7 7 7M5 18l7-7 7 7';
const pitch = 'M3 17C4 9 11 5 20 8m-3-5 3 5-6 2M4 21h16';
const actions = {
  forward:   ['前进','linear',arrow,0],
  back:      ['后退','linear',arrow,180],
  left:      ['左移','linear',arrow,-90],
  right:     ['右移','linear',arrow,90],
  up:        ['上升','linear',vertical,0],
  down:      ['下降','linear',vertical,180],
  pitch_up:  ['抬头','angular',pitch,0],
  pitch_down:['低头','angular',pitch,180],
  open:      ['张开','grip','M2 4v16M22 4v16M6 12h12m-9-3-3 3 3 3m6-6 3 3-3 3',0],
  close:     ['闭合','grip','M9 4v16M15 4v16M1 12h5l-3-3m3 3-3 3m20-3h-5l3-3m-3 3 3 3',0]
};
const panels = new Map();
const pinned = new Map();
const manualStopped = new Set();
const autoSince = new Map();
const autoTried = new Map();
let ws, init, state, view, seq=0, lastPacket=-Infinity, pending={}, powerArm, powerEpoch;
let noticeUntil=0, lastDraw='', timer, lastArm;
const token = location.hash.slice(1) || sessionStorage.getItem('piper-key') || '';
if (location.hash) {
  sessionStorage.setItem('piper-key',token);
  history.replaceState(null,'',location.pathname);
}
window.addEventListener('hashchange',()=>{if(location.hash) location.reload()});

const grid = new CameraGrid($('cameras'), $('online'), loseFocus);
const title = arm => arm.toUpperCase()+' 臂';
const stale = () => !state || performance.now()-lastPacket>900;
const frameFor = arm => init?.simFeedback && !stale()
  ? {name:'simulation',stamp:state.stamp} : grid.controlFrame(arm,pinned.get(arm));
const armBusy = arm => {
  const stage = state?.arms[arm]?.stage;
  return Boolean(stage) && stage!=='ready' && stage!=='locked' && stage!=='prepared';
};
const anyPending = () => Object.values(pending).some(value => value!=null);
const mine = () => Object.values(state?.arms || {}).some(a=>a.mine);
const switchNotes = new Map([
  ['powered_teach','结束示教，带电切换到 MOVE P'],
  ['powered_joint','从 MOVE J 带电切换到 MOVE P'],
  ['teach_hold','结束示教并切换到 MOVE P，仍需单独使能'],
  ['joint_hold','切换到 MOVE P，仍需单独使能']
]);

function button(parent, label, onClick) {
  const el = document.createElement('button');
  el.type='button';
  el.textContent = label;
  el.addEventListener('click', onClick);
  parent.append(el);
  return el;
}

function select(id, key) {
  for(const b of $(id).children) b.setAttribute('aria-pressed',String(b.value===String(key)));
}

function setupSteps(options, ranges){
  const spec={
    linear:{name:'平移',unit:' mm',min:ranges.linear[0],max:ranges.linear[1],step:1},
    angular:{name:'俯仰',unit:'°',min:ranges.angular[0],max:ranges.angular[1],step:0.5},
  };
  for(const id of ['linear','angular']){
    const {name,unit,min,max,step}=spec[id];
    const box=$(id);
    box.replaceChildren();
    const input=document.createElement('input');
    input.type='range';
    input.min=min;
    input.max=max;
    input.step=step;
    input.value=options[id][0];
    input.id=id+'-range';
    input.setAttribute('aria-label',name+'步长');
    const out=document.createElement('output');
    out.id=id+'-value';
    out.textContent=Number(input.value)+unit;
    input.oninput=()=>{
      steps[id]=Number(input.value);
      out.textContent=steps[id]+unit;
    };
    box.append(input,out);
    steps[id]=Number(input.value);
  }
}

function sendSpeed(percent){
  if(ws?.readyState!==WebSocket.OPEN || init?.protocol!==protocol)return;
  if(stale() || state?.busy)return;
  ws.send(JSON.stringify({type:'speed',id:++seq,stamp:state.stamp,percent}));
}

function setupSpeed(percent){
  const box=$('speed');
  if(!box)return;
  box.replaceChildren();
  const input=document.createElement('input');
  input.type='range';
  input.min=1;
  input.max=100;
  input.step=1;
  input.value=percent;
  input.id='speed-range';
  input.setAttribute('aria-label','移动速度');
  const out=document.createElement('output');
  out.id='speed-value';
  out.textContent=percent+'%';
  let timer=null;
  input.oninput=()=>{
    out.textContent=input.value+'%';
    clearTimeout(timer);
    timer=setTimeout(()=>sendSpeed(Number(input.value)),250);
  };
  box.append(input,out);
}

function createPanel(arm, profile) {
  const label=title(arm);
  const el=document.createElement('section');
  el.className='arm-panel panel';
  el.dataset.arm=arm;
  el.setAttribute('aria-label',label+'控制');
  el.innerHTML=`
    <div class="arm-head row">
      <h2>${label}</h2>
      <div class="arm-actions">
        <span class="arm-status"></span>
        <button class="home-btn" hidden disabled>回原位</button>
        <button class="unlock" disabled></button>
      </div>
    </div>
    <div class="unlock-note" id="${arm}-unlock-note" hidden>
      <strong></strong>
      <p>切换可能引起机械臂或夹爪运动。点击即确认设备有支撑、空载静止，其他控制源已隔离，工作区无人，现场急停可用。</p>
      <span></span>
    </div>
    <div class="action-group linear" role="group" aria-label="${label} 平移"></div>
    <div class="action-group angular" role="group" aria-label="${label} 俯仰"></div>
    <div class="grip-title row"><h3>夹爪</h3><span class="grip-width"></span></div>
    <div class="action-group grip" role="group" aria-label="${label} 夹爪"></div>`;
  if(init.mode!=='sim'){
    const port=document.createElement('small');
    port.textContent=init.simFeedback?'仿真':profile.can;
    el.querySelector('h2').append(port);
  }
  const unlock=el.querySelector('.unlock');
  unlock.id=arm+'-unlock';
  unlock.textContent=init.mode==='sim'?'恢复 '+label:'解锁 '+label;
  // Don't turn an in-progress click into a different operation after a state update.
  let pressed;
  unlock.onpointerdown=unlock.onkeydown=()=>{
    pressed={epoch:state?.epoch,path:state?.arms[arm]?.entryPath};
  };
  unlock.onclick=event=>{
    const start=pressed;
    pressed=null;
    if(unlock.disabled || unlock.hidden || event.detail>1)return;
    if(start && (start.epoch!==state?.epoch || start.path!==state?.arms[arm]?.entryPath)){
      notice('状态已变化，请核对后重新点击');
      return;
    }
    requestUnlock(arm);
  };
  const homeBtn=el.querySelector('.home-btn');
  homeBtn.id=arm+'-home';
  homeBtn.setAttribute('aria-label',label+' 回原位');
  homeBtn.onclick=event=>{if(!homeBtn.disabled && event.detail<=1)send('home',arm)};
  const buttons={};
  for(const [id,[text,group,path,rotation]] of Object.entries(actions)){
    const b=button(el.querySelector('.'+group),text,()=>{
      if(b.disabled) return;
      if(group==='grip') send('grip',arm,{action:id});
      else send('move',arm,{action:id,step:steps[group]});
    });
    b.id=arm+'-'+id;
    b.className='move';
    b.dataset.arm=arm;
    b.dataset.action=id;
    b.disabled=true;
    b.setAttribute('aria-label',label+' '+text);
    const endpoint=id==='open'?init.gripMax:0;
    b.innerHTML=`<span class="verb"><svg viewBox="0 0 24 24" aria-hidden="true"><path transform="rotate(${rotation} 12 12)" d="${path}"/></svg>${text}</span>`;
    if(group==='grip'){
      const small=document.createElement('small');
      small.textContent=endpoint+' mm';
      b.append(small);
      b.title=label+' '+text+'至 '+endpoint+' mm';
    }
    buttons[id]=b;
  }
  $('arms').append(el);

  const tr=document.createElement('tr');
  tr.dataset.arm=arm;
  const head=document.createElement('th');
  head.scope='row';
  head.textContent=label;
  head.title=profile.tool?'TCP':'J6';
  tr.append(head);
  const cells={};
  for(const i of metrics){
    const cell=tr.insertCell();
    cell.id=arm+'-m'+i;
    cell.textContent='—';
    cells[i]=cell;
  }
  $('readings').append(tr);
  const count=document.createElement('span');
  count.dataset.arm=arm;
  $('counts').append(count);
  panels.set(arm,{el,unlock,homeBtn,buttons,cells,count,status:el.querySelector('.arm-status'),
    note:el.querySelector('.unlock-note'),linear:el.querySelector('.linear'),
    width:el.querySelector('.grip-width')});
}

function notice(text){
  $('result').textContent=text;
  noticeUntil=performance.now()+2600;
}

function render(){
  if(!init) return;
  if(init.protocol!==protocol){
    $('mode').textContent='服务版本过旧';
    $('result').textContent='请在原终端重启 piper_control，并打开新链接以使用独立步长';
    $('stage').querySelector('strong').textContent='需重启';
    $('stop').disabled=true;
    return;
  }
  const offline=stale(), sim=init.mode==='sim', read=init.mode==='observe';
  const oldLive=init.mode==='live' && init.handoffVersion!==2;
  const blocked=offline || read || oldLive || state.busy || anyPending();
  const blockedFor=arm=>offline || read || oldLive || state.busy || pending[arm]!=null;
  const poses={}, warnings=[];
  let moving=null, ready=0, waitingPower=false;
  for(const [arm,p] of panels){
    const s=state?.arms[arm];
    const profile=init.arms[arm];
    const pose=offline?null:s.pose;
    poses[arm]=pose;
    const error=offline?'连接已中断':oldLive?'后端待更新，已暂停操作':s.error ||
      (init.mode==='live' && !frameFor(arm)?(grid.focus?'放大查看中，已暂停控制':'等待顶视或本臂实时画面'):'');
    const locked=s?.stage==='locked';
    const manual=locked && s.manualMode;
    const prepared=s?.stage==='prepared' && s.mine;
    if(prepared)waitingPower=true;
    if(s?.error?.includes('示教模式')) manualStopped.delete(arm);
    const canAct=!blockedFor(arm) && !error && !manual && s.stage==='ready' && (sim || s.mine);
    const active=!offline && (s.stage==='moving' || s.stage==='homing' || s.action==='home');
    if(active) moving=arm;
    if(!offline && !error && s.stage==='ready' && (sim || s.mine)) ready++;
    if(!offline && manual && !s.error && !s.message.includes('立即现场处理')){
      const label=manual==='teaching'?'示教记录已结束，未获 CAN 控制':'已获 CAN，仍在 MOVE J';
      warnings.push(title(arm)+' · '+label+'，六轴使能静止，只读'+
        (s.jointIssue?' · '+s.jointIssue:'')+(error?' · '+error:''));
    }else if(!offline && (error || (locked && s.message.includes('已锁定') && s.message!=='点动已锁定'))){
      warnings.push(title(arm)+' · '+(s.message.includes('立即现场处理')?s.message:error || s.message));
    }
    p.el.dataset.stage=offline?'offline':s.stage;
    const exercise=init.simFeedback && locked &&
      ({exit_teaching:'退出示教',sim_powered:'模拟带电切换'})[s.entryPath];
    const switchNote=locked && !init.simFeedback && switchNotes.get(s.entryPath);
    const showUnlock=!offline && !read && !state.busy && !manual && !error &&
      (prepared || (locked && (sim || exercise || switchNote || s.entryPath==='verify')));
    const switching=Boolean(showUnlock && switchNote);
    p.note.hidden=!switching;
    p.linear.hidden=switching;
    if(switching){
      p.note.querySelector('strong').textContent=switchNote;
      const zero=s.rawGrip<0?' · 夹爪原始值 '+s.rawGrip.toFixed(1)+' mm，请核实闭合':'';
      p.note.querySelector('span').textContent='点动速度 '+init.speedPercent+'%'+zero;
      p.unlock.setAttribute('aria-describedby',p.note.id);
    }else p.unlock.removeAttribute('aria-describedby');
    const verify=locked && s.entryPath==='verify' && s.hasManualReference && !init.simFeedback;
    p.unlock.textContent=exercise || (sim?'恢复 ':prepared?'使能 ':verify?'带电核验 ':switching?'确认解锁 ':'解锁 ')+title(arm);
    p.unlock.setAttribute('aria-label',exercise?title(arm)+' '+exercise:p.unlock.textContent);
    p.unlock.hidden=!showUnlock;
    p.unlock.disabled=!showUnlock || pending[arm]!=null || (armBusy(arm) && !prepared);
    p.status.hidden=showUnlock;
    const showHome=!offline && !read && !showUnlock && (s?.stage==='ready' || s?.stage==='homing' || s?.action==='home');
    p.homeBtn.hidden=!showHome;
    p.homeBtn.disabled=!canAct || Boolean(s?.atHome);
    p.homeBtn.textContent=(s?.stage==='homing' || s?.action==='home')?'回原位中…':'回原位';
    p.homeBtn.title=s?.atHome?'已在原位':'一键回到初始/示教原位关节姿态';
    const status=offline?'离线':manual==='teaching'?'示教已停 · 只读':manual==='move_j'?'MOVE J · 只读':
      error?(s?.error?.includes('示教模式')?'示教中':'未就绪'):read?'只读':state.busy?'旁观中':
      ({ready:'就绪',moving:'执行中',homing:'回原位中',locked:'已锁定',prepared:'待使能',joint_hold:'核对关节',joint_mode:'等待 MOVE J',
        end_teach:'核验示教状态',pose_mode:'等待 MOVE P',enabling:'使能中',verify:'核验中'})[s.stage];
    p.status.textContent=init.mode==='live' && status==='就绪'?'MOVE P · 就绪':status;
    p.status.dataset.ok=status==='就绪';
    p.status.title=s?.manualDetail || error || s?.message || '';
    for(const i of metrics)p.cells[i].textContent=pose?pose[i].toFixed(1):'—';
    p.width.textContent=pose?pose[6].toFixed(1)+' mm':'—';
    p.width.title=pose && s.rawGrip!=null?'原始反馈 '+s.rawGrip.toFixed(2)+' mm':'';
    p.count.textContent=title(arm)+' · '+(s?.completed ?? 0)+' 步';
    for(const [id,b] of Object.entries(p.buttons)){
      b.disabled=!canAct || (id.startsWith('pitch') && profile.tool===null) ||
        (id==='open' && pose?.[6]>=init.gripMax) || (id==='close' && pose?.[6]<=0);
      b.classList.toggle('active',active && s.action===id);
    }
  }

  const powering=state?.arms[powerArm];
  if(powerArm && !offline && state.epoch!==powerEpoch && $('confirm').open){
    $('confirm').close();
    notice('状态已变化，请重新核对后确认');
  }
  $('enable').disabled=powering?.stage!=='prepared' || !powering.mine || (!init.simFeedback && !$('ack').checked) ||
    offline || oldLive || state.epoch!==powerEpoch || pending[powerArm]!=null || state.busy || !frameFor(powerArm) || Boolean(powering.error);
  $('stop').disabled=offline || read;
  const stage=offline?'离线':state.busy?'旁观中':read?'只读':waitingPower?'待使能':state.running?'执行中':
    anyPending()?'发送中':sim?'模拟'+(ready?'就绪':'已锁定'):ready+' / '+panels.size+' 臂就绪';
  $('stage').className=offline?'bad':ready===panels.size && !blocked?'good':'wait';
  $('stage').querySelector('strong').textContent=stage;
  const recent=moving || lastArm;
  const item=state?.arms[recent];
  const action=item?.action==='home'?'回原位':actions[item?.action]?.[0];
  const feedback=item ? title(recent)+' · '+(action?action+' · ':'')+item.message:'';
  if(offline || warnings.some(w=>w.includes('立即现场处理')) || performance.now()>noticeUntil){
    const normal = read?'仅显示反馈，不能发送动作':state?.busy?'另一窗口持有控制权':
      feedback || (ready?'等待操作':sim?'点动已锁定，请分别恢复':init.simFeedback?
        '点击对应臂的按钮开始仿真切换':'请在现场确认后分别解锁');
    $('result').textContent=offline?'连接已中断':
      [feedback && !warnings.some(w=>w.startsWith(title(recent))) ? normal : '', ...warnings]
        .filter(Boolean).join('  /  ') || normal;
  }
  $('link').className=offline?'bad':'good';
  $('link').querySelector('span').textContent=offline?'未连接':'服务已连接';
  if(view==='sim' && !offline){
    const next=JSON.stringify([moving,poses]);
    if(lastDraw!==next)draw($('drawing'),poses,moving);
    lastDraw=next;
  }
  const uncalibrated=Object.keys(init.arms).filter(a=>init.arms[a].tool===null).map(title);
  $('hint').textContent=init.simFeedback?'仿真反馈 · 仅操作虚拟机械臂，不连接 CAN 或相机。':
    sim?(view==='sim'?'模拟模式 · 不连接机械臂':'真实相机画面 · 机械臂仍为模拟模式，不发送硬件指令'):
    (uncalibrated.length?uncalibrated.join('、')+' 未确认工具偏移，显示 J6 位姿，俯仰已锁定。':'')+
    (init.free?'自由模式：已取消范围限制，机械臂仅受控制器自身限位约束。':'')+' 网页停止不能替代现场急停。';
}

function send(type,arm,fields={}){
  if(ws?.readyState!==WebSocket.OPEN || init?.protocol!==protocol)return;
  if(type==='stop'){
    for(const a of panels.keys()) manualStopped.add(a);
    autoSince.clear();
    $('confirm').close();
    ws.send(JSON.stringify({type}));
    for(const a of panels.keys()) pending[a]=state?.arms[a]?.rev;
    lastArm=null;
    noticeUntil=0;
    render();
    return;
  }
  if(stale() || !state.arms[arm]) return;
  const feed=frameFor(arm);
  if(type!=='heartbeat'){
    if(pending[arm]!=null || armBusy(arm) || state.busy || (init.mode==='live' && !feed))return;
    pending[arm]=state.arms[arm].rev;
    noticeUntil=0;
    lastArm=arm;
    if(type==='unlock' && init.mode==='live')pinned.set(arm,feed.name);
    render();
  }
  ws.send(JSON.stringify({type,id:++seq,arm,epoch:state.epoch,rev:state.arms[arm].rev,
    stamp:state.stamp,source:feed?.name,frame:feed?.stamp,...fields}));
}

function choose(name){
  if(view===name)return;
  view=name;
  select('sources',name);
  $('screen').classList.remove('expanded');
  $('screen').classList.toggle('video',name==='cameras');
  $('simulation').hidden=name==='cameras';
  if(name==='cameras')grid.start();
  else grid.stop();
  $('camError').hidden=name==='sim';
  if(name==='none'){
    $('camLabel').textContent='无相机';
    $('camError').textContent='未启用相机，可查看下方位姿反馈';
  }else $('camLabel').textContent='模拟视图';
  render();
}

function setup(msg){
  init=msg;
  lastArm=null;
  pinned.clear();
  panels.clear();
  for(const id of ['arms','counts','readings','sources'])$(id).replaceChildren();
  if(msg.protocol!==protocol){render();return}
  setupSteps(msg.stepOptions, msg.stepRanges || {linear:[1,200], angular:[0.5,30]});
  setupSpeed(msg.speedPercent ?? 1);
  for(const [arm,profile] of Object.entries(msg.arms))createPanel(arm,profile);
  $('arms').classList.toggle('single',panels.size===1);
  grid.configure(msg.cameras,token);
  if(grid.feeds.size)button($('sources'),'相机同屏',()=>choose('cameras')).value='cameras';
  const schematic=msg.mode==='sim' || msg.simFeedback;
  if(schematic)button($('sources'),'模拟',()=>choose('sim')).value='sim';
  view=null;
  choose(grid.feeds.size?'cameras':schematic?'sim':'none');
  $('mode').textContent=(msg.simFeedback?'仿真反馈':({sim:'模拟模式',observe:'真机只读',live:'真机模式'})[msg.mode])+(msg.free?' · 自由':'');
  $('mode').dataset.mode=msg.simFeedback?'sim-feedback':msg.mode;
  $('mode').title=msg.free?'自由模式：已取消位置盒、最低高度与相对锚点的范围限制':'';
  $('confirm').querySelector('h2').textContent=msg.simFeedback?'确认仿真操作':'确认电机使能';
  $('safety').hidden=$('ack').parentElement.hidden=Boolean(msg.simFeedback);
  const autoWrap=$('autoWrap');
  if(autoWrap){
    autoWrap.hidden=msg.mode!=='live' || Boolean(msg.simFeedback);
    const saved=sessionStorage.getItem('piper-auto-takeover');
    if(saved!==null)$('autoTakeover').checked=saved!=='0';
    $('autoTakeover').onchange=()=>{
      sessionStorage.setItem('piper-auto-takeover',$('autoTakeover').checked?'1':'0');
      if($('autoTakeover').checked) manualStopped.clear();
    };
  }
  manualStopped.clear();
  autoSince.clear();
}

function connect(){
  clearTimeout(timer);
  state=null; pending={};
  ws=new WebSocket('ws://'+location.host+'/ws');
  ws.onopen=()=>ws.send(token);
  ws.onmessage=e=>{
    const data=JSON.parse(e.data);
    if(data.type==='init'){setup(data);return}
    if(data.type==='refused'){
      if(data.arm) pending[data.arm]=null;
      else for(const arm of Object.keys(pending)) pending[arm]=null;
      notice((data.arm?title(data.arm)+' · ':'')+data.message);
      render();
      return;
    }
    if(data.type==='state' && init?.protocol===protocol){
      state=data;
      for(const [arm,s] of Object.entries(data.arms)){
        if(pending[arm]!=null && s.rev!==pending[arm])pending[arm]=null;
        if(!s.mine && pending[arm]==null)pinned.delete(arm);
      }
      lastPacket=performance.now();
      render();
    }
  };
  ws.onclose=e=>{
    pinned.clear(); lastPacket=-Infinity;
    grid.stop();
    $('confirm').close();
    $('screen').classList.remove('expanded');
    render();
    $('link').querySelector('span').textContent='未连接';
    if(e.code===4003){
      sessionStorage.removeItem('piper-key');
      $('result').textContent='连接凭据失效，请打开启动终端中含 # 的完整网址';
      $('mode').textContent='未授权';
    }else{
      $('result').textContent='服务未连接，正在重试…';
      timer=setTimeout(connect,1800);
    }
  };
}

function requestUnlock(arm){
  if(stale() || pending[arm]!=null || state.busy || $('confirm').open)return;
  const feedback=state.arms[arm];
  if(!feedback || feedback.error || feedback.manualMode)return;
  if(feedback.stage==='locked' && !armBusy(arm)){
    if(init.mode==='sim'){send('unlock',arm);return}
    if(init.mode!=='live' || init.handoffVersion!==2 || !frameFor(arm))return;
    // The arm-specific button is the confirmation. Power is a separate action.
    const path=feedback.entryPath;
    const exercise=init.simFeedback && (path==='exit_teaching' || path==='sim_powered');
    if(path!=='verify' && !exercise && (!switchNotes.has(path) || panels.get(arm).note.hidden))return;
    manualStopped.delete(arm);
    send('unlock',arm,{confirm:'ENABLE',entryPath:path});
    return;
  }
  if(init.mode!=='live' || feedback.stage!=='prepared' || !feedback.mine)return;
  powerArm=arm;
  powerEpoch=state.epoch;
  $('ack').checked=false;
  $('enable').disabled=true;
  const zero=feedback.rawGrip<0?'夹爪原始值 '+feedback.rawGrip.toFixed(1)+' mm，请核实已空载闭合。':'';
  $('warning').textContent=init.simFeedback?
    title(arm)+' · MOVE P 已确认。使能虚拟六轴后即可点动。':
    title(arm)+' · '+init.arms[arm].can+'。已核验 CAN / MOVE P。确认后将请求电机使能。'+zero+
    '后续点动速度设为 '+init.speedPercent+'%，请先核实速度、工作区和工具偏移。';
  $('confirm').showModal();
  render();
}
$('stop').onclick=()=>send('stop');
$('confirm').onclose=()=>{powerArm=null;powerEpoch=null};
$('ack').onchange=render;
$('enable').onclick=()=>{
  render();
  if(!$('enable').disabled && powerArm && $('confirm').open){
    send('activate',powerArm,{confirm:'POWER'});
    $('confirm').close();
  }
};
$('help').onclick=()=>$('guide').showModal();
for(const b of document.querySelectorAll('.dismiss'))b.onclick=()=>b.closest('dialog').close();
$('expand').onclick=()=>$('screen').classList.toggle('expanded');
window.addEventListener('keydown',e=>{
  if(e.repeat && (e.key===' ' || e.key==='Enter'))e.preventDefault();
  if(e.key==='Escape' && !e.repeat){
    grid.zoom(null);
    $('screen').classList.remove('expanded');
    if(mine() || !document.querySelector('dialog[open]'))send('stop');
  }
});
function loseFocus(){
  if(init?.mode==='live'){
    $('confirm').close();
    if(mine() || anyPending())send('stop');
  }
}
window.addEventListener('blur',()=>{
  if(init?.mode==='live'){
    $('confirm').close();
    if(mine() || anyPending())send('stop');
  }
});
window.addEventListener('pagehide',loseFocus);
document.addEventListener('visibilitychange',()=>{if(document.hidden)loseFocus()});
setInterval(()=>{
  $('clock').textContent=new Date().toLocaleTimeString('zh-CN',{hour12:false});
  grid.update();
  if(state && !document.hidden){
    for(const [arm,s] of Object.entries(state.arms)){
      if(s.mine)send('heartbeat',arm);
    }
    for(const [arm,s] of Object.entries(state.arms)){
      if(!s.autoUnlock || manualStopped.has(arm) || state.busy || pending[arm]!=null)continue;
      if(s.stage!=='locked' || s.error || s.manualMode || !s.entryPath || !frameFor(arm))continue;
      const now=performance.now();
      if(now-(autoTried.get(arm) ?? -1e9)<1500)continue;
      autoTried.set(arm,now);
      requestUnlock(arm);
    }
    if(init?.mode==='live' && !init.simFeedback && $('autoTakeover')?.checked &&
      !stale() && !state.busy && !state.running && !anyPending() && !$('confirm').open){
      const now=performance.now();
      for(const [arm,s] of Object.entries(state.arms)){
        const readyToAuto=s.stage==='locked' && s.entryPath==='powered_teach' &&
          !s.error && !s.manualMode && !manualStopped.has(arm) && Boolean(frameFor(arm));
        if(!readyToAuto){
          autoSince.delete(arm);
          continue;
        }
        if(!autoSince.has(arm)){
          autoSince.set(arm,now);
          continue;
        }
        if(now-autoSince.get(arm)>=350){
          autoSince.delete(arm);
          notice(title(arm)+' · 检测到已退出示教并静止，正在自动切回操控模式…');
          send('unlock',arm,{confirm:'ENABLE',entryPath:'powered_teach'});
          break;
        }
      }
    }
  }
  if(stale())render();
},300);
connect();
