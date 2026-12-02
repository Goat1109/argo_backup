'use strict';
const $ = id => document.getElementById(id);
const escapeHtml = value => String(value ?? '').replace(/[&<>"']/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const finite = value => typeof value === 'number' && Number.isFinite(value);
const fmt = (value, digits=0) => finite(value) ? value.toFixed(digits) : '—';
const active = job => ['running','stopping'].includes(job.state);
const state = {csrf:null, snapshot:null, tab:'home', pending:new Set(), signature:'', polling:false, logJob:'', logOffset:0, logText:'', bagsLoaded:false};
const modes = {'1,0':'Manual','2,0':'Altitude','3,0':'Position','6,0':'Offboard','4,6':'Land','7,0':'Stabilized'};
const autoModes = {'4,2':'자동 이륙','4,3':'자동 대기','4,4':'자동 임무','4,5':'복귀','4,8':'추종','5,0':'Acro','8,0':'Rattitude'};
const phases = {SUPER_READY_RC8:'준비 완료 · RC8 전환 대기',SUPER_CALIBRATING_HOVER_THRUST:'Position 호버 추력 측정 중',SUPER_HOVER_THRUST_NOT_READY:'호버 추력 미확인 · RC8 LOW에서 다시 준비',SUPER_PRESTREAM:'Offboard 준비 스트림',SUPER_HOVER:'OMMPC 호버 · 목표 명령 대기',SUPER_PLANNING:'회피 경로 계산 중',SUPER_TRACKING:'SUPER 경로 추종 중',SUPER_ENDPOINT_HOLD:'경로 끝점 유지',SUPER_PILOT_MODE:'RC 조종 중',SUPER_WAIT_POSITION_HOVER:'Position 정지 호버링 대기',READY_FOR_RC8_HIGH:'준비 완료 · RC8 전환 대기',OFFBOARD_HOVER_READY:'호버링 · 시험 명령 대기',PRESTREAM:'Offboard 준비 스트림',SEGMENT:'시험 경로 추종 중',COMPLETE_HOLD:'목표 위치 유지',ENTRY_HOLD:'진입 호버링',DWELL:'정지 유지'};
Object.assign(phases,{SUPER_HANDOFF:'호버 추력 확인 · OMMPC 인계 중',SUPER_AUTO_PILOT_ARM:'PX4 이륙 준비 · 조종기 시동 대기',SUPER_PILOT_STICKS:'OMMPC 스틱 조종 중',SUPER_AUTO_WAIT_FEEDBACK:'자동 이륙 · 센서·FC 확인 중',SUPER_AUTO_WAIT_RC8_HIGH:'자동 이륙 · RC8 HIGH 대기',SUPER_AUTO_WAIT_THROTTLE_LOW:'자동 이륙 · 스로틀 최저 확인 대기',SUPER_AUTO_NEED_DISARMED_GROUND:'자동 이륙 · 지상·비무장 확인 대기',SUPER_AUTO_NEED_LEVEL_STOP:'자동 이륙 · 수평·정지 확인 대기',SUPER_AUTO_PRESTREAM:'자동 이륙 · Offboard 스트림 준비',SUPER_AUTO_MODE:'자동 이륙 · FC Offboard 전환 확인',SUPER_AUTO_ARM:'자동 이륙 · FC 시동 확인',SUPER_AUTO_CLIMB:'자동 이륙 · 40cm 수직 상승',SUPER_TAKEOFF_CLIMB:'자동 이륙 · 40cm 수직 상승',SUPER_PATROL_TURN:'Patrol · 정지·바깥쪽 회전',SUPER_RTH_REPLANNING:'RTH · 복귀 경로로 전환',SUPER_RTH_LAND_REQUEST:'RTH · PX4 착륙 전환 확인',SUPER_RTH_LANDING:'RTH · 착륙·시동 해제 대기',SUPER_RTH_LANDED:'RTH · 착륙·시동 해제 완료',SUPER_BACKUP_STOP:'안전 정지 · 목표 미도착'});
phases.SUPER_AUTO_POSITION_FOR_PILOT_ARM='지상 이륙 준비 · Position 복귀 확인 중';
phases.SUPER_AUTO_WAIT_POSITION_SWITCH='Position 모드 스위치 확인 대기';
phases.SUPER_AUTO_HOVER_PARAMETER_MISMATCH='자동 이륙 대기 · 검증 추력과 MPC_THR_HOVER 불일치';
const symbols = {super:'⌁',super_takeoff:'⇡',super_patrol:'▢',super_rth:'⌂',livo:'◈',lio:'◇',super_livo:'▱',super_lio:'⌖',super_example:'↗',go_front:'↑',go_right:'→',go_back:'↓',go_left:'←',waypoint_square:'□',waypoint_circle:'○'};
const jobStates = {running:'실행 중',stopping:'종료·저장 대기',stopped:'종료됨',succeeded:'명령 완료',failed:'실패',exited:'종료됨',unmanaged:'소유권 미확인'};

function compactMode(data, known) {
  if (!known) return '—';
  const key = Array.isArray(data.px4_mode) ? data.px4_mode.join(',') : '';
  return modes[key] || autoModes[key] || '모드 미확인';
}

function flightStatus(data, epic, known, sensorError = false) {
  const off = data.offboard || {};
  const flight = data.telemetry || {};
  const reason = epic.reason || '';
  if (!known) return sensorError ? ['센서 연결 오류', 'bad'] : ['FC 연결 대기', 'wait'];
  if ([5, 6].includes(flight.fc_system_status)) return ['FC 비상 상태', 'bad'];
  if (data.latched) return ['위치 추정 오류', 'bad'];
  if (reason === 'BATTERY_HOLD' || (flight.battery_fresh && [2, 3, 4, 5, 6].includes(flight.battery?.charge_state)))
    return ['배터리 확인', 'bad'];
  if (reason === 'RC7_LOST_HOLD') return ['조종 신호 끊김', 'bad'];
  if (['BOUNDARY_HOLD', 'PREVIEW_BOUNDARY_HOLD'].includes(reason)) return ['탐사 경계 확인', 'bad'];
  if (['NO_GUIDE_HOLD', 'ENTRY_PLAN_FAILED', 'INVALID_GUIDE_HOLD'].includes(reason))
    return ['탐사 경로 없음', 'bad'];
  if (['PROFILE_FRAME_LOST_HOLD', 'PROFILE_FRAME_CHANGED_HOLD'].includes(reason))
    return ['위치 기준 오류', 'bad'];
  if (reason === 'EPIC_TIMEOUT_HOLD') return ['탐사 연결 끊김', 'bad'];
  if (reason === 'EPIC_UNEXPLORED_HOLD') return ['미탐사 구간 도달 불가', 'bad'];
  if (reason === 'RC7_OUTSIDE_MIDDLE_HOLD') return ['RC7로 탐사 중지', 'wait'];
  if (off.stopped || (reason.endsWith('_HOLD') && reason !== 'COMPLETE_HOLD'))
    return ['자율비행 중단', 'bad'];
  if (off.parameter_issue?.startsWith('SUPER_PARAMETER_READBACK')) return ['기체 설정 확인 중', 'wait'];
  if (off.parameter_issue) return ['기체 설정 오류', 'bad'];
  if (sensorError) return ['센서 연결 오류', 'bad'];
  if (epic.active) return [epic.fsm === 'REVISIT' ? '미탐사 구간 재확인 중' : '탐사 중', 'good'];
  if (off.phase === 'SUPER_RTH_LANDED') return ['복귀 완료', 'good'];
  if (off.controller?.mission?.kind === 'rth' || off.phase?.startsWith('SUPER_RTH_'))
    return ['복귀 중', 'good'];
  if (reason === 'COMPLETE_HOLD') return ['탐사 완료', 'good'];
  if (epic.state === 'READY_RC7') return ['RC7 시작 대기', 'wait'];
  if (data.armed !== true && data.ground_ev?.guard_latched) return ['PX4 EV 보호 작동', 'bad'];
  if (data.armed !== true && data.ground_ev?.ready === false) return ['시간 동기화 확인 중', 'wait'];
  if (data.armed !== true) return [data.checks?.recent_odometry === false ? '위치 신호 대기' : '지상 · 비무장', 'wait'];
  if (data.landed === true && data.landed_fresh === true) return ['지상 · 시동 ON', 'wait'];
  if (off.phase === 'SUPER_TRACKING' || off.phase === 'SEGMENT') return ['경로 추종 중', 'good'];
  if (off.hover_ready && /HOVER|HOLD/.test(off.phase || '')) return ['호버링', 'good'];
  return ['비행 중', 'good'];
}

async function api(path, body) {
  const controller=new AbortController(), timer=setTimeout(()=>controller.abort(),7000);
  try {
    const options={credentials:'same-origin',signal:controller.signal};
    if(body!==undefined) {options.method='POST';options.headers={'Content-Type':'application/json','X-CSRF-Token':state.csrf||''};options.body=JSON.stringify(body);}
    const response=await fetch(path,options), value=await response.json();
    if(response.status===401) {disconnect();throw new Error(value.error || '연결이 만료되었습니다.');}
    if(!response.ok) throw new Error(value.error || '요청 실패');
    return value;
  } finally {clearTimeout(timer);}
}
function requestId() {
  const bytes=new Uint8Array(16);crypto.getRandomValues(bytes);
  return Array.from(bytes,n=>n.toString(16).padStart(2,'0')).join('');
}
function toast(message,error=false) {
  $('toast').textContent=message;$('toast').classList.toggle('error',error);$('toast').hidden=false;
  clearTimeout(toast.timer);toast.timer=setTimeout(()=>$('toast').hidden=true,6000);
}
function disconnect() {state.csrf=null;$('app').hidden=true;$('loginScreen').hidden=false;}
async function connected(session) {
  state.csrf=session.csrf;$('loginScreen').hidden=true;$('app').hidden=false;
  $('demoBar').hidden=!session.demo;$('accessCode').value='';state.signature='';await poll();
  loadEpicBoundary();
  try {showSpeed(await api('/api/speed'));} catch(error) { setSpeedNote('속도 설정 조회 실패'); }
}
async function login(code) {
  $('loginError').textContent='';
  try {await connected(await api('/api/login',{code}));history.replaceState(null,'',location.pathname);}
  catch(error) {$('loginError').textContent=error.name==='AbortError'?'Radxa 응답이 없습니다. 연결을 확인하세요.':error.message;}
}
$('loginForm').addEventListener('submit',event=>{event.preventDefault();login($('accessCode').value.trim());});
$('logoutButton').addEventListener('click',async()=>{try{await api('/api/logout',{});}catch(_){}disconnect();});

function confirmAction(title,text,detail,button='실행',kicker='작업 확인') {
  return new Promise(resolve=>{
    $('dialogTitle').textContent=title;$('dialogText').textContent=text;$('dialogDetail').textContent=detail;
    $('confirmButton').textContent=button;$('dialogKicker').textContent=kicker;
    const dialog=$('confirmDialog');dialog.returnValue='';
    dialog.addEventListener('close',()=>resolve(dialog.returnValue==='confirm'),{once:true});dialog.showModal();
  });
}
function groundOverride(reason) {return !!reason && reason.startsWith('FC 상태 미확인:');}
function shortReason(reason) {
  if(!reason) return '';
  if(reason.startsWith('시동 ON:')) return '시동 ON · 착륙·비무장 후 변경';
  if(groundOverride(reason)) return 'FC 미확인 · 지상 확인 필요';
  if(reason.includes('브리지 종류')) return '이 시험용 브리지가 필요합니다.';
  if(reason.startsWith('신선한 FC')) return 'FC 상태 대기';
  if(reason.startsWith('Position에서')) return '실제 Offboard 진입 후 실행';
  if(reason.startsWith('실제 Offboard')) return '정지 호버링·EV 정상 상태 필요';
  if(reason.includes('실행 중입니다. 먼저')) return '다른 구성 실행 중';
  return reason;
}
function operateReason(reason, fallback = '실행 조건 확인') {
  if (!reason) return '';
  if (reason.startsWith('시동 ON') || reason.includes('착륙 상태')) return '착륙 후 시동 해제';
  if (groundOverride(reason)) return '지상·비무장 확인';
  if (reason.startsWith('신선한 FC') || reason.includes('FC 상태를 확인')) return 'FC 연결 확인';
  if (reason.startsWith('Position에서')) return 'Offboard 전환 필요';
  if (reason.startsWith('실제 Offboard')) return '비행 준비 상태 확인';
  if (reason.includes('브리지 종류')) return '브리지 모드 확인';
  if (reason.includes('RTH 기준점')) return '복귀 기준 확인';
  if (reason.includes('복귀·착륙을 진행')) return '복귀 중';
  if (reason.includes('bag 저장')) return '녹화 종료·저장 먼저';
  if (reason.includes('브리지를 먼저 종료')) return '브리지 먼저 종료';
  if (reason.includes('실행 중') || reason.includes('중복')) return '다른 작업 실행 중';
  if (reason.includes('RC8 LOW')) return 'RC8 LOW로 중단';
  if (reason.includes('조회 대기')) return '센서 상태 확인 중';
  if (reason.includes('재부팅')) return 'FC 재부팅 확인';
  if (reason.includes('속도')) return '속도 설정 확인';
  return fallback;
}

function actionMessage(reason, fallback) {
  return state.tab === 'operate' ? operateReason(reason, fallback) : reason;
}

function card(action,snapshot,compact=false) {
  const job=snapshot.jobs.find(job=>job.action===action.id&&active(job));
  const pending=state.pending.has(action.id)||state.pending.has(job?.id);
  const reason=job?job.stop_blocked:action.blocked;
  const note=compact?operateReason(reason):shortReason(reason);
  const enabled=!reason||groundOverride(reason);
  const disabled=pending||!enabled;
  const single=compact&&['super','super_rth'].includes(action.id);
  let buttons;
  if(job) {
    buttons=`<button class="button subtle" data-log="${job.id}">로그</button>`;
    if(!action.once)buttons+=`<button class="button stop" data-stop="${job.id}" ${disabled||job.state==='stopping'?'disabled':''}>${job.state==='stopping'?'종료 대기':'종료'}</button>`;
  } else {
    const label=pending?'요청 중':action.id==='super_takeoff'?'시동·이륙':action.id==='super_rth'?'복귀·착륙':action.id==='super_patrol'?'Patrol 시작':action.motion?'시험 시작':action.id==='fc_reboot'?'FC 재부팅':compact&&action.id==='super'?'탐사 실행':'실행';
    buttons=`<button class="button ${action.motion?'':'primary'}" data-start="${action.id}" title="${escapeHtml(compact?note:reason||action.description)}" ${disabled?'disabled':''}>${label}${compact?'':' <span>↗</span>'}</button>`;
  }
  const running=job?`<div class="running-label"><span class="dot"></span>${job.state==='stopping'?'종료·저장 대기':'실행 중'}</div>`:'';
  const label=compact&&action.id==='lio'?'FAST-LIO':action.label;
  const symbol=compact?'':`<div class="card-symbol">${symbols[action.id]||'⌁'}</div>`;
  const detail=compact?'':`<p class="description">${escapeHtml(action.description)}</p><code class="alias">${escapeHtml(action.id)}</code>`;
  return `<article class="action-card ${job?'selected':''}${single?' single-action':''}">${running}${symbol}${single?'':`<h3>${escapeHtml(label)}</h3>`}${detail}<div class="card-buttons">${buttons}</div>${note?`<p class="blocked-note">${escapeHtml(note)}</p>`:''}</article>`;
}
function renderActions(snapshot) {
  const signature=JSON.stringify([snapshot.actions,snapshot.jobs,Array.from(state.pending)]);
  if(signature===state.signature)return;state.signature=signature;
  $('rebootCard').innerHTML=snapshot.actions.filter(a=>a.category==='maintenance').map(a=>card(a,snapshot)).join('');
  const epicJob=snapshot.jobs.find(job=>job.action==='super'&&active(job));
  $('epicProfile').disabled=!!epicJob||state.pending.has('super');
  if (epicJob?.epic_profile && $('epicProfile').value !== epicJob.epic_profile) {
    $('epicProfile').value = epicJob.epic_profile;
    loadEpicBoundary();
  }
  $('exploreCards').innerHTML=snapshot.actions.filter(a=>a.id==='super').map(a=>card(a,snapshot,true)).join('');
  for(const [category,target] of [['sensors','sensorCards'],['comm','commCards'],['diagnostics','diagnosticCard']])
    $(target).innerHTML=snapshot.actions.filter(a=>a.category===category&&a.id!=='super'&&!a.dashboard_hidden).map(a=>card(a,snapshot,category==='sensors')).join('');
  $('missionCards').innerHTML=snapshot.actions.filter(a=>a.category==='missions'&&a.profile==='super'&&a.id!=='super_rth').map(a=>card(a,snapshot)).join('');
  $('rthCards').innerHTML=snapshot.actions.filter(a=>a.id==='super_rth').map(a=>card(a,snapshot,true)).join('');
  $('offboardCards').innerHTML=snapshot.actions.filter(a=>a.category==='missions'&&a.profile==='legacy').map(a=>card(a,snapshot)).join('');
  const recentJobs=snapshot.jobs.slice(0,5);
  $('jobList').innerHTML=recentJobs.length?recentJobs.map(job=>`<div class="job-row"><div class="job-name"><strong>${escapeHtml(job.label)}</strong><small>${escapeHtml(job.action)} · ${new Date(job.started*1000).toLocaleTimeString('ko-KR',{timeZone:'Asia/Seoul',hour12:false})}${job.message?' · '+escapeHtml(job.message):''}</small></div><span class="job-state ${job.state==='failed'?'failed':''}">${jobStates[job.state]||job.state}</span><div class="job-buttons"><button class="button subtle" data-log="${job.id}">로그 보기</button>${active(job)&&!snapshot.actions.find(a=>a.id===job.action)?.once?`<button class="button stop" data-stop="${job.id}" ${job.state==='stopping'||(job.stop_blocked&&!groundOverride(job.stop_blocked))?'disabled':''} title="${escapeHtml(job.stop_blocked||'')}">${job.state==='stopping'?'저장 대기':'종료'}</button>`:''}</div></div>`).join(''):'<p class="empty">이 웹 화면에서 시작한 작업이 없습니다.</p>';
  const selected=state.logJob;
  $('logSelect').innerHTML='<option value="">작업을 선택하세요</option>'+recentJobs.map(job=>`<option value="${job.id}">${escapeHtml(job.label)} · ${jobStates[job.state]} · ${new Date(job.started*1000).toLocaleTimeString('ko-KR',{timeZone:'Asia/Seoul',hour12:false})}</option>`).join('');
  if(recentJobs.some(job=>job.id===selected))$('logSelect').value=selected;
  else if(selected&&!snapshot.jobs.some(job=>job.id===selected)){
    state.logJob=null;state.logText='';state.logOffset=0;
    $('logOutput').textContent='작업을 선택하세요.';
    $('epicStopSummary').hidden=true;
  }
  const diagnostic=snapshot.jobs.find(job=>job.action==='px4'&&active(job));
  $('diagnosticButtons').innerHTML=Object.entries(snapshot.diagnostics).map(([name,command])=>`<button class="button" data-diagnostic="${name}" ${!diagnostic||snapshot.telemetry.fresh&&snapshot.telemetry.data?.armed?'disabled':''}>${escapeHtml(command)}</button>`).join('');
  renderRecorder(snapshot);
}
function renderRecorder(snapshot) {
  const job=snapshot.jobs.find(job=>active(job)&&job.action.startsWith('bag_'));
  if(job)$('bagMode').value=job.action;
  const action=snapshot.actions.find(a=>a.id===$('bagMode').value);
  $('bagMode').disabled=!!job;$('recordButton').disabled=job?.state==='stopping'||state.pending.has('record')||(!job&&!!action?.blocked);
  $('recordButton').textContent=job?(job.state==='stopping'?'저장 완료 대기…':'녹화 종료·저장'):'녹화 시작';
  $('recordButton').classList.toggle('stop',!!job);$('recordButton').classList.toggle('primary',!job);
  document.querySelector('.recorder').classList.toggle('recording',!!job);
  const camera=snapshot.telemetry.graph?.publishers?.['/camera/image_raw']>0;
  $('recordDetail').textContent=job?`${job.state==='stopping'?'SIGINT 전송 완료 · 파일 저장과 프로세스 종료를 기다립니다.':'녹화 중 · 종료 버튼으로 저장하세요.'} (${job.action})`:action?.blocked||'argo_ws/bags / YYMMDD_HHMMSS_모드'+(camera?' · 카메라 발행 중':' · 카메라 미발행: 영상 기록 시 카메라도 실행하세요.');
}
function renderOperate(telemetry, data = {}, known = false, battery = {}) {
  const epic = telemetry?.epic?.fresh ? telemetry.epic.data || {} : {};
  const [label, tone] = telemetry ? flightStatus(data, epic, known, !!telemetry.error) : ['웹 연결 끊김', 'bad'];
  const summary = $('operateStatus');
  if (summary.textContent !== label) summary.textContent = label;
  summary.dataset.tone = tone;
  $('operateMode').textContent = compactMode(data, known);
  $('operateArmed').textContent = known ? (data.armed ? 'ON' : 'OFF') : '—';
  $('operateBattery').textContent = finite(battery.remaining_pct) ? fmt(battery.remaining_pct)+'%' : '—';
  const progress = $('operateProgress');
  progress.hidden = !known || !epic.active || tone !== 'good' || !finite(epic.progress_m) || !finite(epic.path_length_m);
  if (!progress.hidden) progress.textContent = fmt(epic.progress_m,1)+' / '+fmt(epic.path_length_m,1)+' m';
}

function renderStatus(snapshot) {
  renderEpic(snapshot);
  const system=snapshot.system||{};
  $('cpuUsage').textContent=finite(system.cpu_percent)?fmt(system.cpu_percent,1)+'%':'—';
  $('cpuScope').textContent=system.error?'시스템 조회 오류':`전체 ${system.cpu_cores||'—'}코어 · 100% 기준`;
  $('ramUsage').textContent=finite(system.memory_percent)?fmt(system.memory_percent,1)+'%':'—';
  $('ramCapacity').textContent=`${fmt(finite(system.memory_used_bytes)?system.memory_used_bytes/1024**3:null,2)} / ${fmt(finite(system.memory_total_bytes)?system.memory_total_bytes/1024**3:null,2)} GiB`;
  $('ssdFree').textContent=finite(system.ssd_available_bytes)?fmt(system.ssd_available_bytes/1024**3,1)+' GiB':'—';
  $('ssdCapacity').textContent=finite(system.ssd_total_bytes)?'전체 '+fmt(system.ssd_total_bytes/1024**3,1)+' GiB':'저장장치 조회 대기';
  const {telemetry}=snapshot,d=telemetry.fresh?(telemetry.data||{}):{},off=d.offboard||{},t=d.telemetry||{},od=t.odometry||{};
  const fcKnown=telemetry.fresh&&d.checks?.heartbeat===true;
  const mode=fcKnown?(modes[(d.px4_mode||[]).join(',')]||(d.px4_mode||[]).join('/')):'FC 대기/끊김';
  $('networkDot').className='dot good';$('networkText').textContent='웹 연결됨';$('domainText').textContent='ROS '+snapshot.domain;$('hostName').textContent=snapshot.hostname;
  $('modeBadge').textContent=mode;$('armedBadge').textContent=fcKnown?(d.armed?'시동 ON':'시동 OFF'):'상태 미확인';
  $('armedBadge').className='pill '+(fcKnown?(d.armed?'armed':'disarmed'):'');
  const px4Tracking=off.tracking_backend==='px4';
  const px4Phases={SUPER_HOVER:'PX4 위치 호버',SUPER_PILOT_STICKS:'PX4 스틱 조종',SUPER_HANDOFF:'PX4 위치 추종 준비'};
  const hoverHeight=off.automatic_takeoff?.height_m;
  const takeoffHover=off.phase==='SUPER_PX4_HOVER'?`PX4 ${finite(hoverHeight)?fmt(hoverHeight*100)+' cm ':''}호버 대기`:'';
  $('flightHeadline').textContent=telemetry.fresh?(takeoffHover||(px4Tracking?px4Phases[off.phase]:null)||phases[off.phase]||(off.stopped?'제어 전송 중단':off.phase||'FC 연결됨')):'브리지를 연결하세요';
  const pattern=off.pattern?` · ${off.pattern}`:'';
  let description=off.source==='super'?(px4Tracking?'SUPER / PX4 위치 추종':'SUPER / OMMPC'):`기존 Offboard 시험${pattern}`;
  const controller=off.controller||{};
  const mission=controller.mission||{};
  if(mission.kind&&mission.kind!=='none')description+=` · ${{patrol:'Patrol',rth:'RTH',forward:'전방 이동',takeoff:'자동 이륙'}[mission.kind]||mission.kind}${mission.legs?` ${mission.leg}/${mission.legs}`:''}`;
  if(controller.phase==='PATROL_TURN')description+=' · 코너 정지·바깥쪽 방향 맞춤';
  if(controller.phase==='RTH_LANDING')description+=' · PX4 착륙·시동 해제 대기';
  if(controller.phase==='RTH_LANDED')description+=' · 착륙·시동 해제 확인';
  if(off.source==='super'&&['PLANNING','TRACKING','ENDPOINT_HOLD'].includes(controller.phase)&&Array.isArray(controller.position)&&Array.isArray(controller.goal)) {
    const distance=Math.hypot(...controller.position.map((value,i)=>value-controller.goal[i]));
    description+=` · 목표 직선거리 ${fmt(distance,2)}m`;
  } else if(finite(off.goal_distance_m))description+=` · 남은 거리 ${fmt(off.goal_distance_m,2)}m`;
  if(finite(off.thrust))description+=` · 추력 ${fmt(off.thrust,3)}`;
  if(off.source==='super'&&!px4Tracking&&off.hover_handoff)description+=finite(off.hover_thrust)?` · 호버 기준 ${fmt(off.hover_thrust,3)} (${off.hover_handoff.frozen?'전환 기준 유지':'Position 측정'})`:` · 호버 추력 측정 ${off.hover_handoff.samples||0}개`;
  $('flightDescription').textContent=telemetry.fresh?description:'기체 상태는 브리지에서 읽어옵니다.';
  $('telemetryDot').className='dot '+(fcKnown?'good':'bad');$('telemetryAge').textContent=telemetry.fresh?`브리지 ${fmt(telemetry.age_s,1)}초 전`:'상태 수신 대기/끊김';
  $('rcValue').textContent='RC8 '+fmt(off.rc_pwm)+' us';
  const b=t.battery_fresh?(t.battery||{}):{};
  renderOperate(telemetry,d,fcKnown,b);
  $('batteryVolts').textContent=fmt(b.voltage_v,2);$('batteryPercent').textContent=finite(b.remaining_pct)?`${fmt(b.remaining_pct)}%`:'잔량 미확인';
  $('batteryBar').value=finite(b.remaining_pct)?Math.max(0,Math.min(100,b.remaining_pct)):0;
  $('batteryState').textContent=({1:'정상',2:'낮음',3:'위험',4:'비상'})[b.charge_state]||'수신 대기';
  $('odomHz').innerHTML=fmt(od.hz,1)+' <small>Hz</small>';$('odomDelay').textContent=`지연 ${fmt(od.age_median_ms)} / ${fmt(od.age_max_ms)} ms`;
  $('odomAge').innerHTML=fmt(od.last_measurement_age_ms)+' <small>ms</small>';$('odomLimit').textContent=`제한 ${fmt(d.odom_age_limit_ms||250)} ms`;
  $('speedValue').innerHTML=fmt(off.horizontal_speed_m_s,2)+' <small>m/s</small>';$('controllerTiming').textContent=px4Tracking?'PX4 위치·속도 목표':'OMMPC 연산 '+fmt(off.controller?.solver_ms,2)+' ms';
  const bad=d.latched||off.stopped||(t.fc_system_status===5||t.fc_system_status===6),ready=telemetry.fresh&&d.ready&&!bad;
  $('healthValue').textContent=!telemetry.fresh?'수신 대기':bad?'이상 확인 필요':ready?'EV 조건 충족':'준비 조건 대기';
  $('healthValue').className='health-text '+(ready?'good':bad?'bad':'');
  const groundEv=d.ground_ev;
  const timing=groundEv?.guard_latched?'PX4 EV 보호 작동':groundEv?.ready==null?'':'시각 오차 '+fmt(groundEv.offset_error_ms,1)+' ms · 유효 EV '+fmt(groundEv.accepted_age_ms,1)+' ms';
  $('healthDetail').textContent=!telemetry.fresh?'EV · FC 상태 미확인':d.latched?(d.reasons||[]).join(', '):off.stopped?off.phase:((d.blocked_by||[]).map(reason=>reason==='fc_ev_stable'?'EV 안정화 대기':reason).concat(timing||[]).join(' · ')||'무장 허가 판정과는 다름');
  let alert='';
  if(d.latched)alert='EV 실패 감지: '+(d.reasons||[]).join(', ')+' · 대응 '+(d.phase||'미확인')+' · 실제 FC 모드 '+mode;
  else if(off.stopped)alert='SUPER/시험 전송 중단: '+off.phase+' · 실제 FC 모드를 확인하고 RC8 LOW로 회수하세요.';
  else if(t.fc_system_status===5||t.fc_system_status===6)alert='FC failsafe 활성. 실제 FC 모드를 확인하세요.';
  else if(off.parameter_issue)alert='PX4 확인: '+off.parameter_issue;
  if(!alert&&telemetry.error)alert='ROS 상태 조회: '+telemetry.error;
  $('alertBar').textContent=alert;$('alertBar').hidden=!alert;$('alertBar').classList.toggle('danger',!!bad);
  $('eventList').innerHTML=snapshot.events.length?snapshot.events.map(e=>`<div><time>${new Date(e.time*1000).toLocaleTimeString('ko-KR',{timeZone:'Asia/Seoul',hour12:false})}</time><span>${escapeHtml(e.message)}</span></div>`).join(''):'<p class="empty">아직 실행 요청이 없습니다.</p>';
  const topics=telemetry.graph?.publishers||{};
  $('topicList').innerHTML=Object.keys(topics).length?Object.entries(topics).map(([topic,count])=>`<div class="topic-row"><span class="dot ${count>0?'good':''}"></span><code>${escapeHtml(topic)}</code><span>발행자 ${count}</span></div>`).join(''):'<p class="empty">ROS 그래프 수신 대기</p>';
}
function renderEpic(snapshot) {
  const status=snapshot.telemetry.epic||{},e=status.fresh?(status.data||{}):{};
  const completed=e.active===false&&e.reason==='COMPLETE_HOLD';
  const unresolved=e.active===false&&e.reason==='EPIC_UNEXPLORED_HOLD';
  const displayFsm=completed?'FINISH':unresolved?'UNEXPLORED_BLOCKED':e.fsm||'—';
  const names={EXPLORING:'탐사 중',READY_RC7:'RC7 시작 대기',HOLD_OR_WAIT:'정지 / 준비 대기'};
  const reasons={BRAKING_FOR_EPIC:"RC7 요청 수신 · 정지 호버 후 탐사 시작",BRAKE_TIMEOUT_HOLD:"탐사 전 정지 호버 확인 실패",ENTERING_BOUNDS:'탐사 경계 안으로 진입 중',ENTRY_PLAN_FAILED:'경계 진입 실패 · 호버링',WAIT_READY:'Position 이륙·호버 후 실제 Offboard 전환',WAIT_GUIDE:'첫 탐사 경로 대기',FOLLOW_GUIDE:'SUPER가 탐사 경로를 연속 추종',RC7_LOST_HOLD:'RC7 수신 끊김 · 탐사 중단',EPIC_TIMEOUT_HOLD:'EPIC 상태 끊김 · 탐사 중단',BATTERY_HOLD:'배터리 낮음/상태 미확인 · 조종권 회수 후 착륙',BOUNDARY_HOLD:'탐사 경계 이탈 · 조종권 회수 필요',CONTROL_NOT_READY_HOLD:'제어/센서 조건 이탈 · 실제 FC 모드 확인',RC7_OUTSIDE_MIDDLE_HOLD:'RC7 중간 이탈 · 탐사 중단',INVALID_GUIDE_HOLD:'잘못된/경계 밖 탐사 경로 거부',PREVIEW_BOUNDARY_HOLD:'앞쪽 목표 연결이 탐사 경계를 벗어나 중단',EPIC_UNSAFE_HOLD:'EPIC 위험 상태 · 탐사 중단',COMPLETE_HOLD:'탐사 종료 · 호버링',NO_GUIDE_HOLD:'5초 동안 새 탐사 경로 없음 · 중단',PROFILE_FRAME_LOST_HOLD:'시작 포즈 변환 끊김 · 탐사 중단',PROFILE_FRAME_CHANGED_HOLD:'비행 기준 좌표 변경 감지 · 착륙 후 재실행',MULTIPLE_EPIC_PUBLISHERS_HOLD:'EPIC 경로 발행자 중복 · 탐사 중단',RTH_PREEMPTED:'RTH 복귀·착륙으로 전환',DEMO_ONLY:'데모 · 실제 비행 명령 없음'};
  const blocks={OUTSIDE_ENTRY_ENVELOPE:'기체 안전 고도 또는 진입 허용 범위 밖',GROUND_ANCHOR_REQUIRED:'지상·비무장 시작 포즈 정렬 필요 (비행 중 재설정 불가)',EPIC_STATUS_STALE:'EPIC FSM 수신 대기/끊김',RC7_STALE:'RC7 수신 대기/끊김',ARMED_AIRBORNE_REQUIRED:'무장·공중 상태 필요',BATTERY_NOT_READY:'정상 배터리·잔량 20% 초과 필요',OFFBOARD_HOVER_NOT_READY:'실제 SUPER Offboard 정지 호버링 필요',OUTSIDE_REAL_BOUNDS:'현재 위치가 선택한 탐사 경계 밖',HOVER_HEIGHT_OUTSIDE_FLIGHT_BAND:'현재 호버 고도가 선택한 탐사 고도 범위 밖',HEIGHT_BAND_CONFLICT:'EPIC·SUPER의 고도 허용 범위가 겹치지 않음',WAIT_EPIC_READY:'EPIC 초기화/대기 상태 확인 중',epic_in_progress:'탐사 진행 중'};
  const hasEpicJob=snapshot.jobs.some(job=>job.action==='super'&&active(job));
  $('epicOverview').hidden=!hasEpicJob&&!status.fresh;
  $('epicState').textContent=status.fresh?('EPIC · '+(completed?'탐사 완료':unresolved?'미탐사 구간 도달 불가':e.fsm==='REVISIT'?'미탐사 구간 재확인 중':names[e.state]||e.state||'상태 미확인')):'EPIC 상태 수신 대기/끊김';
  $('epicNativeState').textContent=`EPIC FSM ${displayFsm}${e.fsm_fresh===false?' (끊김)':''} · ${{gym:'체육관',common:'공통',frontier_whole:'frontier whole',frontier_single_floor:'frontier single floor',frontier_single_floor_doorway:'프론티어 · 단일 층 (문틈 시험)',forest:'숲',staircase:'계단 시험'}[e.profile]||'설정 대기'}`;
  $('epicRc').textContent=`RC7 ${e.rc7_fresh?fmt(e.rc7_pwm)+' µs':'미확인'} · ${e.edge_armed?'중간 전환 가능':'LOW/HIGH 재입력 필요'}`;
  $('epicProgress').textContent=Number.isFinite(e.progress_m)&&Number.isFinite(e.path_length_m)?`진행 ${fmt(e.progress_m,1)}/${fmt(e.path_length_m,1)} m${e.pending_plan?' · 새 궤적 대기':''}`:`구간 ${e.leg||0}/${e.legs||0}`;
  const reasonText=unresolved?'재확인 후에도 미탐사 영역이 남아 탐사 중단':reasons[e.reason]||e.reason;
  $('epicReason').textContent=status.fresh?[reasonText, !e.active&&(blocks[e.blocked_by]||e.blocked_by)].filter(Boolean).join(' · '):'EPIC 상태를 기다리는 중입니다.';
}
async function poll() {
  if(!state.csrf||state.polling)return;
  state.polling=true;
  try {const snapshot=await api('/api/state');state.snapshot=snapshot;document.dispatchEvent(new CustomEvent('argo:status',{detail:snapshot}));renderStatus(snapshot);renderActions(snapshot);if(state.tab==='logs'&&state.logJob)await readLogs();}
  catch(error){document.dispatchEvent(new CustomEvent('argo:status',{detail:null}));renderOperate(null);if(state.csrf){$('cpuUsage').textContent='—';$('ramUsage').textContent='—';$('ssdFree').textContent='—';$('ssdCapacity').textContent='수신 대기';$('cpuScope').textContent='웹 연결 끊김';$('ramCapacity').textContent='수신 대기';$('networkDot').className='dot bad';$('networkText').textContent='웹 연결 끊김';$('alertBar').hidden=false;$('alertBar').classList.add('danger');$('alertBar').textContent='웹 연결 끊김 — ROS 작업은 계속 실행될 수 있습니다. 조종권 회수는 RC8 LOW.';document.querySelectorAll('[data-start],[data-stop],#recordButton,[data-diagnostic]').forEach(b=>b.disabled=true);state.signature='';}}
  finally{state.polling=false;}
}
async function startAction(id) {
  const action=state.snapshot?.actions.find(a=>a.id===id);if(!action||state.pending.has(id))return;
  let ground=false;
  let distance;
  if(id==='fc_reboot') {
    if(action.blocked){toast(action.blocked,true);return;}
    if(!await confirmAction('FC를 재부팅할까요?','착륙·시동 해제 상태에서 FC를 재부팅합니다.','재부팅 명령 전송 후 센서 추정기와 브리지를 자동 종료합니다. 녹화 중이면 저장을 먼저 마칩니다.','FC 재부팅','FC 재부팅'))return;
  }
  if(id==='super_example') {
    const input=$('superDistance');distance=input.valueAsNumber;
    if(!input.reportValidity()||!Number.isFinite(distance)||distance<=0||distance>20){toast('이동 거리는 0m 초과 20m 이하로 입력하세요.',true);return;}
  }
  if(action.blocked&&!groundOverride(action.blocked)){toast(actionMessage(action.blocked),true);return;}
  if(id!=='super_takeoff'&&groundOverride(action.blocked)) {
    const text=state.tab==='operate'?'지상·비무장·프로펠러 제거 상태를 확인하세요.':'FC 상태를 읽을 수 없습니다. 프로펠러 제거·비무장·기체 정지를 직접 확인한 경우에만 진행하세요.';
    ground=await confirmAction('지상 상태를 확인했나요?',text,action.label,'지상 확인·실행');
    if(!ground)return;
  }
  if(id==='super_rth'&&state.tab==='operate') {
    if(!await confirmAction('복귀·착륙할까요?',state.snapshot.demo?'데모 복귀를 실행합니다.':'현재 임무를 종료하고 출발점으로 복귀해 착륙합니다.','중단은 RC8 LOW','복귀·착륙'))return;
  } else if(action.motion&&id!=='super_takeoff') {
    const detail=id==='super_patrol'?'현재 위치·방향 기준 7m 정사각형\n각 변의 바깥쪽을 보며 이동 · 코너 정지 후 회전':id==='super_rth'?'현재 SUPER 임무를 복귀 임무로 교체합니다.\nHome XY · Home 높이 + 0.4m 단일 3D 목표\nSUPER 회피 복귀 → 착륙·자동 시동 해제':action.profile==='super'?`현재 전방 ${distance}m · 장애물 회피\n속도: common.yaml 설정 사용\n중단: RC8 LOW → 실제 Position 확인`:'기존 위치 목표 시험 · 기준 속도 상한 3m/s\n중단: RC8 LOW → 실제 Position 확인';
    if(!await confirmAction(action.label+' 시험을 시작할까요?',state.snapshot.demo?'DEMO: 실제 이동 명령을 전송하지 않습니다.':'실제 기체에 이동을 요청합니다. 비행 공간과 현재 Offboard 정지 호버링 상태를 확인하세요.',detail,'시험 시작',state.snapshot.demo?'DEMO TEST':'LIVE FLIGHT REQUEST'))return;
  }
  state.pending.add(id);renderActions(state.snapshot);
  try {const result=await api('/api/start',{action:id,ground_confirmed:ground,request_id:requestId(),...(distance===undefined?{}:{distance_m:distance}),...(id==='super'?{epic_profile:$('epicProfile').value}:{})});toast(state.tab==='operate'?'실행 요청 전송':(result.job?.label||action.label)+' 실행 요청');if(result.job?.id)setLog(result.job.id,false);if(action.motion)window.scrollTo({top:0,behavior:'smooth'});}
  catch(error){toast(error.name==='AbortError'?(state.tab==='operate'?'응답 시간 초과 · 실행 로그 확인':'응답 시간 초과. 실행 작업과 기체 상태를 확인하세요. 자동 재요청하지 않습니다.'):actionMessage(error.message,'실행 실패 · 로그 확인'),true);}
  finally{state.pending.delete(id);state.signature='';await poll();}
}
async function stopJob(id) {
  const job=state.snapshot?.jobs.find(j=>j.id===id);if(!job||state.pending.has(id))return;
  let ground=false;
  if(job.stop_blocked&&!groundOverride(job.stop_blocked)){toast(actionMessage(job.stop_blocked,'종료 조건 확인'),true);return;}
  if(groundOverride(job.stop_blocked)) {
    const text=state.tab==='operate'?'착륙·비무장을 확인하세요.':'현재 FC 상태가 없습니다. 기체가 착륙·비무장 상태임을 직접 확인한 경우에만 종료하세요.';
    ground=await confirmAction('지상 종료 확인',text,'비행 중에는 RC8 LOW로 먼저 회수하세요.','지상 확인·종료');
    if(!ground)return;
  }
  state.pending.add(id);renderActions(state.snapshot);
  try{await api('/api/stop',{job:id,ground_confirmed:ground,request_id:requestId()});toast(state.tab==='operate'?'종료 요청 전송':job.label+' 종료 요청 · 저장 완료 대기');}
  catch(error){toast(actionMessage(error.message,'종료 실패 · 로그 확인'),true);}
  finally{state.pending.delete(id);state.signature='';await poll();}
}
function tab(name) {
  state.tab=name;$('app').dataset.view=name;
  const labels={home:['','홈'],operate:['01 / FLIGHT OPERATIONS','기체 운용'],missions:['02 / MISSIONS','임무'],data:['03 / DATA OPERATIONS','기록·전송'],logs:['04 / PROCESS MONITOR','실행 로그'],diagnostics:['05 / SYSTEM DIAGNOSTICS','PX4 진단']};
  for(const key of Object.keys(labels))$('tab-'+key).hidden=key!==name;
  document.querySelectorAll('[data-tab]').forEach(button=>{
    const current=button.dataset.tab===name;
    button.classList.toggle('active',current);
    if(current)button.setAttribute('aria-current','page');else button.removeAttribute('aria-current');
  });
  document.dispatchEvent(new Event('argo:tab'));
  [$('pageEyebrow').textContent,$('pageTitle').textContent]=labels[name];
  if(name==='data'&&!state.bagsLoaded)loadBags();
  if(name==='logs'&&state.logJob)readLogs();
}
function setLog(id,switchTab=true) {if(state.logJob!==id){state.logJob=id;state.logOffset=0;state.logText='';$('logOutput').textContent='로그 수신 중…';}$('logSelect').value=id;if(switchTab)tab('logs');}
async function readLogs() {
  const stop=state.snapshot?.jobs.find(job=>job.id===state.logJob)?.epic_stop;
  const summary=$('epicStopSummary');
  summary.hidden=!stop;
  summary.textContent=stop ? new Date(stop.time*1000).toLocaleTimeString('ko-KR',{timeZone:'Asia/Seoul',hour12:false})+' · '+stop.message : '';
  if(!state.logJob)return;
  const id=state.logJob;
  try {
    const response=await api('/api/logs?job='+encodeURIComponent(id)+'&offset='+state.logOffset);
    if(id!==state.logJob)return;
    state.logOffset=response.offset;
    const clean=response.text.replace(/\x1b\[[0-?]*[ -/]*[@-~]/g,'').replace(/[\x00-\x08\x0b\x0c\x0e-\x1f]/g,'');
    state.logText=(state.logText+(response.truncated?'\n… 이전 로그 생략 …\n':'')+clean).slice(-65000);
    const panel=$('logOutput'),bottom=panel.scrollHeight-panel.scrollTop-panel.clientHeight<70;
    panel.textContent=state.logText||'아직 출력된 로그가 없습니다.';if(bottom)panel.scrollTop=panel.scrollHeight;
  }catch(error){toast(error.message,true);}
}
function size(bytes){if(bytes>=1024**3)return (bytes/1024**3).toFixed(2)+' GB';if(bytes>=1024**2)return (bytes/1024**2).toFixed(1)+' MB';return (bytes/1024).toFixed(1)+' KB';}
async function loadBags() {
  try {
    const response=await api('/api/bags');state.bagsLoaded=true;
    $('bagList').innerHTML=response.bags.length?response.bags.map(bag=>`<details class="bag-row"><summary><strong>${escapeHtml(bag.name)}</strong><span class="tag ${bag.saved?'':'pending'}">${bag.saved?'저장됨':'기록 중/metadata 없음'}</span><span class="size">${size(bag.bytes)}</span></summary><div class="bag-files">${bag.files.map(file=>bag.saved?`<a class="file-link" href="/api/download?bag=${encodeURIComponent(bag.name)}&file=${encodeURIComponent(file.name)}">${escapeHtml(file.name)} <small>${size(file.bytes)} ↓</small></a>`:`<span class="file-link">${escapeHtml(file.name)} <small>${size(file.bytes)} · 저장 대기</small></span>`).join('')}</div></details>`).join(''):'<p class="empty">argo_ws/bags에 저장된 bag이 없습니다.</p>';
  }catch(error){$('bagList').textContent=error.message;}
}
document.addEventListener('click',async event=>{
  const button=event.target.closest('button');if(!button||button.disabled)return;
  if(button.dataset.tab)tab(button.dataset.tab);
  if(button.dataset.start)startAction(button.dataset.start);
  if(button.dataset.stop)stopJob(button.dataset.stop);
  if(button.dataset.log)setLog(button.dataset.log);
  if(button.dataset.demo){try{await api('/api/demo/state',{mode:button.dataset.demo,request_id:requestId()});await poll();}catch(error){toast(error.message,true);}}
  if(button.dataset.diagnostic){const job=state.snapshot?.jobs.find(j=>j.action==='px4'&&active(j));if(job){try{await api('/api/diagnostic',{job:job.id,command:button.dataset.diagnostic,request_id:requestId()});setLog(job.id);toast('진단 명령 전송');}catch(error){toast(error.message,true);}}}
});
$('recordButton').addEventListener('click',async()=>{const job=state.snapshot?.jobs.find(j=>active(j)&&j.action.startsWith('bag_'));if(job)await stopJob(job.id);else await startAction($('bagMode').value);});
function setSpeedNote(message) {
  const note=$('speedNote');
  note.textContent=message;
  note.hidden=!message;
}
function showSpeed(setting, saved=false) {
  const value=setting.max_vel;
  const formatted=Number.isInteger(value)?value.toFixed(1):String(value);
  $('maxVel').value=formatted;
  setSpeedNote(saved?(value===0?'저장됨 · 다음 탐사 비활성':'저장됨 · 다음 탐사부터 적용'):'');
}
$('speedForm').addEventListener('submit',async event=>{
  event.preventDefault();
  const button=event.currentTarget.querySelector('button');
  button.disabled=true;
  try {showSpeed(await api('/api/speed',{request_id:requestId(),max_vel:$('maxVel').valueAsNumber}),true);}
  catch(error){toast(actionMessage(error.message,'속도 저장 실패'),true);}
  finally{button.disabled=false;}
});
let boundaryRequest = 0;
let boundarySettings = null;

function boundaryButtons(busy = false) {
  $('epicBoundarySave').disabled = busy || !boundarySettings;
  $('epicBoundaryReset').disabled = busy || !boundarySettings?.overridden;
  $('epicBoundaryFields').querySelectorAll('input').forEach(input => { input.disabled = busy; });
}

function showEpicBoundary(setting, profile, note) {
  boundarySettings = setting;
  const labels = ['gym', 'common'].includes(profile)
    ? ['뒤 · X 최소', '앞 · X 최대', '오른쪽 · Y 최소', '왼쪽 · Y 최대', '탐사 하한 · Z 최소', '탐사 상한 · Z 최대']
    : ['X 최소', 'X 최대', 'Y 최소', 'Y 최대', '탐사 하한 · Z 최소', '탐사 상한 · Z 최대'];
  const fields = labels.map((label, i) => ({label, axis: Math.floor(i / 2), edge: i % 2 ? 'up' : 'down'}));
  $('epicBoundaryFields').innerHTML = setting.boxes.map((box, i) => {
    const legend = setting.boxes.length > 1 ? `<legend>구역 ${i + 1}</legend>` : '';
    const inputs = fields.map(({label, axis, edge}) =>
      `<label>${label}<input name="box-${i}-${edge}-${axis}" type="number" step="any" inputmode="decimal" required value="${box[edge][axis]}"></label>`
    ).join('');
    return `<fieldset>${legend}${inputs}</fieldset>`;
  }).join('');
  $('epicBoundaryFlight').textContent = `탐사 경계는 프로필 좌표 기준입니다. 비행 고도 제한 ${setting.flight_height.join('~')} m도 적용됩니다.`;
  $('epicBoundaryNote').textContent = note || (setting.overridden ? '저장된 경계' : 'YAML 기본값');
  boundaryButtons();
}

async function loadEpicBoundary() {
  const request = ++boundaryRequest;
  const profile = $('epicProfile').value;
  boundarySettings = null;
  $('epicBoundaryFields').replaceChildren();
  $('epicBoundaryFlight').textContent = '';
  $('epicBoundaryNote').textContent = '경계 읽는 중';
  boundaryButtons(true);
  try {
    const setting = await api('/api/epic-boundary?profile=' + encodeURIComponent(profile));
    if (request === boundaryRequest) showEpicBoundary(setting, profile);
  } catch (error) {
    if (request === boundaryRequest) $('epicBoundaryNote').textContent = error.message;
  }
}

async function saveEpicBoundary(reset = false) {
  if (!boundarySettings) return;
  const request = ++boundaryRequest;
  const profile = $('epicProfile').value;
  const inputs = $('epicBoundaryForm').elements;
  const boxes = reset ? null : boundarySettings.boxes.map((_, i) => Object.fromEntries(
    ['down','up'].map(edge => [edge, [0,1,2].map(axis => inputs.namedItem(`box-${i}-${edge}-${axis}`).valueAsNumber)])
  ));
  boundaryButtons(true);
  try {
    const setting = await api('/api/epic-boundary', {profile, boxes, request_id:requestId()});
    if (request === boundaryRequest) showEpicBoundary(setting, profile,
      reset ? 'YAML 기본값 복원 · 다음 실행부터 적용' : '저장됨 · 다음 실행부터 적용');
  } catch (error) {
    if (request === boundaryRequest) {
      $('epicBoundaryNote').textContent = error.message;
      boundaryButtons();
    }
  }
}

$('epicProfile').addEventListener('change', loadEpicBoundary);
$('epicBoundaryForm').addEventListener('submit', event => { event.preventDefault(); saveEpicBoundary(); });
$('epicBoundaryReset').addEventListener('click', () => saveEpicBoundary(true));
$('bagMode').addEventListener('change',()=>{if(state.snapshot)renderRecorder(state.snapshot);});
$('logSelect').addEventListener('change',()=>{setLog($('logSelect').value,false);readLogs();});
$('refreshBags').addEventListener('click',loadBags);
$('diagnosticLog').addEventListener('click',()=>{const job=state.snapshot?.jobs.find(j=>j.action==='px4');if(job)setLog(job.id);else toast('PX4 진단 콘솔을 먼저 실행하세요.');});
$('copyLogs').addEventListener('click',async()=>{try{if(navigator.clipboard?.writeText)await navigator.clipboard.writeText(state.logText);else{const area=document.createElement('textarea');area.value=state.logText;document.body.append(area);area.select();document.execCommand('copy');area.remove();}toast('로그를 복사했습니다.');}catch(_){toast('로그를 선택해 복사하세요.',true);}});
setInterval(()=>$('localClock').textContent=new Date().toLocaleTimeString('ko-KR',{timeZone:'Asia/Seoul',hour12:false}),1000);
async function tick(){await poll();setTimeout(tick,document.hidden?3000:1000);}tick();
(async()=>{const code=new URLSearchParams(location.hash.slice(1)).get('code');if(code){await login(code);return;}try{await connected(await api('/api/session'));}catch(_){}})();
