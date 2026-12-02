"""Process ownership, offline simulation and read-only ROS status subscription."""
from collections import deque
from copy import deepcopy
from pathlib import Path
import json
import math
import os
import re
import signal
import subprocess
import threading
import time
import uuid

from .catalog import DIAGNOSTICS, DASHBOARD_HIDDEN_ACTIONS
from .epic_boundary import PROFILE_FILES, boundary_setting, profile_config, read_overrides, validate_boxes


class Rejected(Exception):
    pass


def active_job(job):
    return job['state'] in ('running','stopping')


def atomic_json(path, value):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    temp=path.with_suffix('.tmp')
    with open(temp,'w') as output:
        os.chmod(temp,0o600);json.dump(value,output,ensure_ascii=False,allow_nan=False)
    os.replace(temp,path)


EPIC_END_REASONS = {
    'COMPLETE_HOLD': '탐사 완료 후 호버',
    'NO_GUIDE_HOLD': '5초 동안 새 탐사 경로를 받지 못함',
    'INVALID_GUIDE_HOLD': '탐사 경로 검증 실패',
    'PREVIEW_BOUNDARY_HOLD': '다음 목표까지의 경로가 탐사 경계를 벗어남',
    'BOUNDARY_HOLD': '기체 위치가 허용된 탐사 경계를 벗어남',
    'PROFILE_FRAME_LOST_HOLD': '출발점 기준 좌표 변환을 사용할 수 없음',
    'PROFILE_FRAME_CHANGED_HOLD': '출발점 기준 좌표 변환이 변경됨',
    'HEIGHT_BAND_CONFLICT': 'EPIC과 SUPER의 허용 고도 범위가 겹치지 않음',
    'MULTIPLE_EPIC_PUBLISHERS_HOLD': '탐사 경로 발행자가 여러 개 감지됨',
    'EPIC_TIMEOUT_HOLD': 'EPIC 상태 수신 시간 초과',
    'EPIC_UNSAFE_HOLD': 'EPIC이 주행을 계속할 수 없는 상태로 전환됨',
    'EPIC_UNEXPLORED_HOLD': '미탐사 구간 도달 불가 · 탐사 보류',
    'CONTROL_NOT_READY_HOLD': '제어 또는 센서 준비 조건이 해제됨',
    'RC7_LOST_HOLD': 'RC7 신호 수신 끊김',
    'RC7_OUTSIDE_MIDDLE_HOLD': 'RC7 스위치가 중간 위치에서 벗어남',
    'BATTERY_HOLD': '배터리 상태 미확인 또는 잔량 조건 미충족',
    'RTH_PREEMPTED': '별도 복귀 명령으로 전환됨',
}


class Telemetry:
    def __init__(self):
        self.lock=threading.RLock();self.data=None;self.rx=None;self.epic=None;self.epic_rx=None
        self.on_epic_end=None
        self.graph={'nodes':[],'publishers':{},'rx':None};self.error=None
    def receive(self,data):
        if not isinstance(data,dict):return
        with self.lock:self.data=deepcopy(data);self.rx=time.monotonic()
    def receive_epic(self,data):
        if not isinstance(data,dict):return
        with self.lock:
            ended=(self.epic or {}).get('active') is True and data.get('active') is False
            self.epic=deepcopy(data);self.epic_rx=time.monotonic()
        if ended and self.on_epic_end:
            self.on_epic_end(data)
    def snapshot(self):
        with self.lock:
            age=time.monotonic()-self.rx if self.rx is not None else None
            graph=deepcopy(self.graph)
            graph['age_s']=time.monotonic()-graph['rx'] if graph['rx'] is not None else None
            graph.pop('rx',None)
            return {'fresh':age is not None and 0<=age<2.,'age_s':age,
                    'data':deepcopy(self.data),'graph':graph,'error':self.error,
                    'epic':{'data':deepcopy(self.epic),'age_s':time.monotonic()-self.epic_rx if self.epic_rx is not None else None,
                            'fresh':self.epic_rx is not None and 0<=time.monotonic()-self.epic_rx<1.}}


class RosTelemetry(Telemetry):
    """One /zav_real/status subscription. No camera/cloud/odom subscription or UART."""
    def __init__(self):
        super().__init__();self.stop_event=threading.Event();self.thread=None
    def start(self, epic_map=None):
        import rclpy
        from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
        from std_msgs.msg import String
        rclpy.init(args=[]);self.ros=rclpy;self.node=rclpy.create_node('argo_web_status')
        def receive(message):
            try:self.receive(json.loads(message.data))
            except (ValueError,TypeError):pass
        self.node.create_subscription(String,'/zav_real/status',receive,
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
        def receive_epic(message):
            try:
                value=json.loads(message.data);stamp=value.get('stamp_ns')
                if type(stamp) is int and 0<=(time.time_ns()-stamp)/1e9<1.:self.receive_epic(value)
            except (ValueError,TypeError,AttributeError):pass
        self.node.create_subscription(String,'/zav/epic/status',receive_epic,
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
        def graph():
            try:
                topics=('/zav_real/status','/zav/lio/odometry','/livox/lidar','/livox/imu','/camera/image_raw',
                        '/cloud_registered_body','/lio/cloud_body','/super_lio/odom','/aft_mapped_to_init','/zav/epic/status','/mission/exploration_path')
                value={'nodes':self.node.get_node_names(),
                       'publishers':{topic:self.node.count_publishers(topic) for topic in topics},'rx':time.monotonic()}
                with self.lock:self.graph=value;self.error=None
            except Exception as error:
                with self.lock:self.error=str(error)
        self.node.create_timer(1.,graph)
        from zav_super.srv import GoForward
        from std_srvs.srv import Trigger
        self.mission_clients={name:self.node.create_client(kind,service) for name,kind,service in (
            ('super_example',GoForward,'/zav/super/go_forward'),
            ('super_patrol',Trigger,'/zav/super/patrol'),
            ('super_rth',Trigger,'/zav/super/return_home'),
            ('fc_reboot',Trigger,'/zav_real/reboot_fc'))}
        self.mission_types={'super_example':GoForward,'super_patrol':Trigger,'super_rth':Trigger,'fc_reboot':Trigger}
        if epic_map is not None:epic_map.attach(self.node)
        def spin():
            while not self.stop_event.is_set() and rclpy.ok():
                try:rclpy.spin_once(self.node,timeout_sec=.1)
                except Exception as error:
                    with self.lock:self.error=str(error)
                    break
        self.thread=threading.Thread(target=spin,name='web-ros-status',daemon=True);self.thread.start()
    def submit_mission(self,action,distance):
        client=self.mission_clients[action]
        if not client.service_is_ready():raise Rejected('명령 서비스가 아직 연결되지 않았습니다. 해당 브리지를 확인하세요.')
        request=self.mission_types[action].Request()
        if action=='super_example':request.distance_m=distance
        return client.call_async(request)
    def close(self):
        self.stop_event.set()
        if self.thread:self.thread.join(timeout=2.)
        if hasattr(self,'node'):self.node.destroy_node()
        if hasattr(self,'ros') and self.ros.ok():self.ros.shutdown()


def read_proc(pid):
    try:
        fields=Path(f'/proc/{pid}/stat').read_text().rsplit(')',1)[1].split()
        return {'pid':pid,'state':fields[0],'pgid':int(fields[2]),'start':fields[19]}
    except (OSError,ValueError,IndexError):return None


def owned_members(job):
    """Verify process-group membership by an inherited per-job tag before signals."""
    members=[]
    for path in Path('/proc').iterdir():
        if not path.name.isdecimal():continue
        info=read_proc(int(path.name))
        if not info or info['pgid']!=job['pgid'] or info['state']=='Z':continue
        try:environment=(path/'environ').read_bytes().split(b'\0')
        except OSError:continue
        if ('ARGO_WEB_JOB_ID='+job['id']).encode() not in environment:
            raise Rejected('이 프로세스 그룹의 소유권을 확인할 수 없어 종료하지 않았습니다.')
        members.append(info)
    return members


JOB_HISTORY_LIMIT = 5
FC_PIPELINE_RESOURCES={'sensors','super_controller','fc_link'}


class Manager:
    def __init__(self,workspace,actions,telemetry,runtime,*,demo=False):
        self.ws=Path(workspace);self.actions=actions;self.telemetry=telemetry
        self.runtime=Path(runtime);self.runtime.mkdir(parents=True,exist_ok=True)
        self.demo=demo;self.demo_mode='disarmed';self.lock=threading.RLock();self.jobs={};self.processes={}
        self.inputs={};self.events=deque(maxlen=80);self.closed=threading.Event()
        self.ledger=self.runtime/'jobs.json'
        self.boundary_file = self.runtime / 'epic-boundaries.json'
        if self.ledger.is_file() and not demo:
            for job in json.loads(self.ledger.read_text()):
                if (job.get('action') in actions and re.fullmatch('[a-f0-9]{32}',job.get('id',''))
                    and type(job.get('pgid')) is int and
                    (job['pgid']>1 or (job.get('backend')=='rpc' and not active_job(job)))):
                    self.jobs[job['id']]=job
        self._prune_jobs()
        self.telemetry.on_epic_end=self._epic_ended
        self.mission_futures={}
        self.thread=threading.Thread(target=self._watch,name='web-process-watch',daemon=True);self.thread.start()
    def event(self,message):
        self.events.append({'time':time.time(),'message':message})
    def _epic_ended(self,data):
        reason=str(data.get('reason') or 'UNKNOWN')
        description=EPIC_END_REASONS.get(reason,'상세 사유 미확인')
        message=f"EPIC 자율탐사 종료 · {description} [{reason}] · FSM {data.get('fsm') or '미확인'}"
        ts=data.get('stamp_ns')
        when=ts/1e9 if type(ts) is int and ts>0 else time.time()
        with self.lock:
            self.event(message)
            for job in self._active():
                if job['action']=='super' and job['started']<=when:
                    job['epic_stop']={'time':when,'message':message}
                    self._write(job,time.strftime('%H:%M:%S',time.localtime(when))+' '+message)
                    self._save()
                    break
    def _prune_jobs(self):
        retained=set()
        for job in self.jobs.values():
            cleanup=job.get('cleanup') or {}
            if cleanup.get('state') in ('waiting_for_command','stopping'):
                retained.add(job['id'])
                for stage in cleanup['stages']:
                    retained.update(stage)
        history=sorted((j for j in self.jobs.values() if not active_job(j)),
                       key=lambda j:j['started'],reverse=True)
        for job in history[JOB_HISTORY_LIMIT:]:
            if job['id'] not in retained:
                del self.jobs[job['id']]

    def _save(self):
        self._prune_jobs()
        if not self.demo:
            atomic_json(self.ledger,list(self.jobs.values()))
    def _logpath(self,job):return self.runtime/(job['id']+'.log')
    def _write(self,job,message):
        with open(self._logpath(job),'a') as output:output.write(message+'\n')
    def _active(self):return [j for j in self.jobs.values() if active_job(j)]
    def epic_map_job(self):
        with self.lock:
            job=next((job for job in self._active() if job['action']=='super'),None)
            if job:
                return (job['id'],job.get('epic_profile') or 'gym',job['started'])
        return None
    def _graph(self):
        graph=self.telemetry.snapshot()['graph']
        return graph if graph.get('age_s') is not None and graph['age_s']<3 else {'nodes':[],'publishers':{}}
    def can_start(self,action,ground_confirmed=False):
        snap=self.telemetry.snapshot();d=snap['data'] or {};off=d.get('offboard') or {}
        active=self._active()
        reboot_pending=any(j['action']=='fc_reboot' and
            (active_job(j) or (j.get('cleanup') or {}).get('state')=='stopping') for j in self.jobs.values())
        if reboot_pending and (action.id=='fc_reboot' or
            set(action.resources)&FC_PIPELINE_RESOURCES or action.category=='bags' or action.motion):
            return 'FC 재부팅 작업 정리 중입니다. 자동 종료가 끝난 뒤 실행하세요.'
        if action.id=='fc_reboot':
            if not snap['fresh'] or not d.get('checks',{}).get('heartbeat'):
                return 'FC 상태를 확인할 수 없습니다. 브리지를 연결하세요.'
            if d.get('armed') is not False:return '시동 ON 상태에서는 FC를 재부팅할 수 없습니다.'
            if d.get('landed') is not True or d.get('landed_fresh') is not True:
                return '착륙 상태가 확인된 경우에만 FC를 재부팅할 수 있습니다.'
            reboot=d.get('fc_reboot') or {}
            if reboot.get('allowed') is not True:return reboot.get('reason') or 'FC 재부팅 서비스를 확인하세요.'
            if any(job['action']=='fc_reboot' for job in active):return 'FC 재부팅 요청이 진행 중입니다.'
            return None
        if action.critical and snap['fresh'] and d.get('armed'):
            return '시동 ON: 센서·브리지 재시작은 착륙·비무장 후 가능합니다.'
        graph_state=snap['graph']
        if not self.demo and action.critical and (graph_state.get('age_s') is None or graph_state['age_s']>=3):
            return 'ROS 노드 조회 대기: 기존 실행 작업을 확인 중입니다.'
        for job in active:
            other=self.actions[job['action']]
            if set(other.resources)&set(action.resources):return f'{other.label} 실행 중입니다. 먼저 해당 작업을 종료하세요.'
        graph=self._graph();pubs=graph['publishers'];nodes=graph['nodes']
        if 'sensors' in action.resources and (pubs.get('/zav/lio/odometry',0)>0 or pubs.get('/livox/lidar',0)>0
                or any(n in nodes for n in ('laserMapping','super_lio_node','zav_super_ommpc'))):
            return '웹 밖에서 센서/추정기가 실행 중입니다. 기존 터미널에서 먼저 종료하세요.'
        if 'fc_link' in action.resources and pubs.get('/zav_real/status',0)>0:
            return '이미 브리지가 실행 중입니다. 기존 브리지를 중복 실행하지 않습니다.'
        if 'camera' in action.resources and (pubs.get('/camera/image_raw',0)>0 or 'mvs_camera' in nodes):
            return '이미 카메라가 실행 중입니다. 기존 카메라를 중복 실행하지 않습니다.'
        if 'zcomm' in action.resources and 'robot_bundle_sender_camlidar' in nodes:
            return '이미 zcomm 전송 노드가 실행 중입니다.'
        if action.id=='super_takeoff':
            if not ground_confirmed:return 'FC 상태 미확인: 지상·비무장·이륙 공간·초기 호버 설정을 확인하세요.'
            if snap['fresh'] and d.get('armed'):return '시동 ON: 자동 이륙 구성은 비무장 상태에서만 시작하세요.'
            return None
        if action.motion:
            epic=snap.get('epic') or {}
            if action.id in ('super_example','super_patrol') and epic.get('fresh') and (epic.get('data') or {}).get('active'):
                return 'EPIC 탐사 중입니다. RC7을 중간에서 빼고 정지한 뒤 새 임무를 시작하세요.'
            if not snap['fresh'] or not d.get('checks',{}).get('heartbeat'):
                return '신선한 FC 상태가 없습니다. 브리지와 state를 확인하세요.'
            if not d.get('armed') or tuple(d.get('px4_mode') or ())!=(6,0):
                return 'Position에서 이륙·정지 후 RC8로 실제 Offboard에 진입하세요.'
            source=off.get('source','legacy')
            if source!=action.profile:return '이 시험과 브리지 종류가 다릅니다. 착륙 후 브리지 종류를 바꾸세요.'
            rth=action.id=='super_rth'
            if not d.get('ready') or d.get('latched') or off.get('stopped') or (not rth and not off.get('hover_ready')):
                return '실제 Offboard 호버링·EV 정상·시험 준비 상태가 필요합니다.'
            controller=off.get('controller') or {};mission=controller.get('mission') or {}
            if rth and (not mission.get('home_valid') or not off.get('auto_land_disarm_s',0)>0):
                return 'RTH 기준점과 COM_DISARM_LAND 양수 확인이 필요합니다. SUPER를 이륙 전에 시작하세요.'
            if rth and mission.get('kind')=='rth':return '이미 RTH 복귀·착륙을 진행 중입니다.'
            if action.id in ('super_example','super_patrol') and controller.get('phase') not in ('HOVER','ENDPOINT_HOLD'):
                return 'SUPER HOVER에서 새 목표를 요청할 수 있습니다.'
            if off.get('command_state')=='running':return '기존 시험이 진행 중입니다.'
        if action.category=='bags' and not self.demo and not all(pubs.get(t,0)>0 for t in ('/livox/lidar','/livox/imu')):
            return 'LiDAR/IMU 발행이 없습니다. 센서를 먼저 실행하세요.'
        if action.id=='px4':
            if snap['fresh'] and d.get('armed'):return 'PX4 USB 콘솔은 지상·비무장 상태에서 사용하세요.'
            if not self.demo and not Path('/dev/ttyACM0').exists():return '/dev/ttyACM0가 없습니다. FC USB 연결이 필요합니다.'
            if not snap['fresh'] and not ground_confirmed:return 'FC 상태 미확인: 지상·프로펠러 제거·비무장 확인이 필요합니다.'
        return None
    def can_stop(self,job,ground_confirmed=False):
        action=self.actions[job['action']];snap=self.telemetry.snapshot();d=snap['data'] or {}
        fc_known=snap['fresh'] and d.get('checks',{}).get('heartbeat')
        if action.once:return '이 명령의 종료는 비행 중단이 아닙니다. RC8 LOW로 조종권을 회수하세요.'
        if action.critical:
            if fc_known and d.get('armed'):return '시동 ON: RC8로 회수·착륙·비무장 후 종료하세요.'
            if not fc_known and not ground_confirmed:return 'FC 상태 미확인: 지상·비무장 확인 후 종료할 수 있습니다.'
            if action.category in ('sensors','auxiliary'):
                if any(self.actions[j['action']].category=='bags' for j in self._active()):
                    return 'bag 저장 종료를 먼저 완료하세요.'
                if any(self.actions[j['action']].category=='bridge' for j in self._active()):
                    return '비무장 후 브리지를 먼저 종료하세요.'
        if action.motion and not action.once:
            if fc_known and d.get('armed') is not False and tuple(d.get('px4_mode') or ())==(6,0):return '시험 중단은 RC8 LOW로 먼저 회수하세요.'
            if not fc_known and not ground_confirmed:return 'FC 상태 미확인: RC8 회수·지상 상태를 확인하세요.'
        return None
    def epic_boundary(self, profile):
        with self.lock:
            config = profile_config(self.ws, profile)
            return boundary_setting(config, read_overrides(self.boundary_file).get(profile))

    def save_epic_boundary(self, profile, boxes):
        with self.lock:
            config = profile_config(self.ws, profile)
            setting = boundary_setting(config, boxes)
            overrides = read_overrides(self.boundary_file)
            if setting['overridden']:
                overrides[profile] = setting['boxes']
            else:
                overrides.pop(profile, None)
            atomic_json(self.boundary_file, overrides)
            return setting

    def start(self,action_id,ground_confirmed=False,*,distance_m=None,hover_thrust=None,epic_profile=None):
        with self.lock:
            if action_id not in self.actions:raise Rejected('알 수 없는 작업입니다.')
            action=self.actions[action_id]
            argv=action.argv;label=action.label
            if action_id=='super':
                epic_profile='gym' if epic_profile is None else epic_profile
                if not isinstance(epic_profile, str) or epic_profile not in PROFILE_FILES:
                    raise Rejected('허용된 EPIC 설정을 선택하세요.')
                argv = tuple(v for v in argv if not v.startswith(
                    ('epic_enabled:=','epic_profile:=','epic_bounds:=','auto_takeoff:=','execute:=')
                )) + ('execute:=true', 'auto_takeoff:=false', 'epic_enabled:=true', f'epic_profile:={epic_profile}')
                override = read_overrides(self.boundary_file).get(epic_profile)
                if override is not None:
                    boxes = validate_boxes(override, profile_config(self.ws, epic_profile))
                    argv += ('epic_bounds:=' + json.dumps(boxes, separators=(',', ':'), allow_nan=False),)
            elif epic_profile is not None:raise Rejected('EPIC 설정은 EPIC + SUPER 실행에만 적용할 수 있습니다.')
            if action_id=='super_example':
                if type(distance_m) not in (int,float) or not math.isfinite(distance_m) or not 0<distance_m<=20:
                    raise Rejected('이동 거리는 0m 초과 20m 이하의 숫자로 입력하세요.')
                distance_m=float(distance_m)
                argv=('ros2','service','call','/zav/super/go_forward','zav_super/srv/GoForward',json.dumps({'distance_m':distance_m},allow_nan=False))
                label=f'SUPER 전방 {distance_m:g}m'
            elif distance_m is not None:raise Rejected('SUPER 전방 이동에만 거리를 지정할 수 있습니다.')
            if action_id=='super_takeoff':
                configured=action.hover_thrust
                if type(configured) not in (int,float) or not math.isfinite(configured) or not .1<=configured<=.8:
                    raise Rejected('기체의 자동 이륙 초기 호버 설정을 확인하세요.')
                if hover_thrust is not None and (type(hover_thrust) not in (int,float) or not math.isfinite(hover_thrust) or abs(hover_thrust-configured)>1e-6):
                    raise Rejected('기체 설정의 초기 호버 기준을 사용합니다. 화면을 새로고침하세요.')
                hover_thrust=configured
                argv=action.argv+(f'hover_thrust:={hover_thrust:.8g}','height:=0.4')
            elif hover_thrust is not None:raise Rejected('자동 이륙에만 호버 추력을 지정할 수 있습니다.')
            reason=self.can_start(action,ground_confirmed)
            if reason:raise Rejected(reason)
            ident=uuid.uuid4().hex
            job={'id':ident,'action':action_id,'label':label,'state':'running','started':time.time(),
                 'ended':None,'returncode':None,'pid':None,'pgid':None,'message':None,'argv':list(argv)}
            if action_id=='fc_reboot':
                pipeline=[j for j in self._active() if
                          set(self.actions[j['action']].resources)&FC_PIPELINE_RESOURCES]
                bridges=[j['id'] for j in pipeline if self.actions[j['action']].category=='bridge']
                sensors=[j['id'] for j in pipeline if j['id'] not in bridges]
                bags=[j['id'] for j in self._active() if self.actions[j['action']].category=='bags'] if sensors else []
                job['cleanup']={'state':'waiting_for_command','stages':[bags,bridges,sensors]}
            if action_id=='super':job['epic_profile']=epic_profile
            if action_id=='super_example':job['distance_m']=distance_m
            if action_id=='super_takeoff':job['hover_thrust']=hover_thrust
            if self.demo:
                self._write(job,'[DEMO] '+json.dumps(job['argv'],ensure_ascii=False))
                job['pid']=job['pgid']=0
            elif action.once and (action.profile=='super' or action.id=='fc_reboot'):
                if not hasattr(self.telemetry,'submit_mission'):raise Rejected('ROS 서비스 연결이 없습니다.')
                self.mission_futures[ident]=self.telemetry.submit_mission(action_id,distance_m)
                job['pid']=job['pgid']=0;job['backend']='rpc'
                self._write(job,'서비스 요청: '+action_id+' (기존 ROS 클라이언트 재사용)')
            else:
                env=os.environ.copy();env['ARGO_WEB_JOB_ID']=ident;env['PYTHONUNBUFFERED']='1'
                with open(self._logpath(job),'ab',buffering=0) as output:
                    process=subprocess.Popen(argv,cwd=self.ws,env=env,stdin=subprocess.PIPE if action.id=='px4' else subprocess.DEVNULL,
                        stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
                job['pid']=job['pgid']=process.pid
                self.processes[ident]=process
                if action.id=='px4':self.inputs[ident]=process.stdin
            self.jobs[ident]=job;self.event(label+' 실행 요청');self._save()
            if self.demo:self._demo_status()
            return deepcopy(job)
    def stop(self,ident,ground_confirmed=False):
        with self.lock:
            job=self.jobs.get(ident)
            if not job:raise Rejected('작업을 찾을 수 없습니다.')
            if job['state'] not in ('running','stopping'):return deepcopy(job)
            reason=self.can_stop(job,ground_confirmed)
            if reason:raise Rejected(reason)
            if job['state']=='stopping':return deepcopy(job)
            if self.demo:job.update(state='stopped',ended=time.time())
            else:
                members=owned_members(job)
                if members:os.killpg(job['pgid'],signal.SIGINT)
                job['state']='stopping'
            self.event(job['label']+' 종료 요청 (SIGINT / 저장 완료 대기)');self._save()
            return deepcopy(job)
    def _advance_reboot_cleanup(self):
        changed=False
        for reboot in self.jobs.values():
            cleanup=reboot.get('cleanup') or {}
            if cleanup.get('state')!='stopping':continue
            stage=None
            error=None
            for ids in cleanup['stages']:
                if any(ident not in self.jobs or self.jobs[ident]['state']=='unmanaged' for ident in ids):
                    error='자동 종료 대상의 프로세스 소유권을 확인할 수 없습니다.'
                    break
                pending=[self.jobs[ident] for ident in ids if active_job(self.jobs[ident])]
                if pending:
                    stage=pending
                    break
            if error:
                cleanup['state']='failed';reboot['message']=error
                self.event('FC 재부팅 자동 종료 실패 · '+error);self._write(reboot,error)
                changed=True
                continue
            if stage is None:
                cleanup['state']='complete'
                reboot['message']='FC 재부팅 명령 전송 후 센서·브리지 자동 종료 완료'
                self.event(reboot['message']);self._write(reboot,reboot['message']);changed=True
                continue
            for target in stage:
                if target['state']=='stopping':continue
                try:
                    # The reboot service accepted only fresh disarmed/on-ground state.
                    # Its successful response authorizes cleanup even after FC telemetry disappears.
                    self.stop(target['id'],ground_confirmed=True)
                    changed=True
                except (Rejected,OSError) as failure:
                    cleanup['state']='failed';reboot['message']='자동 종료 실패 · '+str(failure)
                    self.event(reboot['message']);self._write(reboot,reboot['message']);changed=True
                    break
        return changed

    def diagnostic(self,ident,command):
        with self.lock:
            job=self.jobs.get(ident)
            if not job or job['action']!='px4' or job['state']!='running' or command not in DIAGNOSTICS:
                raise Rejected('허용된 PX4 진단 명령만 사용할 수 있습니다.')
            snap=self.telemetry.snapshot()
            if snap['fresh'] and (snap['data'] or {}).get('armed'):raise Rejected('시동 ON: 콘솔 입력을 보내지 않았습니다.')
            if self.demo:self._write(job,'[DEMO] '+DIAGNOSTICS[command]+'\n진단 응답 예시')
            elif ident not in self.inputs:raise Rejected('재접속한 콘솔은 종료 후 다시 열어주세요.')
            else:self.inputs[ident].write((DIAGNOSTICS[command]+'\n').encode());self.inputs[ident].flush()
            self.event('PX4 진단: '+DIAGNOSTICS[command])
    def logs(self,ident,offset=0):
        with self.lock:
            if ident not in self.jobs:raise Rejected('작업을 찾을 수 없습니다.')
            path=self._logpath(self.jobs[ident])
        if not path.is_file():return {'text':'','offset':0,'truncated':False}
        size=path.stat().st_size;start=min(max(int(offset),0),size);truncated=size-start>65536
        if truncated:start=size-65536
        with open(path,'rb') as source:source.seek(start);data=source.read(65536)
        return {'text':data.decode(errors='replace'),'offset':start+len(data),'truncated':truncated}
    def snapshot(self):
        with self.lock:
            actions=[]
            for action in self.actions.values():
                item=action.public();item['blocked']=self.can_start(action)
                item['dashboard_hidden']=action.id in DASHBOARD_HIDDEN_ACTIONS
                actions.append(item)
            jobs=[]
            ordered=sorted(self.jobs.values(),key=lambda j:j['started'],reverse=True)
            visible=[j for j in ordered if active_job(j)]+[j for j in ordered if not active_job(j)][:JOB_HISTORY_LIMIT]
            for job in visible:
                item=deepcopy(job);item['stop_blocked']=self.can_stop(job)
                jobs.append(item)
            return {'actions':actions,'jobs':jobs,'events':list(reversed(self.events))}
    def _watch(self):
        while not self.closed.wait(.5):
            with self.lock:
                changed=False
                for job in self._active():
                    action=self.actions[job['action']]
                    if self.demo:
                        if action.once and time.time()-job['started']>1.:
                            job.update(state='succeeded',returncode=0,ended=time.time(),message=f"[DEMO] {job.get('distance_m',10):g}m 목표 수락")
                            if action.id=='fc_reboot':
                                job['cleanup']['state']='stopping'
                                job['message']='[DEMO] FC 재부팅 후 작업 자동 종료 중'
                            self._write(job,'[DEMO] success=True; 실제 명령은 전송하지 않음');changed=True
                        continue
                    if job.get('backend')=='rpc':
                        future=self.mission_futures.get(job['id'])
                        if future is not None and future.done():
                            try:
                                result=future.result();ok=bool(result.success);message=result.message
                            except Exception as error:ok=False;message=str(error)
                            job.update(state='succeeded' if ok else 'failed',returncode=0 if ok else 1,ended=time.time(),message=message)
                            if action.id=='fc_reboot':
                                job['cleanup']['state']='stopping' if ok else 'cancelled'
                                if ok:job['message']='FC 재부팅 명령 전송 · 센서·브리지 자동 종료 중'
                            self._write(job,f'success={ok}; {message}');self.mission_futures.pop(job['id'],None);changed=True
                        elif time.time()-job['started']>10.:
                            job.update(state='failed',ended=time.time(),message='서비스 응답 시간 초과. 실제 기체 상태를 확인하세요. 자동 재요청하지 않습니다.')
                            if action.id=='fc_reboot':job['cleanup']['state']='cancelled'
                            self.mission_futures.pop(job['id'],None);changed=True
                        continue
                    process=self.processes.get(job['id'])
                    if process:process.poll()
                    if action.once and job['state']=='running' and time.time()-job['started']>10.:
                        # Only end the one-shot service client, never its controller.
                        # A missing reply is not proof the aircraft did not move.
                        try:
                            if owned_members(job):os.killpg(job['pgid'],signal.SIGINT)
                            job.update(state='stopping',message='요청 응답 시간 초과. 기체 상태를 확인하세요. 자동 재요청하지 않습니다.')
                        except (Rejected,ProcessLookupError):pass
                    try:alive=(process is not None and process.returncode is None) or bool(owned_members(job))
                    except Rejected:
                        job.update(state='unmanaged',ended=time.time(),message='기존 PID 소유권 불일치: 신호를 보내지 않았습니다. 원래 터미널을 확인하세요.')
                        changed=True;continue
                    if alive:continue
                    code=process.returncode if process else None
                    state='stopped' if job['state']=='stopping' else 'exited' if code is None or code==0 and not action.once else 'succeeded' if code==0 else 'failed'
                    if action.id=='super_example':
                        text=self.logs(job['id'])['text']
                        if 'success=True' not in text:
                            state='failed';job['message']='목표 수락을 확인하지 못했습니다. 로그·기체 상태를 확인하세요. 자동 재요청하지 않습니다.'
                    job.update(state=state,returncode=code,ended=time.time());changed=True
                    self.event(job['label']+' '+('종료됨' if state!='failed' else '실패 — 로그 확인'))
                    if job['id'] in self.inputs:
                        self.inputs.pop(job['id']).close()
                    self.processes.pop(job['id'],None)
                changed=self._advance_reboot_cleanup() or changed
                if changed:self._save()
                if self.demo:self._demo_status()
    def _demo_status(self):
        active=self._active();active_actions=[self.actions[j['action']] for j in active]
        has_sensor=any('sensors' in a.resources for a in active_actions);has_camera=any('camera' in a.resources for a in active_actions)
        bridge=next((j for j in active if 'fc_link' in self.actions[j['action']].resources),None)
        self.telemetry.graph={'nodes':[], 'publishers':{'/livox/lidar':int(has_sensor),'/livox/imu':int(has_sensor),
            '/zav/lio/odometry':int(has_sensor),'/camera/image_raw':int(has_camera),'/zav_real/status':int(bridge is not None)},'rx':time.monotonic()}
        epic_job=next((j for j in active if j['action']=='super'),None)
        if epic_job:self.telemetry.receive_epic({'enabled':True,'profile':epic_job.get('epic_profile','gym'),
            'active':False,'fsm':'WAIT_TRIGGER','fsm_fresh':True,'state':'READY_RC7',
            'reason':'DEMO_ONLY','blocked_by':'','rc7_pwm':1000,'rc7_fresh':True,'edge_armed':True,'leg':0,'legs':0})
        if not bridge:return
        profile=self.actions[bridge['action']].profile
        d={'ready':True,'latched':False,'armed':self.demo_mode!='disarmed','mode':'LIVE','px4_mode':[6,0] if self.demo_mode=='offboard' else [3,0],
           'phase':'NORMAL_EV_ONLY','checks':{'heartbeat':True},'blocked_by':[],'reasons':[],
           'odom_age_limit_ms':250,'offboard':{'enabled':True,'source':profile,'phase':'SUPER_HOVER' if profile=='super' else 'OFFBOARD_HOVER_READY',
           'hover_ready':True,'stopped':False,'rc_pwm':2000,'fc_mode':[6,0],'controller':{'phase':'HOVER','solver_ms':5.2,'position':[0.,0.,2.],'goal':[10.,0.,2.]},
           'horizontal_speed_m_s':.04,'thrust':.30,'hover_thrust':.30,'local_age_s':.04,'setpoint_age_s':.02,'controller_age_s':.02,'sent':500,'auto_land_disarm_s':2.},
           'telemetry':{'battery_fresh':True,'battery':{'voltage_v':24.1,'remaining_pct':81,'charge_state':1},
           'odometry':{'hz':197.4,'age_median_ms':6,'age_max_ms':32,'last_measurement_age_ms':9},'messages':[]}}
        d['offboard']['controller']['mission']={'kind':'none','leg':0,'legs':0,'complete':False,'home_valid':True,'home':[0.,0.,0.],'home_yaw':0.}
        if bridge['action']=='super_takeoff':
            d['offboard'].update(hover_thrust=bridge['hover_thrust'],thrust=bridge['hover_thrust'])
            d['offboard']['controller']['position']=[0.,0.,.4];d['offboard']['controller']['goal']=[10.,0.,.4]
        for job in reversed(list(self.jobs.values())):
            if job['state']=='succeeded' and job['action'] in ('super_patrol','super_rth'):
                kind='patrol' if job['action']=='super_patrol' else 'rth'
                d['offboard']['controller']['mission'].update(kind=kind,leg=2,legs=4 if kind=='patrol' else 2)
                d['offboard']['controller']['phase']='TRACKING'
                if kind=='patrol':
                    d['offboard']['controller']['position']=[7.,-3.,.4];d['offboard']['controller']['goal']=[7.,-7.,.4]
                d['offboard']['phase']='SUPER_TRACKING';break
        if self.demo_mode!='offboard':
            d['offboard']['hover_ready']=False;d['offboard']['fc_mode']=[3,0]
            d['offboard']['phase']=('SUPER_READY_RC8' if profile=='super' else 'READY_FOR_RC8_HIGH') if self.demo_mode=='position' else ('SUPER_WAIT_POSITION_HOVER' if profile=='super' else 'WAITING')
        if self.demo_mode!='stale':self.telemetry.receive(d)
    def close(self):
        # Deliberately leave detached ROS jobs alive. Closing a browser/server is
        # never a landing, mode-change, or automatic SIGINT of a flying bridge.
        self.closed.set();self.thread.join(timeout=2.)
        with self.lock:self._save()
