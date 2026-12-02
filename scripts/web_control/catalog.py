"""Explicit action catalogue. Browser input never becomes a shell command."""
from dataclasses import dataclass, asdict, replace
from pathlib import Path
import json
import math
import shlex


@dataclass(frozen=True)
class Action:
    id: str
    label: str
    category: str
    description: str
    argv: tuple
    resources: tuple = ()
    profile: str = ''
    critical: bool = False
    once: bool = False
    motion: bool = False
    hover_thrust: float = None

    def public(self):
        result = asdict(self)
        result['command'] = shlex.join(self.argv)
        return result


def catalogue(workspace, bashrc=None):
    ws = Path(workspace)
    # Same aircraft setting as super_takeoff.launch.py; never guess from FC telemetry.
    try:
        takeoff_hover=json.loads((ws/'src/zav_super/config/automatic_takeoff.json').read_text())['hover_thrust']
        if type(takeoff_hover) not in (int,float) or not math.isfinite(takeoff_hover) or not .1<=takeoff_hover<=.8:
            takeoff_hover=None
    except (OSError,ValueError,KeyError,TypeError):
        takeoff_hover=None
    launch = ('ros2', 'launch')
    sensor = launch+('zav_real_control', 'sensors_lio.launch.py')
    super_lio = launch+('zav_real_control', 'sensors_super_lio.launch.py')
    fast_config = f'livo_config:={ws}/src/FAST-LIVO2/config/zenith.yaml'
    actions = [
        Action('super_takeoff','자동 이륙 · 40cm 호버링','autoflight','SUPER·브리지 함께 준비 → 정상 시동 → Offboard → 수직 상승',
               launch+('zav_super','super_takeoff.launch.py'),('sensors','super_controller','fc_link'),'super',True,motion=True,hover_thrust=takeoff_hover),
        Action('super', 'EPIC + SUPER 자율탐사', 'sensors', '선택한 경계에서 EPIC 탐사',
               launch+('zav_super','super_navigation.launch.py','execute:=true'), ('sensors','super_controller'), 'super', True),
        Action('livo', 'FAST-LIVO', 'sensors', 'LiDAR + IMU + 카메라 융합', sensor+('camera:=true',fast_config), ('sensors','camera'), 'legacy', True),
        Action('lio', 'FAST-LIO 모드', 'sensors', '기존 FAST-LIVO2의 LiDAR + IMU 모드', sensor+(fast_config,), ('sensors',), 'legacy', True),
        Action('super_livo', 'SUPER-LIO + 카메라', 'sensors', 'SUPER-LIO 추정 · 카메라는 기록용', super_lio+('camera:=true',), ('sensors','camera'), 'legacy', True),
        Action('super_lio', 'SUPER-LIO', 'sensors', 'LiDAR + IMU 추정', super_lio, ('sensors',), 'legacy', True),
        Action('camera', '카메라 단독', 'auxiliary', 'SUPER 자율주행·LIO에 영상 기록/zcomm용 카메라 추가',
               launch+('mvs_ros2_driver','zenith_camera.launch.py'),('camera',),critical=True),
        Action('fc_reboot','FC 재부팅','maintenance','착륙·시동 해제 확인 후 FC 재부팅',
               ('ros2','service','call','/zav_real/reboot_fc','std_srvs/srv/Trigger','{}'),
               ('fc_reboot',),'fc',once=True),
        Action('bridge', 'SUPER 브리지', 'bridge', '단일 FC 링크 · SUPER 추종 명령',
               launch+('zav_real_control','rc_flight.launch.py','publish:=true','offboard:=true','offboard_source:=super'), ('fc_link',), 'super', True),
        Action('bridge_legacy', '기존 시험 브리지', 'bridge', 'go_front · 정사각형 · 원 시험용',
               launch+('zav_real_control','rc_flight.launch.py','publish:=true','offboard:=true','offboard_source:=legacy'), ('fc_link',), 'legacy', True),
        Action('super_example', 'SUPER 전방 이동', 'missions', '거리 입력 · 장애물 회피 후 끝점 유지',
               ('ros2','service','call','/zav/super/go_front','std_srvs/srv/Trigger','{}'), ('mission',), 'super', False, True, True),
        Action('super_patrol','Patrol · 7m 정사각형','missions','앞·오른쪽·뒤·왼쪽 · 바깥쪽을 보며 각 코너 정지',
               ('ros2','service','call','/zav/super/patrol','std_srvs/srv/Trigger','{}'),('mission',),'super',False,True,True),
        Action('super_rth','RTH · 출발점 복귀·착륙','missions','출발점으로 복귀 후 착륙',
               ('ros2','service','call','/zav/super/return_home','std_srvs/srv/Trigger','{}'),('return_request',),'super',False,True,True),
    ]
    for name, label, description in (
        ('go_front','앞으로 5m','전방 직선 이동'),('go_right','오른쪽 5m','우측 직선 이동'),
        ('go_back','뒤로 5m','후방 직선 이동'),('go_left','왼쪽 5m','좌측 직선 이동'),
        ('waypoint_square','정사각형','5m 변 · 정지 후 90° 회전'),('waypoint_circle','원 비행','반지름 2.5m')):
        actions.append(Action(name,label,'missions',description,
            launch+('zav_real_control','offboard_test.launch.py',f'test:={name}','execute:=true'), ('mission',),'legacy',motion=True))
    for name, mode, label in (('bag_livo','livo','FAST-LIVO'),('bag_lio','lio','FAST-LIO'),
                              ('bag_superlivo','superlivo','SUPER-LIO + 카메라'),('bag_superlio','superlio','SUPER-LIO'),('bag_epic','epic','EPIC 디버깅')):
        actions.append(Action(name,label+' 녹화','bags',
                              ('원시 센서 + EPIC·SUPER·FC 상태/경로/제어/TF' if mode=='epic' else '원시 LiDAR · IMU · 카메라')+' / argo_ws/bags',
                              (str(ws/'scripts/run_bag.sh'),mode),('recorder',)))
    for name, mode, label in (('zcomm_fast_livo','fast_livo','FAST-LIVO 전송'),('zcomm_super_lio','super_lio','SUPER-LIO 전송')):
        actions.append(Action(name,label,'comm','기존 YAML의 서버·토픽·보정 설정 사용',
            launch+('robot_bundle_sender_camlidar','robot_bundle_sender_camlidar.launch.py',f'mode:={mode}'),('zcomm',)))
    actions.append(Action('px4','PX4 진단 콘솔','diagnostics','USB /dev/ttyACM0 · 읽기 전용 진단 명령',
        ('python3','-u',str(ws/'firmware_build/PX4-Autopilot/Tools/mavlink_shell.py'),'/dev/ttyACM0'),('fc_usb',)))
    # Honour arguments in the existing aliases, but only for known executables.
    # No eval, shell=True, command substitution, or browser-provided executable.
    aliases = {}
    if bashrc and Path(bashrc).is_file():
        for line in Path(bashrc).read_text().splitlines():
            try:
                words = shlex.split(line, comments=True)
                if len(words)==2 and words[0]=='alias' and '=' in words[1]:
                    name,value=words[1].split('=',1);aliases[name]=tuple(shlex.split(value))
            except ValueError:
                continue
    result = {}
    for action in actions:
        argv=aliases.get(action.id)
        if argv:
            if action.category in ('sensors','bridge','missions','comm') and action.id not in ('super_patrol','super_rth'):
                prefix = action.argv[:4] if action.id!='super_example' else action.argv[:5]
                same_test=action.category!='missions' or action.id=='super_example' or f'test:={action.id}' in argv
                if argv[:len(prefix)]==prefix and same_test:
                    action=replace(action,argv=argv)
            # Bag scripts and PX4 USB console stay pinned to this workspace.
        if action.id=='bridge':
            profile='super' if 'offboard_source:=super' in action.argv else 'legacy'
            action=replace(action,profile=profile,label='SUPER 브리지' if profile=='super' else '기존 시험 브리지')
        if action.category=='sensors':
            options={'start_fc_bridge':'true'}
            if action.id=='super_lio' or action.id=='super_livo':
                options.update(camera='true',start_camera='true')
            elif action.id=='super':
                options.update(record_camera='true')
                # External odometry has no managed estimator/camera process.
                if 'estimator:=external' in action.argv:
                    options['estimator']='super_lio'
            else:
                options.update(camera='true' if action.id=='livo' else 'false',
                               record_camera='true',start_camera='true')
            argv=tuple(arg for arg in action.argv if arg.split(':=',1)[0] not in options)
            argv+=tuple(f'{key}:={value}' for key,value in options.items())
            action=replace(action,argv=argv,resources=tuple(dict.fromkeys((*action.resources,'camera','fc_link'))))
        result[action.id]=action
    return result


DASHBOARD_HIDDEN_ACTIONS = {'super_livo','camera','super_takeoff','bridge','bridge_legacy'}


DIAGNOSTICS = {'version':'ver all','hardware':'ver hw','mavlink':'mavlink status',
               'ekf':'ekf2 status','commander':'commander status'}
