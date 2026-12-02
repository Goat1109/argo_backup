"""Hardware SUPER + OMMPC. Optional EPIC guides; no simulator, UART, automatic arm or takeoff."""
from pathlib import Path
import hashlib
import json
import tempfile
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction,GroupAction,IncludeLaunchDescription,LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


from zav_real_control.epic_bounds import (
    COMMON_PROFILE, DOORWAY_PROFILE, STAIRCASE_PROFILE, PROFILE_FILES, validate_boxes,
)

DEFAULT_ADAPTER_BACKEND = 'cpp'


def setup(context):
    share=Path(get_package_share_directory('zav_super'));control=Path(get_package_share_directory('zav_real_control'))
    arg=lambda n:LaunchConfiguration(n).perform(context)
    estimator=arg('estimator');execute=arg('execute').lower() in ('true','1')
    epic_enabled=arg('epic_enabled').lower()=='true'
    epic_backend=context.launch_configurations.get('epic_backend','upstream')
    if epic_backend not in ('upstream','legacy'):
        raise ValueError('Unknown EPIC backend')
    lio_adapter_backend = context.launch_configurations.get('lio_adapter_backend', DEFAULT_ADAPTER_BACKEND)
    epic_frame_backend = context.launch_configurations.get('epic_frame_adapter_backend', DEFAULT_ADAPTER_BACKEND)
    if any(backend not in ('python', 'cpp') for backend in (lio_adapter_backend, epic_frame_backend)):
        raise ValueError('Unknown LIO or EPIC frame adapter backend')
    takeoff_height=float(arg('takeoff_height') or ('0.72' if epic_enabled else '0.4'))
    if not .3<=takeoff_height<=2.:
        raise ValueError('Takeoff height must be 0.3..2m')
    source=Path(arg('common_config')).expanduser().resolve()
    values=yaml.safe_load(source.read_text())
    # Per-profile limits apply to the generated SUPER configuration as well as
    # the EPIC controller. Profiles without overrides retain the common values.
    boundary_override = context.launch_configurations.get('epic_bounds', '')
    if boundary_override and not epic_enabled:
        raise ValueError('An EPIC boundary override requires EPIC to be enabled')
    if epic_enabled:
        profile = arg('epic_profile')
        if profile not in PROFILE_FILES:
            raise ValueError('Unknown EPIC profile')
        if profile in (STAIRCASE_PROFILE, COMMON_PROFILE) and epic_backend != 'upstream':
            raise ValueError(f'The {profile} profile requires the upstream EPIC backend')
        epic_share = Path(get_package_share_directory('epic_ros2'))
        epic_config = epic_share / 'config' / PROFILE_FILES[profile]
        epic_document = yaml.safe_load(epic_config.read_text())
        config = epic_document['/**']['ros__parameters']
        if boundary_override:
            boxes = validate_boxes(json.loads(boundary_override), config)
            for index, box in enumerate(boxes):
                for edge, values_override in box.items():
                    config[f'box_{index}.{edge}'] = values_override
        if profile == DOORWAY_PROFILE:
            common_max_vel = float(values['traj_opt']['boundary']['max_vel'])
            source = (share / 'config' / PROFILE_FILES[profile]).resolve()
            values = yaml.safe_load(source.read_text())
            boundary = values['traj_opt']['boundary']
            # The web speed setting can limit or disable the doorway profile.
            boundary['max_vel'] = min(common_max_vel, float(boundary['max_vel']))
        elif values['traj_opt']['boundary'].get('use_profile_max_vel', True) and 'hardware.max_vel' in config:
            values['traj_opt']['boundary']['max_vel'] = float(config['hardware.max_vel'])
        if 'hardware.max_vel_cap' in config:
            boundary = values['traj_opt']['boundary']
            max_vel_cap = float(config['hardware.max_vel_cap'])
            if not 0. < max_vel_cap < float('inf'):
                raise ValueError('Invalid EPIC profile speed cap')
            boundary['max_vel'] = min(float(boundary['max_vel']), max_vel_cap)
        if 'hardware.virtual_ceil_height' in config:
            values['rog_map']['virtual_ceil_height'] = float(config['hardware.virtual_ceil_height'])
    max_vel=float(values['traj_opt']['boundary']['max_vel'])
    if max_vel <= 0:
        raise ValueError('SUPER 최대 속도가 0 m/s입니다. 이동하려면 양수로 저장한 뒤 다시 실행하세요.')
    # Keep common-file tuning and map its I/O to the hardware adapter.
    values['fsm']['click_goal_topic']='/zav/super/goal'
    values['rog_map']['ros_callback'].update(cloud_topic='/argo/super/cloud_world',odom_topic='/argo/super/odom')
    values['rog_map']['visualization']['frame_id']='world'
    run=Path(tempfile.mkdtemp(prefix='zav-super-hardware-'))
    effective=run/'common.yaml';effective.write_text(yaml.safe_dump(values,sort_keys=False))
    (run/'provenance.json').write_text(json.dumps({'source':str(source),'sha256':hashlib.sha256(source.read_bytes()).hexdigest(),'vehicle':'argo_v1','estimator':estimator,'execute':execute,'takeoff_height_m':takeoff_height},indent=2))
    actions=[LogInfo(msg=f'SUPER common config: {effective}; estimator={estimator}; execute={execute}')]
    record_camera=context.launch_configurations.get('record_camera','false').lower() in ('true','1')
    if estimator=='super_lio':
        sensor=yaml.safe_load((control/'config/super_lio_mid360s.yaml').read_text())
        sensor['/**']['ros__parameters'].update(values.get('super_lio',{}).get('ros__parameters',{}))
        sensor['/**']['ros__parameters'].update({'lio.output.map':True,'lio.output.dense':True})
        sensorpath=run/'super_lio.yaml';sensorpath.write_text(yaml.safe_dump(sensor))
        sensor_arguments = {'config':str(sensorpath),'planner_cloud':'true','rviz':'false',
                            'camera':str(record_camera).lower(),'start_fc_bridge':'false',
                            'start_driver':arg('start_driver')}
        if lio_adapter_backend == 'cpp':
            raw_value = context.launch_configurations.get('ev_raw_timestamps', arg('start_driver'))
            sensor_arguments.update(adapt_odometry='false', ev_raw_timestamps=raw_value)
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(control/'launch/sensors_super_lio.launch.py')),
            launch_arguments=sensor_arguments.items()))
        if lio_adapter_backend == 'cpp':
            actions.append(Node(package='zav_super', executable='super_lio_adapter_cpp', output='screen',
                                parameters=[{'raw_timestamps': raw_value.lower() in ('true', '1')}]))
    elif estimator in ('lio','livo'):
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(control/'launch/sensors_lio.launch.py')),
            launch_arguments={'camera':'true' if estimator=='livo' else 'false','record_camera':str(record_camera).lower(),'start_fc_bridge':'false','start_driver':arg('start_driver')}.items()))
    if context.launch_configurations.get('start_fc_bridge','false').lower() in ('true','1'):
        actions.append(GroupAction(actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(control/'launch/rc_flight.launch.py')),
            launch_arguments={'config':arg('hardware_config'),'publish':'true','offboard':'true',
                              'offboard_source':'super','takeoff_height':str(takeoff_height),
                              'ev_raw_timestamps':arg('start_driver') if estimator=='super_lio' else 'false'}.items())]))
    cloud=arg('cloud_topic') or ('/super_lio/cloud_world' if estimator=='super_lio' else '/cloud_registered')
    frame=arg('cloud_frame') or ('world' if estimator=='super_lio' else 'camera_init')
    parameters=values['argo_ommpc_px4']['ros__parameters']
    parameters={**parameters,'trajectory_max_vel':max_vel}
    direct_default=parameters.pop('direct_super_lio_odom',False)
    direct_mode=context.launch_configurations.get('direct_super_lio_odom','auto').lower()
    direct_compatible=(estimator=='super_lio' and arg('odom_topic')=='/zav/lio/odometry'
                       and parameters.get('tracking_backend','ommpc')=='ommpc')
    if direct_mode=='true' and not direct_compatible:
        raise ValueError('Direct odometry requires OMMPC, Super-LIO and its standard odometry path')
    adapter_backend = context.launch_configurations.get('super_adapter_backend', DEFAULT_ADAPTER_BACKEND)
    if adapter_backend not in ('python', 'cpp'):
        raise ValueError('Unknown SUPER adapter backend')
    direct_odometry = direct_compatible and (direct_mode=='true' or (direct_mode=='auto' and direct_default is True))
    if direct_odometry or adapter_backend == 'cpp':
        from zav_real_control.config import load_config
        hardware = load_config(arg('hardware_config'))
    direct_parameters={}
    if direct_odometry:
        direct_parameters={
            'direct_super_lio_odom':True,
            'direct_body_from_imu_q_wxyz':[float(v) for v in hardware['body_from_imu_q_wxyz']],
            'direct_imu_position_body_flu_m':[float(v) for v in hardware['imu_position_body_flu_m']],
        }
    # Legacy simulator-only switches intentionally not passed to the hardware wrapper.
    parameters={k:v for k,v in parameters.items() if k not in ('use_px4_landing','allow_terminal_hold')}
    # Planner and mission supervisor must judge the same accepted goal/limits.
    parameters.update({key:float(values['fsm'].get(key,default)) for key,default in (
        ('goal_position_tolerance',.1),('goal_speed_tolerance',.1),('goal_snap_max_distance',.3),('terminal_settle_time_s',3.))})
    epic_parameters={'epic_enabled':epic_enabled}
    planner_parameters={}
    if epic_enabled:
        floor=float(values['rog_map']['virtual_ground_height'])+.2
        ceiling=float(values['rog_map']['virtual_ceil_height'])-.5
        # YAML flight heights live in PROFILE coordinates. Their intersection
        # with WORLD limits can only be calculated after the ground anchor.
        flight_min=float(config.get('flight_height.min_z',.3))
        flight_max=float(config.get('flight_height.max_z',9.5))
        if floor>=ceiling or flight_min>=flight_max:raise ValueError('Invalid EPIC/SUPER height limits')
        height_margin=.03
        planner_parameters={'flight_height_guard_enabled':True,
            'flight_floor':floor+height_margin,'flight_ceiling':ceiling-height_margin,
            'mission_envelope_enabled':True,'mission_flight_min':flight_min,'mission_flight_max':flight_max,
            'mission_bounds_lower':[float(v) for i in range(config['box_num']) for v in config[f'box_{i}.down']],
            'mission_bounds_upper':[float(v) for i in range(config['box_num']) for v in config[f'box_{i}.up']]}
        epic_parameters.update(epic_path_max_acc=float(values['traj_opt']['boundary']['max_acc']),
            epic_path_max_jerk=float(values['traj_opt']['boundary']['max_jerk']),
            trajectory_max_vel=float(values['traj_opt']['boundary']['max_vel']),
            trajectory_max_acc=float(values['traj_opt']['boundary']['max_acc']),
            trajectory_max_jerk=float(values['traj_opt']['boundary']['max_jerk']))
        seed=json.loads((share/'config/automatic_takeoff.json').read_text())['hover_thrust']
        if type(seed) not in (int,float) or not .1<=seed<=.8:
            raise ValueError('Invalid aircraft ground takeoff thrust')
        epic_parameters['rc_ground_hover_thrust']=float(seed)
        epic_parameters.update(epic_frame_required=True,epic_profile=profile,epic_floor=floor,epic_ceiling=ceiling,
            epic_flight_min=flight_min,epic_flight_max=flight_max,
            epic_bounds_lower=[float(v) for i in range(config['box_num']) for v in config[f'box_{i}.down']],
            epic_bounds_upper=[float(v) for i in range(config['box_num']) for v in config[f'box_{i}.up']])
        single_floor = profile in ('frontier_single_floor', DOORWAY_PROFILE)
        reference=[-3.26924,-.05305,.18920] if single_floor else [0.,0.,0.]
        # Single-floor hardware starts nose-on to the connector, perpendicular to the main corridor (+Y).
        reference_yaw=-180.0 if single_floor else 0.
        provenance=json.loads((run/'provenance.json').read_text())
        effective_epic = epic_config
        if boundary_override:
            effective_epic = run / 'epic.yaml'
            effective_epic.write_text(yaml.safe_dump(epic_document, sort_keys=False))
        provenance['epic']={'profile':profile,'backend':epic_backend,'source':str(epic_config),'sha256':hashlib.sha256(epic_config.read_bytes()).hexdigest(),
            'effective_config':str(effective_epic),'boundary_override':bool(boundary_override),
            'bounds_lower':epic_parameters['epic_bounds_lower'],'bounds_upper':epic_parameters['epic_bounds_upper'],
            'reference_position':reference,'reference_yaw_deg':reference_yaw,'flight_min':flight_min,'flight_max':flight_max,
            'world_floor':floor,'world_ceiling':ceiling,'height_margin_m':height_margin,
            'relative_to_ground_start':True,
            'max_vel':float(values['traj_opt']['boundary']['max_vel']),
            'max_acc':float(values['traj_opt']['boundary']['max_acc']),
            'max_jerk':float(values['traj_opt']['boundary']['max_jerk']),
            'fixed_height_enabled':bool(config.get('ViewpointManager.fixed_height_enabled',False)),
            'nominal_profile_z':float(config.get('ViewpointManager.fixed_height',1.7))}
        (run/'provenance.json').write_text(json.dumps(provenance,indent=2))
        frame_package = 'zav_super' if epic_frame_backend == 'cpp' else 'zav_real_control'
        frame_executable = 'epic_frame_adapter_cpp' if epic_frame_backend == 'cpp' else 'epic_frame_adapter'
        actions.append(Node(package=frame_package,executable=frame_executable,output='screen',parameters=[{
            'use_sim_time':False,'reference_position':reference,'reference_yaw_deg':reference_yaw}]))
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(epic_share/'launch/hardware.launch.py')),
            launch_arguments={'config':str(effective_epic),'backend':epic_backend,'flight_min':str(flight_min),'flight_max':str(flight_max),
                'max_vel':str(values['traj_opt']['boundary']['max_vel']),
                'max_acc':str(values['traj_opt']['boundary']['max_acc']),'max_jerk':str(values['traj_opt']['boundary']['max_jerk']),
                'world_floor':str(floor),'world_ceiling':str(ceiling),'height_margin':str(height_margin)}.items()))
        actions.append(LogInfo(msg=f'EPIC profile={profile}; backend={epic_backend}; file={effective_epic}; profile flight Z={flight_min}..{flight_max}m; takeoff hover={takeoff_height:g}m above launch; fixed ground-start transform + independent world height guards'))
    adapter_parameters = {'use_sim_time':False, 'odom_topic':arg('odom_topic'), 'cloud_topic':cloud, 'cloud_frame':frame}
    if adapter_backend == 'cpp':
        adapter_package, adapter_executable = 'zav_super', 'super_adapter_cpp'
        adapter_parameters.update(
            odom_parent=hardware['odom_parent'], odom_child=hardware['odom_child'],
            body_from_imu_q_wxyz=[float(v) for v in hardware['body_from_imu_q_wxyz']],
            imu_position_body_flu_m=[float(v) for v in hardware['imu_position_body_flu_m']])
    else:
        adapter_package, adapter_executable = 'zav_real_control', 'super_adapter'
        adapter_parameters['config_file'] = arg('hardware_config')
    actions.extend([
        Node(package=adapter_package, executable=adapter_executable, output='screen', parameters=[adapter_parameters]),
        Node(package='super_planner',executable='fsm_node',output='screen',parameters=[{
            'use_sim_time':False,'argo_mission_gate':False,'config_name':str(effective),**planner_parameters}]),
        Node(package='zav_super',executable='super_ommpc',output='screen',parameters=[parameters,epic_parameters,{
            'use_sim_time':False,'execute':execute,'distance_m':float(arg('distance')),
            **direct_parameters,'auto_takeoff':arg('auto_takeoff').lower()=='true','takeoff_height':takeoff_height}])])
    return actions


def generate_launch_description():
    share=Path(get_package_share_directory('zav_super'));control=Path(get_package_share_directory('zav_real_control'))
    return LaunchDescription([
        DeclareLaunchArgument('estimator',default_value='super_lio',choices=['super_lio','lio','livo','external']),
        DeclareLaunchArgument('epic_enabled',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('epic_profile',default_value='gym',choices=list(PROFILE_FILES)),
        DeclareLaunchArgument('epic_bounds',default_value='',description='Optional JSON boundary boxes for the selected profile'),
        DeclareLaunchArgument('epic_backend',default_value='upstream',choices=['upstream','legacy']),
        DeclareLaunchArgument('super_adapter_backend',default_value=DEFAULT_ADAPTER_BACKEND,choices=['python','cpp']),
        DeclareLaunchArgument('lio_adapter_backend',default_value=DEFAULT_ADAPTER_BACKEND,choices=['python','cpp']),
        DeclareLaunchArgument('epic_frame_adapter_backend',default_value=DEFAULT_ADAPTER_BACKEND,choices=['python','cpp']),
        DeclareLaunchArgument('execute',default_value='false'),
        DeclareLaunchArgument('direct_super_lio_odom',default_value='auto',choices=['auto','false','true'],
                              description='Use direct Super-LIO odometry in OMMPC. Auto follows common.yaml.'),
        DeclareLaunchArgument('auto_takeoff',default_value='false'),
        DeclareLaunchArgument('takeoff_height',default_value='',
                              description='Hover height above launch in metres (EPIC defaults to 0.72; other runs to 0.4)'),
        DeclareLaunchArgument('distance',default_value='10.0'),
        DeclareLaunchArgument('common_config',default_value=str(share/'config/common.yaml')),
        DeclareLaunchArgument('hardware_config',default_value=str(control/'config/hardware.yaml')),
        DeclareLaunchArgument('start_fc_bridge',default_value='false'),
        DeclareLaunchArgument('record_camera',default_value='false'),
        DeclareLaunchArgument('start_driver',default_value='true'),
        DeclareLaunchArgument('odom_topic',default_value='/zav/lio/odometry'),
        DeclareLaunchArgument('cloud_topic',default_value=''),
        DeclareLaunchArgument('cloud_frame',default_value=''),
        OpaqueFunction(function=setup)])
