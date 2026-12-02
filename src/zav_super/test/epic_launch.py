#!/usr/bin/env python3
"""Validate launch composition without executing actions or starting ROS nodes."""
import importlib.util,json,tempfile
from pathlib import Path
from unittest.mock import patch
import yaml
from launch import LaunchContext

root=Path(__file__).resolve().parents[3]
def load(path):
    spec=importlib.util.spec_from_file_location('launch_under_test',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module);return module
module=load(root/'src/zav_super/launch/super_navigation.launch.py')
ctx=LaunchContext()
ctx.launch_configurations.update(estimator='external',execute='true',common_config=str(root/'src/zav_super/config/common.yaml'),
    hardware_config=str(root/'src/zav_real_control/config/hardware.yaml'),cloud_topic='',cloud_frame='',
    odom_topic='/zav/lio/odometry',distance='10.',auto_takeoff='false',takeoff_height='.4',start_driver='false',epic_enabled='true')
profiles={'gym':('gym-hardware.yaml',.3,10.0),'frontier_whole':('frontier_bounds.yaml',.3,9.5),
    'common':('common-hardware.yaml',.3,3.0),
    'frontier_single_floor':('frontier-first-floor-sim.yaml',1.2,1.6),
    'frontier_single_floor_doorway':('frontier-first-floor-doorway.yaml',1.2,1.6),
    'forest':('forest-launch-local.yaml',1.2,1.8),
    'staircase':('staircase-launch-local.yaml',.3,10.0)}
for key,(name,low,high) in profiles.items():
    ctx.launch_configurations['epic_profile']=key
    nodes=[]
    with tempfile.TemporaryDirectory() as temp,patch.object(module,'Node',side_effect=lambda **kw:nodes.append(kw) or kw),patch.object(module,'get_package_share_directory',side_effect=lambda package:str(root/'src'/package)),patch.object(module.tempfile,'mkdtemp',return_value=temp):
        values=yaml.safe_load((root/'src/zav_super/config/common.yaml').read_text())
        values['rog_map']['virtual_ceil_height']=10.
        if key in ('frontier_single_floor_doorway', 'staircase'):
            values['traj_opt']['boundary']['max_vel'] = 0.4
        source=Path(temp)/'source.yaml';source.write_text(yaml.safe_dump(values))
        ctx.launch_configurations['common_config']=str(source)
        actions=module.setup(ctx)
    assert [n['executable'] for n in nodes]==['epic_frame_adapter_cpp','super_adapter_cpp','fsm_node','super_ommpc']
    params=nodes[-1]['parameters'][1]
    assert params['epic_frame_required'] and params['epic_enabled'] and params['epic_profile']==key
    assert params['epic_flight_min']==low and params['epic_flight_max']==high
    source=yaml.safe_load((root/'src/epic_ros2/config'/name).read_text())['/**']['ros__parameters']
    assert len(params['epic_bounds_lower'])==source['box_num']*3
    assert params['epic_bounds_lower'][:3]==source['box_0.down']
    if key == 'gym':
        assert params['epic_bounds_upper'][:3] == [36.0, 30.0, 16.5]
    assert nodes[-1]['parameters'][-1]['auto_takeoff'] is False
    single_floor = key in ('frontier_single_floor','frontier_single_floor_doorway')
    frame = nodes[0]['parameters'][0]
    assert frame['reference_position'] == ([-3.26924,-.05305,.18920] if single_floor else [0.,0.,0.])
    assert frame['reference_yaw_deg'] == (-180.0 if single_floor else 0.)
    if key in ('frontier_single_floor_doorway', 'staircase'):
        assert params['trajectory_max_vel'] == 0.4
# Profile values must not be clipped by WORLD numbers before anchoring.
ctx.launch_configurations['common_config']=str(root/'src/zav_super/config/common.yaml')
for profile,(_,low,high) in profiles.items():
    ctx.launch_configurations['epic_profile']=profile;nodes=[]
    with tempfile.TemporaryDirectory() as temp,patch.object(module,'Node',side_effect=lambda **kw:nodes.append(kw) or kw),patch.object(module,'get_package_share_directory',side_effect=lambda package:str(root/'src'/package)),patch.object(module.tempfile,'mkdtemp',return_value=temp):
        module.setup(ctx)
        assert nodes[-1]['parameters'][1]['epic_flight_min']==low
        assert nodes[-1]['parameters'][1]['epic_flight_max']==high
        config=yaml.safe_load((root/'src/zav_super/config/common.yaml').read_text())
        planner=nodes[-2]['parameters'][0]
        params=nodes[-1]['parameters'][1]
        assert planner['flight_height_guard_enabled']
        assert planner['mission_envelope_enabled']
        assert planner['mission_flight_min']==low and planner['mission_flight_max']==high
        assert planner['mission_bounds_lower']==params['epic_bounds_lower']
        assert planner['mission_bounds_upper'] == params['epic_bounds_upper']
        boundary = config['traj_opt']['boundary']
        profile_config = yaml.safe_load((root/'src/epic_ros2/config'/profiles[profile][0]).read_text())['/**']['ros__parameters']
        expected_velocity = boundary['max_vel']
        if boundary.get('use_profile_max_vel', True):
            expected_velocity = profile_config.get('hardware.max_vel', expected_velocity)
        effective = yaml.safe_load(Path(planner['config_name']).read_text())
        if profile == 'frontier_single_floor_doorway':
            expected_velocity = min(expected_velocity, 0.50)
            provenance = json.loads((Path(temp)/'provenance.json').read_text())
            assert provenance['epic']['backend'] == 'upstream'
            assert Path(provenance['source']) == root/'src/zav_super/config/frontier-first-floor-doorway.yaml'
            assert Path(provenance['epic']['source']) == root/'src/epic_ros2/config/frontier-first-floor-doorway.yaml'
            assert effective['super_planner']['robot_r'] == 0.30
            assert tuple(effective['rog_map'][key] for key in ('resolution','inflation_resolution','inflation_step')) == (0.10,0.10,2)
            aperture = profile_config['FrontierManager.measured_aperture_clearance']
            departure = profile_config['DilateRadiusHard'] + profile_config['StartCorridorRecoveryMargin']
            assert departure < aperture == 0.32 < profile_config['bubble_astar.safe_distance']
        elif profile == 'frontier_single_floor':
            assert effective['super_planner']['robot_r'] == config['super_planner']['robot_r']
            assert effective['rog_map']['resolution'] == config['rog_map']['resolution']
        elif profile == 'staircase':
            expected_velocity = min(expected_velocity, .8)
            assert params['epic_bounds_lower'] == [-10., -10., 0.]
            assert params['epic_bounds_upper'] == [10., 10., 10.]
            assert params['epic_ceiling'] == 10.5
            assert json.loads((Path(temp)/'provenance.json').read_text())['epic']['backend'] == 'upstream'
        elif profile == 'common':
            assert params['epic_bounds_lower'] == [-.2, -5., .3]
            assert params['epic_bounds_upper'] == [50., 5., 3.]
            assert profile_config['bubble_astar.safe_distance'] == .30
            assert profile_config['ViewpointManager.min_obstacle_clearance'] == .30
        assert effective['traj_opt']['boundary']['max_vel'] == expected_velocity
        assert params['trajectory_max_vel'] == expected_velocity
        assert params['trajectory_max_acc'] == 1.5 and params['trajectory_max_jerk'] == 3.0
        expected_ceiling = {'gym': 11.0, 'common': 11.0, 'forest': 3.5, 'staircase': 11.0}.get(profile, config['rog_map']['virtual_ceil_height'])
        assert abs(planner['flight_ceiling'] - (expected_ceiling - .53)) < 1e-9
        assert abs(planner['flight_floor']-(config['rog_map']['virtual_ground_height']+.23))<1e-9
# One generated config must drive all three consumers of the boundary.
ctx.launch_configurations.update(epic_profile='gym',
    epic_bounds='[{"down":[-20,-12,-1],"up":[33,19,15]}]')
nodes=[]
with tempfile.TemporaryDirectory() as temp,patch.object(module,'Node',side_effect=lambda **kw:nodes.append(kw) or kw),patch.object(module,'get_package_share_directory',side_effect=lambda package:str(root/'src'/package)),patch.object(module.tempfile,'mkdtemp',return_value=temp):
    actions=module.setup(ctx)
    config_file=Path(temp)/'epic.yaml'
    epic_config=yaml.safe_load(config_file.read_text())['/**']['ros__parameters']
    provenance=json.loads((Path(temp)/'provenance.json').read_text())['epic']
    assert provenance['boundary_override'] and provenance['effective_config']==str(config_file)
    include=next(a for a in actions if hasattr(a,'launch_arguments'))
    assert dict(include.launch_arguments)['config']==[str(config_file)] or str(config_file) in str(dict(include.launch_arguments)['config'])
    epic_params=nodes[-1]['parameters'][1]
    super_params=nodes[-2]['parameters'][0]
    for edge, key in (('down','lower'),('up','upper')):
        assert epic_config[f'box_0.{edge}']==epic_params[f'epic_bounds_{key}']==super_params[f'mission_bounds_{key}']
    assert epic_params['epic_flight_max']==10.0
ctx.launch_configurations.pop('epic_bounds')
nodes = []
with tempfile.TemporaryDirectory() as temp, patch.object(
    module, 'Node', side_effect=lambda **kw: nodes.append(kw) or kw
), patch.object(
    module, 'get_package_share_directory', side_effect=lambda package: str(root / 'src' / package)
), patch.object(module.tempfile, 'mkdtemp', return_value=temp):
    module.setup(ctx)
adapter, = (node for node in nodes if node['executable'] == 'super_adapter_cpp')
assert adapter['package'] == 'zav_super'
mount = yaml.safe_load(Path(ctx.launch_configurations['hardware_config']).read_text())
for key in ('odom_parent', 'odom_child', 'body_from_imu_q_wxyz', 'imu_position_body_flu_m'):
    assert adapter['parameters'][0][key] == mount[key]
ctx.launch_configurations.update(estimator='super_lio', ev_raw_timestamps='true')
nodes = []
with tempfile.TemporaryDirectory() as temp, patch.object(
    module, 'Node', side_effect=lambda **kw: nodes.append(kw) or kw
), patch.object(
    module, 'get_package_share_directory', side_effect=lambda package: str(root / 'src' / package)
), patch.object(module.tempfile, 'mkdtemp', return_value=temp):
    actions = module.setup(ctx)
lio, = (node for node in nodes if node['executable'] == 'super_lio_adapter_cpp')
assert lio['parameters'] == [{'raw_timestamps': True}]
assert any(node['executable'] == 'epic_frame_adapter_cpp' for node in nodes)
sensor_launch = next(action for action in actions if hasattr(action, 'launch_arguments'))
assert 'false' in str(dict(sensor_launch.launch_arguments)['adapt_odometry'])
ctx.launch_configurations.pop('ev_raw_timestamps')
ctx.launch_configurations['estimator'] = 'external'
ctx.launch_configurations['epic_profile']='../../unsafe' 
with tempfile.TemporaryDirectory() as temp,patch.object(module,'get_package_share_directory',side_effect=lambda package:str(root/'src'/package)),patch.object(module.tempfile,'mkdtemp',return_value=temp):
    try:module.setup(ctx)
    except ValueError:pass
    else:raise AssertionError('unlisted profile accepted')
module=load(root/'src/epic_ros2/launch/hardware.launch.py');ctx=LaunchContext()
ctx.launch_configurations.update(config=str(root/'src/epic_ros2/config/gym-epic-full-local.yaml'),max_vel='3.0',max_acc='1.5',max_jerk='3.0',flight_min='.3',flight_max='1.5',world_floor='-.4',world_ceiling='1.2',height_margin='.03')
nodes=[]
with patch.object(module,'Node',side_effect=lambda **kw:nodes.append(kw) or kw):module.setup(ctx)
assert len(nodes)==1 and nodes[0]['executable']=='exploration_node'
p=nodes[0]['parameters'][-1]
assert p['use_sim_time'] is False and p['fsm.external_local_planner'] is True and p['MaxVelMag']==3.
assert p['exploration.planning_workers']==2
assert p['MaxAccMag']==1.5 and p['MaxJerkMag']==3.
assert p['fsm.hardware_height_guard'] and p['fsm.world_ceiling']==1.2 and p['fsm.height_margin']==.03
assert p['odometry_topic']=='/epic/profile_odom' and p['cloud_topic']=='/epic/profile_cloud'
assert ('/px4ctrl/takeoff_land','/epic/unused_takeoff_land') in nodes[0]['remappings']
ctx.launch_configurations['backend']='upstream'
with patch.object(module,'Node',side_effect=lambda **kw:kw):
    upstream,=module.setup(ctx)
assert upstream['executable']=='epic_upstream_guide'
assert ('/mission/exploration_path','/epic/profile_path') in upstream['remappings']
assert upstream['parameters'][-1]['odometry_topic']=='/argo/super/odom'
assert upstream['parameters'][-1]['exploration.odom_in_world'] is True
ctx.launch_configurations['upstream_direct_odom']='false'
with patch.object(module,'Node',side_effect=lambda **kw:kw):
    upstream_profile,=module.setup(ctx)
assert upstream_profile['parameters'][-1]['odometry_topic']=='/epic/profile_odom'
assert upstream_profile['parameters'][-1]['exploration.odom_in_world'] is False
print('PASS: launch profiles, doorway parameters, hardware flight bands, manual takeoff, exploration-only composition')
