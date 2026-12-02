"""No device/ROS access. Real subprocess tests launch Python sleep helpers only."""
from pathlib import Path
import http.cookiejar
import json
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch
import urllib.error
import urllib.request
import uuid

sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from web_control.catalog import Action,catalogue
from web_control.runtime import Manager,Telemetry,Rejected,owned_members
from web_control.server import Application,WebServer,Auth,access_code


def packet(profile='super',armed=True,mode=(6,0)):
    return {'ready':True,'latched':False,'armed':armed,'mode':'LIVE','px4_mode':list(mode),
            'checks':{'heartbeat':True},'offboard':{'source':profile,'hover_ready':True,
            'stopped':False,'enabled':True,'controller':{'phase':'HOVER'}}}


class Base(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.root=Path(self.temp.name)
        config=self.root/'src/zav_super/config/automatic_takeoff.json';config.parent.mkdir(parents=True)
        config.write_text('{"hover_thrust":0.31}')
        self.telemetry=Telemetry();self.actions=catalogue(self.root);self.manager=None
    def make(self,demo=True,actions=None):
        self.manager=Manager(self.root,actions or self.actions,self.telemetry,self.root/'runtime',demo=demo)
        return self.manager
    def tearDown(self):
        if self.manager:
            for job in list(self.manager.jobs.values()):
                if job['pgid'] and job['pgid']>1:
                    try:
                        if owned_members(job):os.killpg(job['pgid'],signal.SIGTERM)
                    except (Rejected,ProcessLookupError):pass
            for process in self.manager.processes.values():
                try:process.wait(timeout=3.)
                except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
            self.manager.close()
        self.temp.cleanup()


class PairingTests(Base):
    def test_code_survives_restart_and_existing_code_is_preserved(self):
        runtime=self.root/'pairing';runtime.mkdir()
        (runtime/'server.json').write_text(json.dumps({'code':'original-pairing-code'}))
        self.assertEqual(access_code(runtime),'original-pairing-code')
        (runtime/'server.json').unlink()
        self.assertEqual(access_code(runtime),'original-pairing-code')
        self.assertEqual((runtime/'access.json').stat().st_mode&0o777,0o600)
    def test_new_code_is_stable_and_invalid_saved_secret_is_not_silently_replaced(self):
        runtime=self.root/'new-pairing'
        code=access_code(runtime)
        self.assertGreaterEqual(len(code),16)
        self.assertEqual(access_code(runtime),code)
        (runtime/'access.json').write_text('{"code":"bad"}')
        with self.assertRaises(ValueError):access_code(runtime)


class CatalogueTests(Base):
    def test_all_alias_actions_and_explicit_bridge_profiles(self):
        self.assertEqual(len(self.actions),27)
        self.assertEqual(self.actions['bridge'].profile,'super')
        self.assertIn('offboard_source:=legacy',self.actions['bridge_legacy'].argv)
        self.assertTrue(all(a.motion for a in self.actions.values() if a.category=='missions'))
        for name in ('bag_lio','bag_livo','bag_superlio','bag_superlivo','bag_epic'):
            self.assertEqual(self.actions[name].argv[0],str(self.root/'scripts/run_bag.sh'))
    def test_alias_words_are_not_shell_evaluated_and_mislabeled_test_not_imported(self):
        file=self.root/'bashrc'
        file.write_text("alias livo='ros2 launch zav_real_control sensors_lio.launch.py camera:=true livo_config:=/with-space/config.yaml'\n"
                        "alias go_front='ros2 launch zav_real_control offboard_test.launch.py test:=waypoint_circle execute:=true'\n"
                        "alias super='rm -rf /'\n")
        value=catalogue(self.root,file)
        self.assertIn('camera:=true',value['livo'].argv)
        self.assertIn('test:=go_front',value['go_front'].argv)
        self.assertEqual(value['super'].argv[:2],('ros2','launch'))


class EpicTests(Base):
    def test_epic_stop_is_logged_once_per_transition(self):
        manager=self.make()
        job=manager.start('super',epic_profile='gym')
        with manager.lock:
            self.telemetry.receive_epic({'active':True,'reason':'FOLLOW_GUIDE'})
            stop={'active':False,'reason':'NO_GUIDE_HOLD','fsm':'EXEC_TRAJ'}
            self.telemetry.receive_epic(stop)
            self.telemetry.receive_epic(stop)
            self.telemetry.receive_epic({'active':False,'reason':'WAIT_READY'})
            text=manager.logs(job['id'])['text']
            self.assertEqual(text.count('[NO_GUIDE_HOLD]'),1)
            self.assertIn('5초',manager.jobs[job['id']]['epic_stop']['message'])
            self.telemetry.receive_epic({'active':True})
            self.telemetry.receive_epic({'active':False,'reason':'COMPLETE_HOLD','fsm':'FINISH'})
            self.assertIn('[COMPLETE_HOLD]',manager.logs(job['id'])['text'])
            self.assertEqual(manager.jobs[job['id']]['state'],'running')

    def test_profile_is_allowlisted_pinned_and_recorded(self):
        manager=self.make()
        for value in ('',0,False,[],{}):
            with self.subTest(value=value),self.assertRaises(Rejected):manager.start('super',epic_profile=value)
        job=manager.start('super',epic_profile='frontier_single_floor_doorway')
        self.assertIn('epic_profile:=frontier_single_floor_doorway',job['argv'])
        self.assertIn('epic_enabled:=true',job['argv'])
        self.assertEqual(job['epic_profile'],'frontier_single_floor_doorway')
        for value in ('../../etc/passwd','gym;touch /tmp/unsafe',[],{},1):
            with self.subTest(value=value),self.assertRaises(Rejected):manager.start('super',epic_profile=value)
        with self.assertRaises(Rejected):manager.start('camera',epic_profile='gym')
    def test_staircase_profile_reaches_launch_and_status(self):
        manager = self.make()
        job = manager.start('super', epic_profile='staircase')
        self.assertIn('epic_profile:=staircase', job['argv'])
        self.assertEqual(job['epic_profile'], 'staircase')
        self.assertEqual(self.telemetry.snapshot()['epic']['data']['profile'], 'staircase')

    def test_saved_bounds_are_profile_specific_and_apply_to_next_launch(self):
        source_root = Path(__file__).resolve().parents[3]
        config_dir = self.root / 'src/epic_ros2/config'
        config_dir.mkdir(parents=True)
        for name in ('gym-hardware.yaml', 'staircase-launch-local.yaml', 'common-hardware.yaml'):
            (config_dir / name).write_bytes((source_root / 'src/epic_ros2/config' / name).read_bytes())
        manager = self.make()
        original = manager.epic_boundary('gym')
        self.assertFalse(original['overridden'])
        self.assertEqual(original['boxes'], [{'down': [-26, -29, 0.3], 'up': [36, 30, 16.5]}])
        job = manager.start('super', epic_profile='gym')
        changed = [{'down': [-25, -27, -1], 'up': [35, 28, 16]}]
        self.assertTrue(manager.save_epic_boundary('gym', changed)['overridden'])
        self.assertFalse(manager.epic_boundary('staircase')['overridden'])
        common = manager.epic_boundary('common')
        self.assertFalse(common['overridden'])
        self.assertEqual(common['boxes'], [{'down': [-.2, -5., .3], 'up': [50., 5., 3.]}])
        self.assertFalse(any(arg.startswith('epic_bounds:=') for arg in manager.jobs[job['id']]['argv']))
        manager.stop(job['id'])
        manager.close()
        self.telemetry = Telemetry()
        manager = self.make()
        second = manager.start('super', epic_profile='gym')
        arg = next(arg for arg in second['argv'] if arg.startswith('epic_bounds:='))
        self.assertEqual(json.loads(arg.split(':=', 1)[1]), changed)
        manager.save_epic_boundary('gym', None)
        self.assertEqual(manager.epic_boundary('gym'), original)

    def test_boundary_validation_rejects_invalid_geometry(self):
        source_root = Path(__file__).resolve().parents[3]
        target = self.root / 'src/epic_ros2/config/gym-hardware.yaml'
        target.parent.mkdir(parents=True)
        target.write_bytes((source_root / 'src/epic_ros2/config/gym-hardware.yaml').read_bytes())
        manager = self.make()
        for boxes in ([], [{'down': [0, 1, 2], 'up': [10, 0, 7]}],
                      [{'down': [0, 0, 0], 'up': [10, 10, float('nan')]}],
                      [{'down': [0, 0, 11], 'up': [10, 10, 15]}],
                      [{'down': [0, 0, 0], 'up': [1e6, 1e6, 10]}]):
            with self.subTest(boxes=boxes), self.assertRaises(ValueError):
                manager.save_epic_boundary('gym', boxes)
        self.assertFalse(manager.boundary_file.exists())

    def test_epic_telemetry_has_independent_expiry_and_blocks_other_missions(self):
        manager=self.make();self.telemetry.receive(packet())
        self.telemetry.receive_epic({'active':True,'fsm':'EXEC_TRAJ'})
        self.assertTrue(self.telemetry.snapshot()['epic']['fresh'])
        with self.assertRaises(Rejected):manager.start('super_example',distance_m=1.)
        with self.assertRaises(Rejected):manager.start('super_patrol')
        self.telemetry.epic_rx=time.monotonic()-2.
        self.assertFalse(self.telemetry.snapshot()['epic']['fresh'])


class GuardTests(Base):
    def test_automatic_takeoff_uses_aircraft_scale_and_requires_ground_confirmation(self):
        manager=self.make()
        for value in (0,.09,.3,.81,True,'0.31',float('nan')):
            with self.subTest(value=value),self.assertRaises(Rejected):manager.start('super_takeoff',True,hover_thrust=value)
        with self.assertRaises(Rejected):manager.start('super_takeoff')
        with patch('subprocess.Popen',side_effect=AssertionError('NO FLIGHT PROCESS')):
            job=manager.start('super_takeoff',True)
        self.assertEqual(job['hover_thrust'],.31)
        self.assertIn('hover_thrust:=0.31',job['argv']);self.assertIn('height:=0.4',job['argv'])
    def test_automatic_takeoff_never_falls_back_when_aircraft_config_is_missing_or_invalid(self):
        config=self.root/'src/zav_super/config/automatic_takeoff.json'
        for text in ('{}','{"hover_thrust":0}','{"hover_thrust":true}','{"hover_thrust":"0.31"}','{"hover_thrust":NaN}'):
            config.write_text(text)
            actions=catalogue(self.root)
            self.assertIsNone(actions['super_takeoff'].hover_thrust)
            manager=Manager(self.root,actions,self.telemetry,self.root/'bad-runtime',demo=True)
            try:
                with self.assertRaises(Rejected):manager.start('super_takeoff',True)
            finally:manager.close()
        config.unlink();self.assertIsNone(catalogue(self.root)['super_takeoff'].hover_thrust)
    def test_rth_can_preempt_super_but_requires_valid_home_and_land_disarm(self):
        manager=self.make();data=packet();off=data['offboard'];off['hover_ready']=False
        off['controller'].update(phase='TRACKING',mission={'home_valid':True,'kind':'patrol'})
        off['auto_land_disarm_s']=2.;self.telemetry.receive(data)
        self.assertIsNone(manager.can_start(self.actions['super_rth']))
        self.assertIsNotNone(manager.can_start(self.actions['super_patrol']))
        off['controller']['mission']['home_valid']=False;self.telemetry.receive(data)
        self.assertIsNotNone(manager.can_start(self.actions['super_rth']))
        off['controller']['mission']['home_valid']=True;off['auto_land_disarm_s']=0.;self.telemetry.receive(data)
        self.assertIsNotNone(manager.can_start(self.actions['super_rth']))
    def test_service_client_is_reused_and_rejection_is_reported_as_failed(self):
        from concurrent.futures import Future
        from types import SimpleNamespace
        manager=self.make(demo=False);data=packet();self.telemetry.receive(data)
        future=Future();self.telemetry.submit_mission=lambda action,distance:future
        with patch('subprocess.Popen',side_effect=AssertionError('NO NEW ROS PROCESS')):
            job=manager.start('super_example',distance_m=7.)
        self.assertEqual(job['backend'],'rpc');self.assertEqual(job['pgid'],0)
        future.set_result(SimpleNamespace(success=False,message='stale_feedback'))
        end=time.monotonic()+2.
        while manager.jobs[job['id']]['state']=='running' and time.monotonic()<end:time.sleep(.05)
        self.assertEqual(manager.jobs[job['id']]['state'],'failed')
        self.assertEqual(manager.jobs[job['id']]['message'],'stale_feedback')
    def test_super_distance_validation_and_fixed_service_payload(self):
        manager=self.make();self.telemetry.receive(packet())
        for value in (None,True,False,'5','5; touch /tmp/injected',0,-1,20.01,float('nan'),float('inf'),[],{}):
            with self.subTest(value=value),self.assertRaises(Rejected):manager.start('super_example',distance_m=value)
        self.assertFalse(manager.jobs)
        with patch('subprocess.Popen',side_effect=AssertionError('NO FLIGHT PROCESS')):
            job=manager.start('super_example',distance_m=3.5)
        self.assertEqual(job['label'],'SUPER 전방 3.5m')
        self.assertEqual(job['distance_m'],3.5)
        self.assertEqual(job['argv'][:5],['ros2','service','call','/zav/super/go_forward','zav_super/srv/GoForward'])
        self.assertEqual(json.loads(job['argv'][5]),{'distance_m':3.5})
        with self.assertRaises(Rejected):manager.start('super_example',distance_m=4)
        with self.assertRaises(Rejected):manager.start('go_front',distance_m=3)
    def test_valid_distance_does_not_bypass_flight_guards(self):
        manager=self.make()
        for data in (packet(armed=False),packet(mode=(3,0)),packet('legacy')):
            self.telemetry.receive(data)
            with self.assertRaises(Rejected):manager.start('super_example',distance_m=5)
        self.assertFalse(manager.jobs)
    def test_demo_never_spawns_real_command(self):
        manager=self.make()
        with patch('subprocess.Popen',side_effect=AssertionError('NO FLIGHT PROCESS')):
            job=manager.start('super')
            self.assertEqual(job['pid'],0)
            self.assertTrue(manager.logs(job['id'])['text'].startswith('[DEMO]'))
    def test_sensor_and_serial_resources_are_exclusive(self):
        manager=self.make();manager.start('livo')
        for name in ('lio','super_lio','super_livo','super'):
            with self.subTest(name=name),self.assertRaises(Rejected):manager.start(name)
        for bridge in ('bridge','bridge_legacy'):
            with self.subTest(bridge=bridge),self.assertRaises(Rejected):
                manager.start(bridge)

    def test_sensor_actions_request_managed_bridge_and_camera(self):
        for name in ('super','lio','livo','super_lio'):
            action=self.actions[name]
            self.assertIn('start_fc_bridge:=true',action.argv)
            self.assertIn('fc_link',action.resources)
            self.assertIn('camera',action.resources)
            self.assertTrue({'record_camera:=true','camera:=true'}.intersection(action.argv))
        self.assertIn('camera:=false',self.actions['lio'].argv)
    def test_motion_requires_actual_offboard_fresh_ready_matching_hover(self):
        manager=self.make()
        for name,mutate in (
            ('missing',lambda d:None),('disarmed',lambda d:d.update(armed=False)),
            ('position',lambda d:d.update(px4_mode=[3,0])),('not_ready',lambda d:d.update(ready=False)),
            ('latched',lambda d:d.update(latched=True)),('stopped',lambda d:d['offboard'].update(stopped=True)),
            ('wrong_source',lambda d:d['offboard'].update(source='legacy')),('not_hover',lambda d:d['offboard'].update(hover_ready=False)),
            ('tracking',lambda d:d['offboard']['controller'].update(phase='TRACKING'))):
            with self.subTest(case=name):
                self.telemetry.data=None;self.telemetry.rx=None
                if name!='missing':
                    value=packet();mutate(value);self.telemetry.receive(value)
                self.assertIsNotNone(manager.can_start(self.actions['super_example']))
        self.telemetry.receive(packet());self.assertIsNone(manager.can_start(self.actions['super_example']))
        self.assertIsNotNone(manager.can_start(self.actions['go_front']))
        self.telemetry.receive(packet('legacy'));self.assertIsNone(manager.can_start(self.actions['go_front']))
        self.telemetry.rx=time.monotonic()-3
        self.assertIsNotNone(manager.can_start(self.actions['go_front']))
    def test_armed_start_and_stop_blocked_even_with_ground_override(self):
        manager=self.make();job=manager.start('lio');self.telemetry.receive(packet())
        with self.assertRaises(Rejected):manager.stop(job['id'],True)
        with self.assertRaises(Rejected):manager.start('bridge',True)
    def test_unknown_stop_requires_ground_confirmation(self):
        manager=self.make();job=manager.start('lio')
        self.telemetry.rx=None
        with self.assertRaises(Rejected):manager.stop(job['id'])
        self.assertEqual(manager.stop(job['id'],True)['state'],'stopped')
    def test_fresh_bridge_with_missing_heartbeat_is_not_a_fresh_fc(self):
        manager=self.make();job=manager.start('lio')
        data=packet(armed=False,mode=(3,0));data['checks']['heartbeat']=False;self.telemetry.receive(data)
        with self.assertRaisesRegex(Rejected,'FC 상태 미확인'):manager.stop(job['id'])
        self.assertEqual(manager.stop(job['id'],True)['state'],'stopped')
    def test_sensor_stop_waits_for_bag_and_stops_managed_stack(self):
        manager=self.make();sensor=manager.start('lio');bag=manager.start('bag_lio')
        self.telemetry.receive(packet(armed=False,mode=(3,0)))
        with self.assertRaisesRegex(Rejected,'bag'):manager.stop(sensor['id'])
        manager.stop(bag['id'])
        self.assertEqual(manager.stop(sensor['id'])['state'],'stopped')
    def test_legacy_motion_cleanup_only_after_rc_takeover(self):
        manager=self.make();self.telemetry.receive(packet('legacy'));job=manager.start('go_front')
        with self.assertRaisesRegex(Rejected,'RC8'):manager.stop(job['id'])
        self.telemetry.receive(packet('legacy',mode=(3,0)))
        self.assertEqual(manager.stop(job['id'])['state'],'stopped')
    def test_diagnostics_are_read_only(self):
        manager=self.make();job=manager.start('px4',True)
        with self.assertRaises(Rejected):manager.diagnostic(job['id'],'commander arm')
        manager.diagnostic(job['id'],'version')
        self.assertIn('ver all',manager.logs(job['id'])['text'])
        self.telemetry.receive(packet())
        with self.assertRaises(Rejected):manager.diagnostic(job['id'],'version')
    def test_external_sensor_bridge_and_comm_are_not_duplicated(self):
        manager=self.make(False)
        self.assertIn('조회 대기',manager.can_start(self.actions['lio']))
        self.telemetry.graph={'nodes':['laserMapping','robot_bundle_sender_camlidar'],
            'publishers':{'/zav/lio/odometry':1,'/zav_real/status':1},'rx':time.monotonic()}
        for name in ('super','bridge','zcomm_fast_livo'):
            with self.subTest(name=name):self.assertIsNotNone(manager.can_start(self.actions[name]))
        self.assertIn('LiDAR/IMU',manager.can_start(self.actions['bag_lio']))


class ProcessTests(Base):
    def test_history_retains_old_active_jobs(self):
        manager=self.make(False)
        running={'id':uuid.uuid4().hex,'action':'lio','label':'lio','state':'running','started':1.,'pgid':987654321,'pid':987654321}
        # No helper process here: inspect persistence while the watch is paused.
        manager.closed.set();manager.thread.join()
        manager.jobs[running['id']]=running
        for i in range(220):
            ident=uuid.uuid4().hex
            manager.jobs[ident]={'id':ident,'action':'bag_lio','label':'bag','state':'stopped','started':2.+i,'pgid':None}
        manager._save()
        saved=json.loads(manager.ledger.read_text())
        self.assertIn(running['id'],[j['id'] for j in saved]);self.assertEqual(len(saved),6);self.assertEqual(len(manager.jobs),6)
        self.assertIn(running['id'],[j['id'] for j in manager.snapshot()['jobs']])
    def test_detached_log_persistence_recovery_and_owned_sigint(self):
        helper=Action('helper','helper','comm','test',
            (sys.executable,'-u','-c','import time,signal; signal.signal(signal.SIGINT,lambda *a:exit(0)); print("HELPER_READY",flush=True); time.sleep(60)'),('helper',))
        manager=self.make(False,{'helper':helper});job=manager.start('helper');process=manager.processes[job['id']]
        deadline=time.monotonic()+2
        while 'HELPER_READY' not in manager.logs(job['id'])['text'] and time.monotonic()<deadline:time.sleep(.02)
        self.assertIsNone(process.poll());manager.close()
        self.assertIsNone(process.poll(),'Closing web server must leave its job alive')
        adopted=Manager(self.root,{'helper':helper},self.telemetry,self.root/'runtime',demo=False)
        self.manager=adopted
        try:
            self.assertIn(job['id'],adopted.jobs);adopted.stop(job['id'])
            self.assertEqual(process.wait(timeout=3),0)
            deadline=time.monotonic()+2
            while adopted.jobs[job['id']]['state']=='stopping' and time.monotonic()<deadline:time.sleep(.05)
            self.assertEqual(adopted.jobs[job['id']]['state'],'stopped')
        finally:
            if process.poll() is None:os.killpg(process.pid,signal.SIGKILL);process.wait()
    def test_never_signals_unowned_process_group(self):
        process=subprocess.Popen([sys.executable,'-c','import time; time.sleep(60)'],start_new_session=True)
        try:
            with self.assertRaises(Rejected):owned_members({'pgid':process.pid,'id':uuid.uuid4().hex})
            self.assertIsNone(process.poll())
        finally:os.killpg(process.pid,signal.SIGTERM);process.wait()
    def test_reused_pid_is_marked_unmanaged_without_signalling(self):
        process=subprocess.Popen([sys.executable,'-c','import time; time.sleep(60)'],start_new_session=True)
        manager=self.make(False)
        try:
            ident=uuid.uuid4().hex
            with manager.lock:
                manager.jobs[ident]={'id':ident,'action':'lio','label':'old lio','state':'running',
                    'started':1.,'pid':process.pid,'pgid':process.pid}
            until=time.monotonic()+2
            while manager.jobs[ident]['state']=='running' and time.monotonic()<until:time.sleep(.05)
            self.assertEqual(manager.jobs[ident]['state'],'unmanaged')
            self.assertIsNone(process.poll())
        finally:os.killpg(process.pid,signal.SIGTERM);process.wait()


class ApiTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.root=Path(self.temp.name)
        self.app=Application(self.root,self.root/'runtime',demo=True,code='offline-test-code')
        self.server=WebServer(('127.0.0.1',0),self.app)
        self.thread=threading.Thread(target=self.server.serve_forever,daemon=True);self.thread.start()
        self.url='http://127.0.0.1:'+str(self.server.server_address[1]);self.csrf=''
        self.jar=http.cookiejar.CookieJar();self.client=urllib.request.build_opener(urllib.request.HTTPCookieProcessor(self.jar))
    def tearDown(self):
        self.server.shutdown();self.server.server_close();self.thread.join();self.app.close();self.temp.cleanup()
    def request(self,path,body=None,origin=None,csrf=None):
        headers={};data=None
        if body is not None:
            headers={'Content-Type':'application/json','Origin':origin if origin is not None else self.url,'X-CSRF-Token':self.csrf if csrf is None else csrf}
            data=json.dumps(body).encode()
        req=urllib.request.Request(self.url+path,data,headers)
        try:
            with self.client.open(req,timeout=3) as response:
                raw=response.read();return response.status,json.loads(raw) if response.headers.get_content_type()=='application/json' else raw
        except urllib.error.HTTPError as error:return error.code,json.load(error)
    def login(self):
        code,body=self.request('/api/login',{'code':'offline-test-code'});self.assertEqual(code,200);self.csrf=body['csrf']
    def test_static_status_authentication_and_logout(self):
        self.assertEqual(self.request('/')[0],200)
        self.assertEqual(self.request('/api/state')[0],401);self.login()
        code,data=self.request('/api/state');self.assertEqual(code,200);self.assertEqual(len(data['actions']),27)
        self.assertEqual(self.request('/api/logout',{})[0],200);self.assertEqual(self.request('/api/state')[0],401)
    def test_cross_origin_and_missing_csrf_cannot_execute(self):
        self.login();body={'action':'super','request_id':uuid.uuid4().hex}
        self.assertEqual(self.request('/api/start',body,origin='http://evil.invalid')[0],403)
        self.assertEqual(self.request('/api/start',body,csrf='wrong')[0],403)
        self.assertFalse(self.app.manager.jobs)
    def test_idempotent_start_and_fixed_actions_only(self):
        self.login();body={'action':'super','request_id':uuid.uuid4().hex}
        first=self.request('/api/start',body);second=self.request('/api/start',body)
        self.assertEqual(first,second);self.assertEqual(first[0],200);self.assertEqual(len(self.app.manager.jobs),1)
        self.assertEqual(self.request('/api/start',dict(body,action='livo'))[0],409)
        self.assertEqual(self.request('/api/start',{'action':'rm -rf /','request_id':uuid.uuid4().hex})[0],409)
        self.assertEqual(self.request('/api/start',{'action':'livo','argv':['arbitrary'],'request_id':uuid.uuid4().hex})[0],409)
        self.assertEqual(self.request('/api/start',{'action':'livo'})[0],409)
    def test_super_distance_request_is_atomic_and_idempotent(self):
        self.login();self.app.telemetry.receive(packet())
        body={'action':'super_example','distance_m':20,'request_id':uuid.uuid4().hex}
        first=self.request('/api/start',body)
        self.assertEqual(first[0],200)
        self.assertEqual(first[1]['job']['distance_m'],20)
        self.assertEqual(first,self.request('/api/start',body))
        self.assertEqual(self.request('/api/start',dict(body,distance_m=8))[0],409)
        self.assertEqual(len(self.app.manager.jobs),1)
    def test_invalid_or_unrelated_distance_does_not_start_jobs(self):
        self.login();self.app.telemetry.receive(packet())
        for value in (None,'2',True,0,-2,20.1,float('nan'),float('inf')):
            with self.subTest(value=value):
                self.assertEqual(self.request('/api/start',{'action':'super_example','distance_m':value,'request_id':uuid.uuid4().hex})[0],409)
        self.assertEqual(self.request('/api/start',{'action':'super_example','request_id':uuid.uuid4().hex})[0],409)
        self.assertEqual(self.request('/api/start',{'action':'lio','distance_m':5,'request_id':uuid.uuid4().hex})[0],409)
        self.assertFalse(self.app.manager.jobs)
    def test_bag_download_range_traversal_and_recording_guard(self):
        self.login();folder=self.root/'bags/261123_120000_fastlio';folder.mkdir(parents=True)
        (folder/'raw.db3').write_bytes(b'0123456789');(folder/'metadata.yaml').write_text('metadata')
        self.assertEqual(self.request('/api/bags')[1]['bags'][0]['bytes'],18)
        req=urllib.request.Request(self.url+'/api/download?bag='+folder.name+'&file=raw.db3',headers={'Range':'bytes=2-5'})
        with self.client.open(req) as response:self.assertEqual(response.status,206);self.assertEqual(response.read(),b'2345')
        self.assertEqual(self.request('/api/download?bag=..&file=secret.db3')[0],409)
        (self.root/'secret.db3').write_text('private');(folder/'link.db3').symlink_to(self.root/'secret.db3')
        self.assertEqual(self.request('/api/download?bag='+folder.name+'&file=link.db3')[0],409)
        (folder/'metadata.yaml').unlink()
        self.assertEqual(self.request('/api/download?bag='+folder.name+'&file=raw.db3')[0],409)
    def test_bag_listing_uses_latest_ten_across_recording_modes(self):
        self.login()
        for index in range(12):
            stamp=f'261127_1200{index:02d}'
            name=f'epic_debug_{stamp}' if index%2 else f'{stamp}_fastlio'
            folder=self.root/'bags'/name;folder.mkdir(parents=True)
            (folder/'metadata.yaml').write_text('metadata')
            (folder/'raw.db3').write_bytes(b'test')
        status,result=self.request('/api/bags')
        self.assertEqual(status,200)
        self.assertEqual(len(result['bags']),10)
        self.assertIn('120011',result['bags'][0]['name'])
        self.assertIn('120002',result['bags'][-1]['name'])

    def test_login_attempts_bounded(self):
        auth=Auth('code')
        for _ in range(5):
            with self.assertRaises(Rejected):auth.login('bad','local')
        with self.assertRaises(Rejected):auth.login('code','local')


if __name__=='__main__':unittest.main(verbosity=2)
