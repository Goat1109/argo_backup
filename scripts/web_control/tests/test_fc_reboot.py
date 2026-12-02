"""FC reboot admission and API deduplication. No ROS, device, or network commands."""
import json
import os
import signal
from dataclasses import replace
from pathlib import Path
import sys
import tempfile
import time
import unittest
from concurrent.futures import Future
from types import SimpleNamespace
import uuid
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from web_control.catalog import catalogue
from web_control.runtime import Manager,Telemetry,Rejected
from web_control.server import Application


def ground():
    return dict(mode='LIVE',armed=False,landed=True,landed_fresh=True,
                checks={'heartbeat':True},fc_reboot={'allowed':True,'reason':None,'requested':False})


class RpcTelemetry(Telemetry):
    def __init__(self):
        super().__init__();self.calls=[]
    def submit_mission(self,action,distance):
        self.calls.append((action,distance))
        reply=Future();reply.set_result(SimpleNamespace(success=True,message='FC 재부팅 명령을 전송했습니다.'))
        return reply


class FcRebootTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.root=Path(self.temp.name)
        self.telemetry=RpcTelemetry()
        self.manager=Manager(self.root,catalogue(self.root),self.telemetry,self.root/'runtime',demo=False)
        self.action=self.manager.actions['fc_reboot']
    def tearDown(self):
        self.manager.close();self.temp.cleanup()
    def test_ground_uses_existing_ros_service(self):
        self.telemetry.receive(ground())
        self.assertIsNone(self.manager.can_start(self.action))
        result=self.manager.start('fc_reboot')
        self.assertEqual(result['backend'],'rpc')
        self.assertEqual(self.telemetry.calls,[('fc_reboot',None)])
        with self.assertRaises(Rejected):self.manager.start('fc_reboot')
    def test_ground_override_never_bypasses_flight_guards(self):
        states=[None,{**ground(),'armed':True},{**ground(),'armed':None},
                {**ground(),'landed':False},{**ground(),'landed_fresh':False},
                {**ground(),'checks':{'heartbeat':False}},
                {**ground(),'fc_reboot':{'allowed':False,'reason':'요청 전송됨'}}]
        for state in states:
            with self.subTest(state=state):
                if state is None:self.telemetry.rx=None;self.telemetry.data=None
                else:self.telemetry.receive(state)
                self.assertIsNotNone(self.manager.can_start(self.action,True))
                with self.assertRaises(Rejected):self.manager.start('fc_reboot',True)
        self.assertFalse(self.telemetry.calls)
    def test_stale_status_denied(self):
        self.telemetry.receive(ground());self.telemetry.rx=time.monotonic()-3
        with self.assertRaises(Rejected):self.manager.start('fc_reboot',True)
        self.assertFalse(self.telemetry.calls)
    def test_latest_status_rechecked_and_request_id_deduplicated(self):
        app=Application(self.root,self.root/'app',telemetry=self.telemetry,code='reboot-test')
        try:
            body={'action':'fc_reboot','request_id':uuid.uuid4().hex}
            self.telemetry.receive({**ground(),'armed':True})
            with self.assertRaises(Rejected):app.mutate('/api/start',body,'test-session')
            self.telemetry.receive(ground())
            first=app.mutate('/api/start',body,'test-session')
            second=app.mutate('/api/start',body,'test-session')
            self.assertEqual(first,second)
            self.assertEqual(self.telemetry.calls,[('fc_reboot',None)])
        finally:app.close()

class FcRebootCleanupTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.root=Path(self.temp.name)
        self.telemetry=RpcTelemetry();self.telemetry.receive(ground())
        self.telemetry.graph={'nodes':[],'publishers':{},'rx':time.monotonic()}
        self.order=self.root/'stop-order.txt'
        actions=catalogue(self.root)
        self.bag_action=next(a.id for a in actions.values() if a.category=='bags')
        self.comm_action=next(a.id for a in actions.values() if a.category=='comm')
        self.roles={'lio':'sensor','bridge':'bridge',self.bag_action:'bag',self.comm_action:'comm'}
        for ident,role in self.roles.items():
            program=('import signal,time;from pathlib import Path;'
                f'path=Path({str(self.order)!r});'
                f'signal.signal(signal.SIGINT,lambda *args:(path.open("a").write({role!r}+"\\n"),exit(0)));'
                'print("READY",flush=True);time.sleep(90)')
            actions[ident]=replace(actions[ident],argv=(sys.executable,'-u','-c',program),
                                  resources=tuple(r for r in actions[ident].resources if ident!='lio' or r!='fc_link'),critical=False)
        self.actions=actions
        self.manager=Manager(self.root,actions,self.telemetry,self.root/'runtime',demo=False)
        self.processes=[]
    def tearDown(self):
        self.manager.close()
        for process in self.processes:
            if process.poll() is None:
                try:os.killpg(process.pid,signal.SIGINT)
                except ProcessLookupError:pass
            try:process.wait(timeout=3)
            except Exception:os.killpg(process.pid,signal.SIGKILL);process.wait()
        self.temp.cleanup()
    def wait(self,predicate,seconds=7):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            if predicate():return
            time.sleep(.02)
        self.fail('Timed out waiting for reboot cleanup')
    def start_helpers(self):
        jobs={}
        for ident in self.roles:
            self.telemetry.receive(ground())
            jobs[ident]=self.manager.start(ident)
            self.processes.append(self.manager.processes[jobs[ident]['id']])
            if ident=='lio':self.telemetry.graph['publishers'].update({'/livox/lidar':1,'/livox/imu':1})
        self.wait(lambda:all('READY' in self.manager.logs(j['id'])['text'] for j in jobs.values()))
        return jobs
    def test_success_stops_recording_bridge_and_estimator_after_reply(self):
        jobs=self.start_helpers()
        reply=Future()
        self.telemetry.submit_mission=lambda action,distance:reply
        self.telemetry.receive(ground())
        request=self.manager.start('fc_reboot')
        time.sleep(.6)
        self.assertTrue(all(p.poll() is None for p in self.processes),'No job stops before the FC service reply')
        # FC telemetry can disappear as soon as the reboot command is sent.
        self.telemetry.rx=None
        reply.set_result(SimpleNamespace(success=True,message='command sent'))
        self.wait(lambda:self.manager.jobs[request['id']]['cleanup']['state']=='complete')
        self.assertEqual(self.order.read_text().splitlines(),['bag','bridge','sensor'])
        for ident in ('lio','bridge',self.bag_action):
            self.assertEqual(self.manager.jobs[jobs[ident]['id']]['state'],'stopped')
        self.assertIsNone(self.manager.processes[jobs[self.comm_action]['id']].poll())
        self.assertEqual(self.telemetry.calls,[])
    def test_rejected_request_keeps_all_helpers_running(self):
        jobs=self.start_helpers()
        self.telemetry.submit_mission=lambda action,distance:self.done(False)
        self.telemetry.receive(ground())
        request=self.manager.start('fc_reboot')
        self.wait(lambda:self.manager.jobs[request['id']]['state']=='failed')
        self.assertEqual(self.manager.jobs[request['id']]['cleanup']['state'],'cancelled')
        self.assertTrue(all(p.poll() is None for p in self.processes))
        self.assertFalse(self.order.exists())
    def done(self,success):
        reply=Future();reply.set_result(SimpleNamespace(success=success,message='reply'));return reply
    def test_cleanup_blocks_new_pipeline_and_survives_web_restart(self):
        jobs=self.start_helpers()
        # Persist the state reached after the FC service succeeded, before any shutdown.
        self.manager.close()
        request={'id':uuid.uuid4().hex,'action':'fc_reboot','label':'FC 재부팅',
                 'state':'succeeded','started':time.time(),'ended':time.time(),'returncode':0,
                 'pid':0,'pgid':0,'backend':'rpc','message':'command sent','argv':[],
                 'cleanup':{'state':'stopping','stages':[[jobs[self.bag_action]['id']],
                            [jobs['bridge']['id']],[jobs['lio']['id']]]}}
        self.manager.jobs[request['id']]=request
        self.assertIn('자동 종료',self.manager.can_start(self.actions['lio']))
        self.manager._save()
        self.telemetry.rx=None
        self.manager=Manager(self.root,self.actions,self.telemetry,self.root/'runtime',demo=False)
        self.wait(lambda:self.manager.jobs[request['id']]['cleanup']['state']=='complete')
        self.assertEqual(self.order.read_text().splitlines(),['bag','bridge','sensor'])
        self.assertIsNone(self.processes[-1].poll())

    def test_disarmed_automatic_takeoff_group_can_stop_with_cached_offboard_mode(self):
        self.telemetry.receive({**ground(),'px4_mode':[6,0]})
        job={'action':'super_takeoff','state':'running'}
        self.assertIsNone(self.manager.can_stop(job,True))
        self.telemetry.receive({**ground(),'armed':True,'px4_mode':[6,0]})
        self.assertIsNotNone(self.manager.can_stop(job,True))

    def test_reboot_stops_combined_pipeline_and_saves_recording(self):
        self.actions['lio']=replace(self.actions['lio'],resources=('sensors','camera','fc_link'))
        del self.roles['bridge']
        jobs=self.start_helpers()
        request=self.manager.start('fc_reboot')
        self.wait(lambda:self.manager.jobs[request['id']]['cleanup']['state']=='complete')
        self.assertEqual(self.order.read_text().splitlines(),['bag','sensor'])
        self.assertEqual(self.manager.jobs[jobs['lio']['id']]['state'],'stopped')
        self.assertIsNone(self.manager.processes[jobs[self.comm_action]['id']].poll())
