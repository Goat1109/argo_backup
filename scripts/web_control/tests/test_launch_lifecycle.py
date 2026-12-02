"""ROS launch lifecycle test: one Python sleep helper, no ROS sensor/FC nodes."""
from pathlib import Path
import os
import shutil
import signal
import sys
import tempfile
import time
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from web_control.catalog import Action
from web_control.runtime import Manager,Telemetry,owned_members


@unittest.skipUnless(shutil.which('ros2') and os.environ.get('ROS_DOMAIN_ID')=='218'
                    and os.environ.get('ROS_LOCALHOST_ONLY')=='1','Requires isolated ROS domain 218 / localhost')
class LaunchLifecycle(unittest.TestCase):
    def test_ros_launch_survives_web_exit_and_stops_its_own_children(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);launch=root/'mock.launch.py'
            launch.write_text('from launch import LaunchDescription\nfrom launch.actions import ExecuteProcess\n'
                'def generate_launch_description():\n'
                ' return LaunchDescription([ExecuteProcess(cmd=["python3","-u","-c",'
                '"import os,time; print(\\\"MOCK_DOMAIN=\\\"+os.environ[\\\"ROS_DOMAIN_ID\\\"],flush=True); time.sleep(60)"],output="screen")])\n')
            action=Action('mock','mock','comm','Only a sleep helper',('ros2','launch',str(launch)),('mock',))
            manager=Manager(root,{'mock':action},Telemetry(),root/'runtime');adopted=None;process=None
            try:
                job=manager.start('mock');process=manager.processes[job['id']]
                until=time.monotonic()+8
                while 'MOCK_DOMAIN=218' not in manager.logs(job['id'])['text'] and time.monotonic()<until:time.sleep(.05)
                self.assertIn('MOCK_DOMAIN=218',manager.logs(job['id'])['text'])
                self.assertGreaterEqual(len(owned_members(job)),2)
                manager.close();self.assertIsNone(process.poll())
                adopted=Manager(root,{'mock':action},Telemetry(),root/'runtime')
                adopted.stop(job['id']);process.wait(timeout=8)
                until=time.monotonic()+3
                while owned_members(job) and time.monotonic()<until:time.sleep(.05)
                self.assertFalse(owned_members(job))
            finally:
                manager.close()
                if adopted:adopted.close()
                if process and process.poll() is None:os.killpg(process.pid,signal.SIGKILL);process.wait()


if __name__=='__main__':unittest.main(verbosity=2)
