"""Recorder CLI contract; the fake ros2 executable cannot access devices or DDS."""
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import unittest
import yaml

SOURCE=Path(__file__).resolve().parents[2]
REQUIRED='''/zav/epic/status /epic/state /epic/trigger /mission/st10_manual
/mission/exploration_complete /epic/profile_path /mission/exploration_path /epic/profile_cloud /viewpoint_centers
/zav/epic/profile_transform /zav/super/goal /zav/super/entry_goal /planning_cmd/poly_traj
/zav/super/controller_status /zav/super/rates /zav_real/status /zav_real/fc_rate_samples
/super_lio/odom /super_lio/imu/odom /zav/lio/odometry /argo/super/odom
/epic/profile_odom /livox/imu /time_cost /rosout'''.split()

class BagTests(unittest.TestCase):
    def test_epic_adds_requested_topics_without_duplicates_and_keeps_other_modes(self):
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp);scripts=root/'scripts';scripts.mkdir();binary=root/'bin';binary.mkdir()
            for name in ('run_bag.sh','bag_epic_qos.yaml'):shutil.copy2(SOURCE/name,scripts/name)
            fake=binary/'ros2';fake.write_text('#!/usr/bin/env python3\nimport json,sys\nprint("ARGS="+json.dumps(sys.argv[1:]))\n');fake.chmod(0o755)
            env=dict(os.environ,PATH=str(binary)+os.pathsep+os.environ['PATH'])
            for mode in ('epic','superlivo','superlio','livo','lio'):
                result=subprocess.run(['bash',str(scripts/'run_bag.sh'),mode],env=env,text=True,capture_output=True,check=True)
                args=json.loads(next(line[5:] for line in result.stdout.splitlines() if line.startswith('ARGS=')))
                topics=[arg for arg in args if arg.startswith('/') and not arg.startswith(temp)]
                self.assertEqual(len(topics),len(set(topics)))
                self.assertTrue({'/livox/lidar','/livox/imu','/camera/full/image_raw/compressed',
                                 '/camera/rear/image_raw/compressed','/camera/front/diagnostics'}<=set(topics))
                if mode=='epic':
                    self.assertTrue(set(REQUIRED)<=set(topics));self.assertIn('/zav/super/planner_cancel',topics)
                    self.assertIn('/zav/super/trajectory_feedback',topics)
                    self.assertRegex(args[args.index('-o')+1],r'/epic_debug_\d{6}_\d{6}$')
                    qos=yaml.safe_load((scripts/'bag_epic_qos.yaml').read_text())
                    self.assertEqual(set(qos),set(topics))
                    self.assertEqual(qos['/camera/full/image_raw/compressed']['reliability'],'reliable')
                    self.assertEqual(qos['/camera/rear/image_raw/compressed']['reliability'],'reliable')
                    self.assertEqual(qos['/livox/imu']['reliability'],'best_effort')
                    self.assertEqual(qos['/zav/epic/profile_transform']['durability'],'transient_local')
                    self.assertEqual(qos['/epic/profile_cloud']['reliability'],'best_effort')
                    self.assertEqual(qos['/viewpoint_centers']['reliability'],'reliable')
                    for topic in ('/epic/profile_cloud','/viewpoint_centers'):
                        self.assertEqual(qos[topic]['durability'],'volatile')
                else:
                    visual = mode in ('livo','superlivo')
                    self.assertEqual('/camera/image_raw' in topics,visual)
                    self.assertEqual(len(topics),6 if visual else 5)
            result=subprocess.run(['bash',str(scripts/'run_bag.sh'),'epic;false'],env=env,capture_output=True)
            self.assertEqual(result.returncode,2)
