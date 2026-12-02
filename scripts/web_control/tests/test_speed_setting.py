import sys
import tempfile
import unittest
from pathlib import Path

import yaml

sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from web_control.runtime import Rejected
from web_control.speed_setting import speed_setting


class SpeedSettingTest(unittest.TestCase):
    def test_update_preserves_other_values_and_comments(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'common.yaml'
            path.write_text('traj_opt:\n  boundary:\n    max_vel: 3 # speed\nother:\n  max_vel: 7\n')
            for value in (1, 1.3, 0, 5, .000001, 1.325):
                speed_setting(path,value)
                data=yaml.safe_load(path.read_text())
                self.assertEqual(data['other']['max_vel'],7)
                self.assertIn('# speed',path.read_text())
                stored=data['traj_opt']['boundary']['max_vel']
                self.assertIs(type(stored),float)
                self.assertEqual(stored,value)
                self.assertEqual(speed_setting(path),dict(max_vel=value,profile_default=False))
            before=path.read_bytes()
            for bad in (-.1,5.01,True,'1',float('nan'),float('inf')):
                with self.assertRaises(Rejected):
                    speed_setting(path,bad)
            self.assertEqual(path.read_bytes(),before)
