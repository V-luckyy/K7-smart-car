"""Exercise the real board script in isolated homes; SSH, ROS and compiler are the boundaries."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools/panel'))
import maintenance as m

class ReleaseTests(unittest.TestCase):
    def test_release_transaction(self):
        for failure in ('build','switch','unreachable','success'):
            with self.subTest(failure=failure),tempfile.TemporaryDirectory(prefix='K7 Windows path ') as temp:
                root=Path(temp);ws=root/'working tree';(ws/'src').mkdir(parents=True)
                (ws/'src/new_algorithm.py').write_text('VALUE=17\n')
                (ws/'build').mkdir();(ws/'build/cache').touch()
                cal=ws/'src/k7_camera/config';cal.mkdir(parents=True)
                for side in ('left','right'):(cal/(side+'.yaml')).write_text('default')
                bins=root/'bin';bins.mkdir()
                setup=root/'jazzy.bash';setup.write_text(':')
                for name,body in {'ros2':'exit 0','pgrep':'exit 1',
                    'python3':'exit 0','colcon':"mkdir -p install; touch install/setup.bash"}.items():
                    f=bins/name;f.write_text('#!/bin/bash\n'+body+'\n');f.chmod(0o755)
                ips={car:f'127.0.0.{i}' for i,car in enumerate(m.CARS,1)}
                homes={k:root/k for k in ips}
                for k,h in homes.items():
                    old=h/'Code/K7_ros2';p=old/'src/k7_camera/config';p.mkdir(parents=True)
                    for side in ('left','right'):(p/(side+'.yaml')).write_text(k+side)
                    (old/'old.py').touch()
                class Local(m.Deployment):
                    def command(self,k,args,script=None):
                        import shutil
                        if args[0]=='scp':
                            shutil.copyfile(args[-2],homes[k]/'upload.tar');return
                        step=args[-1].split()[-4]
                        if failure=='build' and k=='car2' and step=='build':raise RuntimeError('compiler failed')
                        if failure=='unreachable' and k=='car2' and step=='rollback':raise RuntimeError('offline')
                        script=script.replace('/opt/ros/jazzy/setup.bash','"'+str(setup)+'"').replace('/tmp/k7-$id.tar','$HOME/upload.tar').replace('/tmp/k7-panel-board.lock','"$HOME/board.lock"')
                        subprocess.run(['bash','-s','--',step,self.id,k,self.digest],input=script,text=True,check=True,capture_output=True,
                            env={**os.environ,'HOME':str(homes[k]),'PATH':str(bins)+':'+os.environ['PATH']})
                        if failure in ('switch','unreachable') and step=='activate' and k=='car2':raise RuntimeError('lost ack')
                with patch.object(m,'WORKSPACE',ws),patch.object(m,'JOURNAL',root/'versions.json'):
                    d=Local(ips);d.run()
                    self.assertFalse(d.active)
                    if failure=='success':self.assertEqual(d.phase,'完成',d.view())
                    for k,h in homes.items():
                        old=h/'Code/K7_ros2'
                        if failure=='success':
                            self.assertEqual((old/'.k7-source').read_text().strip(),d.digest)
                            self.assertEqual((old/'src/k7_camera/config/left.yaml').read_text(),k+'left')
                            self.assertTrue((old/'src/new_algorithm.py').exists())
                            self.assertFalse((old/'build/cache').exists())
                        elif failure!='unreachable' or k!='car2':self.assertTrue((old/'old.py').exists())
                    self.assertEqual(m.pending_versions(),{ips['car2']} if failure=='unreachable' else set())
                    self.assertEqual(d.phase=='完成',failure=='success')
