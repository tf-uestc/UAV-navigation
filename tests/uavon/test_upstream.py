"""Compare aggregate outputs against the pinned author's unmodified CLI."""
import math
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools/phase2'))
from uavon.metrics import evaluate, export, summarize

SCRIPT = ROOT/'outside/UAV_ON/utils/classify_metric.py'


@unittest.skipUnless(SCRIPT.exists(),'optional upstream scoring package')
class TestOfficialMetrics(unittest.TestCase):
    def test_scored_export(self):
        rows=[]
        # Synthetic paths only, no benchmark results. Cover all three upstream directories.
        samples=[([0,5,10,15,15],'stop'),([0,5,10,15,10,5,5],'stop'),
                 ([0,5,10,15,10],'collision'),([0,5,10,10],'stop'),
                 ([0,5,5],'stop'),([0,5,0,5,10,15,15],'stop')]
        with tempfile.TemporaryDirectory() as tmp:
            for i,(xs,reason) in enumerate(samples):
                task=dict(episode_id=str(i),pose=[[30,0,0]],size=['small','mid','big'][i%3],
                          info=dict(geodesic_distance=12))
                steps=[dict(ned=[x,0,0],yaw=0,action='forward' if j else None,collision=False)
                       for j,x in enumerate(xs)]
                steps[-1].update(action='stop' if reason=='stop' else 'forward',collision=reason=='collision')
                row,logs=evaluate(task,steps,reason)
                row.update(vlm_calls=0,elapsed_s=0)
                rows.append(row)
                export(Path(tmp),'Fixture',task,row,logs)
            result=subprocess.run([sys.executable,'-X','utf8',str(SCRIPT),'--base_root',tmp],
                                  capture_output=True,check=True)
            out=result.stdout.decode('utf-8')
            summary=summarize(rows)
            for pattern,k,factor in [(r'\(SR\): ([\d.]+)','sr',100),(r'\(OSR\): ([\d.]+)','osr',100),
                                     (r'- All\s+: ([\d.]+)','dts',1),
                                     (r'Failure\): ([\d.]+)','spl',100)]:
                reported=float(re.search(pattern,out).group(1))
                self.assertTrue(math.isclose(reported,summary[k]*factor,abs_tol=.0051),k)
            self.assertIn('Total Tasks      : 6',out)
