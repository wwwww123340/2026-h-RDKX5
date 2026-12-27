"""Passive calibration tests. No device access."""

# Source layout: support direct scripts and unittest from src/.
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
_SRC = _ROOT / 'src'
for _p in (str(_SRC / 'control'), str(_SRC / 'hardware'), str(_SRC / 'apps'), str(_SRC / 'tools'), str(_SRC / 'analysis')):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))
_v = str(_SRC / 'vision')
if _v not in _sys.path:
    _sys.path.append(_v)
if str(_SRC) not in _sys.path:
    _sys.path.insert(0, str(_SRC))
FIXTURES = _ROOT / 'data' / 'fixtures'
SERVICES = _ROOT / 'services'
import csv
from pathlib import Path
import shutil
import tempfile
import unittest

from tools.release_report import crossings, report


class ReleaseTests(unittest.TestCase):
    def test_opposite_starts(self):
        for sign in (-1,1):
            x=[sign*q for q in (19,19,18.6,18.4,17.7,12,3,-.2,-1,-2)]
            hits=list(crossings(sign*19,x,[i/30 for i in range(len(x))],list(range(len(x)))))
            self.assertEqual(hits,[(.3,2),(.5,3),(1.,4),(19,7)])

    def test_gaps_and_wrong_direction(self):
        t=[i/30 for i in range(6)]
        with self.assertRaises(ValueError):
            list(crossings(19,[19,19,18,17,16,15],t,[1,2,4,5,6,7]))
        with self.assertRaises(ValueError):
            list(crossings(-19,[-19,-19,-20,-21,-22,-23],t,range(6)))
        self.assertFalse(list(crossings(19,[19,18,19,19,19,19],t,range(6))))

    def test_reference_and_mirrored_positions(self):
        root=FIXTURES
        with tempfile.TemporaryDirectory() as tmp:
            name='release_2755758918054'
            prefix=str(Path(tmp)/name)
            for ext in ('.vision.csv','.edges'):
                shutil.copyfile(root/(name+ext),prefix+ext)
            baseline=report(prefix)
            self.assertEqual(baseline['start_side'],'left')
            self.assertEqual(baseline['events'][0]['deg_at_read'],4.432)
            self.assertAlmostEqual(baseline['to_center_s'],.6325,places=3)
            self.assertEqual(baseline['from_1mm_to_center_s'],.5002)
            self.assertAlmostEqual(baseline['center_speed_mm_s'],64.83,places=1)
            with open(prefix+'.vision.csv',newline='') as f:
                rows=list(csv.DictReader(f))
            for r in rows:
                if r['x_mm']:
                    r['x_mm']=str(-float(r['x_mm']))
            with open(prefix+'.vision.csv','w',newline='') as f:
                writer=csv.DictWriter(f,fieldnames=rows[0].keys())
                writer.writeheader()
                writer.writerows(rows)
            mirrored=report(prefix)
            self.assertEqual(mirrored['start_side'],'right')
            self.assertEqual(mirrored['to_center_s'],baseline['to_center_s'])
            self.assertEqual(mirrored['events'][0]['seq'],400)
            self.assertEqual(mirrored['events'][0]['deg_at_read'],4.432)
            self.assertEqual(mirrored['center_speed_mm_s'],-baseline['center_speed_mm_s'])

    def test_real_right_start(self):
        root=FIXTURES
        with tempfile.TemporaryDirectory() as tmp:
            name='release_380829103015'
            prefix=str(Path(tmp)/name)
            for ext in ('.vision.csv','.edges'):
                shutil.copyfile(root/(name+ext),prefix+ext)
            data=report(prefix)
            self.assertEqual(data['start_side'],'right')
            self.assertEqual(data['events'][2]['deg_at_read'],-7.439)
            self.assertEqual(data['from_1mm_to_center_s'],.3977)
            self.assertLess(data['center_speed_mm_s'],0)
