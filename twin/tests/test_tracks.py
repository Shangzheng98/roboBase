from pathlib import Path
from math import pi, radians
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from tracks import tracks, single_panel, GAP
from lab import analyse


class TrackTest(unittest.TestCase):
    def test_known_projection(self):
        pts = [[284,208],[356,208],[356,239],[284,239]]
        self.assertEqual(single_panel(pts), [(0.,0.,0.)])
        self.assertEqual(single_panel([]), [])

    def test_symmetry(self):
        out = tracks([[(0,0,radians(v))] for v in (89,0,1)], True)
        self.assertAlmostEqual(out[1][0][3],pi/2)
        self.assertAlmostEqual(out[2][0][3],radians(91))

    def test_bracketed_gaps_only(self):
        out = tracks([[],[(0,0,0)],[],[(2,0,.1)],[]],True)
        self.assertEqual(out[0], [])
        self.assertEqual(out[-1], [])
        self.assertEqual(out[2], [[1,1.,0.,.05,False]])
        raw = tracks([[(0,0,0)],[],[(2,0,.1)]],False)
        self.assertFalse(raw[1])

    def test_long_gap(self):
        inp = [[(1,2,3)]]+[[] for _ in range(GAP+1)]+[[(1,2,3)]]
        out = tracks(inp,True)
        self.assertFalse(any(out[1:-1]))
        self.assertNotEqual(out[0][0][0],out[-1][0][0])

    def test_quarter_turn_during_gap(self):
        out = tracks([[(0,0,radians(i*10%90))] if i<5 or i>12 else []
                      for i in range(16)], True)
        for i in range(16):
            self.assertAlmostEqual(out[i][0][3],radians(i*10))

    def test_independent_id_despite_order(self):
        a = (28,40,0)
        b = (-28,-40,.3)
        out = tracks([[a,b],[b],[b,a]],True)
        self.assertEqual(out[1][0],[1,*a,False])
        self.assertEqual(out[-1][1],[2,*b,True])

    def test_estimates_do_not_read_reference(self):
        row = dict(old=[[284,208],[356,208],[356,239],[284,239]], fits=[[0,0,.25,.4,[]]])
        a = [dict(row, truth=[[1,2,0,1]]) for _ in range(3)]
        b = [dict(row, truth=[[100,200,.6,4],[-100,30,.1,3]]) for _ in range(3)]
        s1=analyse(a,'travel',27)
        s2=analyse(b,'reverse',15)
        for key in ['classic','modern']:
            self.assertEqual([r[key] for r in a],[r[key] for r in b])
            self.assertNotEqual(s1[key]['coverage'],s2[key]['coverage'])
