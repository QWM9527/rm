import unittest
import json
from pathlib import Path
import numpy as np
from core.fusion import fuse, transform


class TestFusion(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads((Path(__file__).resolve().parents[1] / "config/example.json").read_text())
        self.images = [np.full((480,640,3), i, np.uint8) for i in (10,20)]
        self.clouds = [[[2,-.1,0],[5,-.1,0]], [[-3,.1,0],[np.nan,0,0]]]

    def test_front_back_and_occlusion(self):
        p, (a,b) = fuse(self.cfg,[0,1,2,3],self.clouds,self.images)
        np.testing.assert_equal(p[:,0], [2,5,-3])
        np.testing.assert_equal(p[:,1:3], 0)
        np.testing.assert_equal(p[:,[3,6]], [[10,-1],[-1,-1],[-1,20]])
        self.assertEqual((a[240,320],b[240,320]), (2,3))
        self.assertTrue(np.isnan(a[0,0]))

    def test_overlap(self):
        self.cfg["cameras"][1] = self.cfg["cameras"][0]
        p,_ = fuse(self.cfg,[0]*4,self.clouds,self.images)
        np.testing.assert_equal(p[0,3:], [10]*3+[20]*3)

    def test_delay(self):
        with self.assertRaises(ValueError):
            fuse(self.cfg,[0,0,0,16000000],self.clouds,self.images)

    def test_empty(self):
        p,_ = fuse(self.cfg,[0]*4,[[],[]],self.images)
        self.assertEqual(p.shape,(0,9))

    def test_mirror(self):
        with self.assertRaises(ValueError):
            transform(np.diag([-1,1,1,1]))
