from unittest import TestCase

from tools.outdoor.consensus import choose
from tools.outdoor.tile_detect import WINDOWS,global_box


class Consensus(TestCase):
    def test_inverse_tile_and_truncation(self):
        target=[405.,424.,515.,600.]
        boxes=[]
        for k in range(4):
            x,y,_,_=WINDOWS[k]
            q=[(t*512-1000*o)/336 for t,o in zip(target,[x,y,x,y])]
            self.assertTrue(all(abs(a-b)<1.e-8 for a,b in zip(target,global_box(q,k))))
            boxes.append(q)
        result=choose([None,[50,40,63,82]]+boxes)
        self.assertEqual(len(result["support"]),4)
        self.assertTrue(result["selected"].startswith("tile"))
        self.assertTrue(all(abs(a-b)<1.e-8 for a,b in zip(target,result["box"])))
        self.assertIsNone(choose([None,None]+[boxes[0]]+[None]*3)["box"])

    def test_do_not_invent_or_average_boxes(self):
        self.assertIsNone(choose([None]*6)["box"])
        a,b=[130,82,420,330],[140,79,390,310]
        one=choose([a,b]+[None]*4)
        self.assertEqual(one["selected"],"scale2.json")
        self.assertEqual(one["box"],b)
        self.assertEqual(choose([a,None]+[None]*4)["box"],a)
        with self.assertRaises(ValueError):
            choose([None]*5)
        with self.assertRaises(ValueError):
            choose([[1,2,4,-5]]+[None]*5)
