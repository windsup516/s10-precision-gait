"""Check the independent wire decoder, including sign and ordering errors."""
from types import SimpleNamespace as NS
import unittest
from loopback import check_output, DIR, OFFSET

class Wire(unittest.TestCase):
    def setUp(self):
        self.rows = [[80 if i%4!=3 else 0, i*.125, 2 if i%4!=3 else .8,
                      -i*.25,i*.5] for i in range(16)]
        self.items = [NS(kp=kp, position=(pos-OFFSET[i])*DIR[i], kd=kd, velocity=v*DIR[i],
                         torque=t*DIR[i], control_word=4)
                      for i,(kp,pos,kd,v,t) in enumerate(self.rows)]
        self.msg = NS(data=NS(joints_data=self.items))

    def test_correct(self):
        self.assertLess(check_output(self.rows,self.msg),1e-12)

    def test_wrong_sign(self):
        self.items[5].velocity *= -1
        self.assertRaises(ValueError,check_output,self.rows,self.msg)

    def test_reordered(self):
        self.items[5],self.items[9] = self.items[9],self.items[5]
        self.assertRaises(ValueError,check_output,self.rows,self.msg)

    def test_unchanged_wrong_gain(self):
        self.rows[3][0]=self.items[3].kp=80
        self.assertRaises(ValueError,check_output,self.rows,self.msg)

    def test_partial(self):
        self.items.pop()
        self.assertRaises(ValueError,check_output,self.rows,self.msg)

    def test_command(self):
        self.items[0].control_word=2
        self.assertRaises(ValueError,check_output,self.rows,self.msg)

    def test_nonfinite(self):
        self.items[7].position=float("nan")
        self.assertRaises(ValueError,check_output,self.rows,self.msg)

    def test_position_offset(self):
        self.items[1].position += .0001
        self.assertRaises(ValueError,check_output,self.rows,self.msg)

if __name__=="__main__":
    unittest.main()
