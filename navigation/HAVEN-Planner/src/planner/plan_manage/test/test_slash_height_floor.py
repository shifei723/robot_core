"""Safety boundary tests; calls actual callbacks with in-memory publishers, no ROS graph."""
import math,sys,unittest
from pathlib import Path
from types import SimpleNamespace
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import leg_height_control as geometry
from leg_height_to_posture import LegHeightToPosture
from slash_leg_controller import SlashLegController
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32
from builtin_interfaces.msg import Time

class Publisher:
 def __init__(self):self.messages=[]
 def publish(self,msg):self.messages.append(msg)
class TestSlashHeightFloor(unittest.TestCase):
 def test_ik_and_ramp_never_command_below_floor(self):
  self.assertEqual(geometry.MIN_LOW,.14)
  for ik in (geometry.left_ik,geometry.right_ik):
   expected=ik(0,.14,0)
   for value in (0,.08,.13,.134,.139999):self.assertEqual(ik(0,value,0),expected)
  for current in (.13,.134,.14,.25):
   for target in (.08,.13,.14,.25):
    self.assertGreaterEqual(geometry.leg_height_ramp(current,target,.02),.14)
 def bridge(self):
  clock=SimpleNamespace(now=lambda:SimpleNamespace(to_msg=lambda:Time()))
  return SimpleNamespace(height_min=.14,height_max=.36,target_h=None,clamped_warned=False,
     get_logger=lambda:SimpleNamespace(warn=lambda *_:None),get_clock=lambda:clock,posture_pub=Publisher())
 def test_final_posture_output_respects_floor(self):
  obj=self.bridge()
  for request in (-1.,0.,.13,.134,.13999,.14,.25,.9):
   LegHeightToPosture._height_callback(obj,Float32(data=request));LegHeightToPosture._publish(obj)
   height=obj.posture_pub.messages[-1].position[0]
   self.assertGreaterEqual(height,.14);self.assertLessEqual(height,.36)
 def test_nonfinite_commands_do_not_replace_previous_target(self):
  obj=self.bridge();LegHeightToPosture._height_callback(obj,Float32(data=.25))
  for request in (float('nan'),float('inf'),float('-inf')):
   LegHeightToPosture._height_callback(obj,Float32(data=request));self.assertEqual(obj.target_h,.25)
 def test_actual_fk_feedback_is_not_clamped_to_command_floor(self):
  msg=JointState();msg.name=['left_front_joint_link','left_back_joint_link','right_front_joint_link','right_back_joint_link'];msg.position=[math.radians(-3.4)]*4
  expected=geometry.measure_leg_height(*([-3.4]*4));self.assertLess(expected,.14)
  obj=SimpleNamespace(leg_height_pub=Publisher())
  SlashLegController._robot_joint_callback(obj,msg)
  self.assertAlmostEqual(obj.current_h,expected,places=12)
  self.assertAlmostEqual(obj.leg_height_pub.messages[-1].data,expected,places=7)
  self.assertLess(obj.leg_height_pub.messages[-1].data,.14)
if __name__=='__main__':unittest.main()
