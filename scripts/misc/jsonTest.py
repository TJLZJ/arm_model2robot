import rospy
from communicationPort.msg import PosCmd
from communicationPort.msg import JointControl
from SlaveRos2SocketPort import ArmSlaveRos 
import time 
import threading
import numpy as np
import json
# jointData = JointControl()
# jointData.joint_pos = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
# jointData.joint_vel = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
# jointData.joint_cur = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
# jointData.mode = 1 

a = ArmSlaveRos()
#a.setBag2cmd()
# a.SendEndPosSlave2(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 7)
# time.sleep(0.01)
# a.SendEndPosSlave1(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 7)
# time.sleep(0.01)

with open('old.json','r') as f:
    data = json.load(f)['data']
    for d in data:
        pos = d['follow_right_position']
        rot = d['follow_right_rotation']
        gripper = d['follow_right_gripper']
        time.sleep(0.05)
        a.SendEndPosSlave2(pos[0],pos[1],pos[2],rot[0],rot[1],rot[2],gripper)

