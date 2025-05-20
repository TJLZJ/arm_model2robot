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


for i in range(100):
    a.SendEndPosSlave2(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.4)
    # a.SendEndPosSlave1(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    # a.jointsCmd1(jointData)
    # a.jointsCmd2(jointData)
    rospy.sleep(0.005)




# ed = 0
# pos = [0.0,0.0,0.0,0.0,0.0,0.0,0.0]

# tt = threading.Thread(target = a.rosSpin)
# tt.start()
# time.sleep(0.5)

# def timeDetection(): 
#     while True:
#         if np.max(np.abs(np.array(a.slave2EndPos)[:3] - np.array(pos)[:3])) < 0.01:
#             ed = rospy.Time.now()
#             print("a.slave2EndPos",a.slave2EndPos[0])
#             print("targetPos:",pos[0])
#             # print("delta secs:",ed.secs - st.secs)
#             print("delta secs",(ed.secs -st.secs) + (ed.nsecs - st.nsecs)/1e9)
#             break

# for i in range(60):
#     if i == 0:
#         t = threading.Thread(target = timeDetection)
#         st = rospy.Time.now()
#         t.start()
#     a.SendEndPosSlave2(pos[0],pos[1],pos[2],pos[3],pos[4],pos[5],pos[6])
#     rospy.sleep(0.005)

