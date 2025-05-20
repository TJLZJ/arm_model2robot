import rospy
from communicationPort.msg import PosCmd
from communicationPort.msg import JointControl
from SlaveRos2SocketPort import ArmSlaveRos 
import time 
import threading
import numpy as np
import json

a = ArmSlaveRos()
time.sleep(3)
endPosCmd1 = a.slave1EndPos
endPosCmd1[6]=4.0
time.sleep(3)

endPosCmd2 = a.slave2EndPos
endPosCmd2[6]=4.0

for i in range(100):
    a.SendEndPosSlave2(endPosCmd2[0],endPosCmd2[1],endPosCmd2[2],endPosCmd2[3],endPosCmd2[4],endPosCmd2[5],endPosCmd2[6])
    a.SendEndPosSlave1(endPosCmd1[0],endPosCmd1[1],endPosCmd1[2],endPosCmd1[3],endPosCmd1[4],endPosCmd1[5],endPosCmd1[6])
    rospy.sleep(0.005)
