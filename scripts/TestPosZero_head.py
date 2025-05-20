import rospy
from communicationPort.msg import PosCmd
from communicationPort.msg import JointControl
from SlaveRos2SocketPort import ArmSlaveRos 
import time 
import threading
import numpy as np
import json

a = ArmSlaveRos()
for i in range(100):
    a.SendEndPosSlave2(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    a.SendEndPosSlave1(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    #rospy.set_param("angle_p",-1.0)
    #rospy.set_param("angle_y",0.0)
    # a.Slave2JointsPub(data)
    rospy.sleep(0.005)
