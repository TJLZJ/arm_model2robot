import rospy
from communicationPort.msg import PosCmd
from communicationPort.msg import JointControl
from SlaveRosPort import ArmSlaveRos

a = ArmSlaveRos()
#a.setBag2cmd()
for i in range(100):
    a.SendEndPosSlave2(0.15, 0.0, -0.09, 0.0, 1.57, 0.0, 0.0)
    a.SendEndPosSlave1(0.1, 0.1, 0.1, 0.0, 0.0, 0.0, 0.0)
    rospy.sleep(0.05)
