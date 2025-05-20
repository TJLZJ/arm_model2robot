import rospy
from communicationPort.msg import PosCmd
from SlaveRosPort import ArmSlaveRos

a = ArmSlaveRos()
a.StartBag2cmd(0)

