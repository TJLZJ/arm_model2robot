import time
from SlaveRos2SocketPort_JointsControl import ArmSlaveRos

arm = ArmSlaveRos()
# arm.setRos2Socket('192.168.1.53',57749)
# arm.startRos2Socket_JointsControl_camera345()

for i in range(50):
    arm.SendJointsCmdSlave2([0.3,0,0,0,0,0,0])
    time.sleep(0.01)
