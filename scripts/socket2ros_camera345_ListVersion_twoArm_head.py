from SlaveRos2SocketPort_ListVersion_twoArm_head import ArmSlaveRos
import time

if __name__ == '__main__':
    arm = ArmSlaveRos()
    arm.setRos2Socket('117.50.185.159',10810)
    # arm.startRos2Socket_camera345_ListVersion()
    arm.startRos2Socket()


