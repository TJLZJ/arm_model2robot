from SlaveRos2SocketPort_ListVersion_twoArm_head import ArmSlaveRos
import time

if __name__ == '__main__':
    arm = ArmSlaveRos()
    arm.setRos2Socket('10.8.10.53',57770)
    # arm.startRos2Socket_camera345_ListVersion()
    arm.startRos2Socket()


