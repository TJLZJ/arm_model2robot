from SlaveRos2SocketPort_ListVersion_twoArm_head_ArmTest import ArmSlaveRos
import time

arm = ArmSlaveRos()
arm.setRos2Socket('10.86.23.10',57771)
# arm.startRos2Socket_camera345_ListVersion()
arm.startRos2Socket_camera12345_ListVersion()


# for i in range(100):
#     arm.SendEndPosSlave1(0,0.1,0,0,0,0,0)
#     arm.SendEndPosSlave2(0.1,0,0,0,0,0,0)
#     time.sleep(0.05)

# time.sleep(0.1)
# print("slave 1 end pos:",arm.slave1EndPos)
# print("slave 2 end pos:",arm.slave2EndPos)
