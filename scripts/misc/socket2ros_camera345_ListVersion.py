from SlaveRos2SocketPort_ListVersion import ArmSlaveRos

arm = ArmSlaveRos()
arm.setRos2Socket('192.168.1.53',57751)
arm.startRos2Socket_camera345_ListVersion()
# arm.startRos2Socket_camera3451_ListVersion()
# for i in range(40):
#     arm.SendEndPosSlave1(0,0.1,0,0,0,0,0)
#     arm.SendEndPosSlave2(0.1,0,0,0,0,0,0)

# import time
# time.sleep(0.1)
# print("slave 1 end pos:",arm.slave1EndPos)
# print("slave 2 end pos:",arm.slave2EndPos)
