from SlaveRos2SocketPort import ArmSlaveRos

arm = ArmSlaveRos()
arm.setRos2Socket('192.168.1.53',57749)
arm.startRos2Socket_camera345()
