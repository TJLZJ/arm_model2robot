import argparse

from SlaveRos2SocketPort_ListVersion_twoArm_head import ArmSlaveRos

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description="Arm socket bridge")
    parser.add_argument("--enable-gradio", action="store_true", help="Enable Gradio visualization dashboard")
    args = parser.parse_args()

    arm = ArmSlaveRos(enable_gradio=args.enable_gradio)
    arm.setRos2Socket('192.168.77.58',57770)
    # arm.startRos2Socket_camera345_ListVersion()
    arm.startRos2Socket()


