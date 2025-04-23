from TritonInferenceClient import TritonInferenceClient
from Turtle1Controller import Turtle1Controller
import numpy as np

class RoboClient:
    def __init__(self, model_name="model", 
                 server_address="10.13.10.62:8001", output_names=None, use_grpc=True):
        output_names = [
            "FOLLOW1_POS",
            "FOLLOW2_POS",
            "FOLLOW1_JOINTS",
            "FOLLOW2_JOINTS"]
        # 建立连接
        self.tiClient = TritonInferenceClient(
            model_name=model_name,
            address=server_address,
            output_names=output_names,
            use_grpc=True)
        self.controller = Turtle1Controller()


    def runOnce(self):
        inputs = {
            "ACTION_FOLLOW1_POS": np.array(self.controller.slave1EndPos).astype(np.float32),
            "ACTION_FOLLOW2_POS": np.array(self.controller.slave2EndPos).astype(np.float32),
            "ACTION_FOLLOW1_JOINTS_CUR": np.array(self.controller.slave1JointsCur).astype(np.float32),
            "ACTION_FOLLOW2_JOINTS_CUR": np.array(self.controller.slave2JointsCur).astype(np.float32),
            "CAMERA_LEFT": self.controller.cv_image1,
            "CAMERA_FRONT": self.controller.cv_image2,
            "CAMERA_RIGHT": self.controller.cv_image3}
        outputs = self.tiClient.infer(inputs) # 接收推理结果
        slave1EndPosCmds = outputs["FOLLOW1_POS"]
        slave2EndPosCmds = outputs["FOLLOW2_POS"]

        for cmd1,cmd2 in zip(slave1EndPosCmds, slave2EndPosCmds):
            self.controller.SendEndPosSlave1(
                x=cmd1[0], y=cmd1[1], z=cmd1[2],
                roll=cmd1[3], pitch=cmd1[4], yaw=cmd1[5],
                gripper=cmd1[6])
            self.controller.SendEndPosSlave2(
                x=cmd2[0], y=cmd2[1], z=cmd2[2],
                roll=cmd2[3], pitch=cmd2[4], yaw=cmd2[5],
                gripper=cmd2[6])
        
        

    def run(self):
        while True:
            try: self.runOnce()
            except Exception as e:
                print(f"推理失败: {str(e)}")


if __name__ == "__main__":
    client = RoboClient(model_name="brew_coffee", server_address="10.13.10.62:8001")
    client.run()
