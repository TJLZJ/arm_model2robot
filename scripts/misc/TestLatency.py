import rospy
import numpy as np
from communicationPort.msg import PosCmd
#from std
from SlaveRos2SocketPort import ArmSlaveRos
from rosbags.rosbag1 import Reader
from rosbags.serde import deserialize_cdr, ros1_to_cdr
from rosbags.image import message_to_cvimage
import cv2
import os
from rosbags.serde import serialize_cdr
from rosbags.typesys import get_types_from_msg, register_types
import json

class bag2CmdList():
    def __init__(self,folderPath):
        JOINTCONTROL_MSG = """
        float32[7] joint_pos
        float32[7] joint_dev
        float32[7] joint_cur
        int32 mode
        """
        register_types(get_types_from_msg(JOINTCONTROL_MSG, 'arm_control/msg/JointInformation'))

        POSCMD_MSG = """
        float64 x
        float64 y
        float64 z
        float64 roll
        float64 pitch
        float64 yaw
        float64 gripper
        int32 mode1
        int32 mode2
        """
        register_types(get_types_from_msg(POSCMD_MSG, 'arm_control/msg/PosCmd'))
        folderPath
        with Reader(filePath) as f:
            for connection, timestamp, rawdata in reader.messages():
                if connection.topic == '/follow1_pos_back':
                    msg = deserialize_cdr(ros1_to_cdr(rawdata, connection.msgtype), connection.msgtype)
                    result_l.append([msg.x,msg.y,msg.z,msg.roll,msg.pitch,msg.yaw,msg.gripper])
                    count_l += 1

                if connection.topic == '/follow2_pos_back':
                    msg = deserialize_cdr(ros1_to_cdr(rawdata, connection.msgtype), connection.msgtype)
                    result_r.append([msg.x,msg.y,msg.z,msg.roll,msg.pitch,msg.yaw,msg.gripper])
                    count_r += 1

        count_l = 0
        count_r = 0
        self.result_l,self.result_r = [],[]

        print(count_l,count_r)
        self.len_result = min(len(result_l),len(result_r))
        self.arm = ArmSlaveRos()

        self.currentTarget_l = []
        self.currentTarget_r = []
        self.initPos_l = []
        self.initPos_r = []
    
    def isFinished(self,minPos):
        currentPos_l = np.array(self.arm.slave1EndPos)
        currentPos_r = np.array(self.arm.slave2EndPos)
        currentTarget_l = np.array(self.currentTarget_l)
        currentTarget_r = np.array(self.currentTarget_r)
        # Only for six dimension
        deltaL = np.abs(currentPos_l - currentTarget_l)[0:6]
        deltaR = np.abs(currentPos_r - currentTarget_r)[0:6]
        for l,r in zip(deltaL,deltaR):
            if l > minPos:return False
            if r > minPos:return False
        return True

    def isStartMoving(self,minPos):
        currentPos_l = np.array(self.arm.slave1EndPos)
        currentPos_r = np.array(self.arm.slave2EndPos)
        initPos_l = np.array(self.initPos_l)
        initPos_r = np.array(self.initPos_r)
        delta_l = np.abs(currentPos_l - initPos_l)
        delta_r = np.abs(currentPos_r - initPos_r)
        if l,r in zip(delta_l,delta_r):
            if l > minPos:return True
            if r > minPos:return True

    def run(self,delay):
        self.data = {}
        for i in range(self.len_result):
            l,r = result_l[i],result_r[i]
            self.arm.SendEndPosSlave1(l[0],l[1],l[2],l[3],l[4],l[5],l[6])
            self.arm.SendEndPosSlave2(r[0],r[1],r[2],r[3],r[4],r[5],r[6])
            minPos = 0.005

            # moving detection blocking
            while self.isFinished(minPos) is False:pass
            st = rospy.Time.now()

            # reaching detection blocking 
            while self.isStartMoving(minPos) is False:pass
            ed = rospy.Time.now()

            deltaT = ed - st
            rospy.sleep(delay)

    def save2File(self,data,filePath):
        with open(filePath,'w',encoding="utf-8") as f:
            json.dump(data, f, ensure_ascii=False, indent=4)

if __name__ == "__main__":
    folderPath = ""
    b = bag2CmdList(folderPath)
    resultPath = "result.json"
    b.run(0.005)
    b.save2File(b.data,resultPath)
