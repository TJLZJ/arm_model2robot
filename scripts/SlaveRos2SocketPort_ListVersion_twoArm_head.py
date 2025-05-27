#!/usr/bin/env python3
import rospy
import sys
import os
sys.path.append('/home/arm/prj/turtle2/modules/src/model2robot/scripts')
sys.path.append('/home/arm/prj/turtle2/modules/src/turtle2_controller')
# import rospkg
# rospack = rospkg.RosPack()
# package_path = rospack.get_path('turtle2_controller')
# sys.path.append(os.path.join(rospack_path, 'turtle2_controller'))
from turtle2_controller.Turtle2Controller import Turtle2Controller

import json
import socket
import cv2
from cv_bridge import CvBridge
import numpy as np
import time
import struct,threading


class ArmSlaveRos():
    ''' Arm Slave Ros Class
    '''
    def __init__(self, nodeName="ArmSlaveNode"):
        # rospy.init_node(nodeName)
        self.bridge = CvBridge()
        self.controller = Turtle2Controller()
        self.rate1 = rospy.Rate(1)  # 1Hz
        self.rate100 = rospy.Rate(100)  # 100Hz

        self.rate1.sleep()
        pose = self.controller.chassis.chassis_pose_data()
        self.controller.set_virtual_zero(pose)

    def setRos2Socket(self, TCP_IP='192.168.1.53', TCP_PORT=57750):
        self.socket_ = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.socket_.setblocking(True) # communication blocking
        self.socket_.connect((TCP_IP, TCP_PORT))
        time.sleep(1)

    def recv_all(self, count):
        print('count:', count)
        buf = b''
        while count:
            newbuf = self.socket_.recv(count)
            if not newbuf: return None
            buf += newbuf
            count -= len(newbuf)
        return buf
    
    def SendDict(self, data):
        # 判断是不是字典
        if not isinstance(data, dict):
            raise ValueError("Data must be a dictionary")
        data_str = json.dumps(data)
        data_bytes = data_str.encode('utf-8')
        self.socket_.sendall(struct.pack('<L', len(data_bytes)))
        self.socket_.sendall(data_bytes)
    
    def RecvDict(self):
        data_size = self.socket_.recv(4)
        if not data_size:
            return None
        data_size = struct.unpack('<L', data_size)[0]
        
        data = self.recv_all(data_size)
        if data is None: return None
        data_str = data.decode('utf-8')
        return json.loads(data_str)

    def SendImage(self, ros_image):
        cv_image = self.bridge.imgmsg_to_cv2(ros_image, "bgr8")
        image_bytes = cv2.imencode('.jpg', cv_image)[1].tobytes()
        image_size = len(image_bytes)
        self.socket_.sendall(struct.pack('<L', image_size))
        self.socket_.sendall(image_bytes)

    def startRos2Socket(self):
        while True:
            # 获取机器人数据
            slave1EndPos,slave2EndPos = self.controller.arms_data()
            slave1JointsCur,slave2JointsCur = self.controller.arms_cur_data()
            slave1Joints,slave2Joints = self.controller.arms_joint_data()
            head_data = self.controller.head_data()
            chassis_pose = self.controller.chassis.chassis_pos_euler_data()
            lift_data = self.controller.lift_data()

            SlaveInfoBack = {
                "follow1_pos": slave1EndPos,
                "follow1_joints": slave1Joints,
                "follow2_pos": slave2EndPos,
                "follow2_joints": slave2Joints,
                "follow1_joints_cur": slave1JointsCur,
                "follow2_joints_cur": slave2JointsCur,
                "head_pos": [head_data[1], head_data[0]],
                "lift": lift_data,
                "car_pose": [chassis_pose[0], chassis_pose[1], chassis_pose[5]]
            }
            self.SendDict(SlaveInfoBack)

            # return image1,2,3
            image1 = self.controller.cam.image1Data
            image2 = self.controller.cam.image2Data
            image3 = self.controller.cam.image3Data
            self.SendImage(image1)
            self.SendImage(image2)
            self.SendImage(image3)

            # receive cmd
            cmd = self.RecvDict()
            d1 = cmd["follow1_pos"]
            d2 = cmd["follow2_pos"]
            # d3 = d["head_ops"]
            # 推理和采集时，需要使得主视角固定， 头部关节[yar,pitch] = [0.0,-1.0]
            if "head_pos" not in cmd: cmd["head_pos"] = [[0.0,-1.0]]*len(d1)
            d3 = cmd["head_pos"]
            d4 = cmd["lift"]
            d5 = cmd["car_pose"]

            for i, j, k, m, n in zip(d1, d2, d3,d4,d5):
                # i,j 应该是 [x,y,z,roll,pitch,yaw,gripper]
                self.controller.arms_control(i,j)
                self.controller.head_control([k[1],k[0]]) # [pitch,yaw]
                self.controller.lift_control(m)
                self.controller.chassis_control_relative_pose(n)
                # print("lift:",d4)
                # print("car_pose",d5)

                rospy.sleep(0.005)
            print("send")
            time.sleep(0.01)
            # rospy.sleep(0.3)

        self.socket_.close()

# test 
if __name__ == "__main__":
    controller = Turtle2Controller()