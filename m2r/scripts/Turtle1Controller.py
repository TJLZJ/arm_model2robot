#!/usr/bin/env python3
import sys,os,struct,threading,json,time
import numpy as np
import cv2
from cv_bridge import CvBridge

import rospy
from std_msgs.msg import Float32MultiArray
from geometry_msgs.msg import Twist, PoseStamped, PoseWithCovarianceStamped
from sensor_msgs.msg import Image

from communicationPort.msg import JointControl
from communicationPort.msg import PosCmd


class Turtle1Controller():
    ''' 乌龟一号控制器
    '''
    def __init__(self, nodeName="Turtle1Controller"):
        rospy.init_node(nodeName)
        self.endPosPub1 = rospy.Publisher('/follow_pos_cmd_1', PosCmd, queue_size=10)
        self.endPosPub2 = rospy.Publisher('/follow_pos_cmd_2', PosCmd, queue_size=10)
        self.endPosSub1 = rospy.Subscriber('/follow1_pos_back', PosCmd, self.Slave1PosBack_callback)
        self.endPosSub2 = rospy.Subscriber('/follow2_pos_back', PosCmd, self.Slave2PosBack_callback)
        self.jointsSub1 = rospy.Subscriber('/joint_information', JointControl, self.Slave1JointsBack_callback)
        self.jointsSub2 = rospy.Subscriber('/joint_information2', JointControl, self.Slave2JointsBack_callback)

        self.slave1EndPos = []
        self.slave2EndPos = []
        self.slave1Joints = []
        self.slave2Joints = []
        self.slave1JointsCur = []
        self.slave2JointsCur = []
        # 分别对应相机的左、中、右
        self.imageSub1 = rospy.Subscriber('/camera1/usb_cam1/image_raw', Image, self.image1_callback)
        self.imageSub2 = rospy.Subscriber('/camera2/usb_cam2/image_raw', Image, self.image2_callback)
        self.imageSub3 = rospy.Subscriber('/camera3/usb_cam3/image_raw', Image, self.image3_callback)

        self.image1Data = 0
        self.image2Data = 0
        self.image3Data = 0
        self.cv_image1 = np.random.randint(0, 256, (1, 480, 640, 3), dtype=np.uint8)
        self.cv_image2 = np.random.randint(0, 256, (1, 480, 640, 3), dtype=np.uint8)
        self.cv_image3 = np.random.randint(0, 256, (1, 480, 640, 3), dtype=np.uint8)

        self.bridge = CvBridge()

    def Slave2JointsPub(self, data):
        data2 = JointControl()
        data2.joint_pos = data
        data2.joint_vel = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        data2.joint_cur = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.jointsPub2.publish(data2)

    def Slave1JointsPub(self, data):
        data2 = JointControl()
        data2.joint_pos = data
        data2.joint_vel = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        data2.joint_cur = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.jointsPub1.publish(data2)

    def Slave1PosBack_callback(self, data):
        self.slave1EndPos = [
            data.x, data.y, data.z, data.roll, data.pitch, data.yaw,data.gripper]

    def Slave1JointsBack_callback(self, data):
        self.slave1Joints = data.joint_pos
        self.slave1JointsCur = data.joint_cur

    def Slave2PosBack_callback(self, data):
        self.slave2EndPos = [
            data.x, data.y, data.z, data.roll, data.pitch, data.yaw, data.gripper]

    def Slave2JointsBack_callback(self, data):
        self.slave2Joints = data.joint_pos
        self.slave2JointsCur = data.joint_cur

    def image1_callback(self, data):
        if data.data is not None:
            self.image1Data = data
            self.cv_image1 = np.expand_dims(self.bridge.imgmsg_to_cv2(data, "bgr8"),axis=0)

    def image2_callback(self, data):
        if data.data is not None:
            self.image2Data = data
            self.cv_image2 = np.expand_dims(self.bridge.imgmsg_to_cv2(data, "bgr8"),axis=0)

    def image3_callback(self, data):
        if data.data is not None:
            self.image3Data = data
            self.cv_image3 = np.expand_dims(self.bridge.imgmsg_to_cv2(data, "bgr8"),axis=0)

    '''Send end position control command to slave1(left slave arm)'''
    def SendEndPosSlave1(self,x=0,y=0,z=0,roll=0,pitch=0,yaw=0,gripper=0):
        data = PosCmd()
        data.x = x
        data.y = y
        data.z = z
        data.roll = roll
        data.pitch = pitch
        data.yaw = yaw
        data.gripper = gripper
        data.mode1 = 0
        data.mode2 = 0
        self.endPosPub1.publish(data)

    '''Send end position control command to slave2(right slave arm)'''
    def SendEndPosSlave2(self,x=0,y=0,z=0,roll=0,pitch=0,yaw=0,gripper=0):
        data = PosCmd()
        data.x = x
        data.y = y
        data.z = z
        data.roll = roll
        data.pitch = pitch
        data.yaw = yaw
        data.gripper = gripper
        data.mode1 = 0
        data.mode2 = 0
        self.endPosPub2.publish(data)

