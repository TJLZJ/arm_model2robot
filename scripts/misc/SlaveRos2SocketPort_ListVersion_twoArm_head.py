#!/usr/bin/env python3
import rospy
import sys
sys.path.append('/home/arm/model2arm/scripts')
from robotics import *
from communicationPort.msg import PosCmd
from std_msgs.msg import Float32MultiArray
from communicationPort.msg import JointControl
from sensor_msgs.msg import Image

from geometry_msgs.msg import Twist, PoseStamped, PoseWithCovarianceStamped
#
import json
import socket
import cv2
from cv_bridge import CvBridge
import numpy as np
import time
import struct


class ArmSlaveRos():
    ''' Arm Slave Ros Class
    '''

    def __init__(self, nodeName="ArmSlaveNode"):
        rospy.init_node(nodeName)
        self.endPosPub1 = rospy.Publisher('/follow_pos_cmd_1',
                                          PosCmd,
                                          queue_size=10)
        self.endPosPub2 = rospy.Publisher('/follow_pos_cmd_2',
                                          PosCmd,
                                          queue_size=10)
        self.jointsPub1 = rospy.Publisher('/follow_joint_control_1',
                                          JointControl,
                                          queue_size=10)
        self.jointsPub2 = rospy.Publisher('/follow_joint_control_2',
                                          JointControl,
                                          queue_size=10)
        self.endPosSub1 = rospy.Subscriber('/follow1_pos_back', PosCmd,
                                           self.Slave1PosBack_callback)
        self.endPosSub2 = rospy.Subscriber('/follow2_pos_back', PosCmd,
                                           self.Slave2PosBack_callback)
        # self.endPosSub2 = rospy.Subscriber('/follow_pos_back2',PosCmd,self.Slave2PosBack_callback)
        self.jointsSub1 = rospy.Subscriber('/joint_information', JointControl,
                                           self.Slave1JointsBack_callback)
        self.jointsSub2 = rospy.Subscriber('/joint_information2', JointControl,
                                           self.Slave2JointsBack_callback)

        self.car_pose_sub = rospy.Subscriber('/car_pose', Float32MultiArray,
                                           self.car_pose_cb)

        self.slave1EndPos = []
        self.slave2EndPos = []
        self.slave1Joints = []
        self.slave2Joints = []
        # image left
        self.imageSub1 = rospy.Subscriber('/camera1/usb_cam1/image_raw', Image,
                                          self.image1_callback)
        # image center
        self.imageSub2 = rospy.Subscriber('/camera2/usb_cam2/image_raw', Image,
                                          self.image2_callback)
        #image right
        self.imageSub3 = rospy.Subscriber('/camera3/usb_cam3/image_raw', Image,
                                          self.image3_callback)
        #image4 and image5
        self.imageSub4 = rospy.Subscriber('/camera4/usb_cam4/image_raw', Image,
                                          self.image4_callback)
        self.imageSub5 = rospy.Subscriber('/camera5/usb_cam5/image_raw', Image,
                                          self.image5_callback)

        self.publisher = rospy.Publisher('/abs_target_pose', PoseStamped, queue_size=10)
        self.position_sub=rospy.Subscriber("/lifting_mechanism_position",Float32,self.positon_cb)

        self.image1Data = 0
        self.image2Data = 0
        self.image3Data = 0
        self.image4Data = 0
        self.image5Data = 0
        self.scoket_ = 0
        # rosbag to poscmd
        self.bag2cmdSub1 = 0
        self.bag2cmdPub1 = 0
        self.bag2cmdSub2 = 0
        self.bag2cmdPub2 = 0
        self.bridge = CvBridge()

        self.recv_car_pose_flag=0
        self.init_car_T=np.eye(4)
        self.init_car_cmd_T=np.eye(4)
        self.relative_current_car_pose=[0,0,0]
        self.recv_car_pose_cmd_flag=0
        self.relative_current_car_T=np.eye(4)
        self.height=0

    def publish_relative_car_pose_cmd(self, x, y, theta):#publish  x y theta relative to init state
        relative_T=RpToTrans(rotz(theta),[x,y,0])
        T_O_target=self.init_car_T @ relative_T
        R,p=TransToRp(T_O_target)

        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = 'map'
        pose.pose.position.x = p[0]
        pose.pose.position.y = p[1]
        pose.pose.position.z = 0
        quaternion = RToQuat(R)
        pose.pose.orientation.x = quaternion[1]
        pose.pose.orientation.y = quaternion[2]
        pose.pose.orientation.z = quaternion[3]
        pose.pose.orientation.w = quaternion[0]
        self.publisher.publish(pose)
        self.TToXyTheta(T_O_target)
        # print("x = {}, y = {}, theta = {}".format(x, y, theta))

    def positon_cb(self,data):
        self.height=data.data


    def car_pose_cb(self,data):
        if self.recv_car_pose_flag==0:
            x=data.data[0]
            y=data.data[1]
            theta=data.data[2]
            self.init_car_T=RpToTrans(rotz(theta),[x,y,0])
            self.recv_car_pose_flag=1
            print(self.init_car_T)
        else:
            x=data.data[0]
            y=data.data[1]
            theta=data.data[2]
            current_car_T=RpToTrans(rotz(theta),[x,y,0])
            self.relative_current_car_T=TransInv(self.init_car_T) @ current_car_T
            R,p=TransToRp(self.relative_current_car_T)
            theta=RToEuler(R)[2]
            self.relative_current_car_pose=[p[0],p[1],theta]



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
            data.x, data.y, data.z, data.roll, data.pitch, data.yaw,
            data.gripper
        ]

    def Slave1JointsBack_callback(self, data):
        self.slave1Joints = data.joint_pos

    def Slave2PosBack_callback(self, data):
        self.slave2EndPos = [
            data.x, data.y, data.z, data.roll, data.pitch, data.yaw,
            data.gripper
        ]

    def Slave2JointsBack_callback(self, data):
        self.slave2Joints = data.joint_pos

    def image1_callback(self, data):
        if data.data is not None:
            self.image1Data = data

    def image2_callback(self, data):
        if data.data is not None:
            self.image2Data = data

    def image3_callback(self, data):
        if data.data is not None:
            self.image3Data = data

    def image4_callback(self, data):
        if data.data is not None:
            self.image4Data = data

    def image5_callback(self, data):
        if data.data is not None:
            self.image5Data = data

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

    def startRos2Socket_camera345_ListVersion(self):
        while True:
            SlaveInfoBack = {
                "follow1_pos": self.slave1EndPos,
                "follow1_joints": self.slave1Joints,
                "follow2_pos": self.slave2EndPos,
                "follow2_joints": self.slave2Joints
            }
            data_str = json.dumps(SlaveInfoBack)
            data_bytes = data_str.encode('utf-8')
            self.socket_.sendall(struct.pack('<L', len(data_bytes)))
            cv_image = self.bridge.imgmsg_to_cv2(self.image3Data, "bgr8")
            # image_bytes = cv_image.tobytes()
            image_bytes = cv2.imencode('.jpg', cv_image)[1].tobytes()
            image_size = len(image_bytes)
            self.socket_.sendall(struct.pack('<L', image_size))
            self.socket_.sendall(image_bytes)

            # return image4
            # cv_image = self.bridge.imgmsg_to_cv2(self.image4Data, "bgr8")
            # image_bytes = cv2.imencode('.jpg', cv_image)[1].tobytes()
            # image_size = len(image_bytes)
            # self.socket_.sendall(struct.pack('<L', image_size))
            # self.socket_.sendall(image_bytes)

            # return image5
            cv_image = self.bridge.imgmsg_to_cv2(self.image5Data, "bgr8")
            # cv2.imwrite("image5.jpg", cv_image)
            # image_bytes = cv_image.tobytes()
            image_bytes = cv2.imencode('.jpg', cv_image)[1].tobytes()
            image_size = len(image_bytes)
            self.socket_.sendall(struct.pack('<L', image_size))
            self.socket_.sendall(image_bytes)
            # self.socket_.sendall(image_bytes)
            data_size = self.socket_.recv(4)
            data_size = struct.unpack('<L', data_size)[0]
            print("receive data_size:", data_size)
            # data = self.socket_.recv(data_size)
            data = self.recv_all(data_size)
            print('here:', len(data))
            if data == None: continue
            # parse socket data and send to ros
            data_str = data.decode('utf-8')
            print("real data size:", len(data_str))
            d = json.loads(data_str) # data dir
            d1 = d["follow1_pos"]
            d2 = d["follow2_pos"]
            #self.SendEndPosSlave1(d1[0],d1[1],d1[2],d1[3],d1[4],d1[5],d1[6])
            for i in d2:
                self.SendEndPosSlave2(i[0], i[1], i[2], i[3], i[4], i[5], i[6])
            time.sleep(0.05)
        self.socket_.close()

    def startRos2Socket_camera12345_ListVersion(self):
        while True:
            st = rospy.Time.now()
            stt = time.time()
            pitch = rospy.get_param("angle_p")
            yaw = rospy.get_param("angle_y")
            SlaveInfoBack = {
                "follow1_pos": self.slave1EndPos,
                "follow1_joints": self.slave1Joints,
                "follow2_pos": self.slave2EndPos,
                "follow2_joints": self.slave2Joints,
                "head_pos": [yaw, pitch]
                "lifting_mechanism_position": self.height,
                "car_pose":self.relative_current_car_pose
            }
            data_str = json.dumps(SlaveInfoBack)
            data_bytes = data_str.encode('utf-8')
            self.socket_.sendall(struct.pack('<L', len(data_bytes)))
            self.socket_.sendall(data_bytes)

            # return image1
            cv_image = self.bridge.imgmsg_to_cv2(self.image1Data, "bgr8")
            image_bytes = cv2.imencode('.jpg', cv_image)[1].tobytes()
            image_size = len(image_bytes)
            self.socket_.sendall(struct.pack('<L', image_size))
            self.socket_.sendall(image_bytes)

            # return image2
            cv_image = self.bridge.imgmsg_to_cv2(self.image2Data, "bgr8")
            image_bytes = cv2.imencode('.jpg', cv_image)[1].tobytes()
            image_size = len(image_bytes)
            self.socket_.sendall(struct.pack('<L', image_size))
            self.socket_.sendall(image_bytes)

            # return image3
            cv_image = self.bridge.imgmsg_to_cv2(self.image3Data, "bgr8")
            # image_bytes = cv_image.tobytes()
            image_bytes = cv2.imencode('.jpg', cv_image)[1].tobytes()
            image_size = len(image_bytes)
            self.socket_.sendall(struct.pack('<L', image_size))
            self.socket_.sendall(image_bytes)

            # # return image4rospy.set_param("angle1",yaw)

            # cv_image = self.bridge.imgmsg_to_cv2(self.image4Data, "bgr8")
            # image_bytes = cv2.imencode('.jpg', cv_image)[1].tobytes()
            # image_size = len(image_bytes)
            # self.socket_.sendall(struct.pack('<L', image_size))
            # self.socket_.sendall(image_bytes)

            # # return image5
            # cv_image = self.bridge.imgmsg_to_cv2(self.image5Data, "bgr8")
            # image_bytes = cv2.imencode('.jpg', cv_image)[1].tobytes()
            # image_size = len(image_bytes)
            # self.socket_.sendall(struct.pack('<L', image_size))
            # self.socket_.sendall(image_bytes)

            data_size = self.socket_.recv(4)
            data_size = struct.unpack('<L', data_size)[0]
            print("receive data_size:", data_size)
            # data = self.socket_.recv(data_size)
            data = self.recv_all(data_size)
            print('here:', len(data))
            if data == None: continue
            # parse socket data and send to ros
            data_str = data.decode('utf-8')
            print("real data size:", len(data_str))
            # end time
            ed = rospy.Time.now()
            edd = time.time()
            print("delta secs:",
                  (ed.secs - st.secs) + (ed.nsecs - st.nsecs) / 1e9)
            print("delta secs time.time:", edd - stt)
            d = json.loads(data_str) # data dir
            d1 = d["follow1_pos"]
            d2 = d["follow2_pos"]
            d3 = d["head_pos"]

            for i, j, k in zip(d1, d2, d3):
                self.SendEndPosSlave1(i[0], i[1], i[2], i[3], i[4], i[5], i[6])
                self.SendEndPosSlave2(j[0], j[1], j[2], j[3], j[4], j[5], j[6])
                pitch = k[1]
                yaw = k[0]
                rospy.set_param("angle_p", pitch)
                rospy.set_param("angle_y", yaw)
                # rospy.sleep(0.005)
                print("pitch:",pitch)
                print("yaw:",yaw)
                rospy.sleep(0.005)

            time.sleep(0.01)
            # rospy.sleep(0.3)

        self.socket_.close()

    '''Warning: it's a block function!!
    '''

    def startRos2Socket(self):
        while True:
            # data = self.socket_.recv(1024)
            # if data == None: continue
            # data_str = data.decode()
            # d = json.loads(data_str) # data dir
            # d1 = d["follow1"]
            # d2 = d["follow2"]
            # self.SendEndPosSlave1(d1[0],d1[1],d1[2],d1[3],d1[4],d1[5],d1[6])
            # self.SendEndPosSlave2(d2[0],d2[1],d2[2],d2[3],d2[4],d2[5],d2[6])

            # return left image
            cv_image = self.bridge.imgmsg_to_cv2(self.image1Data, "bgr8")
            # image_bytes = cv_image.tobytes()
            image_bytes = cv2.imencode('.jpg', cv_image)[1].tobytes()
            image_size = len(image_bytes)
            self.socket_.sendall(struct.pack('<L', image_size))
            self.socket_.sendall(image_bytes)
            # return center image
            cv_image = self.bridge.imgmsg_to_cv2(self.image2Data, "bgr8")
            # cv2.imwrite("image2.jpg", cv_image)
            # image_bytes = cv_image.tobytes()
            # self.socket_.sendall(image_bytes)
            image_bytes = cv2.imencode('.jpg', cv_image)[1].tobytes()
            image_size = len(image_bytes)
            self.socket_.sendstartRos2Socketall(struct.pack('<L', image_size))
            self.socket_.sendall(image_bytes)
            # return right image
            cv_image = self.bridge.imgmsg_to_cv2(self.image3Data, "bgr8")
            # cv2.imwrite("image3.jpg", cv_image)
            # image_bytes = cv_image.tobytes()
            image_bytes = cv2.imencode('.jpg', cv_image)[1].tobytes()
            image_size = len(image_bytes)
            self.socket_.sendall(struct.pack('<L', image_size))
            self.socket_.sendall(image_bytes)
            # self.socket_.sendall(image_bytes)
            data = self.socket_.recv(1024)
            if data == None: startRos2Socketcontinue
            # parse socket data and send to ros
            data_str = data.decode()
            d = json.loads(data_str) # data dir
            d1 = d["follow1"]
            d2 = d["follow2"]
            #self.SendEndPosSlave1(d1[0],d1[1],d1[2],d1[3],d1[4],d1[5],d1[6])
            self.SendEndPosSlave2(d2[0], d2[1], d2[2], d2[3], d2[4], d2[5],
                                  d2[6])
        self.socket_.close()

    def jointsCmd1(self, data):
        self.jointsPub1.publish(data)

    def jointsCmd2(self, data):
        self.jointsPub2.publish(data)

    def bagSub2_callback(self, data):
        data2 = PosCmd()
        data2.x = data.x
        data2.y = data.y
        data2.z = data.z
        data2.roll = data.roll
        data2.pitch = data.pitch
        data2.yaw = data.yaw
        data2.gripper = data.gripper
        data2.mode1 = data.mode1
        data2.mode2 = data.mode2
        self.bag2cmdPub2.publish(data2)

    def bagSub1_callback(self, data):
        data2 = PosCmd()
        data2.x = data.x
        data2.y = data.y
        data2.z = data.z
        data2.roll = data.roll
        data2.pitch = data.pitch
        data2.yaw = data.yaw
        data2.gripper = data.gripper
        data2.mode1 = data.mode1
        data2.mode2 = data.mode2
        self.bag2cmdPub1.publish(data2)

    ''' Warning : it's a block function ! 
    get *pos_back or joints_information form ros-bag to cmd ros-topic
    mode :  mode = 0, end position control mode 
            mode = 1, joints angle control mode
    '''

    def StartBag2cmd(self, mode=0):
        if mode == 0:
            self.bag2cmdSub1 = rospy.Subscriber('/follow1_pos_back_inbag',
                                                PosCmd, self.bagSub1_callback)
            self.bag2cmdPub1 = rospy.Publisher('/follow_pos_cmd_1',
                                               PosCmd,
                                               queue_size=10)
            self.bag2cmdSub2 = rospy.Subscriber('/follow2_pos_back_inbag',
                                                PosCmd, self.bagSub2_callback)
            self.bag2cmdPub2 = rospy.Publisher('/follow_pos_cmd_2',
                                               PosCmd,
                                               queue_size=10)
            # initialize when start
            data2 = PosCmd()
            data2.x = 0
            data2.y = 0
            data2.z = 0
            data2.roll = 0
            data2.pitch = 0
            data2.yaw = 0
            data2.gripper = 0
            data2.mode1 = 0
            data2.mode2 = 0
            self.bag2cmdPub1.publish(data2)
            self.bag2cmdPub2.publish(data2)

            rospy.spin()
        else:
            pass

        # self.bag2cmdSub1 = rospy.Subscriber('/follow2_pos_back',PosCmd,self.bagSub2_callback)
        # self.bag2cmdPub1 = rospy.Publisher('/follow2_pos_cmd_2', PosCmd, queue_size=10)
        rospy.spin()

    '''end Position callback'''

    def endPos_callback(self, data):
        pass

    '''Get end position'''

    def GetEndPos(self):
        pass

    '''Send end position'''

    def sendEndPos_callback(self):
        pass

    '''Send end position control command to slave1(left slave arm)'''

    def SendEndPosSlave1(self,
                         x=0,
                         y=0,
                         z=0,
                         roll=0,
                         pitch=0,
                         yaw=0,
                         gripper=0):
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

    def SendEndPosSlave2(self,
                         x=0,
                         y=0,
                         z=0,
                         roll=0,
                         pitch=0,
                         yaw=0,
                         gripper=0):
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
