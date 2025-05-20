import rospy
import numpy as np
from communicationPort.msg import PosCmd
#from std
from SlaveRos2SocketPort import ArmSlaveRos
a = ArmSlaveRos()
dis = 0.2

from rosbags.rosbag1 import Reader
from rosbags.serde import deserialize_cdr, ros1_to_cdr
from rosbags.image import message_to_cvimage
import cv2
import os
from rosbags.serde import serialize_cdr
from rosbags.typesys import get_types_from_msg, register_types

reader = Reader('/home/arm/prj/prototype1/bagTools/t.bag')
reader.open()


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
count_l = 0
count_r = 0
result_l,result_r = [],[]

for connection, timestamp, rawdata in reader.messages():
    if connection.topic == '/follow1_pos_back':
        msg = deserialize_cdr(ros1_to_cdr(rawdata, connection.msgtype), connection.msgtype)
        result_l.append([msg.x,msg.y,msg.z,msg.roll,msg.pitch,msg.yaw,msg.gripper])
        count_l += 1

    if connection.topic == '/follow_pos_back2':
        msg = deserialize_cdr(ros1_to_cdr(rawdata, connection.msgtype), connection.msgtype)
        result_r.append([msg.x,msg.y,msg.z,msg.roll,msg.pitch,msg.yaw,msg.gripper])
        count_r += 1

print(count_l,count_r)
len_result = min(len(result_l),len(result_r))
# for i in range(0,200):
#     a.SendEndPosSlave2(0.1,0,0,0,0,0,0)
#     rospy.sleep(0.005)
for i in range(len_result):
    l,r = result_l[i],result_r[i]
    a.SendEndPosSlave1(l[0],l[1],l[2],l[3],l[4],l[5],l[6])
    a.SendEndPosSlave2(r[0],r[1],r[2],r[3],r[4],r[5],r[6])
    # print("left:",l)
    # print("right:",r)
    rospy.sleep(0.002)
