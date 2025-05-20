#!/usr/bin/env python3
import rospy
from communicationPort.msg import PosCmd
from communicationPort.msg import JointControl
class ArmSlaveRos():
    ''' Arm Slave Ros Class
    '''
    def __init__(self,nodeName="ArmSlaveNode"):
        rospy.init_node(nodeName)
        self.endPosPub1 = rospy.Publisher('/follow_pos_cmd_1', PosCmd, queue_size=10)
        self.endPosPub2 = rospy.Publisher('/follow_pos_cmd_2', PosCmd, queue_size=10)
        self.jointsPub1 = rospy.Publisher('/follow_joint_control_1',JointControl,queue_size=10)
        self.jointsPub2 = rospy.Publisher('/follow_joint_control_2',JointControl,queue_size=10)
        # rosbag to poscmd
        self.bag2cmdSub1 = 0
        self.bag2cmdPub1 = 0
        self.bag2cmdSub2 = 0
        self.bag2cmdPub2 = 0

        self.oneArmPosMode = 0x01
        self.oneArmJointsMode = 0x02
        self.twoArmPosMode = 0x03 
        self.twoArmJointsMode = 0x04

    def initArmMachine(self,armMode,cameraList):
        
        if self.setArmMode(armMode) is True:
            pass
        if self.setCameras(cameraList) is True:
            pass

    def setArmMode(self,armMode):
        if armMode == self.oneArmPosMode:
            pass
        if armMode == self.twoArmPosMode:
            pass
        if armMode == self.oneArmJointsMode:
            pass
        if armMode == self.twoArmJointsMode:
            pass
    
    def setCameras(self,cameraList):
        pass

    def jointsCmd1(self,data):
        self.jointsPub1.publish(data)

    def jointsCmd2(self,data):
        self.jointsPub2.publish(data)

    def bagSub2_callback(self,data):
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

    def bagSub1_callback(self,data):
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
    def StartBag2cmd(self,mode = 0):
        if mode == 0:
            self.bag2cmdSub1 = rospy.Subscriber('/follow1_pos_back_inbag',PosCmd,self.bagSub1_callback)
            self.bag2cmdPub1 = rospy.Publisher('/follow_pos_cmd_1', PosCmd, queue_size=10)
            self.bag2cmdSub2 = rospy.Subscriber('/follow2_pos_back_inbag',PosCmd,self.bagSub2_callback)
            self.bag2cmdPub2 = rospy.Publisher('/follow_pos_cmd_2', PosCmd, queue_size=10)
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
            rospy.spin()
    
    '''end Position callback'''
    def endPos_callback(self,data):
        pass
    
    '''Get end position'''
    def GetEndPos(self):
        pass
    
    '''Send end position'''
    def sendEndPos_callback(self):
        pass
    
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
