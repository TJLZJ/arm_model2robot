#!/usr/bin/env python3
import rospy
from communicationPort.msg import PosCmd


def _wait_current_pose(topic, timeout=5.0):
    try:
        msg = rospy.wait_for_message(topic, PosCmd, timeout=timeout)
    except rospy.ROSException:
        rospy.logerr("Timeout waiting for %s", topic)
        return None
    return [msg.x, msg.y, msg.z, msg.roll, msg.pitch, msg.yaw, msg.gripper]


def _interpolate(start, target, steps):
    for i in range(1, steps + 1):
        ratio = float(i) / float(steps)
        yield [s + (t - s) * ratio for s, t in zip(start, target)]


def _to_msg(values):
    msg = PosCmd()
    msg.x, msg.y, msg.z, msg.roll, msg.pitch, msg.yaw, msg.gripper = values
    msg.mode1 = 0
    msg.mode2 = 0
    return msg


def main():
    rospy.init_node("reset_arm_safe")
    pub1 = rospy.Publisher('/follow_pos_cmd_1', PosCmd, queue_size=10)
    pub2 = rospy.Publisher('/follow_pos_cmd_2', PosCmd, queue_size=10)
    rate = rospy.Rate(50)

    start1 = _wait_current_pose('/follow1_pos_back')
    start2 = _wait_current_pose('/follow2_pos_back')
    if start1 is None or start2 is None:
        rospy.logerr("Failed to get current poses, aborting reset.")
        return

    start1[6] = 5.0  # Open gripper
    start2[6] = 5.0  # Open gripper
    pub1.publish(_to_msg(start1))
    pub2.publish(_to_msg(start2))
    rospy.sleep(1.0)  # Allow time for gripper to open

    target = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 5.0]
    steps = 75
    rospy.loginfo("Resetting arms to %s in %d steps (~%.1fs)", target, steps, steps / 50.0)

    for pose1, pose2 in zip(_interpolate(start1, target, steps), _interpolate(start2, target, steps)):
        pub1.publish(_to_msg(pose1))
        pub2.publish(_to_msg(pose2))
        rate.sleep()

    pub1.publish(_to_msg([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])) # close gripper
    pub2.publish(_to_msg([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])) # close gripper

    rospy.loginfo("reset_arm complete.")


if __name__ == "__main__":
    main()
