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
from collections import deque
import gradio as gr
import plotly.graph_objects as go


class ArmSlaveRos():
    ''' Arm Slave Ros Class
    '''
    def __init__(self, nodeName="ArmSlaveNode", enable_gradio=False):
        rospy.init_node(nodeName)
        self.bridge = CvBridge()
        self.controller = Turtle2Controller()
        self.rate1 = rospy.Rate(1)  # 1Hz
        self.rate100 = rospy.Rate(100)  # 100Hz
        self.enable_gradio = enable_gradio

        if enable_gradio:
            # 可视化缓冲：分离目标与实测，按 step 轴存储
            self._target_buf = deque(maxlen=1000)  # (step, left_target, right_target)
            self._actual_buf = deque(maxlen=1000)  # (step, left_actual, right_actual)
            self._step_target = 0
            self._step_actual = 0
            self._viz_lock = threading.Lock()

            # 启动 Gradio 界面（非阻塞）
            threading.Thread(target=self._launch_gradio, daemon=True).start()

        self.rate1.sleep()
        self.controller.chassis_set_current_pose_as_virtual_zero()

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
        while rospy.is_shutdown() is False:
            # 获取机器人数据
            slave1EndPos,slave2EndPos = self.controller.arms_data()
            slave1JointsCur,slave2JointsCur = self.controller.arms_cur_data()
            slave1Joints,slave2Joints = self.controller.arms_joint_data()
            head_data = self.controller.head_data()
            chassis_pose = self.controller.chassis_pose_data()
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
                "car_pose": chassis_pose,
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
            for k in ["head_pos", "lift", "car_pose"]:
                if k not in cmd:
                    cmd[k] = [None]*len(d1)
            d3 = cmd["head_pos"]
            d4 = cmd["lift"]
            d5 = cmd["car_pose"]

            if self.enable_gradio:
                # 目标序列提前写入可视化队列（step 轴基于当前最大 step）
                self._push_target_batch(d1, d2)

            for i, j, k, m, n in zip(d1, d2, d3, d4, d5):
                # i,j 应该是 [x,y,z,roll,pitch,yaw,gripper]
                self.controller.arms_control(i,j)
                if k is not None:
                    self.controller.head_control([k[1],k[0]]) # [pitch,yaw]
                if m is not None:
                    self.controller.lift_control(m)
                if n is not None:
                    self.controller.chassis_control_relative_pose(n)
                
                rospy.sleep(0.016)  # approx 60Hz

                if self.enable_gradio:
                    # 记录当前执行步的实测值（目标已在批次写入），step 与执行对齐
                    actual_left, actual_right = self.controller.arms_data()
                    self._push_actual_sample(actual_left=actual_left, actual_right=actual_right)

            time.sleep(0.01)
            # rospy.sleep(0.3)

        self.socket_.close()

    # ===== 可视化相关 =====
    def _push_target_batch(self, target_left_list, target_right_list):
        with self._viz_lock:
            start = max(self._step_target, self._step_actual)
            for idx, (lt, rt) in enumerate(zip(target_left_list, target_right_list)):
                step = start + idx + 1
                self._target_buf.append((step, lt, rt))
                self._step_target = step

    def _push_actual_sample(self, actual_left, actual_right):
        with self._viz_lock:
            self._step_actual += 1
            step = self._step_actual
            self._actual_buf.append((step, actual_left, actual_right))

    def _launch_gradio(self):
        with gr.Blocks(title="Arm Live Plot") as demo:
            gr.Markdown("## 双臂实时执行 vs 目标 (step 轴)")
            with gr.Row(variant='compact'):
                with gr.Column(variant='compact'):
                    plot_left_xyz = gr.Plot(label="Left Arm XYZ")
                    plot_left_rpy = gr.Plot(label="Left Arm RPY")
                with gr.Column(variant='compact'):
                    plot_right_xyz = gr.Plot(label="Right Arm XYZ")
                    plot_right_rpy = gr.Plot(label="Right Arm RPY")
            def build_figures():
                window_len = 1000
                sample_k = 2  # 采样间隔，减少绘图数据量
                with self._viz_lock:
                    tgt_data = list(self._target_buf)
                    act_data = list(self._actual_buf)
                if not tgt_data and not act_data:
                    return [go.Figure() for _ in range(4)]
                def _normalize(buf):
                    steps = []
                    vals = []
                    for step, data in buf:
                        steps.append(float(step))
                        row = [None] * 7
                        for j, v in enumerate(list(data)[:7]):
                            row[j] = float(v)
                        vals.append(row)
                    return steps, vals

                tgt_steps, tgt_l = _normalize([(s, l) for s, l, _ in tgt_data]) if tgt_data else ([], [])
                _, tgt_r = _normalize([(s, r) for s, _, r in tgt_data]) if tgt_data else ([], [])
                act_steps, act_l = _normalize([(s, l) for s, l, _ in act_data]) if act_data else ([], [])
                _, act_r = _normalize([(s, r) for s, _, r in act_data]) if act_data else ([], [])

                def fig_three(act_vals, tgt_vals, act_steps_in, tgt_steps_in, labels, title):
                    fig = go.Figure()
                    colors = {"x": "red", "y": "green", "z": "blue", "roll": "red", "pitch": "green", "yaw": "blue"}
                    for idx, key in enumerate(labels):
                        if act_steps_in:
                            y_act = [row[idx] for row in act_vals]
                            fig.add_trace(go.Scatter(x=act_steps_in, y=y_act, mode="lines", name=f"{key} actual", line=dict(color=colors.get(key, "gray"))))
                        if tgt_steps_in:
                            y_tgt = [row[idx] for row in tgt_vals]
                            fig.add_trace(go.Scatter(x=tgt_steps_in, y=y_tgt, mode="lines", name=f"{key} target", line=dict(color=colors.get(key, "gray"), dash="dash")))
                            fig.update_layout(legend=dict(orientation="h", yanchor="bottom", y=1.02, xanchor="right", x=1))
                    return fig

                # x 轴窗口：默认 0-window_len，超过则显示最近 window_len 个 step
                max_step = max(max(act_steps) if act_steps else 0, max(tgt_steps))
                x0 = max(0, max_step - window_len)
                x1 = max(window_len, max_step)

                fig_l_xyz = fig_three([row[:3] for row in act_l], [row[:3] for row in tgt_l], act_steps, tgt_steps, ["x", "y", "z"], "Left XYZ")
                fig_l_rpy = fig_three([row[3:6] for row in act_l], [row[3:6] for row in tgt_l], act_steps, tgt_steps, ["roll", "pitch", "yaw"], "Left RPY")

                fig_r_xyz = fig_three([row[:3] for row in act_r], [row[:3] for row in tgt_r], act_steps, tgt_steps, ["x", "y", "z"], "Right XYZ")
                fig_r_rpy = fig_three([row[3:6] for row in act_r], [row[3:6] for row in tgt_r], act_steps, tgt_steps, ["roll", "pitch", "yaw"], "Right RPY")       
                

                for fig in (fig_l_xyz, fig_l_rpy, fig_r_xyz, fig_r_rpy):
                    fig.update_layout(xaxis=dict(range=[x0, x1]))

                return [fig_l_xyz, fig_l_rpy, fig_r_xyz, fig_r_rpy]

            # 自动刷新，每 0.1s (10Hz)
            demo.queue(concurrency_count=1)
            demo.load(
                fn=build_figures,
                inputs=None,
                outputs=[
                    plot_left_xyz, plot_left_rpy,
                    plot_right_xyz, plot_right_rpy,
                ],
                every=0.5,
            )

        demo.launch(server_name="0.0.0.0", server_port=7860, share=False, show_error=True, prevent_thread_lock=True)

# test 
if __name__ == "__main__":
    controller = Turtle2Controller()