"""
项目          修改人     修改日期       改动
无人挖掘机     吴青琳    2025/09/26    orin端部署act推理模型
无人挖掘机     吴青琳    2025/10/09    封装为一个class



"""

#!/home/engineer/anaconda3/envs/joypredict2/bin/python
import os
import torch
import cv2
import numpy as np
import time
import rospy
import sys

from interfaces.msg import JointAngles

# 可选：禁用 nvfuser（你的环境缺 nvrtc，会避免崩溃）
os.environ["PYTORCH_JIT_DISABLE_NVFUSER"] = "1"
os.environ["PYTORCH_JIT_ENABLE_NVFUSER"] = "0"
os.environ["TORCH_CUDA_FUSER_DISABLE"] = "1"

class ActInferenceNode:
    """
    一个ROS节点类，用于加载ACT模型并进行实时推理。
    """
    # 将常量作为类属性
    MODEL_PATH = "/home/engineer/project/joy_predict/pingdi/ACT/act_deploy_ws/src/act_deployment/data/policy_best_traced0925pm.pt"
    IMAGE_PATH = "/home/engineer/project/joy_predict/pingdi/ACT/act_deploy_ws/src/act_deployment/data/1700601500043.jpg"

    def __init__(self):
        """
        构造函数：初始化节点、加载模型和设置订阅者。
        """
        rospy.init_node("act_inference_node_py", anonymous=False)

        # 状态变量
        self._last_msg = None
        self._new_msg = False

        # 设置设备
        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        print("使用设备:", self.device)

        # 载入模型
        self.module = torch.jit.load(self.MODEL_PATH, map_location=self.device)
        self.module.eval()
        print(f"模型已从 {self.MODEL_PATH} 加载。")

        # 准备静态图像张量
        self.image_tensor = self._load_image(self.IMAGE_PATH).to(self.device)
        print("image 输入形状:", tuple(self.image_tensor.shape))

        # 订阅关节话题
        rospy.Subscriber("/joints_angles", JointAngles, self.joints_callback, queue_size=1)
        print("已订阅 /joints_angles 话题。")

    def _load_image(self, path):
        """
        加载并预处理图像，将其转换为模型所需的张量格式。
        这是一个内部辅助方法。
        """
        img = cv2.imread(path, cv2.IMREAD_COLOR)
        if img is None:
            raise FileNotFoundError(f"无法读取图片: {path}")
        img = cv2.resize(img, (640, 480))
        img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)

        # 转 tensor: HWC -> CHW, float, 归一化 + 标准化
        tensor = torch.from_numpy(img).to(torch.float32) / 255.0
        tensor = tensor.permute(2, 0, 1)

        mean = torch.tensor([0.485, 0.456, 0.406], device=self.device).view(3, 1, 1)
        std = torch.tensor([0.229, 0.224, 0.225], device=self.device).view(3, 1, 1)
        tensor = (tensor - mean) / std

        # 扩展成 [B,T,C,H,W] = [1,1,3,480,640]
        tensor = tensor.unsqueeze(0).unsqueeze(0)
        return tensor

    def joints_callback(self, msg: JointAngles):
        """
        ROS话题的回调函数，用于接收关节角度消息。
        """
        self._last_msg = msg
        self._new_msg = True

    def run(self):
        """
        主循环，等待新消息并执行模型推理。
        """
        rate = rospy.Rate(10)
        warn_last = 0.0

        with torch.inference_mode():
            while not rospy.is_shutdown():
                if not self._new_msg:
                    now = time.time()
                    if now - warn_last > 1.0:
                        rospy.logwarn("waiting for /joints_angles message...")
                        warn_last = now
                    rate.sleep()
                    continue

                # 读取并复位标志
                self._new_msg = False
                msg = self._last_msg

                # 构造 qpos: [1,4]
                qpos_list = [
                    float(msg.joint_boom),
                    float(msg.joint_arm),
                    float(msg.joint_bucket),
                    float(msg.joint_attachment), # 待改：属具替换成回转角度
                ]
                qpos = torch.tensor(qpos_list, dtype=torch.float32, device=self.device).unsqueeze(0)

                # 前向推理
                try:
                    output = self.module(qpos, self.image_tensor)
                except RuntimeError as e:
                    rospy.logerr(f"推理失败: {e}")
                    rate.sleep()
                    continue

                # 处理并打印输出
                out_cpu = output.detach().cpu()
                print("\n--- 推理结果 ---")
                print("输出张量形状:", tuple(out_cpu.shape))
                if out_cpu.ndim == 3 and out_cpu.shape[0] == 1:
                    actions = out_cpu[0]  # [T, action_dim]
                    print(f"全部预测动作 (共 {actions.shape[0]} 个时间步):")
                    for i, act in enumerate(actions):
                        print(f"  步 {i}: {act.tolist()}")
                else:
                    print(out_cpu)

                rate.sleep()

if __name__ == "__main__":
    try:
        node = ActInferenceNode()
        node.run()
    except (rospy.ROSInterruptException, KeyboardInterrupt):
        print("节点已关闭。")
    except Exception as e:
        rospy.logerr(f"节点遇到未处理的异常: {e}")