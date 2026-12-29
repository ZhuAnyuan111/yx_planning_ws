import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from scipy.interpolate import make_interp_spline

class HysteresisFilter:
    def __init__(self, lower_threshold=0.05, upper_threshold=0.1, smooth_factor=0.1):
        """
        滞环控制滤波器
        
        参数:
        lower_threshold: 下阈值(小的变化被忽略)
        upper_threshold: 上阈值(超出此阈值时开始响应)
        smooth_factor: 平滑因子(0-1之间，值越小越平滑)
        """
        self.lower_threshold = lower_threshold
        self.upper_threshold = upper_threshold
        self.smooth_factor = smooth_factor
        self.last_output = None
    
    def update(self, new_value):
        """更新滤波器状态并返回滤波后的值"""
        if self.last_output is None:
            # 初始化时，输出等于输入值
            self.last_output = new_value
            return new_value
        
        # 计算当前值与上一次输出的差值
        delta = new_value - self.last_output
        
        if abs(delta) < self.lower_threshold:
            # 变化小于下阈值，保持上一次输出
            return self.last_output
        elif abs(delta) > self.upper_threshold:
            # 变化大于上阈值，进行平滑过渡
            self.last_output += self.smooth_factor * delta
            return self.last_output
        else:
            # 变化在阈值之间，保持上一次输出
            return self.last_output

# 生成模拟的IMU数据
def generate_imu_data(length=500):
    # 基础信号 - 正弦波
    t = np.linspace(0, 10, length)
    base_signal = np.sin(t)
    
    # 添加噪声
    noise = np.random.normal(0, 0.2, length)
    
    # 添加一些尖峰干扰
    spikes = np.zeros(length)
    for i in range(5):
        idx = np.random.randint(50, length-50)
        spikes[idx:idx+10] = np.random.uniform(1.0, 2.0, 10)
    
    # 添加阶梯变化
    steps = np.zeros(length)
    steps[150:300] = 1.0
    steps[300:] = 0.5
    
    # 组合所有信号
    signal = base_signal * 0.5 + noise * 0.3 + spikes * 0.2 + steps * 0.7
    
    return t, signal

# 创建图形
fig, ax = plt.subplots(figsize=(12, 7), facecolor='#f0f0f0')
fig.suptitle('IMU数据滞环控制滤波', fontsize=16, fontweight='bold')
ax.set_facecolor('#f5f5f5')
ax.grid(True, linestyle='--', alpha=0.7)
ax.set_xlabel('时间', fontsize=12)
ax.set_ylabel('数值', fontsize=12)
ax.set_title('原始信号(红色) vs 滤波后信号(蓝色)', fontsize=14)

# 生成数据
t, imu_data = generate_imu_data()
filtered_data = np.zeros_like(imu_data)

# 创建滤波器实例
filter = HysteresisFilter(lower_threshold=0.1, upper_threshold=0.3, smooth_factor=0.15)

# 初始化绘图元素
line_raw, = ax.plot([], [], 'r-', linewidth=2, alpha=0.7, label='原始信号')
line_filtered, = ax.plot([], [], 'b-', linewidth=2.5, label='滤波后信号')
ax.legend(loc='upper right', fontsize=10)
ax.set_xlim(0, 10)
ax.set_ylim(-1.5, 3.0)

# 添加阈值区域
threshold_area = ax.axhspan(-filter.lower_threshold, filter.lower_threshold, 
                            color='green', alpha=0.1, label='滞环区域')
ax.axhline(y=filter.upper_threshold, color='purple', linestyle='--', alpha=0.5)
ax.axhline(y=-filter.upper_threshold, color='purple', linestyle='--', alpha=0.5)

# 添加信息框
info_text = ax.text(0.02, 0.95, '', transform=ax.transAxes, fontsize=10,
                    bbox=dict(facecolor='white', alpha=0.8))

# 动画更新函数
def update(frame):
    # 处理数据
    filtered_data[frame] = filter.update(imu_data[frame])
    
    # 更新绘图数据
    line_raw.set_data(t[:frame], imu_data[:frame])
    line_filtered.set_data(t[:frame], filtered_data[:frame])
    
    # 更新信息
    info_text.set_text(f'样本点: {frame}/{len(t)}\n下阈值: {filter.lower_threshold:.2f}\n上阈值: {filter.upper_threshold:.2f}\n平滑因子: {filter.smooth_factor:.2f}')
    
    return line_raw, line_filtered, info_text

# 创建动画
ani = FuncAnimation(fig, update, frames=len(t), interval=20, blit=True)

plt.tight_layout(rect=[0, 0, 1, 0.96])
plt.show()
