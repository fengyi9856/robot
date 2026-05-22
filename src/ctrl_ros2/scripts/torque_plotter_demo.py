#!/usr/bin/env python3
"""
Real-time torque plotter demo
This script demonstrates real-time plotting of robot joint torques using matplotlib
"""

import sys
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from collections import deque
import numpy as np
import math

class TorquePlotterDemo:
    def __init__(self):
        # 数据缓存（模拟来自控制器的力矩数据）
        self.max_buffer_size = 600  # ~10秒@60Hz
        self.torque_buffer = deque(maxlen=self.max_buffer_size)
        self.time_buffer = deque(maxlen=self.max_buffer_size)
        
        # 关节名称
        self.joint_names = ['Joint 1', 'Joint 2', 'Joint 3', 'Joint 4', 'Joint 5', 'Joint 6']
        self.colors = ['#1f77b4', '#ff7f0e', '#2ca02c', '#d62728', '#9467bd', '#8c564b']
        
        # 创建图表
        self.fig, self.axes = plt.subplots(2, 3, figsize=(15, 8))
        self.fig.suptitle('Robot Joint Torques (Real-time Simulation)', fontsize=14, fontweight='bold')
        self.axes = self.axes.flatten()
        
        # 初始化每个子图
        self.lines = []
        for i in range(6):
            ax = self.axes[i]
            ax.set_title(self.joint_names[i])
            ax.set_xlabel('Time (s)')
            ax.set_ylabel('Torque (N·m)')
            ax.grid(True, alpha=0.3)
            ax.set_ylim([-80, 80])
            line, = ax.plot([], [], lw=2, color=self.colors[i], label='Command Torque')
            self.lines.append(line)
        
        plt.tight_layout()
        
        # 时间计数器
        self.current_time = 0
        self.dt = 1.0 / 60.0  # 60Hz
        
        # 启动动画
        self.ani = FuncAnimation(
            self.fig,
            self.update_plot,
            interval=50,  # 每50ms更新一次（20Hz显示刷新率）
            blit=True,
            cache_frame_data=False
        )
        
        print("=" * 60)
        print("Robot Joint Torque Real-time Plotter (Demo Mode)")
        print("=" * 60)
        print("\nThis demo simulates torque commands for a 6-DOF robot.")
        print("The torques are simulated with:")
        print("  - Sinusoidal base commands for each joint")
        print("  - Different frequencies to show varied motion")
        print("  - Realistic clamping similar to hardware limits")
        print("\nClose the window to exit.\n")
        
    def generate_test_torques(self, t):
        """生成测试力矩数据 (模拟控制指令)"""
        tau = np.zeros(6)
        
        # 各关节的基础振幅和频率
        amplitudes = [40, 30, 25, 15, 10, 10]
        frequencies = [0.3, 0.5, 0.2, 0.8, 1.0, 1.2]
        
        for i in range(6):
            # 生成正弦波
            tau[i] = amplitudes[i] * math.sin(2 * math.pi * frequencies[i] * t)
            
            # 添加一些噪声
            tau[i] += np.random.normal(0, 1.0)
            
            # 应用力矩限制（模拟实际的驱动器限制）
            tau_max = [60, 60, 30, 10, 10, 10]
            tau[i] = np.clip(tau[i], -tau_max[i], tau_max[i])
        
        return tau
    
    def update_plot(self, frame):
        """更新绘图"""
        # 生成新的力矩数据
        tau = self.generate_test_torques(self.current_time)
        self.torque_buffer.append(list(tau))
        self.time_buffer.append(self.current_time)
        self.current_time += self.dt
        
        if not self.torque_buffer or not self.time_buffer:
            return self.lines
        
        # 转换为numpy数组便于处理
        times = np.array(list(self.time_buffer))
        torques = np.array(list(self.torque_buffer))
        
        # 更新每个子图
        for i in range(6):
            if i < len(self.joint_names):
                self.lines[i].set_data(times, torques[:, i])
                
                # 自动调整y轴范围
                tau_max = [60, 60, 30, 10, 10, 10]
                margin = tau_max[i] * 0.15
                self.axes[i].set_ylim([-tau_max[i] - margin, tau_max[i] + margin])
                
                # 调整x轴范围，始终显示最新数据（显示最后10秒）
                if len(times) > 0:
                    self.axes[i].set_xlim([max(0, times[-1] - 10), times[-1] + 0.5])
        
        return self.lines

def main():
    plotter = TorquePlotterDemo()
    try:
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        print("\nPlotter closed.")

if __name__ == '__main__':
    main()
