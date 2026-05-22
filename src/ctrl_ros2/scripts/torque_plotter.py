#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from ctrl_ros2.msg import TorqueState
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from collections import deque
import numpy as np
from datetime import datetime
import threading

class TorquePlotter(Node):
    def __init__(self):
        super().__init__('torque_plotter')
        
        # 订阅力矩话题
        self.subscription = self.create_subscription(
            TorqueState,
            'torque_state',
            self.torque_callback,
            10
        )
        
        # 数据缓存（最多保留3000个点，约50秒@60Hz）
        self.max_buffer_size = 3000
        self.torque_buffer = deque(maxlen=self.max_buffer_size)
        self.time_buffer = deque(maxlen=self.max_buffer_size)
        self.start_time = None
        
        # 关节名称
        self.joint_names = [f'Joint {i+1}' for i in range(6)]
        self.colors = ['#1f77b4', '#ff7f0e', '#2ca02c', '#d62728', '#9467bd', '#8c564b']
        
        # 创建图表
        self.fig, self.axes = plt.subplots(2, 3, figsize=(15, 8))
        self.fig.suptitle('Robot Joint Torques (Real-time)', fontsize=14, fontweight='bold')
        self.axes = self.axes.flatten()
        
        # 初始化每个子图
        self.lines = []
        for i in range(6):
            ax = self.axes[i]
            ax.set_title(self.joint_names[i])
            ax.set_xlabel('Time (s)')
            ax.set_ylabel('Torque (N·m)')
            ax.grid(True, alpha=0.3)
            ax.set_ylim([-100, 100])
            line, = ax.plot([], [], lw=1.5, color=self.colors[i])
            self.lines.append(line)
        
        plt.tight_layout()
        
        # 启动动画
        self.ani = FuncAnimation(
            self.fig,
            self.update_plot,
            interval=50,  # 每50ms更新一次（20Hz）
            blit=False,
            cache_frame_data=False
        )
        
        self.get_logger().info('Torque Plotter initialized. Waiting for torque data...')
        
    def torque_callback(self, msg):
        """接收力矩数据的回调函数"""
        if self.start_time is None:
            self.start_time = msg.timestamp
        
        # 计算相对时间
        relative_time = msg.timestamp - self.start_time
        
        self.time_buffer.append(relative_time)
        self.torque_buffer.append(list(msg.torques))
    
    def update_plot(self, frame):
        """更新绘图"""
        if not self.torque_buffer or not self.time_buffer:
            return self.lines
        
        # 转换为numpy数组便于处理
        times = np.array(list(self.time_buffer))
        torques = np.array(list(self.torque_buffer))
        
        # 更新每个子图
        for i in range(6):
            if i < len(self.joint_names):
                self.lines[i].set_data(times, torques[:, i])
                
                # 自动调整y轴范围，保留20%的margin
                if len(torques[:, i]) > 0:
                    tau_max = np.max(np.abs(torques[:, i]))
                    margin = tau_max * 0.2 + 5
                    self.axes[i].set_ylim([-tau_max - margin, tau_max + margin])
                
                # 调整x轴范围，始终显示最新数据
                if len(times) > 0:
                    self.axes[i].set_xlim([max(0, times[-1] - 10), times[-1] + 0.5])
        
        return self.lines

def main(args=None):
    rclpy.init(args=args)
    plotter = TorquePlotter()

    # Start rclpy spinning in a background thread so callbacks are delivered
    spin_thread = threading.Thread(target=rclpy.spin, args=(plotter,), daemon=True)
    spin_thread.start()

    try:
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        # Ensure clean shutdown
        try:
            plotter.destroy_node()
        except Exception:
            pass
        rclpy.shutdown()
        spin_thread.join(timeout=1.0)

if __name__ == '__main__':
    main()
