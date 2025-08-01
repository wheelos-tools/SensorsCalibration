import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import argparse
import os
import sys

# --- 全局变量定义 ---
# 在函数外部定义图形、坐标轴和绘图元素，以便在更新函数中访问
fig = plt.figure(figsize=(12, 10))
ax = fig.add_subplot(111, projection='3d')
path, = ax.plot([], [], [], 'cyan', linewidth=1.5, alpha=0.8, label='Trajectory Path')
x_axis_line, = ax.plot([], [], [], 'r', linewidth=2)
y_axis_line, = ax.plot([], [], [], 'g', linewidth=2)
z_axis_line, = ax.plot([], [], [], 'b', linewidth=2)

# 加载的数据将存储在这里
translations = np.array([])
rotations = np.array([])
axis_length = 0.3

def init():
    """初始化函数，用于设置动画的初始背景"""
    path.set_data([], [])
    path.set_3d_properties([])
    
    x_axis_line.set_data([], [])
    x_axis_line.set_3d_properties([])
    y_axis_line.set_data([], [])
    y_axis_line.set_3d_properties([])
    z_axis_line.set_data([], [])
    z_axis_line.set_3d_properties([])
    
    return path, x_axis_line, y_axis_line, z_axis_line

def update(frame):
    """动画更新函数，每一帧都会调用这个函数"""
    global translations, rotations, axis_length
    
    # 1. 更新轨迹路径 (从起点到当前帧)
    path.set_data(translations[:frame+1, 0], translations[:frame+1, 1])
    path.set_3d_properties(translations[:frame+1, 2])
    
    # 2. 更新姿态坐标系 (只显示当前帧的)
    origin = translations[frame]
    R = rotations[frame].reshape(3, 3)
    
    base_x = np.array([axis_length, 0, 0])
    base_y = np.array([0, axis_length, 0])
    base_z = np.array([0, 0, axis_length])
    
    rot_x = R @ base_x
    rot_y = R @ base_y
    rot_z = R @ base_z
    
    # 更新X轴直线
    x_axis_line.set_data([origin[0], origin[0] + rot_x[0]], [origin[1], origin[1] + rot_x[1]])
    x_axis_line.set_3d_properties([origin[2], origin[2] + rot_x[2]])
    
    # 更新Y轴直线
    y_axis_line.set_data([origin[0], origin[0] + rot_y[0]], [origin[1], origin[1] + rot_y[1]])
    y_axis_line.set_3d_properties([origin[2], origin[2] + rot_y[2]])

    # 更新Z轴直线
    z_axis_line.set_data([origin[0], origin[0] + rot_z[0]], [origin[1], origin[1] + rot_z[1]])
    z_axis_line.set_3d_properties([origin[2], origin[2] + rot_z[2]])

    return path, x_axis_line, y_axis_line, z_axis_line

def main():
    global translations, rotations, axis_length

    parser = argparse.ArgumentParser(description="动态可视化轨迹和姿态。")
    parser.add_argument("pose_file", type=str, help="包含姿态数据的文件路径 (格式: ts r11..r33 x y z)")
    parser.add_argument("--fps", type=int, default=30, help="动画播放的帧率 (Frames Per Second), 默认: 30")
    parser.add_argument("--length", type=float, default=0.3, help="绘制的坐标轴的长度 (米), 默认: 0.3")
    
    args = parser.parse_args()
    
    if not os.path.exists(args.pose_file):
        print(f"错误: 文件 '{args.pose_file}' 不存在。")
        sys.exit(1)

    axis_length = args.length

    # --- 数据加载 ---
    try:
        df = pd.read_csv(args.pose_file, delim_whitespace=True, header=None)
        if df.shape[1] != 13:
            print(f"错误：文件格式似乎不正确。期望13列，但文件中检测到 {df.shape[1]} 列。")
            sys.exit(1)
    except Exception as e:
        print(f"读取或解析文件 '{args.pose_file}' 时出错: {e}")
        sys.exit(1)

    translations = df.iloc[:, 10:13].values
    rotations = df.iloc[:, 1:10].values
    
    # --- 设定坐标轴范围 ---
    # 必须提前设定好范围，否则动画播放时坐标轴会不停跳动
    x_min, x_max = np.min(translations[:, 0]), np.max(translations[:, 0])
    y_min, y_max = np.min(translations[:, 1]), np.max(translations[:, 1])
    z_min, z_max = np.min(translations[:, 2]), np.max(translations[:, 2])
    
    # 为了留出边距，稍微扩大范围
    x_range = x_max - x_min
    y_range = y_max - y_min
    z_range = z_max - z_min
    
    ax.set_xlim(x_min - 0.1 * x_range, x_max + 0.1 * x_range)
    ax.set_ylim(y_min - 0.1 * y_range, y_max + 0.1 * y_range)
    ax.set_zlim(z_min - 0.1 * z_range, z_max + 0.1 * z_range)
    
    ax.set_xlabel('X axis (m)')
    ax.set_ylabel('Y axis (m)')
    ax.set_zlabel('Z axis (m)')
    ax.set_title('Dynamic Trajectory Visualization')
    ax.set_aspect('equal', adjustable='box') # 保证比例尺正确

    # --- 创建并启动动画 ---
    # blit=False 在某些3D后端下更稳定
    ani = FuncAnimation(fig, update, frames=len(translations),
                        init_func=init, blit=False, interval=1000/args.fps)

    print("正在播放运动轨迹动画... 关闭窗口以退出程序。")
    plt.show()

if __name__ == '__main__':
    main()