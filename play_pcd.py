import open3d as o3d
import os
import time
import argparse
import glob
import sys

def play_pcd_sequence(pcd_dir, fps):
    """
    Plays a sequence of PCD files from a directory in an Open3D visualizer.

    Args:
        pcd_dir (str): The path to the directory containing the .pcd files.
        fps (int): The target frames per second for playback.
    """
    # 查找目录中所有的 .pcd 文件
    pcd_files = sorted(glob.glob(os.path.join(pcd_dir, '*.pcd')))

    if not pcd_files:
        print(f"错误：在目录 '{pcd_dir}' 中未找到任何 .pcd 文件。")
        sys.exit(1)

    print(f"找到 {len(pcd_files)} 个 PCD 文件。开始播放...")

    # 初始化可视化窗口
    vis = o3d.visualization.Visualizer()
    vis.create_window(window_name="PCD 播放器")

    # 获取渲染选项以便修改点云大小和背景颜色
    render_option = vis.get_render_option()
    render_option.point_size = 1.5  # 您可以根据需要调整点的大小
    render_option.background_color = [0.05, 0.05, 0.05]  # 设置为深灰色背景

    # 播放控制
    is_playing = True
    current_frame = 0
    total_frames = len(pcd_files)
    
    # 加载第一个点云作为初始几何体
    point_cloud = o3d.io.read_point_cloud(pcd_files[0])
    vis.add_geometry(point_cloud)

    # 计算帧之间的延迟
    delay = 1.0 / fps

    while is_playing:
        # 加载当前帧的点云数据
        new_cloud = o3d.io.read_point_cloud(pcd_files[current_frame])
        
        # 更新点云的顶点和颜色
        # 这是最高效的更新方式，避免了重复添加/删除几何体
        point_cloud.points = new_cloud.points
        if new_cloud.has_colors():
            point_cloud.colors = new_cloud.colors
        else:
            # 如果新点云没有颜色，可以给它一个默认颜色，例如灰色
            point_cloud.paint_uniform_color([0.8, 0.8, 0.8])

        # 更新几何体并渲染
        vis.update_geometry(point_cloud)
        vis.poll_events()
        vis.update_renderer()

        # 移动到下一帧
        current_frame += 1
        if current_frame >= total_frames:
            current_frame = 0  # 循环播放

        # 等待以控制帧率
        time.sleep(delay)
        
        # 检查窗口是否被用户关闭
        if not vis.poll_events():
             break

    vis.destroy_window()
    print("播放结束。")

if __name__ == "__main__":
    # 设置命令行参数解析
    parser = argparse.ArgumentParser(description="播放一个文件夹中的 PCD 点云序列。")
    parser.add_argument("pcd_directory", type=str, help="包含 .pcd 文件的文件夹路径。")
    parser.add_argument("--fps", type=int, default=10, help="播放的帧率 (Frames Per Second)，默认为 10。")
    
    args = parser.parse_args()

    # 检查路径是否存在
    if not os.path.isdir(args.pcd_directory):
        print(f"错误：目录 '{args.pcd_directory}' 不存在。")
        sys.exit(1)

    play_pcd_sequence(args.pcd_directory, args.fps)