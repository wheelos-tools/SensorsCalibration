import os
import numpy as np
import time
import open3d as o3d
import argparse
from tqdm import tqdm

def load_poses(pose_file_path):
    """
    从指定的pose文件中加载位姿。

    Args:
        pose_file_path (str): 位姿文件的路径。
                               格式: timestamp r11 r12 r13 t1 r21 r22 r23 t2 r31 r32 r33 t3

    Returns:
        dict: 一个字典，键是时间戳字符串，值是4x4的numpy变换矩阵。
    """
    poses = {}
    print(f"Loading poses from: {pose_file_path}")
    with open(pose_file_path, 'r') as f:
        i = -1
        for line in f:
            # i = i + 1
            # if i % 20 != 0:
            #     continue
            parts = line.strip().split()
            if len(parts) != 13:
                print(f"Warning: Skipping malformed line with {len(parts)} parts.")
                continue
            
            timestamp = parts[0]
            
            # 将12个数字的变换矩阵部分转换为浮点数
            matrix_elements = [float(x) for x in parts[1:]]
            
            # 构建4x4的齐次变换矩阵
            transform_matrix = np.identity(4)
            transform_matrix[0:3, :] = np.array(matrix_elements).reshape(3, 4)
            
            poses[timestamp] = transform_matrix
            
    print(f"Successfully loaded {len(poses)} poses.")
    return poses

def play_pcd_sequence(pcd_all, fps):
    """
    Plays a sequence of PCD files from a directory in an Open3D visualizer.

    Args:
        pcd_dir (str): The path to the directory containing the .pcd files.
        fps (int): The target frames per second for playback.
    """
    # 初始化可视化窗口
    coordinate_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(
        size=10.0, origin=[0, 0, 0]
    )
    vis = o3d.visualization.Visualizer()
    vis.create_window(window_name="PCD 播放器")
    vis.add_geometry(coordinate_frame)

    # 获取渲染选项以便修改点云大小和背景颜色
    render_option = vis.get_render_option()
    render_option.point_size = 1.5  # 您可以根据需要调整点的大小
    render_option.background_color = [0.05, 0.05, 0.05]  # 设置为深灰色背景

    # 播放控制
    is_playing = True
    current_frame = 0
    total_frames = len(pcd_all)
    
    # 加载第一个点云作为初始几何体
    point_cloud = pcd_all[0]
    vis.add_geometry(point_cloud)

    # 计算帧之间的延迟
    delay = 1.0 / fps

    while is_playing:
        # 加载当前帧的点云数据
        new_cloud = pcd_all[current_frame]
        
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

def main(args):
    """
    主执行函数
    """
    # 1. 加载所有位姿
    try:
        poses_dict = load_poses(args.pose_file)
        if not poses_dict:
            print("Error: No poses were loaded. Please check the pose file.")
            return
    except FileNotFoundError:
        print(f"Error: Pose file not found at '{args.pose_file}'")
        return
    
    pcd_all = []
    
    # 3. 遍历所有位姿，读取对应的PCD文件，进行变换和拼接
    print("Stitching point clouds...")
    # 使用tqdm创建进度条
    for timestamp, transform in tqdm(poses_dict.items(), desc="Processing PCDs"):
        pcd_filename = f"{timestamp}.pcd"
        pcd_path = os.path.join(args.pcd_dir, pcd_filename)
        
        if not os.path.exists(pcd_path):
            # print(f"Warning: PCD file not found for timestamp {timestamp}, skipping.")
            continue
            
        try:
            # 读取单帧点云
            pcd = o3d.io.read_point_cloud(pcd_path)
            
            # （可选）降采样以减少内存消耗和加快处理速度
            if args.voxel_size > 0:
                pcd = pcd.voxel_down_sample(voxel_size=args.voxel_size)

            if not pcd.has_points():
                continue

            # 应用位姿变换
            pcd.transform(transform)
            
            pcd_all.append(pcd)
            
        except Exception as e:
            print(f"Error processing {pcd_filename}: {e}")
    
    play_pcd_sequence(pcd_all, args.fps)

if __name__ == "__main__":
    # 设置命令行参数解析
    parser = argparse.ArgumentParser(description="play transform PCD files.")
    parser.add_argument("pose_file", help="Path to the pose file (format: timestamp r11..t3).")
    parser.add_argument("pcd_dir", help="Path to the directory containing the PCD files.")
    parser.add_argument("--voxel_size", type=float, default=0, 
                        help="Voxel size for downsampling each PCD before stitching. Set to 0 to disable. Default: 0.1 meters.")
    parser.add_argument("--fps", type=int, default=10, help="playing framerate.")
    
    args = parser.parse_args()
    main(args)