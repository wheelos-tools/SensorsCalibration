import open3d as o3d
import numpy as np
import os
import argparse
from pathlib import Path

def filter_pcd_file(input_path, output_path, x_range, y_range, z_range):
    """
    使用 Open3D Tensor API 加载、筛选并保存点云，保留所有字段。
    
    Args:
        input_path (str): 输入PCD文件路径。
        output_path (str): 输出PCD文件路径。
        x_range (list | None): X轴的[min, max]范围。
        y_range (list | None): Y轴的[min, max]范围。
        z_range (list | None): Z轴的[min, max]范围。
    """
    try:
        # 1. 使用 Tensor API 加载，它会读取所有字段
        t_pcd = o3d.t.io.read_point_cloud(str(input_path))
    except Exception as e:
        print(f"❌ 加载文件失败: {input_path}, 错误: {e}")
        return

    # 提取点坐标为 NumPy 数组以便于操作
    positions = t_pcd.point['positions'].numpy()
    
    # 动态构建筛选条件列表
    conditions = []
    if x_range:
        conditions.append((positions[:, 0] >= x_range[0]) & (positions[:, 0] <= x_range[1]))
    if y_range:
        conditions.append((positions[:, 1] >= y_range[0]) & (positions[:, 1] <= y_range[1]))
    if z_range:
        conditions.append((positions[:, 2] >= z_range[0]) & (positions[:, 2] <= z_range[1]))

    # 如果没有设置任何筛选条件，则不进行处理
    if not conditions:
        print(f"⚠️ 未指定任何筛选范围，已跳过文件: {input_path.name}")
        return

    # 2. 使用逻辑“与”合并所有条件
    final_mask = np.logical_and.reduce(conditions)
    
    # 将 NumPy 布尔掩码转回 Open3D 张量
    mask_tensor = o3d.core.Tensor.from_numpy(final_mask)
    
    # 3. 应用掩码，高效筛选所有属性（positions, intensity, etc.）
    filtered_t_pcd = t_pcd.select_by_mask(mask_tensor)

    num_filtered_points = len(filtered_t_pcd.point['positions'])
    if num_filtered_points == 0:
        print(f"🟡 筛选后无剩余点，已跳过文件: {input_path.name}")
        return

    # 4. 保存包含所有字段的筛选后点云
    try:
        o3d.t.io.write_point_cloud(str(output_path), filtered_t_pcd, write_ascii=True)
        print(f"✅ 成功筛选 {input_path.name} -> {output_path.name} ({num_filtered_points} points)")
    except Exception as e:
        print(f"❌ 保存文件失败: {output_path}, 错误: {e}")


def main():
    parser = argparse.ArgumentParser(
        description="批量筛选PCD文件并保留所有字段（如intensity）。",
        formatter_class=argparse.RawTextHelpFormatter  # 美化帮助信息格式
    )
    parser.add_argument("pcd_dir", help="包含PCD文件的源目录。")
    parser.add_argument("--x_range", nargs=2, type=float, default=None, 
                        help="X轴的筛选范围 (min max)。\n示例: --x_range -10.0 10.0")
    parser.add_argument("--y_range", nargs=2, type=float, default=None, 
                        help="Y轴的筛选范围 (min max)。\n示例: --y_range -5.0 5.0")
    parser.add_argument("--z_range", nargs=2, type=float, default=[-100, 2.95], 
                        help="Z轴的筛选范围 (min max)。\n示例: --z_range 0.5 3.0")
    args = parser.parse_args()

    source_dir = Path(args.pcd_dir)
    if not source_dir.is_dir():
        print(f"错误: 目录不存在 -> {source_dir}")
        exit(1)

    # 在源目录旁边创建一个新的过滤后的目录
    output_dir = source_dir.parent / f"{source_dir.name}_filtered"
    output_dir.mkdir(exist_ok=True) # exist_ok=True 确保目录已存在时不会报错

    print(f"源目录: {source_dir}")
    print(f"输出目录: {output_dir}")
    print("-" * 30)

    # 遍历源目录下的所有pcd文件
    for pcd_file in source_dir.glob("*.pcd"):
        output_file_path = output_dir / pcd_file.name
        filter_pcd_file(
            pcd_file, 
            output_file_path, 
            args.x_range, 
            args.y_range, 
            args.z_range
        )

if __name__ == "__main__":
    main()