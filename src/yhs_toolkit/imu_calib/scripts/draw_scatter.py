#!/usr/bin/env python2
# -*- coding: utf-8 -*-

from __future__ import print_function
import rosbag
import matplotlib.pyplot as plt
import numpy as np
import sys
import os
import argparse
import json
from datetime import datetime

try:
    from scipy.stats import gaussian_kde
    HAS_SCIPY = True
except ImportError:
    print("[!] Warning: scipy not found. Will use solid colors instead of gradient.")
    HAS_SCIPY = False

# ================================== 默认配置 ==================================
DEFAULT_BAG_PATH = '/home/yhs/Documents/bags/imu_data_2026-02-04-08-43-29.bag'
DEFAULT_OUTPUT_PATH = '/home/yhs/LOG/imu_calib/20260204_0847/result/scatter_matrix/'
DEFAULT_IMU_TOPIC = '/imu_data'
DEFAULT_DURATION_SEC = 10800
DEFAULT_MAX_POINTS = 10000
# =============================================================================

def makedirs(path):
    if not os.path.exists(path):
        try:
            os.makedirs(path)
        except OSError as e:
            if e.errno == 17:
                pass
            else:
                raise

def read_bag_data(bag_path, topic, duration):
    print("[*] Reading rosbag: {0}".format(bag_path))
    
    acc_x, acc_y, acc_z = [], [], []
    gyr_x, gyr_y, gyr_z = [], [], []
    
    try:
        bag = rosbag.Bag(bag_path)
    except Exception as e:
        print("[-] Error opening bag: {0}".format(e))
        sys.exit(1)

    start_time = None
    count = 0
    
    for topic_name, msg, t in bag.read_messages(topics=[topic]):
        if start_time is None:
            start_time = t.to_sec()
        
        if t.to_sec() - start_time > duration:
            break
            
        gyr_x.append(msg.angular_velocity.x)
        gyr_y.append(msg.angular_velocity.y)
        gyr_z.append(msg.angular_velocity.z)
        
        acc_x.append(msg.linear_acceleration.x)
        acc_y.append(msg.linear_acceleration.y)
        acc_z.append(msg.linear_acceleration.z)
        
        count += 1

    bag.close()
    print("[*] Read {0} samples.".format(count))
    
    if count == 0:
        print("[x] No data found in topic: {0}".format(topic))
        sys.exit(1)

    return (np.array(gyr_x), np.array(gyr_y), np.array(gyr_z),
            np.array(acc_x), np.array(acc_y), np.array(acc_z))

def analyze_scatter_symmetry(data_x, data_y, data_z):
    """
    分析散点数据的对称性
    返回对称性评分(0-100)和问题描述
    """
    issues = []
    recommendations = []
    score = 85  # 基础分
    
    # 检查数据有效性
    if len(data_x) < 10 or len(data_y) < 10 or len(data_z) < 10:
        return 0, ["数据量不足，无法分析对称性"], []
    
    # 去中心化
    dx = data_x - np.mean(data_x)
    dy = data_y - np.mean(data_y)
    dz = data_z - np.mean(data_z)
    
    # 定义三个平面的数据对
    pairs = [
        (dx, dy, 'X-Y'),
        (dy, dz, 'Y-Z'),
        (dx, dz, 'X-Z')
    ]
    
    plane_scores = {}
    plane_issues = {}
    
    for d1, d2, plane_name in pairs:
        plane_score = 85
        plane_issue = []
        
        # 1. 计算质心偏移
        centroid_x = np.mean(d1)
        centroid_y = np.mean(d2)
        
        centroid_offset = np.sqrt(centroid_x**2 + centroid_y**2)
        data_range = max(np.max(np.abs(d1)), np.max(np.abs(d2)))
        
        if data_range > 0:
            normalized_offset = centroid_offset / data_range
            
            if normalized_offset > 0.2:
                plane_issue.append("{0} 平面质心偏移较大 ({1:.1f}%)".format(plane_name, normalized_offset*100))
                plane_score -= 20
            elif normalized_offset > 0.1:
                plane_issue.append("{0} 平面质心略有偏移 ({1:.1f}%)".format(plane_name, normalized_offset*100))
                plane_score -= 10
        
        # 2. 计算对称性指标（四个象限的点数平衡）
        quadrant_counts = [0, 0, 0, 0]  # 右上、左上、左下、右下
        
        for x, y in zip(d1, d2):
            if x >= 0 and y >= 0:
                quadrant_counts[0] += 1  # 第一象限
            elif x < 0 and y >= 0:
                quadrant_counts[1] += 1  # 第二象限
            elif x < 0 and y < 0:
                quadrant_counts[2] += 1  # 第三象限
            else:
                quadrant_counts[3] += 1  # 第四象限
        
        total_points = sum(quadrant_counts)
        if total_points > 0:
            # 对角象限平衡度
            diag1_balance = abs(quadrant_counts[0] - quadrant_counts[2]) / total_points
            diag2_balance = abs(quadrant_counts[1] - quadrant_counts[3]) / total_points
            
            if diag1_balance > 0.3 or diag2_balance > 0.3:
                plane_issue.append("{0} 平面对称性较差".format(plane_name))
                plane_score -= 25
            elif diag1_balance > 0.15 or diag2_balance > 0.15:
                plane_issue.append("{0} 平面对称性一般".format(plane_name))
                plane_score -= 12
        
        # 3. 计算分布的形状（圆形度）
        if len(d1) > 10 and len(d2) > 10:
            std_x = np.std(d1)
            std_y = np.std(d2)
            
            if std_x > 0 and std_y > 0:
                std_ratio = min(std_x, std_y) / max(std_x, std_y)
                
                if std_ratio < 0.5:
                    plane_issue.append("{0} 平面分布不均匀".format(plane_name))
                    plane_score -= 15
                elif std_ratio < 0.7:
                    plane_issue.append("{0} 平面分布略不均匀".format(plane_name))
                    plane_score -= 8
        
        # 4. 检查异常点
        if len(d1) > 10:
            # 使用标准差方法检测异常点
            d1_std = np.std(d1)
            d2_std = np.std(d2)
            
            outliers = 0
            for x, y in zip(d1, d2):
                if np.abs(x) > 3*d1_std or np.abs(y) > 3*d2_std:
                    outliers += 1
            
            outlier_ratio = outliers / len(d1)
            if outlier_ratio > 0.05:
                plane_issue.append("{0} 平面存在异常点 ({1:.1f}%)".format(plane_name, outlier_ratio*100))
                plane_score -= 10
        
        plane_scores[plane_name] = max(0, min(plane_score, 100))
        plane_issues[plane_name] = plane_issue
    
    # 综合评分（取三个平面的平均分）
    if plane_scores:
        score = np.mean(list(plane_scores.values()))
    
    # 收集所有问题
    for plane_name, plane_issue in plane_issues.items():
        issues.extend(plane_issue)
    
    # 根据分数给出建议
    if score >= 85:
        recommendations.append("数据分布对称性优秀")
    elif score >= 75:
        recommendations.append("数据分布基本对称")
    elif score >= 60:
        recommendations.append("数据分布对称性一般，建议优化")
    else:
        recommendations.append("数据分布明显不对称，需要改进")
    
    # 添加平面详情
    for plane_name, plane_score in plane_scores.items():
        recommendations.append("{0}平面: {1:.1f}/100".format(plane_name, plane_score))
    
    return max(0, min(score, 100)), issues, recommendations, plane_scores

def get_density_color(x, y, max_points):
    if not HAS_SCIPY or len(x) < 10:
        return None, x, y

    if len(x) > max_points:
        idx = np.random.choice(len(x), max_points, replace=False)
        x_sample = x[idx]
        y_sample = y[idx]
    else:
        x_sample = x
        y_sample = y

    xy = np.vstack([x_sample, y_sample])
    try:
        z = gaussian_kde(xy)(xy)
    except:
        return None, x_sample, y_sample
    
    idx_sort = z.argsort()
    return z[idx_sort], x_sample[idx_sort], y_sample[idx_sort]

def plot_scatter_matrix(data_x, data_y, data_z, title, unit, output_path, max_points):
    print("[*] Plotting {0} Scatter...".format(title))
    
    # 分析数据对称性
    symmetry_score, symmetry_issues, symmetry_recs, plane_scores = analyze_scatter_symmetry(data_x, data_y, data_z)
    
    dx = data_x - np.mean(data_x)
    dy = data_y - np.mean(data_y)
    dz = data_z - np.mean(data_z)
    
    fig = plt.figure(figsize=(16, 5), dpi=100)
    
    fig.suptitle("{0} Noise Distribution".format(title), 
                 fontsize=13, fontweight='bold', family='sans-serif', y=1.02)
    
    pairs = [
        (dx, dy, 'X', 'Y', 'X-Y'),
        (dy, dz, 'Y', 'Z', 'Y-Z'),
        (dx, dz, 'X', 'Z', 'X-Z')
    ]
    
    cmap_style = 'Spectral_r' 
    
    for i, (d1, d2, label1, label2, plane_name) in enumerate(pairs):
        ax = fig.add_subplot(1, 3, i+1)
        
        colors, x_plot, y_plot = get_density_color(d1, d2, max_points)
        
        if colors is not None:
            scatter = ax.scatter(x_plot, y_plot, c=colors, cmap=cmap_style, 
                                 marker='+', s=30, alpha=0.6, linewidth=1.2)
        else:
            ax.scatter(x_plot, y_plot, c='#333333', marker='+', s=20, alpha=0.6)

        ax.axhline(0, color='grey', linestyle='--', alpha=0.3, linewidth=1)
        ax.axvline(0, color='grey', linestyle='--', alpha=0.3, linewidth=1)
        
        ax.set_xlabel("{0} axis ({1})".format(label1, unit), fontsize=11, fontweight='bold')
        ax.set_ylabel("{0} axis ({1})".format(label2, unit), fontsize=11, fontweight='bold')
        ax.set_title("{0} vs {1}".format(label1, label2), fontsize=12)
        
        ax.spines['top'].set_visible(False)
        ax.spines['right'].set_visible(False)
        ax.spines['left'].set_alpha(0.5)
        ax.spines['bottom'].set_alpha(0.5)
        
        ax.grid(True, linestyle=':', alpha=0.4, color='grey')
        
        ax.set_aspect('equal', 'datalim')
        
        try:
            ax.patch.set_facecolor('white')
        except:
            pass

    plt.tight_layout()
    
    makedirs(output_path)
    
    filename = "scatter_gradient_{0}.png".format(title)
    save_path = os.path.join(output_path, filename)
    plt.savefig(save_path, bbox_inches='tight', dpi=150)
    print("[+] Saved: {0}".format(save_path))
    plt.close()
    
    # 保存分析结果
    analysis_filename = "scatter_analysis_{0}.json".format(title)
    analysis_path = os.path.join(output_path, analysis_filename)
    
    analysis_data = {
        'sensor_type': title,
        'timestamp': datetime.now().strftime('%Y-%m-%d %H:%M:%S'),
        'symmetry_score': float(symmetry_score),
        'plane_scores': plane_scores,
        'issues': symmetry_issues,
        'recommendations': symmetry_recs,
        'data_statistics': {
            'total_points': len(data_x),
            'mean': [float(np.mean(data_x)), float(np.mean(data_y)), float(np.mean(data_z))],
            'std': [float(np.std(data_x)), float(np.std(data_y)), float(np.std(data_z))]
        }
    }
    
    with open(analysis_path, 'w') as f:
        json.dump(analysis_data, f, indent=2)
    print("[+] Saved analysis: {0}".format(analysis_path))
    
    return symmetry_score, symmetry_issues, symmetry_recs, plane_scores

def main():
    parser = argparse.ArgumentParser(
        description='Scatter Matrix Plotter',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog='''
示例用法:
  %(prog)s                       # 使用默认参数
  %(prog)s -b /path/to/bagfile -o /path/to/output
  %(prog)s -b my_data.bag -o ./results -t /imu -d 120 -m 10000
        '''
    )
    
    parser.add_argument('-b', '--bag', default=DEFAULT_BAG_PATH,
                       help='ROS bag文件路径 (默认: %(default)s)')
    parser.add_argument('-o', '--output', default=DEFAULT_OUTPUT_PATH,
                       help='输出图片目录路径 (默认: %(default)s)')
    parser.add_argument('-t', '--topic', default=DEFAULT_IMU_TOPIC,
                       help='IMU话题名称 (默认: %(default)s)')
    parser.add_argument('-d', '--duration', type=int, default=DEFAULT_DURATION_SEC,
                       help='截取数据的时间长度(秒) (默认: %(default)s)')
    parser.add_argument('-m', '--max-points', type=int, default=DEFAULT_MAX_POINTS,
                       help='最大绘图点数 (默认: %(default)s)')
    
    args = parser.parse_args()
    
    bag_path = args.bag
    output_path = args.output
    imu_topic = args.topic
    duration_sec = args.duration
    max_points = args.max_points
    
    if not os.path.exists(bag_path):
        print("[x] Error: Bag file not found: {0}".format(bag_path))
        sys.exit(1)
    
    print("=== IMU Scatter Matrix Plotter with Analysis ===")
    print("[+] Bag file: {0}".format(bag_path))
    print("[+] Output path: {0}".format(output_path))
    print("[+] IMU topic: {0}".format(imu_topic))
    print("[+] Duration: {0} seconds".format(duration_sec))
    print("[+] Max points per plot: {0}".format(max_points))
    print("-" * 50)
    
    # 读取数据
    gx, gy, gz, ax, ay, az = read_bag_data(bag_path, imu_topic, duration_sec)
    
    # 绘制和分析陀螺仪散点图
    print("\n[*] Processing Gyroscope scatter...")
    gyr_score, gyr_issues, gyr_recs, gyr_plane_scores = plot_scatter_matrix(
        gx, gy, gz, "gyr", "rad/s", output_path, max_points)
    
    # 绘制和分析加速度计散点图
    print("\n[*] Processing Accelerometer scatter...")
    acc_score, acc_issues, acc_recs, acc_plane_scores = plot_scatter_matrix(
        ax, ay, az, "acc", "m/s^2", output_path, max_points)
    
    # 打印分析摘要
    print("\n" + "=" * 50)
    print("Symmetry Analysis Summary:")
    print("=" * 50)
    print("Gyroscope symmetry score: {0:.1f}/100".format(gyr_score))
    for plane, score in gyr_plane_scores.items():
        print("  {0}: {1:.1f}/100".format(plane, score))
    
    print("\nAccelerometer symmetry score: {0:.1f}/100".format(acc_score))
    for plane, score in acc_plane_scores.items():
        print("  {0}: {1:.1f}/100".format(plane, score))
    
    print("\n[+] All plots saved to: {0}".format(output_path))
    print("[✔] Done!")

if __name__ == "__main__":
    main()