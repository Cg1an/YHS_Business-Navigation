#!/usr/bin/env python2
# -*- coding: utf-8 -*-

from __future__ import print_function

import numpy as np
import matplotlib.pyplot as plt
import os
import sys
import argparse
import json
from datetime import datetime

# ================================== 默认配置 ==================================
DEFAULT_INPUT_PATH = '/home/yhs/LOG/imu_calib/20260204_0847/data/'
DEFAULT_OUTPUT_PATH = '/home/yhs/LOG/imu_calib/20260204_0847/result/allan_variance/'
DEFAULT_SENSOR_NAME = 'HI226'
# =============================================================================

COLORS_LINE = {
    'x': '#D62728',
    'y': '#2CA02C',
    'z': '#1F77B4'
}

COLORS_MARKER = {
    'x': '#961B1C',
    'y': '#1E701E',
    'z': '#15527D' 
}

def makedirs(path):
    if not os.path.exists(path):
        try:
            os.makedirs(path)
        except OSError as e:
            if e.errno == 17:
                pass
            else:
                raise

def load_data(path, name, sensor_type, axis, is_sim=False):
    prefix = "sim_" if is_sim else ""
    filename_val = "data_{0}_{1}{2}_{3}.txt".format(name, prefix, sensor_type, axis)
    filename_t   = "data_{0}_{1}{2}_t.txt".format(name, prefix, sensor_type)
    path_val = os.path.join(path, filename_val)
    path_t = os.path.join(path, filename_t)

    if not os.path.exists(path_val) or not os.path.exists(path_t):
        if not is_sim:
            pass 
        return None, None, None, None

    try:
        val = np.loadtxt(path_val)
        t = np.loadtxt(path_t)
        
        # 如果存在模拟数据文件，也加载
        if is_sim:
            return t, val, None, None
        else:
            # 尝试加载对应的模拟数据
            sim_filename_val = "data_{0}_sim_{1}_{2}.txt".format(name, sensor_type, axis)
            sim_filename_t = "data_{0}_sim_{1}_t.txt".format(name, sensor_type)
            sim_path_val = os.path.join(path, sim_filename_val)
            sim_path_t = os.path.join(path, sim_filename_t)
            
            sim_val = None
            sim_t = None
            if os.path.exists(sim_path_val) and os.path.exists(sim_path_t):
                sim_val = np.loadtxt(sim_path_val)
                sim_t = np.loadtxt(sim_path_t)
            
            return t, val, sim_t, sim_val
    except Exception as e:
        print("[x] Error reading file: {0}".format(e))
        return None, None, None, None

def analyze_allan_smoothness(t, val, sim_t=None, sim_val=None):
    """
    分析Allan方差曲线的平滑度
    返回平滑度评分(0-100)和问题描述
    """
    issues = []
    score = 85  # 基础分
    
    if t is None or val is None or len(t) < 3 or len(val) < 3:
        return 0, ["数据不足，无法分析平滑度"], []
    
    # 1. 确保数据按时间排序
    sorted_indices = np.argsort(t)
    t_sorted = t[sorted_indices]
    val_sorted = val[sorted_indices]
    
    # 2. 计算对数坐标下的平滑度
    # 在Allan方差图中，x和y轴都是对数坐标
    log_t = np.log10(t_sorted)
    log_val = np.log10(val_sorted)
    
    # 3. 计算一阶导数（斜率）
    if len(log_t) > 1:
        dlog_val = np.diff(log_val)
        dlog_t = np.diff(log_t)
        slopes = dlog_val / dlog_t
        
        # 4. 评估斜率的变化（二阶导数）
        if len(slopes) > 1:
            slope_changes = np.diff(slopes)
            slope_change_std = np.std(slope_changes)
            
            # 5. 检测异常点
            # 使用移动中值滤波检测异常值
            window_size = min(5, len(log_val) // 4)
            if window_size >= 3:
                med_filtered = []
                for i in range(len(log_val)):
                    start = max(0, i - window_size)
                    end = min(len(log_val), i + window_size + 1)
                    median_val = np.median(log_val[start:end])
                    med_filtered.append(median_val)
                
                residuals = log_val - med_filtered
                residual_std = np.std(residuals)
                outliers = np.sum(np.abs(residuals) > 2 * residual_std)
                outlier_ratio = outliers / len(log_val)
                
                # 6. 评分标准
                if slope_change_std > 0.5:
                    issues.append("曲线斜率变化过大")
                    score -= 20
                elif slope_change_std > 0.3:
                    issues.append("曲线有一定波动")
                    score -= 10
                
                if outlier_ratio > 0.2:
                    issues.append("存在明显异常点")
                    score -= 15
                elif outlier_ratio > 0.1:
                    issues.append("存在少量异常点")
                    score -= 8
                
                # 7. 检查理论曲线与实测数据的匹配度（如果有模拟数据）
                if sim_t is not None and sim_val is not None and len(sim_t) > 0:
                    # 插值到相同的时间点进行比较
                    from scipy import interpolate
                    try:
                        f_interp = interpolate.interp1d(sim_t, sim_val, bounds_error=False, fill_value="extrapolate")
                        sim_val_interp = f_interp(t_sorted)
                        
                        # 计算匹配误差
                        valid_mask = ~np.isnan(sim_val_interp)
                        if np.sum(valid_mask) > 3:
                            match_error = np.mean(np.abs(val_sorted[valid_mask] - sim_val_interp[valid_mask]) / val_sorted[valid_mask])
                            
                            if match_error > 0.3:
                                issues.append("实测与理论曲线匹配度较差")
                                score -= 12
                            elif match_error > 0.15:
                                issues.append("实测与理论曲线有一定差异")
                                score -= 6
                    except:
                        pass  # 插值失败时不扣分
    
    # 8. 生成建议
    recommendations = []
    if score >= 80:
        recommendations.append("曲线平滑度良好")
    elif score >= 70:
        recommendations.append("曲线基本平滑，可接受")
    elif score >= 60:
        recommendations.append("曲线平滑度一般")
    else:
        recommendations.append("曲线不够平滑，建议检查数据质量")
    
    return max(0, min(score, 100)), issues, recommendations

def plot_single_graph(sensor_name, sensor_type, unit, axes_list, suffix, input_path, output_path):
    """
    绘制单张图形并分析
    """
    print("[*] Processing {0} [{1}] ...".format(sensor_type, suffix))
    
    fig = plt.figure(figsize=(10, 7), dpi=100)
    ax = fig.add_subplot(111)
    ax.patch.set_facecolor('white') 
    
    has_data = False
    analysis_results = {}
    
    for axis in axes_list:
        line_c = COLORS_LINE[axis]
        marker_c = COLORS_MARKER[axis]
        
        # 加载数据（同时获取实测和模拟数据）
        t, val, sim_t, sim_val = load_data(input_path, sensor_name, sensor_type, axis, is_sim=False)
        
        if t is not None and val is not None:
            has_data = True
            label_str = "{0}_{1} (meas)".format(sensor_type, axis)
            
            # 分析平滑度
            smoothness_score, issues, recommendations = analyze_allan_smoothness(t, val, sim_t, sim_val)
            
            # 保存分析结果
            analysis_results[axis] = {
                'score': float(smoothness_score),
                'issues': issues,
                'recommendations': recommendations,
                'data_points': len(t)
            }
            
            ax.loglog(t, val, color=marker_c, linestyle='None', 
                      marker='+', markersize=9, markeredgewidth=2.0, alpha=0.9,
                      label=label_str)
        
        # 绘制模拟曲线
        if sim_t is not None and sim_val is not None:
            label_str_sim = "{0}_{1} (sim)".format(sensor_type, axis)
            ax.loglog(sim_t, sim_val, color=line_c, linestyle='-', linewidth=2.5, 
                      label=label_str_sim)

    if not has_data:
        print("[-] No data found for {0} axes {1}. Skipping.".format(sensor_type, axes_list))
        plt.close()
        return None

    # 图形设置
    ax.grid(True, which="major", linestyle='-', linewidth=0.75, color='#D9D9D9', alpha=0.8)
    ax.grid(True, which="minor", linestyle=':', linewidth=0.5, color='#E6E6E6', alpha=0.6)
    
    title_suffix = suffix.upper() if suffix != "all" else "XYZ"
    title_str = '{0} [{1}] Allan Variance'.format(sensor_type.upper(), title_suffix)
    ax.set_title(title_str, fontsize=13, fontweight='bold', y=1.02)
    
    ax.set_xlabel('Cluster Time $\\tau$ (s)', fontsize=12)
    ax.set_ylabel('Allan Deviation $\\sigma(\\tau)$ ({0})'.format(unit), fontsize=12)
    ax.tick_params(axis='both', which='major', labelsize=10)

    # 图例
    try:
        legend = ax.legend(loc='upper right', fontsize=10, 
                           fancybox=True, framealpha=0.95, shadow=True, borderpad=0.8)
        legend.get_frame().set_edgecolor('#C0C0C0')
    except:
        legend = ax.legend(loc='upper right', fontsize=10)

    # 创建输出目录
    makedirs(output_path)
    
    # 保存图片
    save_filename = "{0}_{1}_allan.png".format(sensor_type, suffix)
    save_path = os.path.join(output_path, save_filename)
    plt.savefig(save_path, dpi=150, bbox_inches='tight')
    print("[+] Saved: {0}".format(save_path))
    plt.close()
    
    # 如果要求保存分析结果，则保存到JSON文件
    if analysis_results:
        analysis_filename = "{0}_{1}_analysis.json".format(sensor_type, suffix)
        analysis_path = os.path.join(output_path, analysis_filename)
        
        analysis_data = {
            'sensor_name': sensor_name,
            'sensor_type': sensor_type,
            'axes': axes_list,
            'timestamp': datetime.now().strftime('%Y-%m-%d %H:%M:%S'),
            'analysis_results': analysis_results,
            'average_score': float(np.mean([result['score'] for result in analysis_results.values()]))
        }
        
        with open(analysis_path, 'w') as f:
            json.dump(analysis_data, f, indent=2)
        print("[+] Saved analysis: {0}".format(analysis_path))
    
    return analysis_results

def process_sensor(sensor_name, sensor_type, unit, input_path, output_path):
    """
    处理单个传感器的所有图形
    返回：所有分析结果的汇总
    """
    all_analysis = {}
    
    # 处理各轴
    for axis in ['x', 'y', 'z']:
        result = plot_single_graph(sensor_name, sensor_type, unit, [axis], axis, 
                                   input_path, output_path)
        if result:
            all_analysis[axis] = result.get(axis, {})
    
    # 处理三轴合集
    result_all = plot_single_graph(sensor_name, sensor_type, unit, ['x', 'y', 'z'], 'all',
                                   input_path, output_path)
    
    if result_all:
        all_analysis['all'] = result_all
    
    # 保存汇总分析
    if all_analysis:
        summary_path = os.path.join(output_path, '{0}_analysis_summary.json'.format(sensor_type))
        summary_data = {
            'sensor_name': sensor_name,
            'sensor_type': sensor_type,
            'timestamp': datetime.now().strftime('%Y-%m-%d %H:%M:%S'),
            'axes_scores': {axis: data.get('score', 0) for axis, data in all_analysis.items() 
                           if axis in ['x', 'y', 'z']},
            'average_score': float(np.mean([data.get('score', 0) for axis, data in all_analysis.items() 
                                          if axis in ['x', 'y', 'z']])) if any(axis in ['x', 'y', 'z'] 
                                          for axis in all_analysis.keys()) else 0,
            'all_analysis': all_analysis
        }
        
        with open(summary_path, 'w') as f:
            json.dump(summary_data, f, indent=2)
        print("[+] Saved summary: {0}".format(summary_path))
    
    return all_analysis

def main():
    parser = argparse.ArgumentParser(
        description='Allan Variance Plotter',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog='''
示例用法:
  %(prog)s                       # 使用默认参数
  %(prog)s -i /path/to/data -o /path/to/output
  %(prog)s -i ../my_data -o ./results -s MY_IMU
        '''
    )
    
    parser.add_argument('-i', '--input', default=DEFAULT_INPUT_PATH,
                       help='输入数据目录路径 (默认: %(default)s)')
    parser.add_argument('-o', '--output', default=DEFAULT_OUTPUT_PATH,
                       help='输出图片目录路径 (默认: %(default)s)')
    parser.add_argument('-s', '--sensor', default=DEFAULT_SENSOR_NAME,
                       help='传感器名称 (默认: %(default)s)')
    
    args = parser.parse_args()
    
    input_path = args.input
    output_path = args.output
    sensor_name = args.sensor
    
    if not os.path.exists(input_path):
        print("[-] Error: Input data path does not exist: {0}".format(input_path))
        sys.exit(1)
    
    print("===== Allan Variance Plotter =====")
    print("[+] Input path: {0}".format(input_path))
    print("[+] Output path: {0}".format(output_path))
    print("[+] Sensor name: {0}".format(sensor_name))
    print("-" * 50)
    
    # 处理陀螺仪
    print("\n[*] Processing Gyroscope...")
    gyr_analysis = process_sensor(sensor_name, 'gyr', 'deg/h', input_path, output_path)
    
    print("-" * 30)
    
    # 处理加速度计
    print("\n[*] Processing Accelerometer...")
    acc_analysis = process_sensor(sensor_name, 'acc', 'm/s^2', input_path, output_path)
    
    # 打印分析摘要
    print("\n" + "=" * 50)
    print("Analysis Summary:")
    print("=" * 50)
    
    for sensor_type, analysis in [('Gyroscope', gyr_analysis), ('Accelerometer', acc_analysis)]:
        if analysis:
            axes_scores = [result.get('score', 0) for axis, result in analysis.items() 
                          if axis in ['x', 'y', 'z'] and 'score' in result]
            if axes_scores:
                avg_score = np.mean(axes_scores)
                print("{0}: Average smoothness score = {1:.1f}/100".format(sensor_type, avg_score))
    
    print("\n[+] All plots saved to: {0}".format(output_path))
    print("[✔] Done!")

if __name__ == "__main__":
    main()