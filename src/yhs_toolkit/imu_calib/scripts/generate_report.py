#!/usr/bin/env python2
# -*- coding: utf-8 -*-

from __future__ import print_function
import numpy as np
import os
import sys
import argparse
import json
from datetime import datetime
import textwrap

# ================================== 默认配置 ==================================
DEFAULT_ALLAN_PATH = '/home/yhs/LOG/imu_calib/20260204_0847/result/allan_variance/'
DEFAULT_SCATTER_PATH = '/home/yhs/LOG/imu_calib/20260204_0847/result/scatter_matrix/'
DEFAULT_OUTPUT_PATH = '/home/yhs/LOG/imu_calib/20260204_0847/result/report/'
DEFAULT_SENSOR_NAME = 'HI226'
# =============================================================================

def makedirs(path):
    """创建目录"""
    if not os.path.exists(path):
        try:
            os.makedirs(path)
        except OSError as e:
            if e.errno == 17:
                pass
            else:
                raise

def safe_unicode(s):
    """安全处理 Unicode 字符串"""
    if isinstance(s, str):
        try:
            return s.decode('utf-8')
        except:
            return s.decode('latin-1')
    elif isinstance(s, unicode):
        return s
    else:
        return unicode(s)

def safe_encode(s):
    """安全编码为 UTF-8 字符串"""
    if isinstance(s, unicode):
        return s.encode('utf-8')
    return str(s)

class IMUEvaluator:
    """IMU 标定评估器"""
    
    def __init__(self, sensor_name, allan_path, scatter_path, output_path):
        self.sensor_name = sensor_name
        self.allan_path = allan_path
        self.scatter_path = scatter_path
        self.output_path = output_path
        
        self.report = {
            'sensor_name': sensor_name,
            'timestamp': datetime.now().strftime('%Y-%m-%d %H:%M:%S'),
            'overall_score': 0,
            'summary': '',
            'details': {
                'gyroscope': {
                    'score': 0,
                    'allan_score': 0,
                    'scatter_score': 0,
                    'issues': [],
                    'recommendations': [],
                    'analysis_details': {}
                },
                'accelerometer': {
                    'score': 0,
                    'allan_score': 0,
                    'scatter_score': 0,
                    'issues': [],
                    'recommendations': [],
                    'analysis_details': {}
                }
            },
            'files_found': 0
        }
        
        self.allan_analysis = self.load_allan_analysis()
        self.scatter_analysis = self.load_scatter_analysis()
    
    def load_allan_analysis(self):
        """加载 Allan 方差分析结果"""
        analysis_results = {}
        
        for root, dirs, files in os.walk(self.allan_path):
            for file in files:
                if file.endswith('_analysis_summary.json'):
                    filepath = os.path.join(root, file)
                    try:
                        with open(filepath, 'r') as f:
                            data = json.load(f)
                            sensor_type = data.get('sensor_type', 'unknown')
                            analysis_results[sensor_type] = data
                    except Exception as e:
                        print(u"警告: 无法读取 Allan 分析文件 {0}: {1}".format(filepath, str(e)))
        
        return analysis_results
    
    def load_scatter_analysis(self):
        """加载散点图分析结果"""
        analysis_results = {}
        
        for root, dirs, files in os.walk(self.scatter_path):
            for file in files:
                if file.startswith('scatter_analysis_') and file.endswith('.json'):
                    filepath = os.path.join(root, file)
                    try:
                        with open(filepath, 'r') as f:
                            data = json.load(f)
                            sensor_type = data.get('sensor_type', 'unknown').replace('scatter_analysis_', '')
                            analysis_results[sensor_type] = data
                    except Exception as e:
                        print(u"警告: 无法读取散点分析文件 {0}: {1}".format(filepath, str(e)))
        
        return analysis_results
    
    def analyze_gyroscope(self):
        """分析陀螺仪标定结果"""
        issues = []
        recommendations = []
        
        # 获取 Allan 方差分析结果
        gyr_allan_data = self.allan_analysis.get('gyr', {})
        gyr_allan_score = gyr_allan_data.get('average_score', 0)
        gyr_axes_scores = gyr_allan_data.get('axes_scores', {})
        
        # 获取散点图分析结果
        gyr_scatter_data = self.scatter_analysis.get('gyr', {})
        gyr_scatter_score = gyr_scatter_data.get('symmetry_score', 0)
        gyr_plane_scores = gyr_scatter_data.get('plane_scores', {})
        
        # 收集问题
        if 'all_analysis' in gyr_allan_data:
            for axis, axis_data in gyr_allan_data['all_analysis'].items():
                if axis in ['x', 'y', 'z']:
                    axis_issues = axis_data.get('issues', [])
                    for issue in axis_issues:
                        issues.append(u"陀螺仪 {0} 轴: {1}".format(axis.upper(), safe_unicode(issue)))
        
        scatter_issues = gyr_scatter_data.get('issues', [])
        for issue in scatter_issues:
            issues.append(u"陀螺仪散点图: {0}".format(safe_unicode(issue)))
        
        # 计算综合得分（Allan 方差权重 80%，散点图权重 20%）
        if gyr_allan_score > 0 and gyr_scatter_score > 0:
            gyro_score = int(gyr_allan_score * 0.8 + gyr_scatter_score * 0.2)
        elif gyr_allan_score > 0:
            gyro_score = int(gyr_allan_score)
            recommendations.append(u"陀螺仪散点图分析结果缺失，仅基于 Allan 方差评分")
        elif gyr_scatter_score > 0:
            gyro_score = int(gyr_scatter_score)
            recommendations.append(u"陀螺仪 Allan 方差分析结果缺失，仅基于散点图评分")
        else:
            gyro_score = 0
            issues.append(u"缺少陀螺仪分析数据")
        
        # 生成建议
        if gyro_score >= 90:
            recommendations.append(u"✅ 陀螺仪标定结果优秀，适合高精度应用")
        elif gyro_score >= 80:
            recommendations.append(u"✅ 陀螺仪标定结果良好，满足一般应用需求")
        elif gyro_score >= 70:
            recommendations.append(u"⚠️ 陀螺仪标定结果中等，建议检查长期稳定性")
        elif gyro_score >= 60:
            recommendations.append(u"⚠️ 陀螺仪标定结果及格，建议进行优化")
        else:
            recommendations.append(u"❌ 陀螺仪标定可能存在问题，建议重新标定")
        
        # 详细分析
        analysis_details = {
            'allan_analysis': {
                'average_score': gyr_allan_score,
                'axes_scores': gyr_axes_scores,
                'data_source': gyr_allan_data.get('timestamp', 'N/A')
            },
            'scatter_analysis': {
                'symmetry_score': gyr_scatter_score,
                'plane_scores': gyr_plane_scores,
                'data_source': gyr_scatter_data.get('timestamp', 'N/A')
            }
        }
        
        return gyro_score, gyr_allan_score, gyr_scatter_score, issues, recommendations, analysis_details
    
    def analyze_accelerometer(self):
        """分析加速度计标定结果"""
        issues = []
        recommendations = []
        
        # 获取 Allan 方差分析结果
        acc_allan_data = self.allan_analysis.get('acc', {})
        acc_allan_score = acc_allan_data.get('average_score', 0)
        acc_axes_scores = acc_allan_data.get('axes_scores', {})
        
        # 获取散点图分析结果
        acc_scatter_data = self.scatter_analysis.get('acc', {})
        acc_scatter_score = acc_scatter_data.get('symmetry_score', 0)
        acc_plane_scores = acc_scatter_data.get('plane_scores', {})
        
        # 收集问题
        if 'all_analysis' in acc_allan_data:
            for axis, axis_data in acc_allan_data['all_analysis'].items():
                if axis in ['x', 'y', 'z']:
                    axis_issues = axis_data.get('issues', [])
                    for issue in axis_issues:
                        issues.append(u"加速度计 {0} 轴: {1}".format(axis.upper(), safe_unicode(issue)))
        
        scatter_issues = acc_scatter_data.get('issues', [])
        for issue in scatter_issues:
            issues.append(u"加速度计散点图: {0}".format(safe_unicode(issue)))
        
        # 计算综合得分（Allan 方差权重 80%，散点图权重 20%）
        if acc_allan_score > 0 and acc_scatter_score > 0:
            acc_score = int(acc_allan_score * 0.8 + acc_scatter_score * 0.2)
        elif acc_allan_score > 0:
            acc_score = int(acc_allan_score)
            recommendations.append(u"加速度计散点图分析结果缺失，仅基于 Allan 方差评分")
        elif acc_scatter_score > 0:
            acc_score = int(acc_scatter_score)
            recommendations.append(u"加速度计 Allan 方差分析结果缺失，仅基于散点图评分")
        else:
            acc_score = 0
            issues.append(u"缺少加速度计分析数据")
        
        # 生成建议
        if acc_score >= 90:
            recommendations.append(u"✅ 加速度计标定结果优秀，数据分布对称")
        elif acc_score >= 80:
            recommendations.append(u"✅ 加速度计标定结果良好，重力测量准确")
        elif acc_score >= 70:
            recommendations.append(u"⚠️ 加速度计标定结果中等，建议检查重力测量精度")
        elif acc_score >= 60:
            recommendations.append(u"⚠️ 加速度计标定结果及格，可能存在系统误差")
        else:
            recommendations.append(u"❌ 加速度计标定存在问题，建议重新标定")
        
        # 添加详细分析
        analysis_details = {
            'allan_analysis': {
                'average_score': acc_allan_score,
                'axes_scores': acc_axes_scores,
                'data_source': acc_allan_data.get('timestamp', 'N/A')
            },
            'scatter_analysis': {
                'symmetry_score': acc_scatter_score,
                'plane_scores': acc_plane_scores,
                'data_source': acc_scatter_data.get('timestamp', 'N/A')
            }
        }
        
        return acc_score, acc_allan_score, acc_scatter_score, issues, recommendations, analysis_details
    
    def get_score_class(self, score):
        """根据得分返回 CSS 类名后缀"""
        if score >= 90:
            return 'success'
        elif score >= 80:
            return 'primary'
        elif score >= 70:
            return 'warning'
        elif score >= 60:
            return 'secondary'
        else:
            return 'danger'
    
    def count_files(self):
        """统计文件数量"""
        count = 0
        for root, dirs, files in os.walk(self.allan_path):
            for file in files:
                if file.endswith('.png'):
                    count += 1
        for root, dirs, files in os.walk(self.scatter_path):
            for file in files:
                if file.endswith('.png'):
                    count += 1
        self.report['files_found'] = count
        return count
    
    def generate_sub_score_html(self, sensor_type, details):
        """生成子项评分的 HTML 块"""
        if sensor_type == 'gyroscope':
            score_class = self.get_score_class(self.report['details']['gyroscope']['score'])
            allan_score = self.report['details']['gyroscope']['allan_score']
            scatter_score = self.report['details']['gyroscope']['scatter_score']
        else:
            score_class = self.get_score_class(self.report['details']['accelerometer']['score'])
            allan_score = self.report['details']['accelerometer']['allan_score']
            scatter_score = self.report['details']['accelerometer']['scatter_score']
            
        html = u"""
        <div class="sub-score-container">
            <div class="sub-score-card">
                <div class="sub-score-header">Allan 方差分析</div>
                <div class="sub-score-value text-{0}">{1:.1f}</div>
                <div class="sub-score-label">平均平滑度</div>
                <div class="axis-scores">
        """.format(score_class, allan_score)
        
        if 'allan_analysis' in details and 'axes_scores' in details['allan_analysis']:
            for axis, score in details['allan_analysis']['axes_scores'].items():
                html += u"""
                <div class="axis-item">
                    <span class="axis-name">{0}</span>
                    <div class="axis-bar-bg"><div class="axis-bar-fill bg-{1}" style="width: {2}%"></div></div>
                </div>""".format(axis.upper(), self.get_score_class(score), score)
        
        html += u"""
                </div>
            </div>
            
            <div class="sub-score-card">
                <div class="sub-score-header">散点矩阵分析</div>
                <div class="sub-score-value text-{0}">{1:.1f}</div>
                <div class="sub-score-label">对称性评分</div>
                <div class="axis-scores">
        """.format(score_class, scatter_score)
        
        if 'scatter_analysis' in details and 'plane_scores' in details['scatter_analysis']:
            for plane, score in details['scatter_analysis']['plane_scores'].items():
                html += u"""
                <div class="axis-item">
                    <span class="axis-name">{0}</span>
                    <div class="axis-bar-bg"><div class="axis-bar-fill bg-{1}" style="width: {2}%"></div></div>
                </div>""".format(plane, self.get_score_class(score), score)
                
        html += u"""
                </div>
            </div>
        </div>
        """
        return html
    
    def generate_html_report(self):
        """生成 HTML 评估报告"""
        
        self.count_files()
        
        overall_score = self.report['overall_score']
        overall_class = self.get_score_class(overall_score)
        
        gyro_score = self.report['details']['gyroscope']['score']
        gyro_class = self.get_score_class(gyro_score)
        
        acc_score = self.report['details']['accelerometer']['score']
        acc_class = self.get_score_class(acc_score)
        
        gyro_sub_html = self.generate_sub_score_html('gyroscope', self.report['details']['gyroscope'].get('analysis_details', {}))
        acc_sub_html = self.generate_sub_score_html('accelerometer', self.report['details']['accelerometer'].get('analysis_details', {}))
        
        html = u"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>IMU 标定评估报告 - {sensor_name}</title>
    <link rel="stylesheet" href="https://cdnjs.cloudflare.com/ajax/libs/octicons/8.5.0/build.css">
    <style>
        :root {{
            --primary: #2c3e50;
            --secondary: #95a5a6;
            --bg-body: #f3f4f6;
            --bg-card: #ffffff;
            --text-main: #1f2937;
            --text-light: #6b7280;

            --success: #10b981;
            --primary-blue: #3b82f6;
            --warning: #f59e0b;
            --danger: #ef4444;
            --secondary-score: #8b5cf6;
            
            --shadow-sm: 0 1px 2px 0 rgba(0, 0, 0, 0.05);
            --shadow-md: 0 4px 6px -1px rgba(0, 0, 0, 0.1), 0 2px 4px -1px rgba(0, 0, 0, 0.06);
            --shadow-lg: 0 10px 15px -3px rgba(0, 0, 0, 0.1), 0 4px 6px -2px rgba(0, 0, 0, 0.05);
            
            --radius-md: 0.5rem;
            --radius-lg: 0.5rem;
        }}
        
        body {{
            font-family: 'Inter', -apple-system, BlinkMacSystemFont, "Segoe UI", Helvetica, Arial, sans-serif;
            background-color: var(--bg-body);
            color: var(--text-main);
            margin: 0;
            padding: 20px;
            line-height: 1.6;
        }}
        
        .container {{
            max-width: 1200px;
            margin: 0 auto;
        }}
        
        .header-banner {{
            background: linear-gradient(120deg, #1e293b 0%, #334155 100%);
            color: white;
            border-radius: var(--radius-lg);
            padding: 2rem 3rem;
            box-shadow: var(--shadow-lg);
            display: flex;
            justify-content: space-between;
            align-items: center;
            margin-bottom: 2rem;
            position: relative;
            overflow: hidden;
        }}
        
        .header-banner::after {{
            content: "";
            position: absolute;
            top: -50%;
            right: -10%;
            width: 400px;
            height: 400px;
            background: rgba(255,255,255,0.05);
            border-radius: 50%;
        }}
        
        .header-info h1 {{
            margin: 0;
            font-size: 1.8rem;
            font-weight: 700;
        }}
        
        .header-info .meta {{
            margin-top: 0.5rem;
            opacity: 0.8;
            font-size: 0.9rem;
            display: flex;
            gap: 1.5rem;
        }}
        
        .header-info .subtitle {{
            font-size: 16px;
            color: var(--color-text-secondary);
            margin-bottom: 4px;
        }}
        
        .score-ring-container {{
            position: relative;
            width: 140px;
            height: 140px;
            background: rgba(255,255,255,0.1);
            border-radius: 50%;
            display: flex;
            align-items: center;
            justify-content: center;
            backdrop-filter: blur(5px);
        }}
        
        .score-ring {{
            width: 120px;
            height: 120px;
            border-radius: 50%;
            background: conic-gradient(var(--score-color) var(--score-pct), rgba(255,255,255,0.2) 0deg);
            display: flex;
            align-items: center;
            justify-content: center;
            position: relative;
        }}
        
        .score-ring::before {{
            content: "";
            position: absolute;
            width: 84px;
            height: 84px;
            background: #1e293b;
            border-radius: 50%;
        }}
        
        .score-text {{
            position: relative;
            z-index: 2;
            font-size: 2.0rem;
            font-weight: 800;
        }}

        .card {{
            background: var(--bg-card);
            border-radius: var(--radius-lg);
            box-shadow: var(--shadow-md);
            padding: 2rem;
            margin-bottom: 2rem;
            border: 1px solid rgba(0,0,0,0.02);
        }}
        
        .card-header {{
            display: flex;
            align-items: center;
            gap: 0.8rem;
            margin-bottom: 1.5rem;
            padding-bottom: 1rem;
            border-bottom: 2px solid #f1f5f9;
        }}
        
        .card-header h2 {{
            margin: 0;
            font-size: 1.25rem;
            color: var(--primary);
        }}

        .summary-content {{
            font-size: 1.05rem;
            color: var(--text-main);
            background: #f8fafc;
            padding: 1.5rem;
            border-left: 4px solid var(--score-color);
            border-radius: 0 var(--radius-md) var(--radius-md) 0;
        }}

        .sensor-grid {{
            display: grid;
            grid-template-columns: repeat(auto-fit, minmax(500px, 1fr));
            gap: 2rem;
        }}
        
        .sensor-card {{
            background: white;
            border-radius: var(--radius-lg);
            border: 1px solid #e2e8f0;
            overflow: hidden;
            transition: transform 0.2s ease, box-shadow 0.2s ease;
        }}
        
        .sensor-card:hover {{
            transform: translateY(-4px);
            box-shadow: var(--shadow-lg);
        }}
        
        .sensor-header {{
            padding: 1.5rem;
            background: #f8fafc;
            border-bottom: 1px solid #e2e8f0;
            display: flex;
            justify-content: space-between;
            align-items: center;
        }}
        
        .sensor-title {{
            font-weight: 700;
            font-size: 1.1rem;
            color: var(--primary);
            display: flex;
            align-items: center;
            gap: 0.5rem;
        }}
        
        .badge {{
            padding: 0.25rem 0.75rem;
            border-radius: 999px;
            font-size: 0.85rem;
            font-weight: 600;
            color: white;
        }}

        .sensor-body {{
            padding: 1.5rem;
        }}
        
        .sub-score-container {{
            display: grid;
            grid-template-columns: 1fr 1fr;
            gap: 1rem;
            margin-bottom: 1.5rem;
        }}
        
        .sub-score-card {{
            background: #f8fafc;
            padding: 1rem;
            border-radius: var(--radius-md);
            text-align: center;
        }}
        
        .sub-score-value {{
            font-size: 1.5rem;
            font-weight: 700;
            margin: 0.5rem 0;
        }}
        
        .sub-score-label {{
            font-size: 0.8rem;
            color: var(--text-light);
            text-transform: uppercase;
            letter-spacing: 0.05em;
        }}
        
        .axis-scores {{
            margin-top: 1rem;
            text-align: left;
        }}
        
        .axis-item {{
            display: flex;
            align-items: center;
            gap: 0.5rem;
            margin-bottom: 6px;
        }}
        
        .axis-name {{
            font-size: 0.75rem;
            font-weight: 600;
            width: 20px;
            color: var(--text-light);
        }}
        
        .axis-bar-bg {{
            flex: 1;
            height: 6px;
            background: #e2e8f0;
            border-radius: 3px;
            overflow: hidden;
        }}
        
        .axis-bar-fill {{
            height: 100%;
            border-radius: 3px;
        }}

        .criteria-grid {{
            display: grid;
            grid-template-columns: repeat(auto-fit, minmax(300px, 1fr));
            gap: 1.5rem;
        }}
        
        .criteria-column {{
            background: #f8fafc;
            padding: 1.5rem;
            border-radius: var(--radius-md);
        }}
        
        .criteria-title {{
            font-size: 1rem;
            font-weight: 600;
            margin: 0 0 1rem 0;
            color: var(--primary);
            border-bottom: 2px solid #e2e8f0;
            padding-bottom: 0.5rem;
        }}
        
        .criteria-list {{
            list-style: none;
            padding: 0;
            margin: 0;
            font-size: 0.9rem;
        }}
        
        .criteria-list li {{
            margin-bottom: 0.8rem;
            display: flex;
            align-items: center;
            gap: 0.8rem;
        }}

        .info-list {{
            list-style: none;
            padding: 0;
            margin: 0;
        }}
        
        .info-list li {{
            padding: 0.8rem;
            border-bottom: 1px solid #f1f5f9;
            display: flex;
            align-items: flex-start;
            gap: 0.8rem;
            font-size: 0.95rem;
        }}
        
        .info-list li:last-child {{
            border-bottom: none;
        }}

        .bg-success {{ background-color: var(--success); }}
        .bg-primary {{ background-color: var(--primary-blue); }}
        .bg-warning {{ background-color: var(--warning); }}
        .bg-secondary {{ background-color: var(--secondary-score); }}
        .bg-danger {{ background-color: var(--danger); }}
        
        .text-success {{ color: var(--success); }}
        .text-primary {{ color: var(--primary-blue); }}
        .text-warning {{ color: var(--warning); }}
        .text-secondary {{ color: var(--secondary-score); }}
        .text-danger {{ color: var(--danger); }}

        .footer {{
            text-align: center;
            margin-top: 3rem;
            color: var(--text-light);
            font-size: 0.85rem;
            padding-top: 2rem;
            border-top: 1px solid #e2e8f0;
        }}
        
        @media print {{
            body {{ background: white; }}
            .card, .sensor-card, .header-banner {{ box-shadow: none; border: 1px solid #ccc; }}
        }}
        
        @media (max-width: 768px) {{
            .sensor-grid {{ grid-template-columns: 1fr; }}
            .header-banner {{ flex-direction: column; text-align: center; gap: 1.5rem; }}
            .header-info .meta {{ justify-content: center; }}
        }}
    </style>
    
    <style>
        .score-overall {{ --score-color: {overall_color_hex}; --score-pct: {overall_score}%; }}
        .summary-box {{ --score-color: {overall_color_hex}; }}
    </style>
</head>
<body>
    <div class="container">
        
        <div class="header-banner">
            <div class="header-info">
                <h1>IMU 标定评估报告</h1>
                    <div class="subtitle"> 传感器： {sensor_name}</div>
                    <div class="subtitle"> 评估时间： {timestamp}</div>
            </div>
            
            <div class="score-ring-container score-overall">
                <div class="score-ring">
                    <div class="score-text">{overall_score}</div>
                </div>
            </div>
        </div>
        
        <!-- 总体评价 -->
        <div class="card summary-box">
            <div class="card-header" style="border-bottom:none; margin-bottom:0.5rem;">
                <span class="octicon octicon-graph" style="font-size: 1.2rem; color: var(--primary);"></span>
                <h2>总体评估</h2>
            </div>
            <div class="summary-content">
                {summary}
            </div>
        </div>
        
        <!-- 传感器详情 -->
        <div class="sensor-grid">
            
            <!-- 陀螺仪卡片 -->
            <div class="sensor-card">
                <div class="sensor-header">
                    <div class="sensor-title">
                        <span class="octicon octicon-pulse"></span>
                        陀螺仪 (Gyroscope)
                    </div>
                    <div class="badge bg-{gyro_class}">{gyro_score} 分</div>
                </div>
                
                <div class="sensor-body">
                    <!-- 子评分 -->
                    {gyro_sub_html}
                    
                    <!-- 问题列表 -->
                    <div style="margin-top: 1.5rem;">
                        <h4 style="margin:0 0 0.5rem 0; font-size:0.9rem; color:var(--text-light); text-transform:uppercase;">发现问题</h4>
                        <ul class="info-list">
""".format(
    sensor_name=self.report['sensor_name'],
    timestamp=self.report['timestamp'],
    overall_score=self.report['overall_score'],
    overall_color_hex=self.color_map(overall_class),
    summary=self.report['summary'],
    gyro_class=gyro_class,
    gyro_score=gyro_score,
    gyro_sub_html=gyro_sub_html
)

        # 陀螺仪问题
        if self.report['details']['gyroscope']['issues']:
            for issue in self.report['details']['gyroscope']['issues']:
                html += u'<li><span class="octicon octicon-x text-danger"></span> {}</li>'.format(issue)
        else:
            html += u'<li><span class="octicon octicon-check text-success"></span> 未发现明显问题</li>'
            
        html += u"""
                        </ul>
                    </div>
                    
                    <!-- 建议列表 -->
                    <div style="margin-top: 1.5rem;">
                        <h4 style="margin:0 0 0.5rem 0; font-size:0.9rem; color:var(--text-light); text-transform:uppercase;">改进建议</h4>
                        <ul class="info-list">
"""
        if self.report['details']['gyroscope']['recommendations']:
            for rec in self.report['details']['gyroscope']['recommendations']:
                html += u'<li><span class="octicon octicon-light-bulb text-warning"></span> {}</li>'.format(rec)
        else:
            html += u'<li><span class="octicon octicon-dash text-secondary"></span> 暂无建议</li>'

        html += u"""
                        </ul>
                    </div>
                </div>
            </div>
            
            <!-- 加速度计卡片 -->
            <div class="sensor-card">
                <div class="sensor-header">
                    <div class="sensor-title">
                        <span class="octicon octicon-dashboard"></span>
                        加速度计 (Accelerometer)
                    </div>
                    <div class="badge bg-{acc_class}">{acc_score} 分</div>
                </div>
                
                <div class="sensor-body">
                    <!-- 子评分 -->
                    {acc_sub_html}
                    
                    <!-- 问题列表 -->
                    <div style="margin-top: 1.5rem;">
                        <h4 style="margin:0 0 0.5rem 0; font-size:0.9rem; color:var(--text-light); text-transform:uppercase;">发现问题</h4>
                        <ul class="info-list">
""".format(
    acc_class=acc_class,
    acc_score=acc_score,
    acc_sub_html=acc_sub_html
)

        # 加速度计问题
        if self.report['details']['accelerometer']['issues']:
            for issue in self.report['details']['accelerometer']['issues']:
                html += u'<li><span class="octicon octicon-x text-danger"></span> {}</li>'.format(issue)
        else:
            html += u'<li><span class="octicon octicon-check text-success"></span> 未发现明显问题</li>'

        html += u"""
                        </ul>
                    </div>
                    
                    <!-- 建议列表 -->
                    <div style="margin-top: 1.5rem;">
                        <h4 style="margin:0 0 0.5rem 0; font-size:0.9rem; color:var(--text-light); text-transform:uppercase;">改进建议</h4>
                        <ul class="info-list">
"""
        if self.report['details']['accelerometer']['recommendations']:
            for rec in self.report['details']['accelerometer']['recommendations']:
                html += u'<li><span class="octicon octicon-light-bulb text-warning"></span> {}</li>'.format(rec)
        else:
            html += u'<li><span class="octicon octicon-dash text-secondary"></span> 暂无建议</li>'

        html += u"""
                        </ul>
                    </div>
                </div>
            </div>
        </div> <!-- end grid -->
        
        <!-- 评估标准 -->
        <div class="card" style="margin-top: 2rem;">
            <div class="card-header">
                <span class="octicon octicon-info" style="font-size: 1.2rem; color: var(--primary);"></span>
                <h2>评估标准说明</h2>
            </div>
            
            <div class="criteria-grid">
                <!-- 评分等级 -->
                <div class="criteria-column">
                    <h4 class="criteria-title">评分等级</h4>
                    <ul class="criteria-list">
                        <li><span class="badge bg-success">90-100</span> <span class="text-success" style="font-weight:600;">优秀</span></li>
                        <li><span class="badge bg-primary">80-89</span> <span class="text-primary" style="font-weight:600;">良好</span></li>
                        <li><span class="badge bg-warning">70-79</span> <span class="text-warning" style="font-weight:600;">中等</span></li>
                        <li><span class="badge bg-secondary">60-69</span> <span class="text-secondary" style="font-weight:600;">及格</span></li>
                        <li><span class="badge bg-danger">0-59</span> <span class="text-danger" style="font-weight:600;">不及格</span></li>
                    </ul>
                </div>
                
                <!-- 权重分配 -->
                <div class="criteria-column">
                    <h4 class="criteria-title">权重分配</h4>
                    <ul class="criteria-list">
                        <li>
                            <div style="flex:1;">
                                <div style="display:flex; justify-content:space-between; margin-bottom:4px;">
                                    <span>Allan 方差分析</span>
                                    <span style="font-weight:bold;">80%</span>
                                </div>
                                <div style="height:6px; background:#e2e8f0; border-radius:3px; overflow:hidden;">
                                    <div style="width:80%; height:100%; background:var(--primary-blue);"></div>
                                </div>
                                <div style="font-size:0.8rem; color:var(--text-light); margin-top:4px;">评估噪声特性与长期稳定性</div>
                            </div>
                        </li>
                        <li>
                            <div style="flex:1;">
                                <div style="display:flex; justify-content:space-between; margin-bottom:4px;">
                                    <span>散点矩阵分析</span>
                                    <span style="font-weight:bold;">20%</span>
                                </div>
                                <div style="height:6px; background:#e2e8f0; border-radius:3px; overflow:hidden;">
                                    <div style="width:20%; height:100%; background:var(--secondary-score);"></div>
                                </div>
                                <div style="font-size:0.8rem; color:var(--text-light); margin-top:4px;">评估数据对称性与系统误差</div>
                            </div>
                        </li>
                    </ul>
                </div>
                
                <!-- 分析原理 -->
                <div class="criteria-column">
                    <h4 class="criteria-title">分析原理</h4>
                    <ul class="criteria-list">
                        <li>
                            <span class="octicon octicon-graph" style="color:var(--primary);"></span>
                            <div>
                                <strong>平滑度检测</strong>
                                <div style="font-size:0.8rem; color:var(--text-light);">检测 Allan 方差曲线是否存在异常抖动</div>
                            </div>
                        </li>
                        <li>
                            <span class="octicon octicon-mirror" style="color:var(--primary);"></span>
                            <div>
                                <strong>对称性检测</strong>
                                <div style="font-size:0.8rem; color:var(--text-light);">检测原始数据在各平面分布是否均匀</div>
                            </div>
                        </li>
                        <li>
                            <span class="octicon octicon-pulse" style="color:var(--primary);"></span>
                            <div>
                                <strong>离群值检测</strong>
                                <div style="font-size:0.8rem; color:var(--text-light);">识别传感器数据中的异常跳变点</div>
                            </div>
                        </li>
                    </ul>
                </div>
            </div>
        </div>
        
        <!-- 底部 -->
        <div class="footer">
            <p>分析文件数: {files_count} | 生成时间: {timestamp}</p>
            <p>&copy; 2026 <a href="https://www.yuhesen.com/" target="_blank">YUHESEN</a> | Powered by OS-mate Navigation Stack</p>
        </div>
        
    </div>
</body>
</html>
""".format(
    files_count=self.report['files_found'],
    timestamp=datetime.now().strftime('%Y-%m-%d %H:%M')
)
        return html.encode('utf-8')

    def generate_txt_report(self):
        """生成纯文本格式评估报告"""
        
        width = 72
        line_sep = u"=" * width
        sub_sep = u"-" * width
        
        lines = []
        lines.append(line_sep)
        lines.append(u"                          IMU 标定评估报告")
        lines.append(line_sep)
        lines.append(u"")
        lines.append(u"  传感器   : {0}".format(self.report['sensor_name']))
        lines.append(u"  评估时间 : {0}".format(self.report['timestamp']))
        lines.append(u"")
        lines.append(sub_sep)
        lines.append(u"  1. 总体评估")
        lines.append(sub_sep)
        lines.append(u"  综合得分 : {0} / 100".format(self.report['overall_score']))
        lines.append(u"  总体评语 :")
        
        # 自动换行处理评语
        summary_unicode = safe_unicode(self.report['summary'])
        summary_lines = textwrap.wrap(summary_unicode, width=60)
        
        for line in summary_lines:
            lines.append(u"    {0}".format(safe_unicode(line)))
        lines.append(u"")
        
        # 详细分析部分
        lines.append(sub_sep)
        lines.append(u"  2. 详细分析")
        lines.append(sub_sep)
        
        def format_sensor_block(title, data):
            block = []
            block.append(u"  [{0}]".format(title))
            block.append(u"    得分 : {0} / 100".format(data['score']))
            block.append(u"    > Allan 方差分析 : {0:.1f}".format(data['allan_score']))
            block.append(u"    > 散点矩阵分析   : {0:.1f}".format(data['scatter_score']))
            block.append(u"")
            
            block.append(u"    [!] 发现问题:")
            if data['issues']:
                for issue in data['issues']:
                    block.append(u"      - {0}".format(issue))
            else:
                block.append(u"      - 未发现明显问题")
            block.append(u"")
            
            block.append(u"    [i] 改进建议:")
            if data['recommendations']:
                for rec in data['recommendations']:
                    block.append(u"      - {0}".format(rec))
            else:
                block.append(u"      - 暂无特殊建议")
            block.append(u"")
            return block

        # 陀螺仪
        lines.extend(format_sensor_block(u"陀螺仪", self.report['details']['gyroscope']))
        lines.append(u"  " + u". " * 30)
        lines.append(u"")
        # 加速度计
        lines.extend(format_sensor_block(u"加速度计", self.report['details']['accelerometer']))
        
        # 附录
        lines.append(sub_sep)
        lines.append(u"  3. 附录")
        lines.append(sub_sep)
        lines.append(u"  分析文件总数: {0}".format(self.report['files_found']))
        lines.append(u"  评估标准说明: ")
        lines.append(u"    - 评分等级:")
        lines.append(u"       * 优秀 (90-100): 传感器性能卓越，适合高精度应用")
        lines.append(u"       * 良好 (80-89) : 性能良好，满足大多数应用需求")
        lines.append(u"       * 中等 (70-79) : 性能一般，建议检查长期稳定性")
        lines.append(u"       * 及格 (60-69) : 性能基本可用，但存在明显问题")
        lines.append(u"       * 不及格 (0-59): 性能不理想，建议重新标定")
        lines.append(u"    - 权重分配:")
        lines.append(u"       * Allan 方差分析 (权重: 80%)")
        lines.append(u"       * 散点矩阵分析   (权重: 20%)")
        lines.append(line_sep)
        
        return u"\n".join(lines).encode('utf-8')

    def color_map(self, class_name):
        """将 bootstrap 类名映射回十六进制颜色，用于 CSS 变量"""
        if class_name == 'success': return '#10b981'
        if class_name == 'primary': return '#3b82f6'
        if class_name == 'warning': return '#f59e0b'
        if class_name == 'danger': return '#ef4444'
        return '#8b5cf6' # secondary

    def evaluate(self):
        """执行完整评估"""
        print(u"[-] 开始 IMU 标定质量评估...")
        print(u"[-] 加载分析数据...")
        
        # 检查数据可用性
        if not self.allan_analysis and not self.scatter_analysis:
            print(u"[!] 警告: 未找到分析数据文件，请先运行绘图程序")
        
        # 分析陀螺仪
        print(u"[-] 分析陀螺仪标定结果...")
        gyro_score, gyr_allan_score, gyr_scatter_score, gyro_issues, gyro_recs, gyro_details = self.analyze_gyroscope()
        
        self.report['details']['gyroscope']['score'] = gyro_score
        self.report['details']['gyroscope']['allan_score'] = gyr_allan_score
        self.report['details']['gyroscope']['scatter_score'] = gyr_scatter_score
        self.report['details']['gyroscope']['issues'] = [safe_encode(issue) for issue in gyro_issues]
        self.report['details']['gyroscope']['recommendations'] = [safe_encode(rec) for rec in gyro_recs]
        self.report['details']['gyroscope']['analysis_details'] = gyro_details
        
        # 分析加速度计
        print(u"[-] 分析加速度计标定结果...")
        acc_score, acc_allan_score, acc_scatter_score, acc_issues, acc_recs, acc_details = self.analyze_accelerometer()
        
        self.report['details']['accelerometer']['score'] = acc_score
        self.report['details']['accelerometer']['allan_score'] = acc_allan_score
        self.report['details']['accelerometer']['scatter_score'] = acc_scatter_score
        self.report['details']['accelerometer']['issues'] = [safe_encode(issue) for issue in acc_issues]
        self.report['details']['accelerometer']['recommendations'] = [safe_encode(rec) for rec in acc_recs]
        self.report['details']['accelerometer']['analysis_details'] = acc_details
        
        # 计算综合得分（陀螺仪和加速度计各占 50%）
        overall_score = int((gyro_score + acc_score) / 2)
        self.report['overall_score'] = overall_score
        
        # 生成总体总结
        if overall_score >= 90:
            summary = u"✅ 标定结果优秀！所有指标均表现良好，适合高精度应用。"
        elif overall_score >= 80:
            summary = u"✅ 标定结果良好，满足大多数应用需求，可考虑进行小幅优化。"
        elif overall_score >= 70:
            summary = u"⚠️ 标定结果中等，建议检查长期稳定性和数据一致性。"
        elif overall_score >= 60:
            summary = u"⚠️ 标定结果基本可用，但存在明显问题，建议重新标定或优化。"
        else:
            summary = u"❌ 标定结果不理想，可能存在严重问题，建议重新进行标定。"
        
        self.report['summary'] = safe_encode(summary)
        
        # 生成报告
        print(u"[-] 生成评估报告...")
        
        makedirs(self.output_path)
        
        # 1. 生成 HTML 报告
        html_report = self.generate_html_report()
        html_report_path = os.path.join(self.output_path, 'imu_calibration_report.html')
        with open(html_report_path, 'w') as f:
            f.write(html_report)
        
        # 2. 生成 JSON 报告
        json_report_path = os.path.join(self.output_path, 'imu_calibration_report.json')
        with open(json_report_path, 'w') as f:
            json.dump(self.report, f, indent=2, ensure_ascii=False)
            
        # 3. 生成 TXT 报告
        txt_report = self.generate_txt_report()
        txt_report_path = os.path.join(self.output_path, 'imu_calibration_report.txt')
        with open(txt_report_path, 'w') as f:
            f.write(txt_report)
        
        print(u"[✔] 评估完成！")
        print(u"[+] HTML 格式评估报告: {0}".format(html_report_path))
        print(u"[+] TXT  格式评估报告: {0}".format(txt_report_path))
        print(u"[+] JSON 格式评估报告: {0}".format(json_report_path))
        
        return self.report

def main():
    """主函数"""
    import sys
    reload(sys)
    sys.setdefaultencoding('utf-8')
    
    parser = argparse.ArgumentParser(
        description='IMU 标定质量评估',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog='''
使用说明:
1. 首先运行绘图程序并启用分析功能:
   python draw_allan.py
   python draw_scatter.py

2. 然后运行本程序生成评估报告:
   python generate_report.py

示例用法:
  %(prog)s                                   # 使用默认参数
  %(prog)s -a /path/to/allan -s /path/to/scatter -o /path/to/output
  %(prog)s -a ./allan_results -s ./scatter_results -o ./report -n MY_IMU
        '''
    )
    
    parser.add_argument('-a', '--allan', default=DEFAULT_ALLAN_PATH,
                       help='Allan 方差图目录路径 (默认: %(default)s)')
    parser.add_argument('-s', '--scatter', default=DEFAULT_SCATTER_PATH,
                       help='散点矩阵图目录路径 (默认: %(default)s)')
    parser.add_argument('-o', '--output', default=DEFAULT_OUTPUT_PATH,
                       help='输出报告目录路径 (默认: %(default)s)')
    parser.add_argument('-n', '--name', default=DEFAULT_SENSOR_NAME,
                       help='传感器名称 (默认: %(default)s)')
    
    args = parser.parse_args()
    
    if not os.path.exists(args.allan):
        print(u"错误: Allan 方差图目录不存在: {0}".format(args.allan))
        sys.exit(1)
    
    if not os.path.exists(args.scatter):
        print(u"错误: 散点矩阵图目录不存在: {0}".format(args.scatter))
        sys.exit(1)
    
    print(u"====== IMU 标定质量评估 ======")
    print(u"传感器名称: {0}".format(args.name))
    print(u"Allan 方差图目录: {0}".format(args.allan))
    print(u"散点矩阵图目录: {0}".format(args.scatter))
    print(u"输出报告目录: {0}".format(args.output))
    print(u"-" * 50)
    
    evaluator = IMUEvaluator(args.name, args.allan, args.scatter, args.output)
    report = evaluator.evaluate()
    
    print(u"\n" + "=" * 50)
    print(u"评估结果摘要:")
    print(u"=" * 50)
    print(u"综合得分: {0} / 100".format(report['overall_score']))
    print(u"陀螺仪得分: {0} / 100".format(report['details']['gyroscope']['score']))
    print(u"加速度计得分: {0} / 100".format(report['details']['accelerometer']['score']))
    print(u"\n总体评估: {0}".format(report['summary']))
    print(u"=" * 50)

if __name__ == "__main__":
    main()