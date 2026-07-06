#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import argparse

def parse_error_code(error_code):
    """解析错误码并返回触发的错误标志"""
    error_flags = {
        0: "bms_flag_fb_single_ov (单体过压)",
        1: "bms_flag_fb_single_uv (单体欠压)",
        2: "bms_flag_fb_ov (总电压过压)",
        3: "bms_flag_fb_uv (总电压欠压)",
        4: "bms_flag_fb_charge_ot (充电过温)",
        5: "bms_flag_fb_charge_ut (充电欠温)",
        6: "bms_flag_fb_discharge_ot (放电过温)",
        7: "bms_flag_fb_discharge_ut (放电欠温)",
        8: "bms_flag_fb_charge_oc (充电过流)",
        9: "bms_flag_fb_discharge_oc (放电过流)",
        10: "bms_flag_fb_short (短路)",
        11: "bms_flag_fb_ic_error (IC错误)",
        12: "bms_flag_fb_lock_mos (MOS锁定)"
    }
    
    triggered = []
    for bit, flag_name in error_flags.items():
        if error_code & (1 << bit):
            triggered.append(flag_name)
    
    return triggered


def parse_error_code_hex(error_code_hex):
    """支持十六进制字符串输入"""
    try:
        if error_code_hex.startswith('0x') or error_code_hex.startswith('0X'):
            error_code = int(error_code_hex, 16)
        else:
            error_code = int(error_code_hex)
        return parse_error_code(error_code)
    except ValueError:
        return None


def print_error_summary(error_code):
    """打印错误码解析结果"""
    triggered = parse_error_code(error_code)
    
    if not triggered:
        print("✓ 没有触发任何错误标志，BMS状态正常")
    else:
        print(f"✗ 错误码: {error_code} (0x{error_code:04X})")
        print(f"  触发了 {len(triggered)} 个错误标志:")
        for flag in triggered:
            print(f"    - {flag}")
    print()


def interactive_mode():
    """交互模式"""
    print("=" * 55)
    print("        BMS错误码解析工具 (Python3版本)")
    print("=" * 55)
    print("输入一个整数错误码，程序将解析触发了哪些错误标志")
    print("输入 'q' 退出程序")
    print("输入 'h' 或 'help' 查看错误位对照表")
    print("-" * 55)
    
    while True:
        user_input = input("\n请输入错误码(十进制或十六进制): ").strip()
        
        if user_input.lower() == 'q':
            print("退出程序")
            break
        
        if user_input.lower() in ['h', 'help']:
            print_help()
            continue
        
        try:
            # 解析输入（支持十进制和十六进制）
            if user_input.startswith('0x') or user_input.startswith('0X'):
                error_code = int(user_input, 16)
            else:
                error_code = int(user_input)
            
            print_error_summary(error_code)
            
        except ValueError:
            print("✗ 输入无效，请输入一个有效的整数或十六进制数(如 255 或 0xFF)")


def print_help():
    """打印错误位对照表"""
    print("\n" + "=" * 55)
    print("错误位对照表 (bit位 -> 错误标志)")
    print("=" * 55)
    
    error_flags = {
        0: "single_ov (单体过压)",
        1: "single_uv (单体欠压)",
        2: "ov (总电压过压)",
        3: "uv (总电压欠压)",
        4: "charge_ot (充电过温)",
        5: "charge_ut (充电欠温)",
        6: "discharge_ot (放电过温)",
        7: "discharge_ut (放电欠温)",
        8: "charge_oc (充电过流)",
        9: "discharge_oc (放电过流)",
        10: "short (短路)",
        11: "ic_error (IC错误)",
        12: "lock_mos (MOS锁定)"
    }
    
    for bit, name in error_flags.items():
        print(f"  bit{bit:2d} (0x{(1 << bit):04X}): {name}")
    print("=" * 55)


def single_parse_mode(error_input):
    """单次解析模式（命令行参数）"""
    try:
        if error_input.startswith('0x') or error_input.startswith('0X'):
            error_code = int(error_input, 16)
        else:
            error_code = int(error_input)
        
        triggered = parse_error_code(error_code)
        
        if not triggered:
            print(f"错误码 {error_code} (0x{error_code:04X}) -> 无错误")
        else:
            print(f"错误码 {error_code} (0x{error_code:04X}) 触发了: {', '.join(triggered)}")
            
    except ValueError:
        print(f"无效输入: {error_input}")


def main():
    parser = argparse.ArgumentParser(
        description="BMS错误码解析工具 - 将整数错误码解析为具体的电池故障类型",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
使用示例:
  %(prog)s                    # 进入交互模式
  %(prog)s 0x83              # 解析十六进制错误码 0x83
  %(prog)s 131               # 解析十进制错误码 131
  %(prog)s --help            # 显示帮助信息
        """
    )
    
    parser.add_argument(
        'error_code', 
        nargs='?', 
        help='错误码（十进制如 131 或十六进制如 0x83）'
    )
    parser.add_argument(
        '-s', '--summary',
        action='store_true',
        help='仅显示简要信息（用于脚本调用）'
    )
    
    args = parser.parse_args()
    
    if args.error_code:
        # 单次解析模式
        single_parse_mode(args.error_code)
    else:
        # 交互模式
        try:
            interactive_mode()
        except KeyboardInterrupt:
            print("\n\n程序被中断，退出")
            sys.exit(0)


if __name__ == "__main__":
    main()