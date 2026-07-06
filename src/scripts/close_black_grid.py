#! /usr/bin/env python3
import numpy as np
import yaml
import os
from scipy import ndimage
import time
import sys

PGM_FREE = 254
PGM_OCC = 0
PGM_UNK = 205

def trim(s):
    return s.strip()

def dir_of(path):
    return os.path.dirname(path) if os.path.dirname(path) else "."

def stem_of(path):
    return os.path.splitext(os.path.basename(path))[0]

class MapMeta:
    def __init__(self):
        self.resolution = 0.05
        self.origin_x = 0.0
        self.origin_y = 0.0

def loadYAML_meta_only(yaml_file):
    meta = MapMeta()
    try:
        with open(yaml_file, 'r') as in_file:
            data = yaml.safe_load(in_file)
            meta.resolution = data.get('resolution', meta.resolution)
            origin = data.get('origin', [meta.origin_x, meta.origin_y])
            meta.origin_x = origin[0]
            meta.origin_y = origin[1]
    except Exception as e:
        print(f"无法打开YAML: {yaml_file}\n错误: {e}")
        return None
    return meta

def readPGM(pgm):
    with open(pgm, 'rb') as f:

        magic = f.readline().strip()
        if magic not in [b'P5', b'P6']:
            print("仅支持 P5/P6 PGM 格式")
            return None, None, None
        
        def skip_comments(f):
            line = f.readline().strip()
            while line.startswith(b'#'):
                line = f.readline().strip()
            return line
        
        line = skip_comments(f)
        width, height = map(int, line.split())
        
        line = skip_comments(f)
        maxval = int(line)
        assert maxval == 255, "仅支持 8 位 PGM 图像"

        img = np.fromfile(f, dtype=np.uint8).reshape((height, width))
        
        if magic == b'P6':
            img = np.dot(img[..., :3], [0.299, 0.587, 0.114]).astype(np.uint8)

    return img, width, height

def writePGM(pgm, img):
    height, width = img.shape
    with open(pgm, 'wb') as f:
        f.write(b'P5\n')
        f.write(f"{width} {height}\n".encode())
        f.write(b"255\n")
        img.tofile(f)

def makeSquareSE(k):
    return np.ones((k, k), dtype=bool)

def binaryDilate(m, se):
    return ndimage.binary_dilation(m, structure=se).astype(np.uint8)

def binaryErode(m, se):
    return ndimage.binary_erosion(m, structure=se).astype(np.uint8)

def binaryOpen(m, se):
    return ndimage.binary_opening(m, structure=se).astype(np.uint8)

def binaryClose(m, se):
    return ndimage.binary_closing(m, structure=se).astype(np.uint8)

def keepLargeCCs(m, min_area):
    labeled, num_labels = ndimage.label(m)
    sizes = ndimage.sum(m, labeled, range(1, num_labels + 1))
    mask_sizes = sizes >= min_area
    remove_labels = np.where(~mask_sizes)[0] + 1
    for label in remove_labels:
        m[labeled == label] = 0
    return m

def ensureNotTouchFrame(m):
    H, W = m.shape
    touches_frame = (np.any(m[0, :]) or np.any(m[-1, :]) or 
                     np.any(m[:, 0]) or np.any(m[:, -1]))
    if touches_frame:
        se = makeSquareSE(3)
        return binaryErode(m, se)
    return m

def drawAllClosedBoundaries(freeMask, original_black_mask, border_thickness=1):
    H, W = freeMask.shape
    imgOut = np.full((H, W), PGM_UNK, dtype=np.uint8)
    
    imgOut[freeMask == 1] = PGM_FREE

    if border_thickness == 1:
        se = makeSquareSE(3)
        dilated = binaryDilate(freeMask, se)
    else:
        se = makeSquareSE(border_thickness * 2 + 1)
        dilated = binaryDilate(freeMask, se)
    
    boundary_mask = (dilated.astype(bool) & ~freeMask.astype(bool))

    boundary_mask = boundary_mask & ~original_black_mask
    imgOut[boundary_mask] = PGM_OCC
    
    imgOut[original_black_mask] = PGM_OCC
    
    return imgOut

def main():
    start_time = time.time()

    if len(sys.argv) < 3:
        print("用法: python script.py input_map.yaml output_base [--smooth_kernel K] [--min_cc_area A] [--ensure_inside 0|1] [--border_thickness B]")
        return
    
    in_yaml = sys.argv[1]
    out_base = sys.argv[2]
    smooth_kernel = 1
    min_cc_area = 1000
    ensure_inside = 1
    border_thickness = 2

    i = 3
    while i < len(sys.argv):
        if sys.argv[i] == '--smooth_kernel' and i + 1 < len(sys.argv):
            smooth_kernel = max(1, int(sys.argv[i+1]))
            if smooth_kernel % 2 == 0:
                smooth_kernel += 1
            i += 2
        elif sys.argv[i] == '--min_cc_area' and i + 1 < len(sys.argv):
            min_cc_area = max(0, int(sys.argv[i+1]))
            i += 2
        elif sys.argv[i] == '--ensure_inside' and i + 1 < len(sys.argv):
            ensure_inside = int(sys.argv[i+1]) > 0
            i += 2
        elif sys.argv[i] == '--border_thickness' and i + 1 < len(sys.argv):
            border_thickness = int(sys.argv[i+1])
            i += 2
        else:
            print(f"未知参数: {sys.argv[i]}")
            return

    meta = loadYAML_meta_only(in_yaml)
    if not meta:
        return

    stem = stem_of(in_yaml)
    pgm_in = os.path.join(dir_of(in_yaml), f"{stem}.pgm")
    img, W, H = readPGM(pgm_in)
    if img is None:
        return

    original_black_mask = (img <= 10).astype(bool)
    
    print(f"原始地图中检测到 {np.sum(original_black_mask)} 个黑色栅格，这些栅格将被保护")

    freeMask = (img >= 250).astype(np.uint8)

    if min_cc_area > 0:
        freeMask = keepLargeCCs(freeMask, min_cc_area)

    if ensure_inside:
        freeMask = ensureNotTouchFrame(freeMask)

    if smooth_kernel > 1:
        se = makeSquareSE(smooth_kernel)
        freeMask = binaryClose(freeMask, se)
        freeMask = binaryOpen(freeMask, se)
    
    freeMask[original_black_mask] = 0

    outImg = drawAllClosedBoundaries(freeMask, original_black_mask, border_thickness)

    out_pgm = f"{out_base}.pgm"
    writePGM(out_pgm, outImg)

    out_yaml = f"{out_base}.yaml"
    with open(out_yaml, 'w') as oy:
        oy.write(f"image: {out_pgm}\n")
        oy.write(f"resolution: {meta.resolution}\n")
        oy.write(f"origin: [{meta.origin_x}, {meta.origin_y}, 0.0]\n")
        oy.write("negate: 0\n")
        oy.write("occupied_thresh: 0.65\n")
        oy.write("free_thresh: 0.196\n")

    end_time = time.time()
    elapsed_time = end_time - start_time
    print(f"完成")
    print(f"输入: {pgm_in} , {in_yaml}")
    print(f"输出: {out_pgm} , {out_yaml}")
    print(f"程序运行时间：{elapsed_time:.3f} 秒")

if __name__ == "__main__":
    main()