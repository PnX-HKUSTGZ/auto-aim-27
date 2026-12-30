#!/usr/bin/env python3
"""微调 R_camera2gimbal，输出行优先 YAML 矩阵，无第三方依赖。

例：绕云台轴 yaw +1 度、pitch -0.5 度、roll 0 度：
  python3 tools/adjust_rotation_matrix.py \
    --matrix 1 0 0 0 1 0 0 0 1 --ypr 1 -0.5 0

所有角度单位为度，正方向遵循右手定则，不代表电控反馈的符号。
gimbal 约定（默认）：yaw 绕 Z，pitch 绕 X，roll 绕 Y。
zyx 约定：yaw 绕 Z，pitch 绕 Y，roll 绕 X。
增量矩阵按 ΔR = R_yaw · R_pitch · R_roll 构造，作用于列向量。
--frame gimbal：R_new = ΔR · R_old，增量轴属于输出云台系。
--frame camera：R_new = R_old · ΔR，增量轴属于输入相机系。
这里的轴是所选坐标系的 X/Y/Z；选择 camera 不会自动重映射 YPR 轴。
脚本仅输出结果，不修改配置文件或平移外参。
"""

import argparse
import math


def multiply(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3))
             for j in range(3)] for i in range(3)]


def axis_rotation(axis, degrees):
    angle = math.radians(degrees)
    c, s = math.cos(angle), math.sin(angle)
    if axis == "x":
        return [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]
    if axis == "y":
        return [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]
    if axis == "z":
        return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
    raise ValueError(f"未知旋转轴：{axis}")


def validate_rotation(matrix):
    if not all(math.isfinite(v) for row in matrix for v in row):
        raise ValueError("矩阵元素必须是有限数值")
    transpose = [list(row) for row in zip(*matrix)]
    gram = multiply(transpose, matrix)
    error = max(abs(gram[i][j] - float(i == j)) for i in range(3) for j in range(3))
    a, b, c = matrix
    determinant = (a[0] * (b[1] * c[2] - b[2] * c[1])
                   - a[1] * (b[0] * c[2] - b[2] * c[0])
                   + a[2] * (b[0] * c[1] - b[1] * c[0]))
    if error > 1e-5 or abs(determinant - 1.0) > 1e-5:
        raise ValueError(
            f"输入不是有效旋转矩阵：正交误差={error:.6g}，det={determinant:.6g}；"
            "请使用完整精度的行优先矩阵")


def adjust_rotation(matrix, ypr, frame="gimbal", convention="gimbal"):
    validate_rotation(matrix)
    if not all(math.isfinite(v) for v in ypr):
        raise ValueError("微调角必须是有限数值")
    if convention not in ("gimbal", "zyx") or frame not in ("gimbal", "camera"):
        raise ValueError("未知坐标系或 YPR 约定")
    axes = "zxy" if convention == "gimbal" else "zyx"
    rotations = [axis_rotation(axis, angle) for axis, angle in zip(axes, ypr)]
    delta = multiply(multiply(rotations[0], rotations[1]), rotations[2])
    return multiply(delta, matrix) if frame == "gimbal" else multiply(matrix, delta)


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--matrix", type=float, nargs=9, required=True,
                        help="原始旋转矩阵，按行输入 9 个数，以空格分隔")
    parser.add_argument("--ypr", type=float, nargs=3, required=True,
                        metavar=("YAW", "PITCH", "ROLL"), help="YPR 微调角，单位度")
    parser.add_argument("--frame", choices=("gimbal", "camera"), default="gimbal",
                        help="微调所用坐标系，默认 gimbal（左乘）")
    parser.add_argument("--convention", choices=("gimbal", "zyx"), default="gimbal",
                        help="YPR 对应轴：gimbal 为 Z/X/Y；zyx 为 Z/Y/X")
    args = parser.parse_args()
    matrix = [args.matrix[i:i + 3] for i in range(0, 9, 3)]
    try:
        result = adjust_rotation(matrix, args.ypr, args.frame, args.convention)
    except ValueError as error:
        parser.error(str(error))
    axes = "Z/X/Y" if args.convention == "gimbal" else "Z/Y/X"
    print(f"# YPR(deg)={args.ypr}, axes={axes}, frame={args.frame}, right-hand positive")
    for row in result:
        print("# [" + ", ".join(f"{value:.17g}" for value in row) + "]")
    print("R_camera2gimbal: [" + ", ".join(f"{v:.17g}" for row in result for v in row) + "]")


if __name__ == "__main__":
    main()
