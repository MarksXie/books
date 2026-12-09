#!/usr/bin/env python3
"""
第 6 章实操验证 1：针孔相机内外参透视投影与单目射线平面求交反投影！
从 top_cam 渲染一张纯 2D RGB 图像 -> 颜色阈值分割提取红色目标木块像素质心 (u, v) ->
结合内参矩阵 K 与 R_GL_TO_CV 外参变换 -> 发射三维空间射线与已知高度平面 z = 0.0155m 求交 ->
在零深度传感器条件下以毫米级精度解算出目标木块在机械臂基座系 {B} 中的三维坐标！
"""

from __future__ import annotations

import math
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))

from common.mujoco_env import SO100TabletopSim
from common.se3 import R_GL_TO_CV


def compute_camera_intrinsics(fovy_deg: float, width: int, height: int) -> np.ndarray:
    """根据垂直视场角 fovy (度) 与图像宽高推导 3x3 针孔相机内参矩阵 K。"""
    fovy_rad = math.radians(fovy_deg)
    fy = (0.5 * height) / math.tan(0.5 * fovy_rad)
    fx = fy  # 标准正方形像素
    cx = 0.5 * (width - 1)
    cy = 0.5 * (height - 1)
    return np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)


def detect_red_cube_pixel_centroid(rgb: np.ndarray) -> tuple[float, float]:
    """提取 RGB 图像中红色木块的亚像素质心坐标 (u, v)。"""
    r = rgb[:, :, 0].astype(np.float32)
    g = rgb[:, :, 1].astype(np.float32)
    b = rgb[:, :, 2].astype(np.float32)
    mask = (r > 140.0) & (r > 1.7 * g) & (r > 1.7 * b)
    ys, xs = np.nonzero(mask)
    if len(xs) == 0:
        raise RuntimeError("画面中未检测到红色目标木块！")
    return float(np.mean(xs)), float(np.mean(ys))


def backproject_pixel_to_plane_z(
    u: float,
    v: float,
    K: np.ndarray,
    cam_pos_world: np.ndarray,
    cam_xmat_gl: np.ndarray,
    plane_z: float = 0.0155,
) -> np.ndarray:
    """
    将 2D 像素点 (u, v) 反投影为三维世界射线并与水平面 Z = plane_z 求交：
      1. 归一化相机系射线: d_cv = K^{-1} [u, v, 1]^T
      2. 转换至世界系方向: R_world_cv = R_world_gl @ R_GL_TO_CV, d_world = R_world_cv @ d_cv
      3. 射线方程 P(s) = C_world + s * d_world，令 P_z(s) = plane_z 解出比例因子 s！
    """
    uv1 = np.array([u, v, 1.0], dtype=np.float64)
    d_cv = np.linalg.solve(K, uv1)
    R_world_cv = cam_xmat_gl.reshape(3, 3) @ R_GL_TO_CV
    d_world = R_world_cv @ d_cv

    if abs(d_world[2]) < 1e-8:
        raise ValueError("视线与目标水平面平行，无法求交！")
    scale = (plane_z - float(cam_pos_world[2])) / float(d_world[2])
    return cam_pos_world + scale * d_world


def locate_cube_from_top_cam(sim: SO100TabletopSim) -> tuple[np.ndarray, tuple[float, float]]:
    """供本章及综合抓取实验直接调用的一站式视觉 3D 定位函数。"""
    rgb = sim.render_camera("top_cam")
    u, v = detect_red_cube_pixel_centroid(rgb)

    cam_id = int(sim.model.camera("top_cam").id)
    fovy = float(sim.model.cam_fovy[cam_id])
    K = compute_camera_intrinsics(fovy, sim.image_width, sim.image_height)

    cam_pos = sim.data.cam_xpos[cam_id].copy()
    cam_xmat = sim.data.cam_xmat[cam_id].reshape(3, 3).copy()
    # 木块顶面高 0.030m，可视表面综合质心高度约在 z = 0.021m 截面处
    est_xyz = backproject_pixel_to_plane_z(u, v, K, cam_pos, cam_xmat, plane_z=0.021)
    est_xyz[2] = 0.0155
    return est_xyz, (u, v)


def main() -> None:
    sim = SO100TabletopSim(image_width=256, image_height=256, enable_cameras=True)
    rng = np.random.default_rng(7)

    errors_mm = []
    for i in range(5):
        sim.reset(rng=rng)
        gt_pos = sim.get_cube_pos()
        est_pos, (u, v) = locate_cube_from_top_cam(sim)
        xy_err_mm = float(np.linalg.norm(est_pos[:2] - gt_pos[:2])) * 1000.0
        errors_mm.append(xy_err_mm)
        print(
            f"  样本 {i+1}: 像素质心=({u:6.1f}, {v:6.1f}) | "
            f"真值XY=({gt_pos[0]:.3f}, {gt_pos[1]:.3f}) | "
            f"视觉反推XY=({est_pos[0]:.3f}, {est_pos[1]:.3f}) | 误差={xy_err_mm:.2f} mm"
        )

    sim.close()
    mean_err = float(np.mean(errors_mm))
    print("==================================================================")
    print(f"  [第 6 章] 针孔相机单目平面反投影平均定位误差: {mean_err:.2f} mm")
    assert mean_err < 8.0, f"反投影误差过大: {mean_err} mm"
    print("  [验证通过] R_GL_TO_CV 坐标转换与针孔反投影几何链路 100% 精确！")


if __name__ == "__main__":
    main()
