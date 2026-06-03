#!/usr/bin/env python3
"""Build a 5-slide BIM localization analysis deck."""

from __future__ import annotations

from pathlib import Path

from pptx import Presentation
from pptx.dml.color import RGBColor
from pptx.enum.shapes import MSO_SHAPE
from pptx.enum.text import PP_ALIGN, MSO_ANCHOR
from pptx.util import Inches, Pt


ROOT = Path("/home/zyj/bim_ws")
PKG = ROOT / "outputs123/ppt_agent_package_running2"
ASSETS = PKG / "assets"
OUT = ROOT / "outputs123/ppt_agent_package_running2/bim_lidar_localization_analysis_5slides.pptx"

BLUE = RGBColor(33, 86, 158)
GREEN = RGBColor(31, 139, 76)
RED = RGBColor(197, 69, 54)
DARK = RGBColor(28, 34, 42)
MUTED = RGBColor(92, 101, 112)
LIGHT = RGBColor(244, 247, 250)
LINE = RGBColor(214, 221, 229)


def add_textbox(slide, x, y, w, h, text, size=18, bold=False, color=DARK, align=None):
    box = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    frame = box.text_frame
    frame.clear()
    frame.margin_left = Inches(0.05)
    frame.margin_right = Inches(0.05)
    frame.margin_top = Inches(0.02)
    frame.margin_bottom = Inches(0.02)
    p = frame.paragraphs[0]
    if align is not None:
        p.alignment = align
    run = p.add_run()
    run.text = text
    run.font.name = "Microsoft YaHei"
    run.font.size = Pt(size)
    run.font.bold = bold
    run.font.color.rgb = color
    return box


def add_title(slide, title, subtitle=None, section="BIM × LiDAR LOCALIZATION"):
    add_textbox(slide, 0.55, 0.23, 2.9, 0.24, section, size=8, bold=True, color=BLUE)
    add_textbox(slide, 0.55, 0.46, 8.4, 0.46, title, size=24, bold=True, color=DARK)
    if subtitle:
        add_textbox(slide, 0.58, 0.94, 8.9, 0.34, subtitle, size=11, color=MUTED)
    slide.shapes.add_shape(MSO_SHAPE.RECTANGLE, Inches(0.55), Inches(1.26), Inches(11.7), Inches(0.01)).fill.solid()
    slide.shapes[-1].fill.fore_color.rgb = LINE
    slide.shapes[-1].line.color.rgb = LINE


def add_bullet_list(slide, x, y, w, h, items, size=13, color=DARK):
    box = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    tf = box.text_frame
    tf.clear()
    tf.word_wrap = True
    for idx, item in enumerate(items):
        p = tf.paragraphs[0] if idx == 0 else tf.add_paragraph()
        p.text = item
        p.level = 0
        p.font.name = "Microsoft YaHei"
        p.font.size = Pt(size)
        p.font.color.rgb = color
        p.space_after = Pt(7)
    return box


def add_card(slide, x, y, w, h, title, body, color=BLUE):
    shape = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(x), Inches(y), Inches(w), Inches(h))
    shape.fill.solid()
    shape.fill.fore_color.rgb = RGBColor(250, 252, 254)
    shape.line.color.rgb = RGBColor(210, 218, 226)
    add_textbox(slide, x + 0.18, y + 0.16, w - 0.36, 0.28, title, size=12, bold=True, color=color)
    add_textbox(slide, x + 0.18, y + 0.52, w - 0.36, h - 0.62, body, size=10.5, color=DARK)
    return shape


def add_metric(slide, x, y, w, h, label, value, note, color=BLUE):
    shape = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(x), Inches(y), Inches(w), Inches(h))
    shape.fill.solid()
    shape.fill.fore_color.rgb = RGBColor(255, 255, 255)
    shape.line.color.rgb = RGBColor(212, 219, 227)
    add_textbox(slide, x + 0.12, y + 0.12, w - 0.24, 0.24, label, size=9, bold=True, color=MUTED)
    add_textbox(slide, x + 0.12, y + 0.42, w - 0.24, 0.42, value, size=20, bold=True, color=color)
    add_textbox(slide, x + 0.12, y + 0.88, w - 0.24, h - 0.96, note, size=8.5, color=MUTED)


def add_image(slide, path, x, y, w=None, h=None):
    if w is not None and h is not None:
        return slide.shapes.add_picture(str(path), Inches(x), Inches(y), width=Inches(w), height=Inches(h))
    if w is not None:
        return slide.shapes.add_picture(str(path), Inches(x), Inches(y), width=Inches(w))
    if h is not None:
        return slide.shapes.add_picture(str(path), Inches(x), Inches(y), height=Inches(h))
    return slide.shapes.add_picture(str(path), Inches(x), Inches(y))


def add_table(slide, x, y, w, h, headers, rows, col_widths=None, font_size=8.5):
    table_shape = slide.shapes.add_table(len(rows) + 1, len(headers), Inches(x), Inches(y), Inches(w), Inches(h))
    table = table_shape.table
    if col_widths:
        for idx, cw in enumerate(col_widths):
            table.columns[idx].width = Inches(cw)
    for c, header in enumerate(headers):
        cell = table.cell(0, c)
        cell.text = header
        cell.fill.solid()
        cell.fill.fore_color.rgb = RGBColor(231, 238, 247)
        for p in cell.text_frame.paragraphs:
            p.font.name = "Microsoft YaHei"
            p.font.size = Pt(font_size)
            p.font.bold = True
            p.font.color.rgb = DARK
    for r, row in enumerate(rows, 1):
        for c, value in enumerate(row):
            cell = table.cell(r, c)
            cell.text = value
            cell.fill.solid()
            cell.fill.fore_color.rgb = RGBColor(255, 255, 255) if r % 2 else RGBColor(248, 250, 252)
            for p in cell.text_frame.paragraphs:
                p.font.name = "Microsoft YaHei"
                p.font.size = Pt(font_size)
                p.font.color.rgb = DARK
                p.alignment = PP_ALIGN.CENTER if c > 0 else PP_ALIGN.LEFT
    return table_shape


def set_bg(slide):
    bg = slide.background.fill
    bg.solid()
    bg.fore_color.rgb = RGBColor(255, 255, 255)


def main() -> None:
    prs = Presentation()
    prs.slide_width = Inches(13.333)
    prs.slide_height = Inches(7.5)
    blank = prs.slide_layouts[6]

    # Slide 1
    s = prs.slides.add_slide(blank)
    set_bg(s)
    add_textbox(s, 0.65, 0.55, 8.0, 0.35, "BIM × LiDAR 室内定位分析", size=16, bold=True, color=BLUE)
    add_textbox(s, 0.62, 1.05, 8.3, 0.8, "基于 BIM 几何先验的\nLiDAR 定位与一致性验证", size=31, bold=True, color=DARK)
    add_textbox(
        s,
        0.68,
        2.18,
        7.4,
        0.55,
        "running2 序列 · Ours / M3 · FAST-LIO pseudo-reference · Huan Yin et al. 语义 ICP 复现对比",
        size=13,
        color=MUTED,
    )
    add_image(s, ASSETS / "trajectory_three_way_comparison.png", 7.25, 0.75, w=5.45, h=3.65)
    add_metric(s, 0.68, 4.45, 2.45, 1.1, "M3 成功帧", "854 / 854", "running2 全序列 tracking", GREEN)
    add_metric(s, 3.35, 4.45, 2.45, 1.1, "M3 path", "20.53 m", "BIM self-check pass", GREEN)
    add_metric(s, 6.02, 4.45, 2.45, 1.1, "FAST-LIO path", "13.72 m", "平滑里程计参考，不是 GT", BLUE)
    add_metric(s, 8.69, 4.45, 2.85, 1.1, "Huan Yin 复现", "30.96 m", "红色轨迹，BIM 自检 fail", RED)
    add_textbox(s, 0.68, 6.52, 10.5, 0.3, "分析目标：解释我们的 BIM 定位技术路线，并分析 residual、轨迹平滑性与 BIM 一致性之间的关系。", size=12, color=DARK)

    # Slide 2
    s = prs.slides.add_slide(blank)
    set_bg(s)
    add_title(s, "任务与总体框架", "目标不是纯 odometry，而是在 as-designed BIM 坐标系下输出可验证的连续位姿。")
    add_image(s, ASSETS / "method_three_part_pipeline.png", 0.78, 1.62, w=7.4, h=4.15)
    add_card(s, 8.55, 1.68, 3.8, 1.25, "Input", "BIM/IFC 模型\n3D LiDAR 点云\nIMU yaw 信息", BLUE)
    add_card(s, 8.55, 3.15, 3.8, 1.25, "Output", "map_bim → base_link\n每帧定位质量\nBIM free-space 一致性", GREEN)
    add_card(s, 8.55, 4.62, 3.8, 1.45, "Analysis Value", "为后续 as-designed / as-built 差异检测提供 BIM-frame pose 和观测可信度信号。", RED)

    # Slide 3
    s = prs.slides.add_slide(blank)
    set_bg(s)
    add_title(s, "BIM 先验地图 + Scan-to-Wall ICP", "用轻量 BIM 几何约束进入定位，而不是直接依赖完整语义点云。")
    add_image(s, ASSETS / "map_lmap_over_occ.png", 0.75, 1.55, w=5.4, h=4.2)
    add_image(s, ASSETS / "map_distance_field.png", 6.35, 1.55, w=2.75, h=2.15)
    add_card(s, 9.35, 1.55, 3.05, 1.0, "L_map", "87 段 BIM 墙线\nscan-to-wall-line ICP", BLUE)
    add_card(s, 9.35, 2.72, 3.05, 1.0, "G_occ / G_dist", "占据栅格 + 距离场\nfree-space 与 clearance 检查", GREEN)
    add_card(s, 6.35, 3.95, 6.05, 1.45, "核心残差", "LiDAR 点经 SE(2) 位姿投影到 map_bim 后，与最近 BIM 墙线建立点到线残差；优化得到当前帧 pose。", BLUE)
    add_bullet_list(
        s,
        0.85,
        5.95,
        11.4,
        0.6,
        ["预处理：base_link 高度过滤、半径裁剪、体素降采样；在线只加载轻量地图结构。"],
        size=11,
        color=MUTED,
    )

    # Slide 4
    s = prs.slides.add_slide(blank)
    set_bg(s)
    add_title(s, "IMU 辅助跟踪 + BIM 质量验证", "路径抖动不是靠降低 residual 解决，而是需要运动连续性与 BIM 合法性约束。")
    add_image(s, ASSETS / "ours_m3_residual_quality.png", 0.72, 1.45, w=6.1, h=2.65)
    add_image(s, ASSETS / "ours_m3_status_timeline.png", 0.72, 4.2, w=6.1, h=1.45)
    add_table(
        s,
        7.15,
        1.55,
        5.25,
        1.35,
        ["variant", "path", "residual", "inlier"],
        [
            ["frozen", "28.96 m", "0.087", "0.939"],
            ["IMU deskew", "25.03 m", "0.080", "0.955"],
            ["IMU + prior", "20.53 m", "0.080", "0.954"],
        ],
        col_widths=[1.65, 1.15, 1.15, 1.15],
        font_size=8.2,
    )
    add_card(s, 7.15, 3.25, 2.45, 1.35, "IMU yaw", "yaw-only deskew\nprediction 初值\n降低运动畸变", BLUE)
    add_card(s, 9.95, 3.25, 2.45, 1.35, "motion prior", "弱运动先验\n抑制局部来回振荡\n不改变最终质量统计口径", GREEN)
    add_card(s, 7.15, 4.9, 5.25, 1.25, "BIM validation", "inlier / residual / covariance + free-space consistency + trajectory self-check。低 residual 不直接等于正确定位。", RED)

    # Slide 5
    s = prs.slides.add_slide(blank)
    set_bg(s)
    add_title(s, "对比设置与 running2 结果分析", "红色轨迹为 Huan Yin et al. semantic_wall_column 复现/适配结果，不是我们的方法。")
    add_image(s, ASSETS / "trajectory_three_way_comparison.png", 0.58, 1.42, w=6.0, h=4.0)
    add_table(
        s,
        6.9,
        1.48,
        5.9,
        1.75,
        ["method", "path", "residual", "FAST mean/p95", "BIM"],
        [
            ["FAST-LIO", "13.72", "n/a", "reference", "n/a"],
            ["Ours / M3", "20.53", "0.080", "0.397 / 0.936", "pass"],
            ["Huan Yin repr.", "30.96", "0.055", "5.666 / 6.809", "fail"],
        ],
        col_widths=[1.35, 0.95, 0.95, 1.65, 0.8],
        font_size=7.8,
    )
    add_card(s, 6.9, 3.55, 5.9, 0.92, "FAST-LIO", "轨迹更平滑，但不是 BIM 坐标系定位，也不提供 free-space / as-designed consistency。", BLUE)
    add_card(s, 6.9, 4.62, 5.9, 0.92, "Huan Yin et al. 复现", "局部 residual 更低，但 path 更长、FAST-LIO 对齐更差，且最差版本 BIM 自检失败。", RED)
    add_card(s, 6.9, 5.69, 5.9, 0.92, "Ours / M3", "提供 BIM-frame pose 与一致性验证；相对 FAST-LIO 仍存在局部 jitter，但不是 6.8 m 全局漂移。", GREEN)
    add_textbox(s, 0.75, 6.55, 10.5, 0.32, "分析点：本实验关注 BIM 约束定位与观测可信度，不把 FAST-LIO 当 GT，也不把 ICP residual 当唯一定位质量指标。", size=10.5, color=MUTED)

    OUT.parent.mkdir(parents=True, exist_ok=True)
    prs.save(OUT)
    print(OUT)


if __name__ == "__main__":
    main()
