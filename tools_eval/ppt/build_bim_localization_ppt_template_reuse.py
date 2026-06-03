#!/usr/bin/env python3
"""Build BIM localization slides by reusing the user's PPTX template."""

from __future__ import annotations

from pathlib import Path

from pptx import Presentation
from pptx.dml.color import RGBColor
from pptx.enum.shapes import MSO_SHAPE
from pptx.enum.text import PP_ALIGN
from pptx.util import Inches, Pt


ROOT = Path("/home/zyj/bim_ws")
TEMPLATE = ROOT / "C0_C7_single_slide_zh.pptx"
PKG = ROOT / "outputs123/ppt_agent_package_running2"
ASSETS = PKG / "assets"
OUT = PKG / "bim_lidar_localization_analysis_5slides_template_reuse.pptx"

BLUE = RGBColor(33, 86, 158)
GREEN = RGBColor(31, 139, 76)
RED = RGBColor(197, 69, 54)
DARK = RGBColor(30, 36, 45)
MUTED = RGBColor(88, 98, 110)
LINE = RGBColor(218, 224, 232)
PANEL = RGBColor(247, 249, 252)


def delete_slide(prs: Presentation, index: int) -> None:
    slide_id_list = prs.slides._sldIdLst  # noqa: SLF001
    slide_id = slide_id_list[index]
    rel_id = slide_id.rId
    prs.part.drop_rel(rel_id)
    slide_id_list.remove(slide_id)


def clear_slide(slide) -> None:
    for shape in list(slide.shapes):
        shape._element.getparent().remove(shape._element)  # noqa: SLF001


def add_text(slide, x, y, w, h, text, size=12, bold=False, color=DARK, align=None):
    box = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    tf = box.text_frame
    tf.clear()
    tf.margin_left = Inches(0.02)
    tf.margin_right = Inches(0.02)
    tf.margin_top = Inches(0.01)
    tf.margin_bottom = Inches(0.01)
    p = tf.paragraphs[0]
    if align is not None:
        p.alignment = align
    run = p.add_run()
    run.text = text
    run.font.name = "Microsoft YaHei"
    run.font.size = Pt(size)
    run.font.bold = bold
    run.font.color.rgb = color
    return box


def add_header(slide, title, subtitle, page):
    add_text(slide, 0.5, 0.02, 7.5, 0.15, "基于 BIM 的定位 · BIM-BASED LOCALIZATION", 7, True, BLUE)
    add_text(slide, 0.5, 0.30, 11.35, 0.50, title, 21, True, DARK)
    add_text(slide, 0.5, 0.86, 12.25, 0.40, subtitle, 10.5, False, MUTED)
    line = slide.shapes.add_shape(MSO_SHAPE.RECTANGLE, Inches(0.5), Inches(1.33), Inches(12.32), Inches(0.015))
    line.fill.solid()
    line.fill.fore_color.rgb = LINE
    line.line.color.rgb = LINE
    add_text(slide, 12.43, 7.18, 0.6, 0.22, f"{page} / 5", 8, False, MUTED, PP_ALIGN.RIGHT)


def add_arrow(slide, x, y, w, h, color=RGBColor(130, 142, 156)):
    shp = slide.shapes.add_shape(MSO_SHAPE.RIGHT_ARROW, Inches(x), Inches(y), Inches(w), Inches(h))
    shp.fill.solid()
    shp.fill.fore_color.rgb = color
    shp.line.color.rgb = color
    return shp


def add_footer(slide, text):
    add_text(slide, 0.5, 7.22, 11.65, 0.20, text, 7.4, False, MUTED)


def add_pic(slide, filename, x, y, w=None, h=None):
    path = ASSETS / filename
    if w is not None and h is not None:
        return slide.shapes.add_picture(str(path), Inches(x), Inches(y), width=Inches(w), height=Inches(h))
    if w is not None:
        return slide.shapes.add_picture(str(path), Inches(x), Inches(y), width=Inches(w))
    if h is not None:
        return slide.shapes.add_picture(str(path), Inches(x), Inches(y), height=Inches(h))
    return slide.shapes.add_picture(str(path), Inches(x), Inches(y))


def card(slide, x, y, w, h, title, body, color=BLUE):
    shp = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(x), Inches(y), Inches(w), Inches(h))
    shp.fill.solid()
    shp.fill.fore_color.rgb = RGBColor(255, 255, 255)
    shp.line.color.rgb = RGBColor(212, 220, 229)
    add_text(slide, x + 0.16, y + 0.13, w - 0.32, 0.25, title, 10.5, True, color)
    add_text(slide, x + 0.16, y + 0.44, w - 0.32, h - 0.52, body, 8.4, False, DARK)
    return shp


def metric(slide, x, y, w, h, value, label, note, color=BLUE):
    shp = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(x), Inches(y), Inches(w), Inches(h))
    shp.fill.solid()
    shp.fill.fore_color.rgb = RGBColor(255, 255, 255)
    shp.line.color.rgb = RGBColor(212, 220, 229)
    add_text(slide, x + 0.14, y + 0.13, w - 0.28, 0.30, value, 18, True, color, PP_ALIGN.CENTER)
    add_text(slide, x + 0.14, y + 0.52, w - 0.28, 0.20, label, 8.5, True, DARK, PP_ALIGN.CENTER)
    add_text(slide, x + 0.14, y + 0.75, w - 0.28, h - 0.82, note, 7.0, False, MUTED, PP_ALIGN.CENTER)


def bullet(slide, x, y, w, h, items, size=10.0):
    box = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    tf = box.text_frame
    tf.clear()
    tf.word_wrap = True
    for i, item in enumerate(items):
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        p.text = item
        p.font.name = "Microsoft YaHei"
        p.font.size = Pt(size)
        p.font.color.rgb = DARK
        p.space_after = Pt(4)
    return box


def table(slide, x, y, w, h, headers, rows, col_widths, font_size=7.4):
    shape = slide.shapes.add_table(len(rows) + 1, len(headers), Inches(x), Inches(y), Inches(w), Inches(h))
    tbl = shape.table
    for idx, col_w in enumerate(col_widths):
        tbl.columns[idx].width = Inches(col_w)
    for c, header in enumerate(headers):
        cell = tbl.cell(0, c)
        cell.text = header
        cell.fill.solid()
        cell.fill.fore_color.rgb = RGBColor(230, 237, 247)
        for p in cell.text_frame.paragraphs:
            p.font.name = "Microsoft YaHei"
            p.font.bold = True
            p.font.size = Pt(font_size)
            p.font.color.rgb = DARK
            p.alignment = PP_ALIGN.CENTER
    for r, row in enumerate(rows, 1):
        for c, value in enumerate(row):
            cell = tbl.cell(r, c)
            cell.text = value
            cell.fill.solid()
            cell.fill.fore_color.rgb = RGBColor(255, 255, 255) if r % 2 else PANEL
            for p in cell.text_frame.paragraphs:
                p.font.name = "Microsoft YaHei"
                p.font.size = Pt(font_size)
                p.font.color.rgb = DARK
                p.alignment = PP_ALIGN.LEFT if c == 0 else PP_ALIGN.CENTER
    return shape


def slide1(slide):
    clear_slide(slide)
    # Reuse the cover layout positions from the original template.
    add_text(slide, 1.1, 1.62, 8.0, 0.35, "阶段实验汇报", 16, True, RGBColor(210, 230, 245))
    add_text(slide, 1.1, 2.04, 11.0, 0.85, "BIM × LiDAR 室内定位", 30, True, RGBColor(255, 255, 255))
    add_text(slide, 1.1, 2.90, 11.0, 0.55, "技术路线与结果分析", 22, True, RGBColor(235, 246, 255))
    add_text(
        slide,
        1.1,
        3.86,
        8.9,
        0.62,
        "BIM 几何先验 · 点到墙线 ICP · IMU 辅助跟踪 · BIM 一致性验证",
        13,
        False,
        RGBColor(205, 224, 238),
    )
    add_pic(slide, "trajectory_three_way_comparison.png", 7.15, 1.35, w=5.2, h=3.45)
    metric(slide, 1.1, 5.12, 2.35, 0.92, "854 / 854", "M3 成功帧", "running2 全序列", GREEN)
    metric(slide, 3.7, 5.12, 2.35, 0.92, "20.53 m", "M3 path", "BIM 自检 pass", GREEN)
    metric(slide, 6.3, 5.12, 2.35, 0.92, "13.72 m", "FAST-LIO path", "平滑伪参考，非 GT", BLUE)
    metric(slide, 8.9, 5.12, 2.55, 0.92, "30.96 m", "Huan Yin 复现", "红色轨迹，BIM fail", RED)
    add_text(slide, 0.6, 7.05, 8.0, 0.35, "BIM 定位 · running2 · 方法分析", 9, False, RGBColor(205, 224, 238))
    add_text(slide, 10.13, 7.05, 2.6, 0.35, "2026 · 05 · 15", 9, False, RGBColor(205, 224, 238), PP_ALIGN.RIGHT)


def slide2(slide):
    clear_slide(slide)
    add_header(slide, "任务与总体技术路线", "本工作不是纯 SLAM / odometry，而是在给定 BIM 先验地图上输出可验证的 map_bim → base_link 位姿。", 2)
    add_text(slide, 0.72, 1.56, 7.2, 0.30, "三段式技术路线", 13, True, DARK)
    card(
        slide,
        0.72,
        2.02,
        1.95,
        2.02,
        "① BIM 几何先验",
        "IFC / BIM 离线解析\n生成墙线、占据栅格、距离场\nL_map / G_occ / G_dist / R_map",
        BLUE,
    )
    add_arrow(slide, 2.84, 2.72, 0.46, 0.52)
    card(
        slide,
        3.48,
        2.02,
        1.95,
        2.02,
        "② LiDAR-to-BIM 跟踪",
        "点云预处理\n点到墙线 ICP\nIMU yaw deskew + 弱运动先验",
        GREEN,
    )
    add_arrow(slide, 5.60, 2.72, 0.46, 0.52)
    card(
        slide,
        6.24,
        2.02,
        1.95,
        2.02,
        "③ BIM 质量验证",
        "residual / inlier\nfree-space consistency\n轨迹 clearance 自检",
        RED,
    )
    shape = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(1.10), Inches(4.75), Inches(7.1), Inches(0.62))
    shape.fill.solid()
    shape.fill.fore_color.rgb = RGBColor(246, 248, 250)
    shape.line.color.rgb = RGBColor(210, 218, 226)
    add_text(slide, 1.25, 4.91, 6.82, 0.25, "输出：BIM 坐标系下的连续位姿 + 定位质量 + 模型一致性证据", 10, True, DARK, PP_ALIGN.CENTER)
    card(slide, 8.55, 1.63, 3.82, 1.13, "输入", "as-designed BIM / IFC\n在线 3D LiDAR 点云\nIMU yaw 信息", BLUE)
    card(slide, 8.55, 3.05, 3.82, 1.13, "输出", "map_bim → base_link 位姿\n每帧定位质量\nBIM 一致性状态", GREEN)
    card(slide, 8.55, 4.47, 3.82, 1.35, "分析价值", "为后续 as-designed / as-built 差异检测提供 BIM-frame pose 和观测可信度信号。", RED)
    add_footer(slide, "技术路线：BIM 几何先验 → LiDAR-to-BIM 跟踪 → BIM 一致性质量验证。")


def slide3(slide):
    clear_slide(slide)
    add_header(slide, "BIM 先验地图 + 点到墙线 ICP", "在线定位使用轻量 BIM 几何结构，而不是直接依赖完整语义点云。", 3)
    add_pic(slide, "map_lmap_over_occ.png", 0.58, 1.55, w=5.45, h=4.25)
    add_pic(slide, "map_distance_field.png", 6.25, 1.55, w=2.75, h=2.15)
    card(slide, 9.22, 1.55, 3.1, 0.92, "L_map", "87 段 BIM 墙线\n作为 scan-to-wall ICP 对应源", BLUE)
    card(slide, 9.22, 2.64, 3.1, 0.92, "G_occ / G_dist", "占据栅格 + 距离场\n用于自由空间与 clearance 检查", GREEN)
    card(slide, 6.25, 3.88, 6.07, 1.22, "定位残差", "LiDAR 点投影到 map_bim 后，与最近 BIM 墙线建立点到线残差；优化 SE(2) 位姿。", BLUE)
    bullet(
        slide,
        6.35,
        5.45,
        5.8,
        0.85,
        [
            "点云预处理：base_link 高度过滤、半径裁剪、体素降采样。",
            "当前 M3 不加载 M_sem 主定位；语义点云仅用于复现对比与分析。",
        ],
        9.5,
    )
    add_footer(slide, "核心设计：用稳定、轻量的 BIM 墙线约束实现实时定位。")


def slide4(slide):
    clear_slide(slide)
    add_header(slide, "IMU 辅助跟踪 + BIM 质量验证", "M3 的稳定性来自运动连续性约束和 BIM 合法性检查，而不是只降低 residual。", 4)
    add_pic(slide, "ours_m3_residual_quality.png", 0.58, 1.52, w=6.15, h=2.63)
    add_pic(slide, "ours_m3_status_timeline.png", 0.58, 4.25, w=6.15, h=1.43)
    table(
        slide,
        7.0,
        1.58,
        5.25,
        1.33,
        ["版本", "path", "residual", "inlier"],
        [
            ["冻结基线", "28.96 m", "0.087", "0.939"],
            ["IMU deskew", "25.03 m", "0.080", "0.955"],
            ["IMU + prior", "20.53 m", "0.080", "0.954"],
        ],
        [1.45, 1.25, 1.25, 1.25],
        7.4,
    )
    card(slide, 7.0, 3.28, 2.48, 1.16, "IMU yaw", "yaw-only deskew\nIMU yaw prediction\n减少运动畸变", BLUE)
    card(slide, 9.75, 3.28, 2.48, 1.16, "弱运动先验", "约束帧间连续性\n抑制局部来回振荡", GREEN)
    card(slide, 7.0, 4.76, 5.23, 1.02, "BIM quality", "inlier / residual / covariance + free-space consistency + trajectory self-check。低 residual 不等于正确定位。", RED)
    add_footer(slide, "优化观察：residual 变化不大，但 path 从 28.96 m 降到 20.53 m，说明运动约束主要减少局部抖动。")


def slide5(slide):
    clear_slide(slide)
    add_header(slide, "对比设置与 running2 结果分析", "FAST-LIO 是平滑伪参考；红色轨迹是 Huan Yin et al. semantic_wall_column 复现/适配结果。", 5)
    add_pic(slide, "trajectory_three_way_comparison.png", 0.58, 1.50, w=6.05, h=4.02)
    table(
        slide,
        6.92,
        1.55,
        5.78,
        1.70,
        ["方法", "path", "residual", "FAST mean/p95", "BIM"],
        [
            ["FAST-LIO", "13.72", "n/a", "reference", "n/a"],
            ["Ours / M3", "20.53", "0.080", "0.397 / 0.936", "pass"],
            ["Huan Yin 复现", "30.96", "0.055", "5.666 / 6.809", "fail"],
        ],
        [1.35, 0.85, 0.88, 1.58, 0.72],
        7.1,
    )
    card(slide, 6.92, 3.55, 5.78, 0.82, "FAST-LIO", "轨迹更平滑，但不在 BIM 坐标系中验证自由空间，也不能直接判断模型—观测一致性。", BLUE)
    card(slide, 6.92, 4.52, 5.78, 0.82, "Huan Yin et al. 复现", "局部 residual 更低，但 path 更长、FAST-LIO 对齐误差更大，最差版本 BIM 自检失败。", RED)
    card(slide, 6.92, 5.49, 5.78, 0.82, "Ours / M3", "提供 BIM-frame pose 与一致性验证；相对 FAST-LIO 仍有局部 jitter，但不是 6.8 m 全局漂移。", GREEN)
    add_footer(slide, "分析重点：本实验关注 BIM 约束定位与观测可信度，不把 FAST-LIO 当 GT，也不把 ICP residual 当唯一质量指标。")


def main() -> None:
    prs = Presentation(str(TEMPLATE))
    prs.core_properties.title = "BIM × LiDAR 室内定位：技术路线与结果分析"
    prs.core_properties.subject = "BIM-constrained LiDAR localization analysis"
    prs.core_properties.author = "zyj"
    while len(prs.slides) > 5:
        delete_slide(prs, len(prs.slides) - 1)
    slide_funcs = [slide1, slide2, slide3, slide4, slide5]
    for slide, func in zip(prs.slides, slide_funcs):
        func(slide)
    prs.save(OUT)
    print(OUT)


if __name__ == "__main__":
    main()
