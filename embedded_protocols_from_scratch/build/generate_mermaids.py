#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
离线将全书 6 幅 Mermaid 流程图/状态机渲染为与全书配色统一的出版级白底高清 JPG
保存路径：assets/images/mermaid/mermaid_{ch}_{idx:02d}.jpg
"""

import sys
import tempfile
from pathlib import Path

BUILD_DIR = Path(__file__).resolve().parent
ROOT = BUILD_DIR.parent
MERMAID_DIR = ROOT / "assets" / "images" / "mermaid"

sys.path.insert(0, str(BUILD_DIR))
from render_assets import rasterize_svg  # noqa: E402

FONT_CN = "Microsoft YaHei, PingFang SC, SimHei, sans-serif"
FONT_MONO = "Consolas, Courier New, monospace"

NAVY = "#0F2744"
BLUE = "#1E3A5F"
BLUE_LT = "#EFF6FF"
TEAL = "#0D9488"
TEAL_LT = "#F0FDFA"
AMBER = "#D97706"
AMBER_LT = "#FFFBEB"
RED = "#DC2626"
RED_LT = "#FEF2F2"
SLATE = "#64748B"
SLATE_LT = "#F8FAFC"
BORDER = "#CBD5E1"
TEXT = "#1E293B"
GREEN = "#16A34A"
GREEN_LT = "#F0FDF4"
PURPLE = "#7C3AED"
PURPLE_LT = "#F5F3FF"


def wrap(w: int, h: int, body: str) -> str:
    return f'''<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}">
  <defs>
    <marker id="arr" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6.5" markerHeight="6.5" orient="auto-start-reverse">
      <path d="M 0 1 L 10 5 L 0 9 z" fill="{BLUE}"/>
    </marker>
    <marker id="arr-teal" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6.5" markerHeight="6.5" orient="auto-start-reverse">
      <path d="M 0 1 L 10 5 L 0 9 z" fill="{TEAL}"/>
    </marker>
    <marker id="arr-red" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6.5" markerHeight="6.5" orient="auto-start-reverse">
      <path d="M 0 1 L 10 5 L 0 9 z" fill="{RED}"/>
    </marker>
  </defs>
  <rect x="0" y="0" width="{w}" height="{h}" fill="#FFFFFF"/>
  <rect x="8" y="8" width="{w-16}" height="{h-16}" rx="12" fill="{SLATE_LT}" stroke="{BORDER}" stroke-width="1.5"/>
  {body}
</svg>'''


def box(x: int, y: int, w: int, h: int, title: str, sub: str = "", fill: str = BLUE_LT, stroke: str = BLUE, title_col: str = NAVY) -> str:
    if sub:
        return f'''
  <rect x="{x}" y="{y}" width="{w}" height="{h}" rx="10" fill="{fill}" stroke="{stroke}" stroke-width="2"/>
  <text x="{x+w/2}" y="{y+h/2-4}" text-anchor="middle" font-family="{FONT_CN}" font-size="14" font-weight="700" fill="{title_col}">{title}</text>
  <text x="{x+w/2}" y="{y+h/2+17}" text-anchor="middle" font-family="{FONT_CN}" font-size="12" fill="{SLATE}">{sub}</text>'''
    return f'''
  <rect x="{x}" y="{y}" width="{w}" height="{h}" rx="10" fill="{fill}" stroke="{stroke}" stroke-width="2"/>
  <text x="{x+w/2}" y="{y+h/2+5}" text-anchor="middle" font-family="{FONT_CN}" font-size="14" font-weight="700" fill="{title_col}">{title}</text>'''


def m_00_01() -> str:
    """序章：七段式阅读体验与学习地图"""
    w, h = 1320, 220
    body = f'<text x="32" y="38" font-family="{FONT_CN}" font-size="15" font-weight="700" fill="{NAVY}">本书每章统一采用“七段式”渐进学习闭环</text>'
    items = [
        ("1. 生活直觉类比", "零门槛秒懂本质", BLUE_LT, BLUE),
        ("2. 物理接线与电路", "推挽/开漏/差分", TEAL_LT, TEAL),
        ("3. 波形与帧结构", "SVG 逐位拆解", BLUE_LT, BLUE),
        ("4. 硬核原理进阶", "容差/电容/仲裁", AMBER_LT, AMBER),
        ("5. 手搓 C 时序", "Bit-Banging 代码", TEAL_LT, TEAL),
        ("6. 双视角落地", "MCU & Linux 实战", PURPLE_LT, PURPLE),
        ("7. 翻车排错清单", "现象→根因定位", RED_LT, RED),
    ]
    bw, bh, gap = 158, 92, 24
    for i, (t, s, f, st) in enumerate(items):
        x = 34 + i * (bw + gap)
        body += box(x, 78, bw, bh, t, s, f, st)
        if i < len(items) - 1:
            body += f'<line x1="{x+bw}" y1="{78+bh/2}" x2="{x+bw+gap-2}" y2="{78+bh/2}" stroke="{BLUE}" stroke-width="2.2" marker-end="url(#arr)"/>'
    return wrap(w, h, body)


def m_01_01() -> str:
    """第1章：四大分类维度"""
    w, h = 1120, 300
    body = box(410, 30, 300, 62, "嵌入式接口协议四大分类维度", "30 秒给任何陌生协议建立画像", NAVY, NAVY, "#FFFFFF")
    body = body.replace(f'fill="{SLATE}"', 'fill="#CBD5E1"')
    dims = [
        (40, "维度一：线数 / 位数", "串行 vs 并行", BLUE_LT, BLUE),
        (310, "维度二：节拍方式", "同步 vs 异步", TEAL_LT, TEAL),
        (580, "维度三：方向与车道", "单工 / 半双工 / 全双工", AMBER_LT, AMBER),
        (850, "维度四：电信号参考", "单端 vs 差分", PURPLE_LT, PURPLE),
    ]
    for x, t, s, f, st in dims:
        cx = x + 115
        body += f'<path d="M 560 92 L 560 128 L {cx} 128 L {cx} 162" fill="none" stroke="{st}" stroke-width="2.2" marker-end="url(#arr)"/>'
        body += box(x, 166, 230, 88, t, s, f, st)
    return wrap(w, h, body)


def m_02_01() -> str:
    """第2章：UART 16倍过采样状态机"""
    w, h = 1220, 340
    body = f'<text x="32" y="38" font-family="{FONT_CN}" font-size="15" font-weight="700" fill="{NAVY}">UART 硬件接收器 16 倍过采样核心状态机</text>'
    body += box(40, 118, 175, 82, "IDLE 空闲态", "持续监听高电平", BLUE_LT, BLUE)
    body += box(285, 118, 205, 82, "CHECK_START", "第 7/8/9 拍三票表决", AMBER_LT, AMBER)
    body += box(575, 118, 235, 82, "RECV_DATA (×8)", "每隔 16 拍正中央采样", TEAL_LT, TEAL)
    body += box(895, 118, 275, 82, "CHECK_STOP / 校验", "高=存缓冲 | 低=帧错误(FE)", GREEN_LT, GREEN)

    body += f'<line x1="215" y1="159" x2="283" y2="159" stroke="{BLUE}" stroke-width="2.2" marker-end="url(#arr)"/>'
    body += f'<text x="249" y="148" text-anchor="middle" font-family="{FONT_CN}" font-size="11" fill="{BLUE}">1→0沿</text>'

    body += f'<line x1="490" y1="159" x2="573" y2="159" stroke="{TEAL}" stroke-width="2.2" marker-end="url(#arr-teal)"/>'
    body += f'<text x="531" y="148" text-anchor="middle" font-family="{FONT_CN}" font-size="11" fill="{TEAL}">确认真低</text>'

    body += f'<line x1="810" y1="159" x2="893" y2="159" stroke="{BLUE}" stroke-width="2.2" marker-end="url(#arr)"/>'
    body += f'<text x="851" y="148" text-anchor="middle" font-family="{FONT_CN}" font-size="11" fill="{BLUE}">收满8位</text>'

    # 毛刺回退
    body += f'<path d="M 387 200 L 387 254 L 127 254 L 127 202" fill="none" stroke="{RED}" stroke-width="2" stroke-dasharray="6,4" marker-end="url(#arr-red)"/>'
    body += f'<rect x="175" y="238" width="170" height="24" rx="4" fill="{RED_LT}"/>'
    body += f'<text x="260" y="255" text-anchor="middle" font-family="{FONT_CN}" font-size="11.5" font-weight="700" fill="{RED}">非低电平 → 判定毛刺丢弃</text>'

    # 数据收完回空闲
    body += f'<path d="M 1032 200 L 1032 292 L 102 292 L 102 202" fill="none" stroke="{BLUE}" stroke-width="1.8" marker-end="url(#arr)"/>'
    body += f'<text x="560" y="284" text-anchor="middle" font-family="{FONT_CN}" font-size="11.5" fill="{SLATE}">完成一帧接收，返回 IDLE 等待下一个起始位下降沿</text>'
    return wrap(w, h, body)


def m_09_01() -> str:
    """第9章：JTAG TAP 核心简化状态机"""
    w, h = 1180, 390
    body = f'<text x="32" y="38" font-family="{FONT_CN}" font-size="15" font-weight="700" fill="{NAVY}">JTAG TAP 16 状态机核心双支路（DR 数据扫描 / IR 指令扫描）</text>'

    body += box(38, 165, 168, 70, "Test-Logic-Reset", "连 5 拍 TMS=1 必回此", RED_LT, RED)
    body += box(256, 165, 152, 70, "Run-Test / Idle", "TMS=0", BLUE_LT, BLUE)
    body += box(458, 165, 152, 70, "Select-DR-Scan", "TMS=1", AMBER_LT, AMBER)

    # DR 上支路
    body += box(675, 76, 130, 62, "Capture-DR", "TMS=0", TEAL_LT, TEAL)
    body += box(845, 76, 130, 62, "Shift-DR", "TMS=0 移位", TEAL_LT, TEAL)
    body += box(1015, 76, 130, 62, "Update-DR", "TMS=1→1 生效", GREEN_LT, GREEN)

    # IR 下支路
    body += box(458, 280, 152, 62, "Select-IR-Scan", "TMS=1", PURPLE_LT, PURPLE)
    body += box(675, 280, 130, 62, "Capture-IR", "TMS=0", PURPLE_LT, PURPLE)
    body += box(845, 280, 130, 62, "Shift-IR", "TMS=0 移位", PURPLE_LT, PURPLE)
    body += box(1015, 280, 130, 62, "Update-IR", "TMS=1→1 生效", GREEN_LT, GREEN)

    # 主干箭头
    body += f'<line x1="206" y1="200" x2="254" y2="200" stroke="{BLUE}" stroke-width="2" marker-end="url(#arr)"/>'
    body += f'<line x1="408" y1="200" x2="456" y2="200" stroke="{BLUE}" stroke-width="2" marker-end="url(#arr)"/>'
    # DR 支路
    body += f'<path d="M 534 165 L 534 107 L 673 107" fill="none" stroke="{TEAL}" stroke-width="2" marker-end="url(#arr-teal)"/>'
    body += f'<line x1="805" y1="107" x2="843" y2="107" stroke="{TEAL}" stroke-width="2" marker-end="url(#arr-teal)"/>'
    body += f'<line x1="975" y1="107" x2="1013" y2="107" stroke="{TEAL}" stroke-width="2" marker-end="url(#arr-teal)"/>'
    # IR 支路
    body += f'<line x1="534" y1="235" x2="534" y2="278" stroke="{BLUE}" stroke-width="2" marker-end="url(#arr)"/>'
    body += f'<line x1="610" y1="311" x2="673" y2="311" stroke="{BLUE}" stroke-width="2" marker-end="url(#arr)"/>'
    body += f'<line x1="805" y1="311" x2="843" y2="311" stroke="{BLUE}" stroke-width="2" marker-end="url(#arr)"/>'
    body += f'<line x1="975" y1="311" x2="1013" y2="311" stroke="{BLUE}" stroke-width="2" marker-end="url(#arr)"/>'
    # 回到 Run-Test/Idle
    body += f'<path d="M 1080 138 L 1080 200 L 1080 200" fill="none" stroke="{SLATE}"/>'
    body += f'<text x="1080" y="218" text-anchor="middle" font-family="{FONT_CN}" font-size="11.5" fill="{SLATE}">TMS=0 → 返回 Run-Test/Idle</text>'
    body += f'<line x1="1080" y1="138" x2="1080" y2="195" stroke="{SLATE}" stroke-width="1.5" stroke-dasharray="4,3"/>'
    body += f'<line x1="1080" y1="280" x2="1080" y2="228" stroke="{SLATE}" stroke-width="1.5" stroke-dasharray="4,3"/>'
    return wrap(w, h, body)


def m_10_01() -> str:
    """第10章：嵌入式场景选型决策树"""
    w, h = 1180, 440
    body = f'<text x="32" y="36" font-family="{FONT_CN}" font-size="15" font-weight="700" fill="{NAVY}">一秒拍板：嵌入式接口协议实战选型决策树</text>'
    body += box(40, 185, 190, 74, "我要连接什么？", "按场景与速率分流", NAVY, NAVY, "#FFFFFF")
    body = body.replace(f'fill="{SLATE}"', 'fill="#CBD5E1"')

    branches = [
        (60, "板内低速传感器", "温湿度/IMU/RTC/OLED", "优先 I2C（省脚多器件） | 极简测温选 1-Wire", TEAL_LT, TEAL),
        (134, "板内高速外设", "彩屏/Flash/SD卡/高速ADC", "优先 SPI / QSPI（高速全双工）", BLUE_LT, BLUE),
        (208, "跨板 / 长距 / 强干扰", "电机/车间/汽车/户外", "简单抄表选 RS-485 | 多主实时控制选 CAN / FD", AMBER_LT, AMBER),
        (282, "连电脑或手机", "日志/升级/摄像头/外设", "调试口用 USB-TTL | 高速或免驱用 USB", PURPLE_LT, PURPLE),
        (356, "数字高保真声音", "麦克风/Codec/功放", "控制走 I2C + 音频流走 I2S / TDM", GREEN_LT, GREEN),
    ]
    for y, qt, qs, ans, bg, st in branches:
        cy = y + 29
        body += f'<path d="M 230 222 L 268 222 L 268 {cy} L 308 {cy}" fill="none" stroke="{st}" stroke-width="2" marker-end="url(#arr)"/>'
        body += f'<rect x="310" y="{y}" width="290" height="58" rx="8" fill="{bg}" stroke="{st}" stroke-width="1.8"/>'
        body += f'<text x="455" y="{y+24}" text-anchor="middle" font-family="{FONT_CN}" font-size="13.5" font-weight="700" fill="{NAVY}">{qt}</text>'
        body += f'<text x="455" y="{y+44}" text-anchor="middle" font-family="{FONT_CN}" font-size="11.5" fill="{SLATE}">{qs}</text>'
        body += f'<line x1="600" y1="{cy}" x2="656" y2="{cy}" stroke="{st}" stroke-width="2" marker-end="url(#arr)"/>'
        body += f'<rect x="658" y="{y+4}" width="482" height="50" rx="8" fill="#FFFFFF" stroke="{st}" stroke-width="1.8"/>'
        body += f'<text x="899" y="{y+34}" text-anchor="middle" font-family="{FONT_CN}" font-size="13" font-weight="700" fill="{st}">{ans}</text>'
    return wrap(w, h, body)


def m_11_01() -> str:
    """第11章：五步漏斗排错法"""
    w, h = 1220, 210
    body = f'<text x="32" y="38" font-family="{FONT_CN}" font-size="15" font-weight="700" fill="{NAVY}">嵌入式硬件“望闻问切”五步漏斗排错法（70% 问题死在前两步！）</text>'
    steps = [
        ("1. 查电源与共地", "万用表: VCC/GND/短路", RED_LT, RED),
        ("2. 查静态电平连线", "万用表: 空闲电压/通断", AMBER_LT, AMBER),
        ("3. 查有没有波形", "逻辑分析仪: 看动静", TEAL_LT, TEAL),
        ("4. 查波形是否畸变", "示波器: 爬坡/振铃/噪声", BLUE_LT, BLUE),
        ("5. 查协议解码逻辑", "核对地址/模式/ACK/CRC", GREEN_LT, GREEN),
    ]
    bw, bh, gap = 204, 88, 30
    for i, (t, s, f, st) in enumerate(steps):
        x = 34 + i * (bw + gap)
        body += box(x, 76, bw, bh, t, s, f, st)
        if i < len(steps) - 1:
            body += f'<line x1="{x+bw}" y1="{76+bh/2}" x2="{x+bw+gap-2}" y2="{76+bh/2}" stroke="{BLUE}" stroke-width="2.2" marker-end="url(#arr)"/>'
    return wrap(w, h, body)


def main():
    MERMAID_DIR.mkdir(parents=True, exist_ok=True)
    items = {
        "mermaid_00_01": m_00_01(),
        "mermaid_01_01": m_01_01(),
        "mermaid_02_01": m_02_01(),
        "mermaid_09_01": m_09_01(),
        "mermaid_10_01": m_10_01(),
        "mermaid_11_01": m_11_01(),
    }
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        for name, svg_txt in items.items():
            svg_p = tmp / f"{name}.svg"
            jpg_p = MERMAID_DIR / f"{name}.jpg"
            svg_p.write_text(svg_txt, encoding="utf-8")
            rasterize_svg(svg_p, jpg_p, max_dim=1600, fmt="JPEG", quality=90)
            print(f"  [Mermaid->JPG] {jpg_p.name} ({jpg_p.stat().st_size // 1024} KB)")
    print(f"全部 {len(items)} 幅 Mermaid 高清位图生成完毕！")


if __name__ == "__main__":
    main()
