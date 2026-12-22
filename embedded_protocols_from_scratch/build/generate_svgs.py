#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
《嵌入式接口协议全解》11 幅教学矢量 SVG + 1 幅专属矢量书封生成器
所有图形统一采用：
  - 深海电路蓝 #1E3A5F | 示波器青绿 #0D9488 | 琥珀强调橙 #D97706 | 绯红警示 #DC2626
  - 精确坐标排版、充足留白与白底背景，适配印刷与无头浏览器超采样导出
"""

from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent.parent
IMG_DIR = ROOT / "assets" / "images"
BUILD_DIR = ROOT / "build"

FONT_CN = "Microsoft YaHei, PingFang SC, SimHei, sans-serif"
FONT_MONO = "Consolas, Courier New, monospace"

NAVY = "#0F2744"
BLUE = "#1E3A5F"
BLUE_LT = "#EFF6FF"
BLUE_MD = "#3B82F6"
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


def svg_wrap(w: int, h: int, body: str, bg: str = "#FFFFFF") -> str:
    return f'''<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}">
  <defs>
    <marker id="arr-blue" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse">
      <path d="M 0 1 L 10 5 L 0 9 z" fill="{BLUE}"/>
    </marker>
    <marker id="arr-teal" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse">
      <path d="M 0 1 L 10 5 L 0 9 z" fill="{TEAL}"/>
    </marker>
    <marker id="arr-amber" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse">
      <path d="M 0 1 L 10 5 L 0 9 z" fill="{AMBER}"/>
    </marker>
    <marker id="arr-red" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse">
      <path d="M 0 1 L 10 5 L 0 9 z" fill="{RED}"/>
    </marker>
    <marker id="arr-slate" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse">
      <path d="M 0 1 L 10 5 L 0 9 z" fill="{SLATE}"/>
    </marker>
  </defs>
  <rect x="0" y="0" width="{w}" height="{h}" fill="{bg}"/>
  {body}
</svg>
'''


def header(w: int, title: str, subtitle: str) -> str:
    return f'''
  <rect x="0" y="0" width="{w}" height="68" fill="{NAVY}"/>
  <rect x="0" y="64" width="{w}" height="4" fill="{TEAL}"/>
  <text x="36" y="34" font-family="{FONT_CN}" font-size="22" font-weight="700" fill="#FFFFFF">{title}</text>
  <text x="36" y="55" font-family="{FONT_CN}" font-size="13" fill="#CBD5E1">{subtitle}</text>
'''


def card(x: int, y: int, w: int, h: int, title: str, badge_color: str = BLUE) -> str:
    return f'''
  <rect x="{x}" y="{y}" width="{w}" height="{h}" rx="8" fill="#FFFFFF" stroke="{BORDER}" stroke-width="1.5"/>
  <rect x="{x}" y="{y}" width="{w}" height="32" rx="8" fill="{SLATE_LT}"/>
  <rect x="{x}" y="{y+20}" width="{w}" height="12" fill="{SLATE_LT}"/>
  <line x1="{x}" y1="{y+32}" x2="{x+w}" y2="{y+32}" stroke="{BORDER}" stroke-width="1"/>
  <rect x="{x+12}" y="{y+9}" width="6" height="14" rx="2" fill="{badge_color}"/>
  <text x="{x+26}" y="{y+21}" font-family="{FONT_CN}" font-size="14" font-weight="700" fill="{NAVY}">{title}</text>
'''


def draw_resistor_v(x: int, y: int, h: int = 44, label: str = "R", color: str = AMBER) -> str:
    """绘制垂直矩形电阻（简洁国标风格）"""
    top = y
    bot = y + h
    mid = y + h / 2
    return f'''
  <line x1="{x}" y1="{top}" x2="{x}" y2="{mid-14}" stroke="{TEXT}" stroke-width="2"/>
  <rect x="{x-7}" y="{mid-14}" width="14" height="28" fill="{AMBER_LT}" stroke="{color}" stroke-width="2"/>
  <line x1="{x}" y1="{mid+14}" x2="{x}" y2="{bot}" stroke="{TEXT}" stroke-width="2"/>
  <text x="{x+12}" y="{mid+5}" font-family="{FONT_MONO}" font-size="12" font-weight="700" fill="{color}">{label}</text>
'''


def draw_gnd(x: int, y: int) -> str:
    return f'''
  <line x1="{x}" y1="{y}" x2="{x}" y2="{y+10}" stroke="{TEXT}" stroke-width="2"/>
  <line x1="{x-12}" y1="{y+10}" x2="{x+12}" y2="{y+10}" stroke="{TEXT}" stroke-width="2.2"/>
  <line x1="{x-7}" y1="{y+16}" x2="{x+7}" y2="{y+16}" stroke="{TEXT}" stroke-width="2"/>
  <line x1="{x-3}" y1="{y+22}" x2="{x+3}" y2="{y+22}" stroke="{TEXT}" stroke-width="1.8"/>
'''


def wave_path(points: list[tuple[float, float]]) -> str:
    return " ".join(("M" if i == 0 else "L") + f" {px:.1f} {py:.1f}" for i, (px, py) in enumerate(points))


# ==============================================================================
# 封面 cover.svg (1200 x 1600)
# ==============================================================================
def make_cover() -> str:
    w, h = 1200, 1600
    # 电路装饰走线
    traces = []
    for i in range(0, 1200, 80):
        traces.append(f'<line x1="{i}" y1="0" x2="{i}" y2="{h}" stroke="#173355" stroke-width="1" opacity="0.45"/>')
    for j in range(0, 1600, 80):
        traces.append(f'<line x1="0" y1="{j}" x2="{w}" y2="{j}" stroke="#173355" stroke-width="1" opacity="0.45"/>')
    trace_svg = "\n  ".join(traces)

    # 底部抽象示波器波形（青绿、琥珀、天蓝）
    body = f'''
  <defs>
    <linearGradient id="bg-grad" x1="0" y1="0" x2="1" y2="1">
      <stop offset="0%" stop-color="#07182B"/>
      <stop offset="55%" stop-color="#0F2744"/>
      <stop offset="100%" stop-color="#0C3B47"/>
    </linearGradient>
    <linearGradient id="bar-grad" x1="0" y1="0" x2="1" y2="0">
      <stop offset="0%" stop-color="#0D9488"/>
      <stop offset="60%" stop-color="#14B8A6"/>
      <stop offset="100%" stop-color="#D97706"/>
    </linearGradient>
  </defs>
  <rect x="0" y="0" width="{w}" height="{h}" fill="url(#bg-grad)"/>
  {trace_svg}

  <!-- 装饰性 PCB 走线与过孔 -->
  <g stroke="#14B8A6" stroke-width="3" fill="none" opacity="0.35">
    <path d="M 0 240 L 180 240 L 240 300 L 360 300"/>
    <path d="M 0 270 L 160 270 L 220 330 L 320 330"/>
    <path d="M 1200 1120 L 980 1120 L 920 1060 L 780 1060"/>
    <path d="M 1200 1160 L 960 1160 L 900 1100 L 820 1100"/>
  </g>
  <g fill="#07182B" stroke="#14B8A6" stroke-width="3" opacity="0.55">
    <circle cx="360" cy="300" r="8"/>
    <circle cx="320" cy="330" r="8"/>
    <circle cx="780" cy="1060" r="8"/>
    <circle cx="820" cy="1100" r="8"/>
  </g>

  <!-- 顶部标签徽章 -->
  <rect x="110" y="140" width="360" height="46" rx="23" fill="#0D9488" opacity="0.22" stroke="#14B8A6" stroke-width="1.5"/>
  <text x="290" y="170" text-anchor="middle" font-family="{FONT_CN}" font-size="20" font-weight="700" fill="#5EEAD4" letter-spacing="2">嵌入式底层硬核图解专著</text>

  <!-- 主标题 -->
  <text x="110" y="340" font-family="{FONT_CN}" font-size="92" font-weight="700" fill="#FFFFFF" letter-spacing="4">嵌入式</text>
  <text x="110" y="460" font-family="{FONT_CN}" font-size="92" font-weight="700" fill="#FFFFFF" letter-spacing="4">接口协议全解</text>

  <!-- 渐变分隔条 -->
  <rect x="110" y="510" width="520" height="10" rx="5" fill="url(#bar-grad)"/>

  <!-- 副标题 -->
  <text x="110" y="590" font-family="{FONT_CN}" font-size="38" font-weight="600" fill="#E2E8F0">从零基础入门到硬件时序与底层驱动贯通</text>

  <!-- 协议胶囊标签矩阵 -->
  <g font-family="{FONT_MONO}" font-size="24" font-weight="700">
    <rect x="110" y="655" width="128" height="48" rx="8" fill="#1E3A5F" stroke="#38BDF8" stroke-width="1.8"/>
    <text x="174" y="687" text-anchor="middle" fill="#BAE6FD">UART</text>

    <rect x="256" y="655" width="108" height="48" rx="8" fill="#134E4A" stroke="#2DD4BF" stroke-width="1.8"/>
    <text x="310" y="687" text-anchor="middle" fill="#99F6E4">I2C</text>

    <rect x="382" y="655" width="142" height="48" rx="8" fill="#1E3A5F" stroke="#38BDF8" stroke-width="1.8"/>
    <text x="453" y="687" text-anchor="middle" fill="#BAE6FD">SPI/QSPI</text>

    <rect x="542" y="655" width="136" height="48" rx="8" fill="#451A03" stroke="#F59E0B" stroke-width="1.8"/>
    <text x="610" y="687" text-anchor="middle" fill="#FDE68A">1-Wire</text>

    <rect x="696" y="655" width="112" height="48" rx="8" fill="#451A03" stroke="#F59E0B" stroke-width="1.8"/>
    <text x="752" y="687" text-anchor="middle" fill="#FDE68A">PWM</text>

    <rect x="110" y="720" width="160" height="48" rx="8" fill="#3B0764" stroke="#C084FC" stroke-width="1.8"/>
    <text x="190" y="752" text-anchor="middle" fill="#E9D5FF">CAN / FD</text>

    <rect x="288" y="720" width="108" height="48" rx="8" fill="#134E4A" stroke="#2DD4BF" stroke-width="1.8"/>
    <text x="342" y="752" text-anchor="middle" fill="#99F6E4">I2S</text>

    <rect x="414" y="720" width="112" height="48" rx="8" fill="#1E3A5F" stroke="#38BDF8" stroke-width="1.8"/>
    <text x="470" y="752" text-anchor="middle" fill="#BAE6FD">USB</text>

    <rect x="544" y="720" width="180" height="48" rx="8" fill="#4C0519" stroke="#FB7185" stroke-width="1.8"/>
    <text x="634" y="752" text-anchor="middle" fill="#FECDD3">SWD / JTAG</text>
  </g>

  <!-- 核心视觉：抽象逻辑分析仪波形窗口 -->
  <rect x="110" y="835" width="980" height="390" rx="18" fill="#061423" stroke="#1E4D6B" stroke-width="2.5"/>
  <rect x="110" y="835" width="980" height="44" rx="18" fill="#0B2239"/>
  <rect x="110" y="862" width="980" height="17" fill="#0B2239"/>
  <circle cx="144" cy="857" r="7" fill="#EF4444"/>
  <circle cx="168" cy="857" r="7" fill="#F59E0B"/>
  <circle cx="192" cy="857" r="7" fill="#10B981"/>
  <text x="220" y="863" font-family="{FONT_MONO}" font-size="16" fill="#94A3B8">LOGIC ANALYZER &amp; OSCILLOSCOPE CAPTURE  |  CH0~CH3</text>

  <!-- 通道标注 -->
  <text x="140" y="948" font-family="{FONT_MONO}" font-size="18" font-weight="700" fill="#2DD4BF">SCL</text>
  <text x="140" y="1028" font-family="{FONT_MONO}" font-size="18" font-weight="700" fill="#38BDF8">SDA</text>
  <text x="140" y="1108" font-family="{FONT_MONO}" font-size="18" font-weight="700" fill="#FBBF24">CAN+</text>
  <text x="140" y="1178" font-family="{FONT_MONO}" font-size="18" font-weight="700" fill="#F472B6">PWM</text>

  <!-- 波形虚线网格 -->
  <g stroke="#1E3A5F" stroke-width="1" stroke-dasharray="4,6" opacity="0.6">
    <line x1="210" y1="900" x2="210" y2="1200"/>
    <line x1="350" y1="900" x2="350" y2="1200"/>
    <line x1="490" y1="900" x2="490" y2="1200"/>
    <line x1="630" y1="900" x2="630" y2="1200"/>
    <line x1="770" y1="900" x2="770" y2="1200"/>
    <line x1="910" y1="900" x2="910" y2="1200"/>
    <line x1="1050" y1="900" x2="1050" y2="1200"/>
  </g>

  <!-- SCL 方波 -->
  <path d="M 210 920 L 250 920 L 250 960 L 290 960 L 290 920 L 330 920 L 330 960 L 370 960 L 370 920 L 410 920 L 410 960 L 450 960 L 450 920 L 490 920 L 490 960 L 530 960 L 530 920 L 570 920 L 570 960 L 610 960 L 610 920 L 650 920 L 650 960 L 690 960 L 690 920 L 730 920 L 730 960 L 770 960 L 770 920 L 810 920 L 810 960 L 850 960 L 850 920 L 890 920 L 890 960 L 930 960 L 930 920 L 970 920 L 970 960 L 1050 960"
        fill="none" stroke="#2DD4BF" stroke-width="3.2"/>
  <!-- SDA 数据波 -->
  <path d="M 210 998 L 240 998 L 240 1042 L 320 1042 L 320 998 L 440 998 L 440 1042 L 560 1042 L 560 998 L 640 998 L 640 1042 L 720 1042 L 720 998 L 880 998 L 880 1042 L 960 1042 L 960 998 L 1050 998"
        fill="none" stroke="#38BDF8" stroke-width="3.2"/>
  <!-- CAN 差分模拟波 -->
  <path d="M 210 1104 L 280 1104 L 295 1076 L 415 1076 L 430 1104 L 520 1104 L 535 1076 L 620 1076 L 635 1104 L 740 1104 L 755 1076 L 900 1076 L 915 1104 L 1050 1104"
        fill="none" stroke="#FBBF24" stroke-width="3.2"/>
  <path d="M 210 1108 L 280 1108 L 295 1134 L 415 1134 L 430 1108 L 520 1108 L 535 1134 L 620 1134 L 635 1108 L 740 1108 L 755 1134 L 900 1134 L 915 1108 L 1050 1108"
        fill="none" stroke="#F59E0B" stroke-width="2" stroke-dasharray="6,4" opacity="0.75"/>
  <!-- PWM 波 -->
  <path d="M 210 1192 L 210 1154 L 310 1154 L 310 1192 L 420 1192 L 420 1154 L 580 1154 L 580 1192 L 630 1192 L 630 1154 L 700 1154 L 700 1192 L 840 1192 L 840 1154 L 1010 1154 L 1010 1192 L 1050 1192"
        fill="none" stroke="#F472B6" stroke-width="3"/>

  <!-- 亮点卖点 -->
  <g font-family="{FONT_CN}" font-size="25" fill="#CBD5E1">
    <text x="110" y="1310">●  生活化类比破冰 · 零基础无痛理解</text>
    <text x="110" y="1355">●  11 幅精绘矢量时序图 · 电路原理一目了然</text>
    <text x="110" y="1400">●  手搓 C 语言模拟时序 · MCU &amp; Linux 双视角实战</text>
  </g>

  <!-- 底部作者署名 -->
  <line x1="110" y1="1450" x2="1090" y2="1450" stroke="#1E4D6B" stroke-width="1.5"/>
  <text x="110" y="1512" font-family="{FONT_CN}" font-size="38" font-weight="700" fill="#FFFFFF">风起先生</text>
  <text x="290" y="1512" font-family="{FONT_CN}" font-size="26" fill="#94A3B8">著</text>
  <text x="1090" y="1512" text-anchor="end" font-family="{FONT_MONO}" font-size="22" fill="#5EEAD4">2026 EDITION · EPUB 3.0</text>
'''
    return svg_wrap(w, h, body, bg="#07182B")


# ==============================================================================
# 图1：逻辑电平窗口 + 推挽 vs 开漏
# ==============================================================================
def make_ch01() -> str:
    w, h = 1200, 740
    body = header(w, "图 1-1  常见数字逻辑电平阈值窗口与推挽 / 开漏输出结构", "搞懂“为什么 0 和 1 是一段电压区间”以及“为什么 I2C 非要外接上拉电阻”")

    # 左卡：电平阈值对比
    body += card(30, 92, 550, 616, "A. 1.8V / 3.3V / 5V 逻辑电平高低阈值对比（CMOS &amp; TTL）", BLUE)

    def level_bar(x, y, max_v, title, v_il, v_ih, v_dd, note):
        bar_w = 100
        bar_h = 370
        scale = bar_h / 5.5  # 统一 0 ~ 5.5V 标尺
        def vy(v): return y + bar_h - v * scale
        h_low = (v_il) * scale
        h_mid = (v_ih - v_il) * scale
        h_high = (v_dd - v_ih) * scale
        return f'''
        <text x="{x + bar_w/2}" y="{y - 12}" text-anchor="middle" font-family="{FONT_CN}" font-size="13" font-weight="700" fill="{NAVY}">{title}</text>
        <!-- 电源顶线 -->
        <rect x="{x}" y="{vy(v_dd)}" width="{bar_w}" height="{h_high}" fill="#DCFCE7" stroke="{GREEN}" stroke-width="1.5"/>
        <rect x="{x}" y="{vy(v_ih)}" width="{bar_w}" height="{h_mid}" fill="#FEF3C7" stroke="{AMBER}" stroke-width="1.5"/>
        <rect x="{x}" y="{vy(v_il)}" width="{bar_w}" height="{h_low}" fill="#DBEAFE" stroke="{BLUE_MD}" stroke-width="1.5"/>
        <text x="{x + bar_w/2}" y="{vy((v_dd+v_ih)/2)+4}" text-anchor="middle" font-family="{FONT_CN}" font-size="12" font-weight="700" fill="#166534">逻辑 1</text>
        <text x="{x + bar_w/2}" y="{vy((v_ih+v_il)/2)+4}" text-anchor="middle" font-family="{FONT_CN}" font-size="11" font-weight="700" fill="#92400E">不定态</text>
        <text x="{x + bar_w/2}" y="{vy(v_il/2)+4}" text-anchor="middle" font-family="{FONT_CN}" font-size="12" font-weight="700" fill="#1E40AF">逻辑 0</text>
        <text x="{x+bar_w+5}" y="{vy(v_dd)+4}" font-family="{FONT_MONO}" font-size="10" fill="{GREEN}">{v_dd:.1f}V</text>
        <text x="{x+bar_w+5}" y="{vy(v_ih)+4}" font-family="{FONT_MONO}" font-size="10" fill="{AMBER}">{v_ih:.2f}V</text>
        <text x="{x+bar_w+5}" y="{vy(v_il)+4}" font-family="{FONT_MONO}" font-size="10" fill="{BLUE_MD}">{v_il:.2f}V</text>
        <text x="{x + bar_w/2}" y="{y + bar_h + 22}" text-anchor="middle" font-family="{FONT_CN}" font-size="11" fill="{SLATE}">{note}</text>
        '''

    # 左侧刻度线
    for v in [0, 1, 2, 3, 4, 5]:
        yy = 190 + 370 - v * (370 / 5.5)
        body += f'<line x1="78" y1="{yy:.1f}" x2="555" y2="{yy:.1f}" stroke="#E2E8F0" stroke-width="1" stroke-dasharray="3,4"/>'
        body += f'<text x="72" y="{yy+4:.1f}" text-anchor="end" font-family="{FONT_MONO}" font-size="11" fill="{SLATE}">{v}V</text>'

    body += level_bar(96, 190, 5.5, "1.8V CMOS", 0.54, 1.26, 1.8, "SoC/传感器低功耗")
    body += level_bar(246, 190, 5.5, "3.3V CMOS", 0.99, 2.31, 3.3, "STM32/ESP32主流")
    body += level_bar(396, 190, 5.5, "5V TTL 经典", 0.80, 2.00, 5.0, "老式Arduino/74LS")

    # 危险警示条
    body += f'''
    <rect x="52" y="608" width="506" height="78" rx="6" fill="{RED_LT}" stroke="{RED}" stroke-width="1.3"/>
    <text x="68" y="632" font-family="{FONT_CN}" font-size="13" font-weight="700" fill="{RED}">跨电压直连危险警示：</text>
    <text x="68" y="653" font-family="{FONT_CN}" font-size="12" fill="{TEXT}">1. 5V 输出直连未标 FT(5V容忍)的 3.3V 引脚 → 击穿保护二极管烧毁 IO！</text>
    <text x="68" y="673" font-family="{FONT_CN}" font-size="12" fill="{TEXT}">2. 1.8V 输出连 3.3V 输入 → 1.8V 低于 3.3V 的 VIH(2.31V)，永远读不到 1！</text>
    '''

    # 右上卡：推挽输出
    body += card(600, 92, 570, 296, "B. 推挽输出（Push-Pull）：双管轮流“主动推高、主动拉低”", TEAL)
    body += f'''
    <!-- VCC -->
    <text x="720" y="150" text-anchor="middle" font-family="{FONT_MONO}" font-size="13" font-weight="700" fill="{RED}">VDD (3.3V)</text>
    <line x1="720" y1="158" x2="720" y2="180" stroke="{TEXT}" stroke-width="2"/>
    <!-- P-MOS 上管 -->
    <rect x="684" y="180" width="72" height="48" rx="6" fill="{GREEN_LT}" stroke="{GREEN}" stroke-width="2"/>
    <text x="720" y="201" text-anchor="middle" font-family="{FONT_MONO}" font-size="12" font-weight="700" fill="#166534">P-MOS</text>
    <text x="720" y="218" text-anchor="middle" font-family="{FONT_CN}" font-size="11" fill="#166534">上管(推)</text>
    <!-- 中间节点 -->
    <line x1="720" y1="228" x2="720" y2="274" stroke="{TEXT}" stroke-width="2"/>
    <circle cx="720" cy="251" r="4.5" fill="{BLUE}"/>
    <line x1="720" y1="251" x2="835" y2="251" stroke="{BLUE}" stroke-width="2.5" marker-end="url(#arr-blue)"/>
    <text x="845" y="246" font-family="{FONT_MONO}" font-size="13" font-weight="700" fill="{BLUE}">IO 引脚</text>
    <text x="845" y="264" font-family="{FONT_CN}" font-size="11" fill="{SLATE}">主动强 0 / 强 1</text>
    <!-- N-MOS 下管 -->
    <rect x="684" y="274" width="72" height="48" rx="6" fill="{BLUE_LT}" stroke="{BLUE_MD}" stroke-width="2"/>
    <text x="720" y="295" text-anchor="middle" font-family="{FONT_MONO}" font-size="12" font-weight="700" fill="#1E40AF">N-MOS</text>
    <text x="720" y="312" text-anchor="middle" font-family="{FONT_CN}" font-size="11" fill="#1E40AF">下管(拉)</text>
    <line x1="720" y1="322" x2="720" y2="338" stroke="{TEXT}" stroke-width="2"/>
    {draw_gnd(720, 338)}

    <!-- 右侧说明 -->
    <text x="955" y="168" font-family="{FONT_CN}" font-size="13" font-weight="700" fill="{NAVY}">工作规律（互斥导通）</text>
    <text x="955" y="194" font-family="{FONT_CN}" font-size="12" fill="{TEXT}">● 输出 1：P-MOS 导通、N-MOS 关</text>
    <text x="955" y="216" font-family="{FONT_CN}" font-size="12" fill="{TEXT}">   把引脚强力“推”到 VDD</text>
    <text x="955" y="242" font-family="{FONT_CN}" font-size="12" fill="{TEXT}">● 输出 0：N-MOS 导通、P-MOS 关</text>
    <text x="955" y="264" font-family="{FONT_CN}" font-size="12" fill="{TEXT}">   把引脚强力“拉”到 GND</text>
    <rect x="955" y="282" width="195" height="82" rx="6" fill="{TEAL_LT}" stroke="{TEAL}" stroke-width="1.2"/>
    <text x="968" y="304" font-family="{FONT_CN}" font-size="12" font-weight="700" fill="{TEAL}">优点：边沿陡、驱动强、高速</text>
    <text x="968" y="326" font-family="{FONT_CN}" font-size="12" font-weight="700" fill="{RED}">禁忌：两推挽不可直接并联！</text>
    <text x="968" y="347" font-family="{FONT_CN}" font-size="11" fill="{SLATE}">（一高一低会瞬间短路烧管）</text>
    '''

    # 右下卡：开漏输出
    body += card(600, 412, 570, 296, "C. 开漏输出（Open-Drain）：只能“拉低”，靠外接上拉变高", AMBER)
    body += f'''
    <!-- 外部上拉电源 -->
    <text x="802" y="470" text-anchor="middle" font-family="{FONT_MONO}" font-size="13" font-weight="700" fill="{AMBER}">V_pullup (可选1.8/3.3/5V)</text>
    <line x1="802" y1="478" x2="802" y2="494" stroke="{TEXT}" stroke-width="2"/>
    {draw_resistor_v(802, 494, 48, "Rp", AMBER)}
    <line x1="802" y1="542" x2="802" y2="571" stroke="{TEXT}" stroke-width="2"/>
    <circle cx="802" cy="571" r="4.5" fill="{BLUE}"/>

    <!-- 内部虚线框 -->
    <rect x="636" y="505" width="134" height="175" rx="6" fill="{SLATE_LT}" stroke="{SLATE}" stroke-width="1.3" stroke-dasharray="5,4"/>
    <text x="703" y="525" text-anchor="middle" font-family="{FONT_CN}" font-size="11" fill="{SLATE}">芯片内部</text>
    <text x="703" y="555" text-anchor="middle" font-family="{FONT_CN}" font-size="11" fill="{RED}">(无 P-MOS 上管!)</text>
    <rect x="668" y="594" width="72" height="48" rx="6" fill="{BLUE_LT}" stroke="{BLUE_MD}" stroke-width="2"/>
    <text x="704" y="615" text-anchor="middle" font-family="{FONT_MONO}" font-size="12" font-weight="700" fill="#1E40AF">N-MOS</text>
    <text x="704" y="632" text-anchor="middle" font-family="{FONT_CN}" font-size="11" fill="#1E40AF">下管(拉)</text>
    <line x1="704" y1="594" x2="704" y2="571" stroke="{TEXT}" stroke-width="2"/>
    <line x1="704" y1="571" x2="855" y2="571" stroke="{BLUE}" stroke-width="2.5" marker-end="url(#arr-blue)"/>
    <text x="862" y="567" font-family="{FONT_MONO}" font-size="13" font-weight="700" fill="{BLUE}">总线</text>
    <text x="862" y="585" font-family="{FONT_CN}" font-size="11" fill="{SLATE}">线与共享</text>
    <line x1="704" y1="642" x2="704" y2="656" stroke="{TEXT}" stroke-width="2"/>
    {draw_gnd(704, 656)}

    <!-- 右侧说明 -->
    <text x="955" y="488" font-family="{FONT_CN}" font-size="13" font-weight="700" fill="{NAVY}">工作规律（“放手”才为高）</text>
    <text x="955" y="514" font-family="{FONT_CN}" font-size="12" fill="{TEXT}">● 输出 0：N-MOS 导通，死死拉地</text>
    <text x="955" y="540" font-family="{FONT_CN}" font-size="12" fill="{TEXT}">● 输出 1：N-MOS 断开(高阻态 Hi-Z)</text>
    <text x="955" y="562" font-family="{FONT_CN}" font-size="12" fill="{TEXT}">   由外部上拉电阻 Rp 牵引至高电平</text>
    <rect x="955" y="584" width="195" height="96" rx="6" fill="{AMBER_LT}" stroke="{AMBER}" stroke-width="1.2"/>
    <text x="968" y="606" font-family="{FONT_CN}" font-size="12" font-weight="700" fill="{AMBER}">三大绝技：</text>
    <text x="968" y="627" font-family="{FONT_CN}" font-size="11.5" fill="{TEXT}">1. 天然支持“线与”多主仲裁</text>
    <text x="968" y="647" font-family="{FONT_CN}" font-size="11.5" fill="{TEXT}">2. 轻松实现跨电压域电平转换</text>
    <text x="968" y="667" font-family="{FONT_CN}" font-size="11.5" fill="{TEXT}">3. 多颗芯片并联绝不短路烧毁</text>
    '''
    return svg_wrap(w, h, body)


# ==============================================================================
# 图2：UART 8N1 帧 + TTL/RS232/RS485 对比
# ==============================================================================
def make_ch02() -> str:
    w, h = 1200, 740
    body = header(w, "图 2-1  UART 8N1 数据帧逐位波形（发送字符 'A'）与电平演进", "字符 'A' = ASCII 65 = 0x41 = 0b0100_0001  |  UART 铁律：LSB（最低位）先发！")

    # 上卡：UART 帧逐位波形
    body += card(30, 90, 1140, 325, "A. 标准 8N1 数据帧波形与 16 倍过采样中点（共 10 bit 时间）", BLUE)

    bits = [
        ("空闲", 1, SLATE, "Idle"),
        ("起始位", 0, RED, "Start"),
        ("D0(LSB)", 1, BLUE, "1"),
        ("D1", 0, BLUE, "0"),
        ("D2", 0, BLUE, "0"),
        ("D3", 0, BLUE, "0"),
        ("D4", 0, BLUE, "0"),
        ("D5", 0, BLUE, "0"),
        ("D6", 1, BLUE, "1"),
        ("D7(MSB)", 0, BLUE, "0"),
        ("停止位", 1, TEAL, "Stop"),
        ("空闲", 1, SLATE, "Idle"),
    ]
    x0, bit_w = 100, 86
    y_hi, y_lo = 190, 290

    # 参考线
    body += f'<text x="86" y="{y_hi+5}" text-anchor="end" font-family="{FONT_MONO}" font-size="12" font-weight="700" fill="{GREEN}">1 (高)</text>'
    body += f'<text x="86" y="{y_lo+5}" text-anchor="end" font-family="{FONT_MONO}" font-size="12" font-weight="700" fill="{RED}">0 (低)</text>'

    pts = []
    for i, (label, val, col, sub) in enumerate(bits):
        xs = x0 + i * bit_w
        xe = xs + bit_w
        yy = y_hi if val == 1 else y_lo
        if i == 0:
            pts.append((xs, yy))
        else:
            prev_y = y_hi if bits[i-1][1] == 1 else y_lo
            if prev_y != yy:
                pts.append((xs, prev_y))
                pts.append((xs, yy))
        pts.append((xe, yy))

        # 槽背景与垂直虚线
        bg_c = RED_LT if i == 1 else (TEAL_LT if i == 10 else ("#F8FAFC" if i in (0, 11) else "#FFFFFF"))
        body += f'<rect x="{xs}" y="170" width="{bit_w}" height="140" fill="{bg_c}" opacity="0.65"/>'
        body += f'<line x1="{xs}" y1="168" x2="{xs}" y2="322" stroke="#CBD5E1" stroke-width="1" stroke-dasharray="3,4"/>'
        body += f'<text x="{xs+bit_w/2}" y="158" text-anchor="middle" font-family="{FONT_CN}" font-size="12" font-weight="700" fill="{col}">{label}</text>'
        body += f'<text x="{xs+bit_w/2}" y="340" text-anchor="middle" font-family="{FONT_MONO}" font-size="13" font-weight="700" fill="{col}">{sub}</text>'
        # 采样点三角（仅 D0~D7 和 Start/Stop）
        if 1 <= i <= 10:
            mx = xs + bit_w / 2
            body += f'<line x1="{mx}" y1="172" x2="{mx}" y2="310" stroke="{AMBER}" stroke-width="1" stroke-dasharray="2,3" opacity="0.6"/>'
            body += f'<circle cx="{mx}" cy="{yy}" r="4.5" fill="{AMBER}"/>'

    body += f'<path d="{wave_path(pts)}" fill="none" stroke="{NAVY}" stroke-width="3.2"/>'
    body += f'''
    <!-- 发送方向与标注 -->
    <line x1="272" y1="364" x2="960" y2="364" stroke="{BLUE}" stroke-width="1.8" marker-end="url(#arr-blue)"/>
    <text x="616" y="384" text-anchor="middle" font-family="{FONT_CN}" font-size="12.5" font-weight="700" fill="{BLUE}">时间轴方向 →（数据位线上顺序：1 0 0 0 0 0 1 0  |  倒序拼回：0b01000001 = 0x41 = 'A'）</text>
    <circle cx="118" cy="396" r="4.5" fill="{AMBER}"/>
    <text x="130" y="400" font-family="{FONT_CN}" font-size="11.5" fill="{AMBER}">橙点：接收端第 7/8/9 拍过采样判决点（精准落在每位正中央，远离跳变毛刺）</text>
    '''

    # 下卡：三种电平形态对比
    body += card(30, 435, 1140, 275, "B. 物理层三兄弟：TTL vs RS-232 vs RS-485 电压定义与波形对比", TEAL)

    # 子卡1 TTL
    body += f'''
    <rect x="52" y="485" width="340" height="205" rx="6" fill="{BLUE_LT}" stroke="{BLUE_MD}" stroke-width="1.4"/>
    <text x="222" y="510" text-anchor="middle" font-family="{FONT_CN}" font-size="14" font-weight="700" fill="{NAVY}">1. TTL 串口（单端正逻辑）</text>
    <path d="M 80 545 L 140 545 L 140 595 L 220 595 L 220 545 L 290 545 L 290 595 L 350 595" fill="none" stroke="{BLUE}" stroke-width="2.8"/>
    <line x1="72" y1="595" x2="365" y2="595" stroke="{SLATE}" stroke-width="1" stroke-dasharray="3,3"/>
    <text x="72" y="542" font-family="{FONT_MONO}" font-size="10.5" fill="{GREEN}">+3.3V (逻辑1)</text>
    <text x="72" y="610" font-family="{FONT_MONO}" font-size="10.5" fill="{RED}">0V (逻辑0)</text>
    <text x="68" y="638" font-family="{FONT_CN}" font-size="11.5" fill="{TEXT}">● 全双工（TX/RX/GND），板内短距 ≤1m</text>
    <text x="68" y="658" font-family="{FONT_CN}" font-size="11.5" fill="{TEXT}">● 抗干扰弱，直接连电脑需 USB-TTL</text>
    <text x="68" y="678" font-family="{FONT_CN}" font-size="11.5" fill="{BLUE}">● 典型：MCU调试口、GPS、蓝牙模组</text>
    '''

    # 子卡2 RS-232
    body += f'''
    <rect x="430" y="485" width="340" height="205" rx="6" fill="{AMBER_LT}" stroke="{AMBER}" stroke-width="1.4"/>
    <text x="600" y="510" text-anchor="middle" font-family="{FONT_CN}" font-size="14" font-weight="700" fill="{NAVY}">2. RS-232（单端负逻辑高压）</text>
    <path d="M 458 595 L 518 595 L 518 540 L 598 540 L 598 595 L 668 595 L 668 540 L 728 540" fill="none" stroke="{AMBER}" stroke-width="2.8"/>
    <line x1="450" y1="568" x2="745" y2="568" stroke="{SLATE}" stroke-width="1" stroke-dasharray="3,3"/>
    <text x="450" y="534" font-family="{FONT_MONO}" font-size="10.5" fill="{RED}">+3~+15V (逻辑0!)</text>
    <text x="450" y="611" font-family="{FONT_MONO}" font-size="10.5" fill="{GREEN}">-3~-15V (逻辑1!)</text>
    <text x="446" y="638" font-family="{FONT_CN}" font-size="11.5" fill="{TEXT}">● 全双工点对点，距离约 15m</text>
    <text x="446" y="658" font-family="{FONT_CN}" font-size="11.5" fill="{RED}">● 严禁直连MCU！需 MAX3232 转换</text>
    <text x="446" y="678" font-family="{FONT_CN}" font-size="11.5" fill="{AMBER}">● 典型：老式工控机 DB9、仪器仪表</text>
    '''

    # 子卡3 RS-485
    body += f'''
    <rect x="808" y="485" width="340" height="205" rx="6" fill="{TEAL_LT}" stroke="{TEAL}" stroke-width="1.4"/>
    <text x="978" y="510" text-anchor="middle" font-family="{FONT_CN}" font-size="14" font-weight="700" fill="{NAVY}">3. RS-485（双绞差分半双工）</text>
    <!-- A 线 -->
    <path d="M 836 550 L 896 550 L 896 590 L 976 590 L 976 550 L 1046 550 L 1046 590 L 1106 590" fill="none" stroke="{TEAL}" stroke-width="2.6"/>
    <!-- B 线 -->
    <path d="M 836 590 L 896 590 L 896 550 L 976 550 L 976 590 L 1046 590 L 1046 550 L 1106 550" fill="none" stroke="{RED}" stroke-width="2.2" stroke-dasharray="5,3"/>
    <text x="830" y="542" font-family="{FONT_MONO}" font-size="10.5" fill="{TEAL}">A(D+) vs B(D-)</text>
    <text x="830" y="611" font-family="{FONT_MONO}" font-size="10.5" fill="{SLATE}">V_AB &gt; +200mV→1 | &lt;-200mV→0</text>
    <text x="824" y="638" font-family="{FONT_CN}" font-size="11.5" fill="{TEXT}">● 半双工一呼百应，距可达 1200m!</text>
    <text x="824" y="658" font-family="{FONT_CN}" font-size="11.5" fill="{TEXT}">● 差分抗干扰极强，需 DE/RE 控收发</text>
    <text x="824" y="678" font-family="{FONT_CN}" font-size="11.5" fill="{TEAL}">● 典型：Modbus工业电表、PLC、楼宇</text>
    '''
    return svg_wrap(w, h, body)


# ==============================================================================
# 图3：I2C 电路拓扑 + 完整时序 + 仲裁
# ==============================================================================
def make_ch03() -> str:
    w, h = 1200, 760
    body = header(w, "图 3-1  I2C 开漏上拉总线拓扑、完整帧时序与多主“线与”仲裁", "只用 SDA（数据）与 SCL（时钟）两根线，实现 7 位地址寻址与多主机无损抢麦")

    # 上卡：I2C 拓扑
    body += card(30, 90, 1140, 200, "A. I2C 标准开漏上拉总线拓扑（所有设备并联在同一对 SDA / SCL 上）", TEAL)
    body += f'''
    <text x="160" y="148" text-anchor="end" font-family="{FONT_MONO}" font-size="12" font-weight="700" fill="{AMBER}">VDD (3.3V)</text>
    <line x1="168" y1="143" x2="255" y2="143" stroke="{AMBER}" stroke-width="2"/>
    {draw_resistor_v(200, 143, 38, "Rp", AMBER)}
    {draw_resistor_v(255, 143, 38, "Rp", AMBER)}
    <text x="200" y="192" text-anchor="middle" font-family="{FONT_MONO}" font-size="10" fill="{SLATE}">4.7kΩ</text>

    <!-- SDA 和 SCL 主干 -->
    <line x1="120" y1="181" x2="1080" y2="181" stroke="{BLUE}" stroke-width="3"/>
    <text x="110" y="185" text-anchor="end" font-family="{FONT_MONO}" font-size="13" font-weight="700" fill="{BLUE}">SDA</text>
    <line x1="120" y1="215" x2="1080" y2="215" stroke="{TEAL}" stroke-width="3"/>
    <text x="110" y="219" text-anchor="end" font-family="{FONT_MONO}" font-size="13" font-weight="700" fill="{TEAL}">SCL</text>
    <circle cx="200" cy="181" r="4" fill="{AMBER}"/>
    <circle cx="255" cy="215" r="4" fill="{AMBER}"/>

    <!-- Master / Slaves -->
    '''
    nodes = [
        (320, "Master 主机\n(MCU / SoC)", BLUE, BLUE_LT),
        (520, "Slave 1\nOLED 0x3C", TEAL, TEAL_LT),
        (720, "Slave 2\nEEPROM 0x50", AMBER, AMBER_LT),
        (920, "Slave 3\nIMU 0x68", PURPLE, PURPLE_LT),
    ]
    for nx, label, col, bgc in nodes:
        l1, l2 = label.split("\n")
        body += f'''
        <line x1="{nx+45}" y1="181" x2="{nx+45}" y2="235" stroke="{BLUE}" stroke-width="2"/>
        <line x1="{nx+75}" y1="215" x2="{nx+75}" y2="235" stroke="{TEAL}" stroke-width="2"/>
        <circle cx="{nx+45}" cy="181" r="3.5" fill="{BLUE}"/>
        <circle cx="{nx+75}" cy="215" r="3.5" fill="{TEAL}"/>
        <rect x="{nx}" y="235" width="130" height="44" rx="6" fill="{bgc}" stroke="{col}" stroke-width="1.8"/>
        <text x="{nx+65}" y="254" text-anchor="middle" font-family="{FONT_CN}" font-size="12" font-weight="700" fill="{NAVY}">{l1}</text>
        <text x="{nx+65}" y="271" text-anchor="middle" font-family="{FONT_MONO}" font-size="11" fill="{col}">{l2}</text>
        '''

    # 中卡：I2C 完整写字节时序
    body += card(30, 308, 1140, 260, "B. I2C 典型写操作完整时序（START → 7位地址 → R/W → ACK → 8位数据 → ACK → STOP）", BLUE)

    # 简化精确方波绘制
    segs = [
        ("S", 70, 140, RED_LT, RED, "起始"),
        ("A6", 140, 195, BLUE_LT, BLUE, "地址MSB"),
        ("A5~A1", 195, 315, BLUE_LT, BLUE, "7位地址"),
        ("A0", 315, 370, BLUE_LT, BLUE, "地址LSB"),
        ("R/W", 370, 435, AMBER_LT, AMBER, "0写/1读"),
        ("ACK", 435, 505, GREEN_LT, GREEN, "从机拉低"),
        ("D7", 505, 560, "#F1F5F9", NAVY, "数据MSB"),
        ("D6~D1", 560, 820, "#F1F5F9", NAVY, "数据位(MSB→LSB)"),
        ("D0", 820, 875, "#F1F5F9", NAVY, "数据LSB"),
        ("ACK", 875, 945, GREEN_LT, GREEN, "从机拉低"),
        ("P", 945, 1020, RED_LT, RED, "停止"),
    ]
    for title, xs, xe, bgc, col, sub in segs:
        body += f'<rect x="{xs}" y="352" width="{xe-xs}" height="170" fill="{bgc}" opacity="0.55" stroke="#E2E8F0" stroke-width="0.8"/>'
        body += f'<text x="{(xs+xe)/2}" y="371" text-anchor="middle" font-family="{FONT_MONO}" font-size="12" font-weight="700" fill="{col}">{title}</text>'
        body += f'<text x="{(xs+xe)/2}" y="538" text-anchor="middle" font-family="{FONT_CN}" font-size="10.5" fill="{SLATE}">{sub}</text>'

    # SCL 标签与波形
    body += f'<text x="58" y="410" text-anchor="end" font-family="{FONT_MONO}" font-size="12" font-weight="700" fill="{TEAL}">SCL</text>'
    body += f'<text x="58" y="486" text-anchor="end" font-family="{FONT_MONO}" font-size="12" font-weight="700" fill="{BLUE}">SDA</text>'
    scl_pts = [(70, 392), (125, 392), (125, 424), (150, 424), (150, 392), (185, 392), (185, 424),
               (210, 424), (210, 392), (245, 392), (245, 424), (270, 424), (270, 392), (305, 392), (305, 424),
               (330, 424), (330, 392), (360, 392), (360, 424), (385, 424), (385, 392), (425, 392), (425, 424),
               (450, 424), (450, 392), (495, 392), (495, 424),
               (520, 424), (520, 392), (550, 392), (550, 424), (585, 424), (585, 392), (620, 392), (620, 424),
               (660, 424), (660, 392), (695, 392), (695, 424), (735, 424), (735, 392), (770, 392), (770, 424),
               (810, 424), (810, 392), (865, 392), (865, 424), (890, 424), (890, 392), (935, 392), (935, 424),
               (960, 424), (960, 392), (1020, 392)]
    body += f'<path d="{wave_path(scl_pts)}" fill="none" stroke="{TEAL}" stroke-width="2.6"/>'

    # SDA 波形（START: SCL高时SDA↓；STOP: SCL高时SDA↑；ACK拉低）
    sda_pts = [(70, 464), (105, 464), (105, 498), (140, 498),
               (140, 464), (195, 464), (195, 498), (255, 498), (255, 464), (315, 464), (315, 498),
               (370, 498), (370, 498), (435, 498),  # R/W=0, ACK=0
               (505, 498), (505, 464), (560, 464), (560, 498), (640, 498), (640, 464), (710, 464),
               (710, 498), (780, 498), (780, 464), (875, 464), (875, 498),  # ACK=0
               (945, 498), (988, 498), (988, 464), (1020, 464)]
    body += f'<path d="{wave_path(sda_pts)}" fill="none" stroke="{BLUE}" stroke-width="2.8"/>'
    # 标注 START / STOP 箭头
    body += f'<circle cx="105" cy="481" r="10" fill="none" stroke="{RED}" stroke-width="2"/>'
    body += f'<circle cx="988" cy="481" r="10" fill="none" stroke="{RED}" stroke-width="2"/>'
    body += f'<text x="1040" y="405" font-family="{FONT_CN}" font-size="11.5" font-weight="700" fill="{TEAL}">数据有效性铁律：</text>'
    body += f'<text x="1040" y="425" font-family="{FONT_CN}" font-size="11" fill="{TEXT}">SCL高时 SDA必须稳！</text>'
    body += f'<text x="1040" y="445" font-family="{FONT_CN}" font-size="11" fill="{TEXT}">SCL低时 SDA才准变！</text>'
    body += f'<text x="1040" y="473" font-family="{FONT_CN}" font-size="11" font-weight="700" fill="{RED}">唯一例外：</text>'
    body += f'<text x="1040" y="492" font-family="{FONT_CN}" font-size="11" fill="{RED}">S: SCL高，SDA下降沿</text>'
    body += f'<text x="1040" y="510" font-family="{FONT_CN}" font-size="11" fill="{RED}">P: SCL高，SDA上升沿</text>'

    # 下卡：多主“线与”仲裁
    body += card(30, 586, 1140, 144, "C. 多主机“线与”无损仲裁（谁先输出 0 谁赢，输出 1 者自觉闭嘴退让）", AMBER)
    body += f'''
    <text x="68" y="646" font-family="{FONT_MONO}" font-size="12" font-weight="700" fill="{BLUE}">主机 A 意图</text>
    <text x="68" y="676" font-family="{FONT_MONO}" font-size="12" font-weight="700" fill="{AMBER}">主机 B 意图</text>
    <text x="68" y="708" font-family="{FONT_MONO}" font-size="12" font-weight="700" fill="{RED}">实际 SDA 总线</text>
    '''
    arb = [("1", "1", "1"), ("0", "0", "0"), ("1", "1", "1"), ("0", "1", "0 ★")]
    for idx, (va, vb, vr) in enumerate(arb):
        ax = 210 + idx * 140
        bg_c = RED_LT if idx == 3 else SLATE_LT
        body += f'<rect x="{ax}" y="624" width="126" height="94" rx="4" fill="{bg_c}" stroke="{BORDER}"/>'
        body += f'<text x="{ax+63}" y="646" text-anchor="middle" font-family="{FONT_MONO}" font-size="13" font-weight="700" fill="{BLUE}">{va}</text>'
        body += f'<text x="{ax+63}" y="676" text-anchor="middle" font-family="{FONT_MONO}" font-size="13" font-weight="700" fill="{AMBER}">{vb}</text>'
        body += f'<text x="{ax+63}" y="708" text-anchor="middle" font-family="{FONT_MONO}" font-size="13" font-weight="700" fill="{RED}">{vr}</text>'
    body += f'''
    <rect x="782" y="626" width="366" height="90" rx="6" fill="{GREEN_LT}" stroke="{GREEN}" stroke-width="1.3"/>
    <text x="798" y="650" font-family="{FONT_CN}" font-size="12.5" font-weight="700" fill="#166534">第 4 拍裁决结果（低者胜出）：</text>
    <text x="798" y="673" font-family="{FONT_CN}" font-size="12" fill="{TEXT}">● 主机 A 发 0、总线确实为 0 → <tspan font-weight="700" fill="#166534">赢得总线继续发</tspan></text>
    <text x="798" y="695" font-family="{FONT_CN}" font-size="12" fill="{TEXT}">● 主机 B 想发 1 却回读到 0 → <tspan font-weight="700" fill="{RED}">立刻退避变从机</tspan></text>
    '''
    return svg_wrap(w, h, body)


# ==============================================================================
# 图4：SPI 拓扑 + 四种 CPOL/CPHA 模式
# ==============================================================================
def make_ch04() -> str:
    w, h = 1200, 780
    body = header(w, "图 4-1  SPI 拓扑结构与四种 CPOL / CPHA 工作模式采样边沿全图鉴", "记牢两句话：CPOL 决定“空闲时高还是低”；CPHA 决定“第 1 个边沿还是第 2 个边沿采样”")

    # 上卡：独立片选 vs 菊花链
    body += card(30, 88, 555, 195, "A. 独立片选拓扑（最常用，按 /CS 选人）", BLUE)
    body += f'''
    <rect x="55" y="138" width="120" height="122" rx="6" fill="{BLUE_LT}" stroke="{BLUE}" stroke-width="1.8"/>
    <text x="115" y="182" text-anchor="middle" font-family="{FONT_CN}" font-size="13" font-weight="700" fill="{NAVY}">Master</text>
    <text x="115" y="202" text-anchor="middle" font-family="{FONT_MONO}" font-size="11" fill="{BLUE}">SCLK/MOSI</text>
    <text x="115" y="218" text-anchor="middle" font-family="{FONT_MONO}" font-size="11" fill="{BLUE}">MISO/CS1/2</text>

    <rect x="370" y="132" width="160" height="58" rx="6" fill="{TEAL_LT}" stroke="{TEAL}" stroke-width="1.6"/>
    <text x="450" y="156" text-anchor="middle" font-family="{FONT_CN}" font-size="12" font-weight="700" fill="{NAVY}">Slave 1 (Flash)</text>
    <text x="450" y="176" text-anchor="middle" font-family="{FONT_MONO}" font-size="11" fill="{TEAL}">/CS1 低有效</text>

    <rect x="370" y="208" width="160" height="58" rx="6" fill="{AMBER_LT}" stroke="{AMBER}" stroke-width="1.6"/>
    <text x="450" y="232" text-anchor="middle" font-family="{FONT_CN}" font-size="12" font-weight="700" fill="{NAVY}">Slave 2 (LCD屏)</text>
    <text x="450" y="252" text-anchor="middle" font-family="{FONT_MONO}" font-size="11" fill="{AMBER}">/CS2 低有效</text>

    <line x1="175" y1="150" x2="370" y2="150" stroke="{TEAL}" stroke-width="2" marker-end="url(#arr-teal)"/>
    <line x1="250" y1="150" x2="250" y2="225" stroke="{TEAL}" stroke-width="2"/>
    <line x1="250" y1="225" x2="370" y2="225" stroke="{TEAL}" stroke-width="2" marker-end="url(#arr-teal)"/>
    <text x="268" y="141" text-anchor="middle" font-family="{FONT_MONO}" font-size="10.2" fill="{TEAL}">SCLK/MOSI/MISO 共享</text>
    <line x1="175" y1="172" x2="370" y2="172" stroke="{RED}" stroke-width="1.8" stroke-dasharray="5,3"/>
    <text x="275" y="168" font-family="{FONT_MONO}" font-size="10" fill="{RED}">/CS1</text>
    <line x1="175" y1="248" x2="370" y2="248" stroke="{AMBER}" stroke-width="1.8" stroke-dasharray="5,3"/>
    <text x="275" y="244" font-family="{FONT_MONO}" font-size="10" fill="{AMBER}">/CS2</text>
    '''

    body += card(605, 88, 565, 195, "B. 菊花链拓扑（节省片选线，数据串联接力）", AMBER)
    body += f'''
    <rect x="630" y="144" width="110" height="106" rx="6" fill="{BLUE_LT}" stroke="{BLUE}" stroke-width="1.8"/>
    <text x="685" y="192" text-anchor="middle" font-family="{FONT_CN}" font-size="13" font-weight="700" fill="{NAVY}">Master</text>
    <text x="685" y="212" text-anchor="middle" font-family="{FONT_MONO}" font-size="10.5" fill="{BLUE}">只用 1 个 /CS</text>

    <rect x="815" y="144" width="115" height="72" rx="6" fill="{TEAL_LT}" stroke="{TEAL}" stroke-width="1.6"/>
    <text x="872" y="176" text-anchor="middle" font-family="{FONT_CN}" font-size="12" font-weight="700" fill="{NAVY}">Slave 1</text>
    <text x="872" y="196" text-anchor="middle" font-family="{FONT_MONO}" font-size="10.5" fill="{TEAL}">DI → 移位 → DO</text>

    <rect x="1005" y="144" width="115" height="72" rx="6" fill="{PURPLE_LT}" stroke="{PURPLE}" stroke-width="1.6"/>
    <text x="1062" y="176" text-anchor="middle" font-family="{FONT_CN}" font-size="12" font-weight="700" fill="{NAVY}">Slave 2</text>
    <text x="1062" y="196" text-anchor="middle" font-family="{FONT_MONO}" font-size="10.5" fill="{PURPLE}">DI → 移位 → DO</text>

    <line x1="740" y1="168" x2="815" y2="168" stroke="{BLUE}" stroke-width="2" marker-end="url(#arr-blue)"/>
    <text x="777" y="162" text-anchor="middle" font-family="{FONT_MONO}" font-size="10" fill="{BLUE}">MOSI</text>
    <line x1="930" y1="168" x2="1005" y2="168" stroke="{BLUE}" stroke-width="2" marker-end="url(#arr-blue)"/>
    <path d="M 1120 180 L 1142 180 L 1142 238 L 740 238" fill="none" stroke="{TEAL}" stroke-width="2" marker-end="url(#arr-teal)"/>
    <text x="945" y="256" text-anchor="middle" font-family="{FONT_MONO}" font-size="10.5" fill="{TEAL}">MISO 接力回传（典型：级联 LED 驱动芯片 / 多片移位寄存器）</text>
    '''

    # 下卡：4 种模式波形矩阵
    body += card(30, 302, 1140, 448, "C. 四种 SPI 模式精确时钟波形对照（红箭头 = 采样锁存边沿，蓝虚线 = 数据切换边沿）", TEAL)

    modes = [
        (0, 0, 0, "Mode 0（最主流 90% 芯片）", "空闲低(0) · 第 1 沿(上升沿)采样"),
        (1, 0, 1, "Mode 1", "空闲低(0) · 第 2 沿(下降沿)采样"),
        (2, 1, 0, "Mode 2", "空闲高(1) · 第 1 沿(下降沿)采样"),
        (3, 1, 1, "Mode 3（Flash 常用）", "空闲高(1) · 第 2 沿(上升沿)采样"),
    ]
    for row, (m, cpol, cpha, mtitle, mdesc) in enumerate(modes):
        yy = 362 + row * 94
        body += f'<rect x="50" y="{yy-16}" width="1100" height="82" rx="6" fill="{SLATE_LT if row%2==0 else "#FFFFFF"}" stroke="{BORDER}" stroke-width="1"/>'
        body += f'<text x="68" y="{yy+12}" font-family="{FONT_CN}" font-size="13.5" font-weight="700" fill="{NAVY}">{mtitle}</text>'
        body += f'<text x="68" y="{yy+33}" font-family="{FONT_MONO}" font-size="11.5" fill="{BLUE}">CPOL={cpol}, CPHA={cpha}</text>'
        body += f'<text x="68" y="{yy+52}" font-family="{FONT_CN}" font-size="11" fill="{SLATE}">{mdesc}</text>'

        # 画 4 个完整时钟周期
        xs = 320
        half = 62
        y_hi = yy + 4
        y_lo = yy + 40
        idle_y = y_hi if cpol == 1 else y_lo
        act_y = y_lo if cpol == 1 else y_hi

        pts = [(xs, idle_y), (xs + 35, idle_y)]
        edges_sample = []
        for k in range(4):
            e1 = xs + 35 + k * 2 * half
            e2 = e1 + half
            pts.append((e1, idle_y))
            pts.append((e1, act_y))
            pts.append((e2, act_y))
            pts.append((e2, idle_y))
            edges_sample.append(e1 if cpha == 0 else e2)
            # 数据切换沿
            es = e2 if cpha == 0 else e1
            body += f'<line x1="{es}" y1="{yy-6}" x2="{es}" y2="{yy+54}" stroke="{BLUE_MD}" stroke-width="1" stroke-dasharray="3,3" opacity="0.5"/>'

        pts.append((xs + 35 + 4 * 2 * half + 28, idle_y))
        body += f'<path d="{wave_path(pts)}" fill="none" stroke="{TEAL}" stroke-width="2.6"/>'

        # 采样边沿红箭头
        for se in edges_sample:
            body += f'<line x1="{se}" y1="{yy+55}" x2="{se}" y2="{yy-2}" stroke="{RED}" stroke-width="2" marker-end="url(#arr-red)"/>'
            body += f'<circle cx="{se}" cy="{(y_hi+y_lo)/2}" r="4" fill="{RED}"/>'

        # 数据位块示例
        body += f'<rect x="920" y="{yy+6}" width="210" height="36" rx="4" fill="{AMBER_LT if m in (0,3) else "#FFFFFF"}" stroke="{AMBER if m in (0,3) else BORDER}"/>'
        sample_edge_name = "上升沿 ↑" if ((cpol == 0 and cpha == 0) or (cpol == 1 and cpha == 1)) else "下降沿 ↓"
        body += f'<text x="1025" y="{yy+29}" text-anchor="middle" font-family="{FONT_CN}" font-size="12" font-weight="700" fill="{RED}">采样边沿：{sample_edge_name}</text>'

    return svg_wrap(w, h, body)


# ==============================================================================
# 图5：1-Wire 时隙 + PWM 与舵机控制
# ==============================================================================
def make_ch05() -> str:
    w, h = 1200, 760
    body = header(w, "图 5-1  单总线 1-Wire 微秒级时隙与 PWM 占空比 / 舵机控制波形", "一边是一根线上的极致微秒舞蹈（DS18B20），一边是用高低比例魔法控制世界的脉冲调制")

    # 上卡：1-Wire 复位 + 读写时隙
    body += card(30, 88, 1140, 315, "A. 1-Wire 单总线核心时序（开漏 + 4.7kΩ 上拉，所有交互严格卡死微秒窗口）", BLUE)

    # 复位/存在脉冲
    body += f'<text x="58" y="152" font-family="{FONT_CN}" font-size="13" font-weight="700" fill="{NAVY}">1. 复位与存在检测脉冲</text>'
    rst_pts = [(58, 175), (90, 175), (90, 225), (320, 225), (320, 175), (370, 175), (370, 225), (465, 225), (465, 175), (560, 175)]
    body += f'<path d="{wave_path(rst_pts)}" fill="none" stroke="{BLUE}" stroke-width="2.8"/>'
    body += f'<rect x="90" y="170" width="230" height="60" fill="{BLUE_LT}" opacity="0.4"/>'
    body += f'<rect x="370" y="170" width="95" height="60" fill="{TEAL_LT}" opacity="0.6"/>'
    body += f'<text x="205" y="246" text-anchor="middle" font-family="{FONT_CN}" font-size="11" fill="{BLUE}">主机拉低 480~960μs</text>'
    body += f'<text x="345" y="168" text-anchor="middle" font-family="{FONT_MONO}" font-size="10" fill="{SLATE}">15~60μs</text>'
    body += f'<text x="418" y="246" text-anchor="middle" font-family="{FONT_CN}" font-size="11" font-weight="700" fill="{TEAL}">从机拉低 60~240μs</text>'
    body += f'<text x="512" y="168" text-anchor="middle" font-family="{FONT_CN}" font-size="10" fill="{TEAL}">存在应答!</text>'

    # 写 0 与 写 1
    body += f'<text x="615" y="152" font-family="{FONT_CN}" font-size="13" font-weight="700" fill="{NAVY}">2. 写时隙（每个 ≥60μs）</text>'
    w0_pts = [(615, 175), (635, 175), (635, 225), (815, 225), (815, 175), (845, 175)]
    w1_pts = [(880, 175), (900, 175), (900, 225), (930, 225), (930, 175), (1110, 175)]
    body += f'<path d="{wave_path(w0_pts)}" fill="none" stroke="{RED}" stroke-width="2.8"/>'
    body += f'<path d="{wave_path(w1_pts)}" fill="none" stroke="{GREEN}" stroke-width="2.8"/>'
    body += f'<text x="725" y="246" text-anchor="middle" font-family="{FONT_CN}" font-size="11" fill="{RED}">写 0：拉低保持 60~120μs</text>'
    body += f'<text x="995" y="246" text-anchor="middle" font-family="{FONT_CN}" font-size="11" fill="{GREEN}">写 1：拉低 1~15μs 后释放</text>'

    # 读时隙强调 15μs 黄金采样窗
    body += f'<text x="58" y="294" font-family="{FONT_CN}" font-size="13" font-weight="700" fill="{NAVY}">3. 读时隙（最容易写崩的地方：主机必须在拉低起 15μs 内完成采样！）</text>'
    r_pts_1 = [(58, 312), (105, 312), (105, 362), (145, 362), (145, 312), (560, 312)]
    r_pts_0 = [(615, 312), (662, 312), (662, 362), (960, 362), (960, 312), (1110, 312)]
    body += f'<rect x="105" y="306" width="120" height="62" fill="{AMBER_LT}" stroke="{AMBER}" stroke-width="1" stroke-dasharray="3,3"/>'
    body += f'<rect x="662" y="306" width="120" height="62" fill="{AMBER_LT}" stroke="{AMBER}" stroke-width="1" stroke-dasharray="3,3"/>'
    body += f'<path d="{wave_path(r_pts_1)}" fill="none" stroke="{GREEN}" stroke-width="2.8"/>'
    body += f'<path d="{wave_path(r_pts_0)}" fill="none" stroke="{RED}" stroke-width="2.8"/>'
    body += f'<line x1="205" y1="300" x2="205" y2="375" stroke="{AMBER}" stroke-width="2" marker-end="url(#arr-amber)"/>'
    body += f'<text x="215" y="330" font-family="{FONT_CN}" font-size="11" font-weight="700" fill="{AMBER}">读到 1（采样点 &lt;15μs）</text>'
    body += f'<line x1="762" y1="300" x2="762" y2="375" stroke="{AMBER}" stroke-width="2" marker-end="url(#arr-amber)"/>'
    body += f'<text x="772" y="330" font-family="{FONT_CN}" font-size="11" font-weight="700" fill="{AMBER}">读到 0（从机继续拽低）</text>'
    body += f'<text x="330" y="384" text-anchor="middle" font-family="{FONT_CN}" font-size="11" fill="{SLATE}">整个时隙总时长 ≥60μs，间隔恢复 ≥1μs</text>'
    body += f'<text x="870" y="384" text-anchor="middle" font-family="{FONT_CN}" font-size="11" fill="{SLATE}">注意：关闭全局中断防止延时被拉长！</text>'

    # 下卡：PWM 与舵机
    body += card(30, 422, 1140, 310, "B. PWM 占空比等效电压（左）与经典 50Hz 舵机脉宽控制（右）", AMBER)

    # 左：25% / 50% / 75%
    pwms = [("25% 占空比", 0.25, "等效 ≈ 0.83V", BLUE), ("50% 占空比", 0.50, "等效 ≈ 1.65V", TEAL), ("75% 占空比", 0.75, "等效 ≈ 2.48V", AMBER)]
    for idx, (lbl, duty, eq, col) in enumerate(pwms):
        yy = 486 + idx * 78
        body += f'<text x="58" y="{yy+16}" font-family="{FONT_CN}" font-size="12.5" font-weight="700" fill="{col}">{lbl}</text>'
        body += f'<text x="58" y="{yy+34}" font-family="{FONT_MONO}" font-size="10.5" fill="{SLATE}">{eq}</text>'
        pts = [(165, yy+36)]
        period = 120
        for p in range(3):
            xs = 165 + p * period
            hi_w = period * duty
            pts += [(xs, yy+36), (xs, yy), (xs+hi_w, yy), (xs+hi_w, yy+36), (xs+period, yy+36)]
        body += f'<path d="{wave_path(pts)}" fill="none" stroke="{col}" stroke-width="2.8"/>'
        eq_y = yy + 36 - 36 * duty
        body += f'<line x1="165" y1="{eq_y:.1f}" x2="525" y2="{eq_y:.1f}" stroke="{RED}" stroke-width="1.3" stroke-dasharray="5,4"/>'

    body += f'<text x="345" y="712" text-anchor="middle" font-family="{FONT_CN}" font-size="11.5" fill="{SLATE}">红虚线：经过 RC 低通滤波后的平滑平均电压（按 3.3V 基准）</text>'

    # 分隔线
    body += f'<line x1="575" y1="468" x2="575" y2="710" stroke="{BORDER}" stroke-width="1.5" stroke-dasharray="4,4"/>'

    # 右：舵机 50Hz (20ms 周期)
    servos = [("0°（最左）", 0.5, 40, BLUE), ("90°（居中）", 1.5, 110, TEAL), ("180°（最右）", 2.5, 180, AMBER)]
    body += f'<text x="605" y="478" font-family="{FONT_CN}" font-size="13" font-weight="700" fill="{NAVY}">经典 SG90 / MG996R 舵机控制（固定 50Hz / 20ms 周期）</text>'
    for idx, (lbl, ms, px_w, col) in enumerate(servos):
        yy = 502 + idx * 66
        body += f'<text x="605" y="{yy+24}" font-family="{FONT_CN}" font-size="12" font-weight="700" fill="{col}">{lbl}</text>'
        pts = [(705, yy+34), (705, yy+4), (705+px_w, yy+4), (705+px_w, yy+34), (1135, yy+34)]
        body += f'<path d="{wave_path(pts)}" fill="none" stroke="{col}" stroke-width="2.8"/>'
        body += f'<rect x="705" y="{yy+4}" width="{px_w}" height="30" fill="{col}" opacity="0.14"/>'
        body += f'<text x="{705 + px_w/2}" y="{yy+23}" text-anchor="middle" font-family="{FONT_MONO}" font-size="10.5" font-weight="700" fill="{col}">{ms}ms</text>'
        body += f'<text x="1135" y="{yy+23}" text-anchor="end" font-family="{FONT_MONO}" font-size="10.5" fill="{SLATE}">周期 20ms</text>'
    body += f'<rect x="605" y="688" width="535" height="30" rx="5" fill="{AMBER_LT}" stroke="{AMBER}" stroke-width="1"/>'
    body += f'<text x="872" y="707" text-anchor="middle" font-family="{FONT_CN}" font-size="11.5" fill="{NAVY}">注意：舵机看的是高电平绝对宽度（0.5ms~2.5ms），占空比仅 2.5%~12.5%</text>'

    return svg_wrap(w, h, body)


# ==============================================================================
# 图6：CAN 差分拓扑 + 显性/隐性 + 非破坏性逐位仲裁
# ==============================================================================
def make_ch06() -> str:
    w, h = 1200, 760
    body = header(w, "图 6-1  CAN 总线双端 120Ω 匹配拓扑、差分电平与非破坏性逐位仲裁", "两根双绞线抗住汽车/工业强干扰，凭“显性 0 覆盖隐性 1”实现 ID 越小优先级越高")

    # 上卡：双端 120Ω 拓扑
    body += card(30, 88, 1140, 175, "A. 高速 CAN 标准总线拓扑（双绞线两端各挂一颗 120Ω 终端电阻，形成 60Ω 并联等效负载）", TEAL)
    body += f'''
    <line x1="115" y1="158" x2="1085" y2="158" stroke="{AMBER}" stroke-width="3.2"/>
    <line x1="115" y1="186" x2="1085" y2="186" stroke="{BLUE}" stroke-width="3.2"/>
    <text x="108" y="162" text-anchor="end" font-family="{FONT_MONO}" font-size="12" font-weight="700" fill="{AMBER}">CAN_H</text>
    <text x="108" y="190" text-anchor="end" font-family="{FONT_MONO}" font-size="12" font-weight="700" fill="{BLUE}">CAN_L</text>

    <!-- 左右 120Ω -->
    <rect x="122" y="158" width="16" height="28" fill="{RED_LT}" stroke="{RED}" stroke-width="2"/>
    <text x="130" y="148" text-anchor="middle" font-family="{FONT_MONO}" font-size="11" font-weight="700" fill="{RED}">120Ω</text>
    <rect x="1062" y="158" width="16" height="28" fill="{RED_LT}" stroke="{RED}" stroke-width="2"/>
    <text x="1070" y="148" text-anchor="middle" font-family="{FONT_MONO}" font-size="11" font-weight="700" fill="{RED}">120Ω</text>
    '''
    for idx, (nx, lbl) in enumerate([(220, "节点 A\n电机驱动"), (460, "节点 B\nIMU 传感器"), (700, "节点 C\n主控板")]):
        l1, l2 = lbl.split("\n")
        body += f'''
        <line x1="{nx+40}" y1="158" x2="{nx+40}" y2="208" stroke="{AMBER}" stroke-width="2"/>
        <line x1="{nx+70}" y1="186" x2="{nx+70}" y2="208" stroke="{BLUE}" stroke-width="2"/>
        <rect x="{nx}" y="208" width="118" height="42" rx="6" fill="{BLUE_LT}" stroke="{BLUE}" stroke-width="1.6"/>
        <text x="{nx+59}" y="226" text-anchor="middle" font-family="{FONT_CN}" font-size="12" font-weight="700" fill="{NAVY}">{l1}</text>
        <text x="{nx+59}" y="242" text-anchor="middle" font-family="{FONT_CN}" font-size="10.5" fill="{SLATE}">{l2}</text>
        '''
    body += f'<text x="955" y="232" text-anchor="middle" font-family="{FONT_CN}" font-size="11.5" font-weight="700" fill="{RED}">断电测 H/L 间阻值 ≈ 60Ω 才合格！</text>'

    # 中卡：差分电压波形
    body += card(30, 282, 1140, 210, "B. CAN_H / CAN_L 差分电压与显性（逻辑 0）/ 隐性（逻辑 1）定义", BLUE)
    body += f'''
    <line x1="120" y1="340" x2="800" y2="340" stroke="#E2E8F0" stroke-dasharray="3,3"/>
    <line x1="120" y1="395" x2="800" y2="395" stroke="{SLATE}" stroke-dasharray="5,4"/>
    <line x1="120" y1="450" x2="800" y2="450" stroke="#E2E8F0" stroke-dasharray="3,3"/>
    <text x="110" y="344" text-anchor="end" font-family="{FONT_MONO}" font-size="11.5" fill="{AMBER}">3.5V</text>
    <text x="110" y="399" text-anchor="end" font-family="{FONT_MONO}" font-size="11.5" fill="{SLATE}">2.5V</text>
    <text x="110" y="454" text-anchor="end" font-family="{FONT_MONO}" font-size="11.5" fill="{BLUE}">1.5V</text>

    <!-- 显性背景 -->
    <rect x="220" y="330" width="160" height="135" fill="{AMBER_LT}" opacity="0.6"/>
    <rect x="520" y="330" width="160" height="135" fill="{AMBER_LT}" opacity="0.6"/>

    <!-- CAN_H -->
    <path d="M 120 393 L 220 393 L 232 340 L 368 340 L 380 393 L 520 393 L 532 340 L 668 340 L 680 393 L 800 393" fill="none" stroke="{AMBER}" stroke-width="3"/>
    <!-- CAN_L -->
    <path d="M 120 397 L 220 397 L 232 450 L 368 450 L 380 397 L 520 397 L 532 450 L 668 450 L 680 397 L 800 397" fill="none" stroke="{BLUE}" stroke-width="3"/>

    <text x="170" y="476" text-anchor="middle" font-family="{FONT_CN}" font-size="11.5" fill="{SLATE}">隐性 1 (0V差)</text>
    <text x="300" y="476" text-anchor="middle" font-family="{FONT_CN}" font-size="11.5" font-weight="700" fill="{AMBER}">显性 0 (≈2V差)</text>
    <text x="450" y="476" text-anchor="middle" font-family="{FONT_CN}" font-size="11.5" fill="{SLATE}">隐性 1 (0V差)</text>
    <text x="600" y="476" text-anchor="middle" font-family="{FONT_CN}" font-size="11.5" font-weight="700" fill="{AMBER}">显性 0 (≈2V差)</text>

    <rect x="830" y="330" width="310" height="145" rx="6" fill="{TEAL_LT}" stroke="{TEAL}" stroke-width="1.3"/>
    <text x="846" y="356" font-family="{FONT_CN}" font-size="13" font-weight="700" fill="{TEAL}">为什么双绞差分不怕干扰？</text>
    <text x="846" y="382" font-family="{FONT_CN}" font-size="12" fill="{TEXT}">电磁噪声同时把两根线都抬高 +10V：</text>
    <text x="846" y="406" font-family="{FONT_MONO}" font-size="11.5" fill="{NAVY}">(3.5+10) - (1.5+10) = 2.0V</text>
    <text x="846" y="432" font-family="{FONT_CN}" font-size="12" fill="{TEXT}">收发器只看“差值”→ 干扰完美抵消！</text>
    <text x="846" y="456" font-family="{FONT_CN}" font-size="11.5" fill="{AMBER}">提示：压差 &gt;0.9V 判为显性 0</text>
    '''

    # 下卡：逐位仲裁
    body += card(30, 512, 1140, 220, "C. 非破坏性逐位仲裁示例：节点 A（ID=0x105）vs 节点 B（ID=0x112）同时发送", AMBER)
    bits_a = list("00100000101")
    bits_b = list("00100010010")
    labels = ["ID10", "ID9", "ID8", "ID7", "ID6", "ID5", "ID4★", "ID3", "ID2", "ID1", "ID0"]
    body += f'''
    <text x="64" y="596" font-family="{FONT_CN}" font-size="12" font-weight="700" fill="{BLUE}">节点 A (0x105)</text>
    <text x="64" y="634" font-family="{FONT_CN}" font-size="12" font-weight="700" fill="{AMBER}">节点 B (0x112)</text>
    <text x="64" y="672" font-family="{FONT_CN}" font-size="12" font-weight="700" fill="{TEAL}">实际总线电平</text>
    '''
    for i in range(11):
        bx = 185 + i * 86
        win_a = i > 6
        bg_c = RED_LT if i == 6 else (GREEN_LT if i > 6 else SLATE_LT)
        body += f'<rect x="{bx}" y="556" width="80" height="132" rx="4" fill="{bg_c}" stroke="{RED if i==6 else BORDER}" stroke-width="{2 if i==6 else 1}"/>'
        body += f'<text x="{bx+40}" y="574" text-anchor="middle" font-family="{FONT_MONO}" font-size="10.5" font-weight="700" fill="{RED if i==6 else SLATE}">{labels[i]}</text>'
        body += f'<text x="{bx+40}" y="598" text-anchor="middle" font-family="{FONT_MONO}" font-size="14" font-weight="700" fill="{BLUE}">{bits_a[i]}</text>'
        b_txt = bits_b[i] if i <= 6 else "退出"
        body += f'<text x="{bx+40}" y="636" text-anchor="middle" font-family="{FONT_MONO if i<=6 else FONT_CN}" font-size="{14 if i<=6 else 11}" font-weight="700" fill="{RED if i==6 else (AMBER if i<6 else SLATE)}">{b_txt}</text>'
        bus_txt = bits_a[i]
        body += f'<text x="{bx+40}" y="674" text-anchor="middle" font-family="{FONT_MONO}" font-size="14" font-weight="700" fill="{TEAL}">{bus_txt}</text>'
    body += f'<text x="600" y="713" text-anchor="middle" font-family="{FONT_CN}" font-size="12" fill="{NAVY}">在 <tspan font-weight="700" fill="{RED}">ID4</tspan> 位，节点 A 发显性 <tspan font-weight="700">0</tspan>、节点 B 发隐性 <tspan font-weight="700">1</tspan>；总线表现为 <tspan font-weight="700">0</tspan> → B 瞬间退出等待下一帧，A 帧毫发无损零重传！</text>'
    return svg_wrap(w, h, body)


# ==============================================================================
# 图7：I2S 音频三格式对比
# ==============================================================================
def make_ch07() -> str:
    w, h = 1200, 740
    body = header(w, "图 7-1  I2S 数字音频四线架构与三种常见数据对齐格式波形对比", "看清飞利浦标准“WS 跳变后故意空等 1 个 SCK 节拍再送 MSB”的经典设计")

    # 上卡：I2S 4线连接
    body += card(30, 88, 1140, 145, "A. I2S 典型四线连接（MCLK 可选用于高保真 Codec 内部锁相环与滤波器）", TEAL)
    body += f'''
    <rect x="85" y="138" width="220" height="78" rx="8" fill="{BLUE_LT}" stroke="{BLUE}" stroke-width="2"/>
    <text x="195" y="170" text-anchor="middle" font-family="{FONT_CN}" font-size="14" font-weight="700" fill="{NAVY}">主控芯片 (MCU / SoC)</text>
    <text x="195" y="194" text-anchor="middle" font-family="{FONT_CN}" font-size="11.5" fill="{BLUE}">I2S 控制器（音频主机）</text>

    <rect x="895" y="138" width="220" height="78" rx="8" fill="{TEAL_LT}" stroke="{TEAL}" stroke-width="2"/>
    <text x="1005" y="170" text-anchor="middle" font-family="{FONT_CN}" font-size="14" font-weight="700" fill="{NAVY}">音频 Codec / 数字功放</text>
    <text x="1005" y="194" text-anchor="middle" font-family="{FONT_CN}" font-size="11.5" fill="{TEAL}">如 ES8388 / MAX98357A</text>
    '''
    wires = [
        (148, "MCLK（主时钟，通常 256×fs，如 12.288MHz）", PURPLE, True),
        (168, "SCK / BCLK（位时钟 = fs × 位深 × 2）", TEAL, False),
        (188, "WS / LRCLK（声道选择：低=左声道 / 高=右声道）", AMBER, False),
        (208, "SD / DIN / DOUT（串行 PCM 音频数据，MSB 先发）", BLUE, False),
    ]
    for wy, wlabel, wcol, dashed in wires:
        dash = ' stroke-dasharray="6,4"' if dashed else ""
        body += f'<line x1="305" y1="{wy}" x2="895" y2="{wy}" stroke="{wcol}" stroke-width="2.2"{dash} marker-end="url(#arr-blue)"/>'
        body += f'<rect x="410" y="{wy-10}" width="380" height="18" fill="#FFFFFF" opacity="0.9"/>'
        body += f'<text x="600" y="{wy+4}" text-anchor="middle" font-family="{FONT_CN}" font-size="11.5" font-weight="700" fill="{wcol}">{wlabel}</text>'

    # 下卡：三种格式对比
    body += card(30, 252, 1140, 460, "B. 三大对齐格式逐位对比（以 16-bit/槽位简化演示 6 个有效位 D5~D0）", BLUE)

    def draw_i2s_fmt(y0, title, desc, shift_bits, accent):
        body_part = f'''
        <rect x="52" y="{y0}" width="1096" height="122" rx="6" fill="{SLATE_LT}" stroke="{BORDER}"/>
        <text x="70" y="{y0+23}" font-family="{FONT_CN}" font-size="13.5" font-weight="700" fill="{accent}">{title}</text>
        <text x="360" y="{y0+23}" font-family="{FONT_CN}" font-size="11.5" fill="{SLATE}">{desc}</text>
        <text x="108" y="{y0+50}" text-anchor="end" font-family="{FONT_MONO}" font-size="11.5" font-weight="700" fill="{TEAL}">SCK</text>
        <text x="108" y="{y0+78}" text-anchor="end" font-family="{FONT_MONO}" font-size="11.5" font-weight="700" fill="{AMBER}">WS</text>
        <text x="108" y="{y0+106}" text-anchor="end" font-family="{FONT_MONO}" font-size="11.5" font-weight="700" fill="{BLUE}">SD</text>
        '''
        cell = 62
        xs = 122
        # SCK 16 half cells
        sck_pts = [(xs, y0+54)]
        for k in range(16):
            cx = xs + k * cell
            sck_pts += [(cx, y0+54), (cx, y0+36), (cx+cell/2, y0+36), (cx+cell/2, y0+54), (cx+cell, y0+54)]
        body_part += f'<path d="{wave_path(sck_pts)}" fill="none" stroke="{TEAL}" stroke-width="2"/>'
        # WS: 前8拍低(左)，后8拍高(右)
        ws_pts = [(xs, y0+84), (xs+8*cell, y0+84), (xs+8*cell, y0+66), (xs+16*cell, y0+66)]
        body_part += f'<path d="{wave_path(ws_pts)}" fill="none" stroke="{AMBER}" stroke-width="2.6"/>'
        body_part += f'<text x="{xs+4*cell}" y="{y0+79}" text-anchor="middle" font-family="{FONT_CN}" font-size="10.5" fill="{AMBER}">左声道 (Left)</text>'
        body_part += f'<text x="{xs+12*cell}" y="{y0+80}" text-anchor="middle" font-family="{FONT_CN}" font-size="10.5" fill="{AMBER}">右声道 (Right)</text>'

        # 数据槽位
        for ch_idx in range(2):
            base = ch_idx * 8
            for b in range(8):
                bx = xs + (base + b) * cell
                if shift_bits == 1:  # Philips: 延迟 1 个 SCK
                    if b == 0:
                        txt, fillc = "LSB*", "#E2E8F0"
                    elif 1 <= b <= 6:
                        txt, fillc = f"D{6-b}", BLUE_LT
                    else:
                        txt, fillc = "0", "#F8FAFC"
                elif shift_bits == 0:  # Left-Justified
                    if b <= 5:
                        txt, fillc = f"D{5-b}", TEAL_LT
                    else:
                        txt, fillc = "0", "#F8FAFC"
                else:  # Right-Justified
                    if b >= 2:
                        txt, fillc = f"D{7-b}", AMBER_LT
                    else:
                        txt, fillc = "0", "#F8FAFC"
                body_part += f'<rect x="{bx+2}" y="{y0+90}" width="{cell-4}" height="24" rx="3" fill="{fillc}" stroke="{accent if txt.startswith("D") else BORDER}"/>'
                body_part += f'<text x="{bx+cell/2}" y="{y0+106}" text-anchor="middle" font-family="{FONT_MONO}" font-size="10.5" font-weight="700" fill="{NAVY if txt.startswith("D") else SLATE}">{txt}</text>'
        return body_part

    body += draw_i2s_fmt(302, "1. 飞利浦标准（Philips I2S，最常见）", "WS 跳变后故意延迟 1 个 SCK 周期才出现最高位 MSB（解决不同芯片位宽差）", 1, BLUE)
    body += draw_i2s_fmt(438, "2. 左对齐格式（Left-Justified / MSB）", "WS 跳变沿立刻跟上 MSB；多出来未用完的低位补 0", 0, TEAL)
    body += draw_i2s_fmt(574, "3. 右对齐格式（Right-Justified / LSB）", "数据紧贴下一个 WS 跳变沿收尾；前面高位空闲处补 0（需事先约定精确位深）", 2, AMBER)
    return svg_wrap(w, h, body)


# ==============================================================================
# 图8：USB 速度识别 + NRZI 位填充 + 枚举流程
# ==============================================================================
def make_ch08() -> str:
    w, h = 1200, 760
    body = header(w, "图 8-1  USB 物理层速度识别、NRZI 编码与位填充及主机枚举全流程", "揭开“插上 USB 电脑怎么瞬间认出鼠标还是 U 盘”的神秘面纱")

    # 左上：速度识别
    body += card(30, 88, 540, 260, "A. 插入瞬间如何识别低速 / 全速？（1.5kΩ 上拉魔法）", TEAL)
    body += f'''
    <!-- 主机 -->
    <rect x="52" y="148" width="145" height="145" rx="6" fill="{BLUE_LT}" stroke="{BLUE}" stroke-width="1.8"/>
    <text x="124" y="176" text-anchor="middle" font-family="{FONT_CN}" font-size="13" font-weight="700" fill="{NAVY}">USB 主机</text>
    <text x="124" y="196" text-anchor="middle" font-family="{FONT_CN}" font-size="11" fill="{SLATE}">D+/D- 各下拉</text>
    <text x="124" y="214" text-anchor="middle" font-family="{FONT_MONO}" font-size="11.5" font-weight="700" fill="{BLUE}">15kΩ → GND</text>
    <text x="124" y="246" text-anchor="middle" font-family="{FONT_CN}" font-size="10.5" fill="{SLATE}">空载时均为 0V</text>

    <line x1="197" y1="185" x2="365" y2="185" stroke="{GREEN}" stroke-width="2.6"/>
    <text x="280" y="177" text-anchor="middle" font-family="{FONT_MONO}" font-size="12" font-weight="700" fill="{GREEN}">D+ (DP)</text>
    <line x1="197" y1="250" x2="365" y2="250" stroke="{AMBER}" stroke-width="2.6"/>
    <text x="280" y="242" text-anchor="middle" font-family="{FONT_MONO}" font-size="12" font-weight="700" fill="{AMBER}">D- (DM)</text>

    <!-- 设备上拉 -->
    <rect x="365" y="148" width="185" height="145" rx="6" fill="{TEAL_LT}" stroke="{TEAL}" stroke-width="1.8"/>
    <text x="458" y="174" text-anchor="middle" font-family="{FONT_CN}" font-size="13" font-weight="700" fill="{NAVY}">USB 设备</text>
    <text x="458" y="200" text-anchor="middle" font-family="{FONT_CN}" font-size="11.5" fill="{GREEN}">全速 12Mbps：D+ 接</text>
    <text x="458" y="218" text-anchor="middle" font-family="{FONT_MONO}" font-size="11.5" font-weight="700" fill="{GREEN}">1.5kΩ → 3.3V</text>
    <line x1="382" y1="232" x2="532" y2="232" stroke="{BORDER}"/>
    <text x="458" y="254" text-anchor="middle" font-family="{FONT_CN}" font-size="11.5" fill="{AMBER}">低速 1.5Mbps：D- 接</text>
    <text x="458" y="272" text-anchor="middle" font-family="{FONT_MONO}" font-size="11.5" font-weight="700" fill="{AMBER}">1.5kΩ → 3.3V</text>

    <text x="300" y="325" text-anchor="middle" font-family="{FONT_CN}" font-size="11.5" fill="{SLATE}">注：高速 480Mbps 先按全速 D+ 上拉接入，再通过 Chirp K/J 握手升级</text>
    '''

    # 右上：NRZI + 位填充
    body += card(590, 88, 580, 260, "B. NRZI 编码与位填充（逢 0 翻转，逢 1 保持，连 6 个 1 插 0）", AMBER)
    raw = ["1", "1", "1", "1", "1", "1", "0*", "1", "0", "1"]
    nrzi = [1, 1, 1, 1, 1, 1, 0, 0, 1, 1]
    x0, cw = 625, 51
    body += f'<text x="618" y="168" font-family="{FONT_CN}" font-size="11.5" font-weight="700" fill="{NAVY}">原始位流</text>'
    for i, b in enumerate(raw):
        bx = x0 + i * cw
        is_stuff = b == "0*"
        body += f'<rect x="{bx}" y="180" width="{cw-4}" height="32" rx="4" fill="{RED_LT if is_stuff else BLUE_LT}" stroke="{RED if is_stuff else BLUE_MD}"/>'
        body += f'<text x="{bx+(cw-4)/2}" y="201" text-anchor="middle" font-family="{FONT_MONO}" font-size="12" font-weight="700" fill="{RED if is_stuff else BLUE}">{b}</text>'
    body += f'<text x="618" y="238" font-family="{FONT_CN}" font-size="11.5" font-weight="700" fill="{TEAL}">NRZI 线上电平（逢 0 必翻！）</text>'
    pts = []
    for i, v in enumerate(nrzi):
        bx = x0 + i * cw
        yy = 252 if v == 1 else 292
        if i == 0:
            pts.append((bx, yy))
        else:
            py = 252 if nrzi[i-1] == 1 else 292
            if py != yy:
                pts.append((bx, py))
                pts.append((bx, yy))
        pts.append((bx + cw, yy))
    body += f'<path d="{wave_path(pts)}" fill="none" stroke="{TEAL}" stroke-width="3"/>'
    body += f'<text x="880" y="325" text-anchor="middle" font-family="{FONT_CN}" font-size="11.5" fill="{RED}">0* = 硬件自动强行塞入的填充位，强迫制造一次翻转，防接收时钟跑偏！</text>'

    # 下卡：枚举 8 步流程
    body += card(30, 368, 1140, 360, "C. USB 设备枚举全过程（从通电插入到操作系统加载对应驱动的 8 个关键瞬间）", BLUE)
    steps = [
        ("1. 上电检测", "5V VBUS 通电\n主机测到 D+/D- 拉高", BLUE),
        ("2. 消抖复位", "等待 ≥100ms 稳定\n主机拉低发送 Reset", TEAL),
        ("3. 默认地址 0", "设备重置为地址 0\n开启 EP0 控制端点", AMBER),
        ("4. 查最大包长", "GET_DESCRIPTOR\n先读前 8 字节摸底", BLUE),
        ("5. 分配新地址", "再次 Reset 后下发\nSET_ADDRESS(如 0x05)", PURPLE),
        ("6. 读完整简历", "读设备/配置/接口/\n端点/字符串描述符", TEAL),
        ("7. 匹配驱动", "OS 核对 VID/PID 与\n类代码(HID/MSC/CDC)", AMBER),
        ("8. 配置就绪", "下发 SET_CONFIG\n正式开始业务通信!", GREEN),
    ]
    for i, (t, desc, col) in enumerate(steps):
        row = i // 4
        col_i = i % 4
        sx = 60 + col_i * 274
        sy = 432 + row * 145
        body += f'<rect x="{sx}" y="{sy}" width="242" height="106" rx="10" fill="{SLATE_LT}" stroke="{col}" stroke-width="2"/>'
        body += f'<rect x="{sx}" y="{sy}" width="242" height="32" rx="10" fill="{col}"/>'
        body += f'<rect x="{sx}" y="{sy+18}" width="242" height="14" fill="{col}"/>'
        body += f'<text x="{sx+121}" y="{sy+22}" text-anchor="middle" font-family="{FONT_CN}" font-size="13.5" font-weight="700" fill="#FFFFFF">{t}</text>'
        l1, l2 = desc.split("\n")
        body += f'<text x="{sx+121}" y="{sy+62}" text-anchor="middle" font-family="{FONT_CN}" font-size="12" fill="{TEXT}">{l1}</text>'
        body += f'<text x="{sx+121}" y="{sy+84}" text-anchor="middle" font-family="{FONT_CN}" font-size="11.5" fill="{SLATE}">{l2}</text>'
        if col_i < 3:
            body += f'<line x1="{sx+242}" y1="{sy+53}" x2="{sx+274}" y2="{sy+53}" stroke="{BLUE}" stroke-width="2.2" marker-end="url(#arr-blue)"/>'
    # 换行箭头 4 -> 5
    body += f'<path d="M 1003 538 L 1003 558 L 181 558 L 181 577" fill="none" stroke="{TEAL}" stroke-width="2" stroke-dasharray="6,4" marker-end="url(#arr-teal)"/>'
    return svg_wrap(w, h, body)


# ==============================================================================
# 图9：JTAG vs SWD
# ==============================================================================
def make_ch09() -> str:
    w, h = 1200, 720
    body = header(w, "图 9-1  JTAG 菊花链架构 vs ARM SWD 两线精简调试协议包结构", "理解下载器到底靠哪几根线实现“暂停 CPU、打断点、单步执行与读写内存”")

    # 左卡：JTAG
    body += card(30, 88, 555, 600, "A. JTAG（IEEE 1149.1）：4~5 线菊花链 + 边界扫描", BLUE)
    body += f'''
    <rect x="65" y="150" width="115" height="165" rx="6" fill="{BLUE_LT}" stroke="{BLUE}" stroke-width="2"/>
    <text x="122" y="218" text-anchor="middle" font-family="{FONT_CN}" font-size="13" font-weight="700" fill="{NAVY}">调试器</text>
    <text x="122" y="238" text-anchor="middle" font-family="{FONT_MONO}" font-size="11" fill="{BLUE}">J-Link</text>
    <text x="122" y="255" text-anchor="middle" font-family="{FONT_MONO}" font-size="11" fill="{BLUE}">OpenOCD</text>

    <rect x="255" y="150" width="120" height="120" rx="6" fill="{TEAL_LT}" stroke="{TEAL}" stroke-width="1.8"/>
    <text x="315" y="192" text-anchor="middle" font-family="{FONT_CN}" font-size="12.5" font-weight="700" fill="{NAVY}">芯片 1</text>
    <text x="315" y="212" text-anchor="middle" font-family="{FONT_MONO}" font-size="10.5" fill="{TEAL}">TAP 状态机</text>
    <text x="315" y="230" text-anchor="middle" font-family="{FONT_MONO}" font-size="10.5" fill="{SLATE}">IR / DR 移位</text>

    <rect x="430" y="150" width="120" height="120" rx="6" fill="{PURPLE_LT}" stroke="{PURPLE}" stroke-width="1.8"/>
    <text x="490" y="192" text-anchor="middle" font-family="{FONT_CN}" font-size="12.5" font-weight="700" fill="{NAVY}">芯片 2</text>
    <text x="490" y="212" text-anchor="middle" font-family="{FONT_MONO}" font-size="10.5" fill="{PURPLE}">FPGA / MCU</text>
    <text x="490" y="230" text-anchor="middle" font-family="{FONT_MONO}" font-size="10.5" fill="{SLATE}">TAP 菊花链</text>

    <line x1="180" y1="175" x2="255" y2="175" stroke="{BLUE}" stroke-width="2" marker-end="url(#arr-blue)"/>
    <text x="218" y="168" text-anchor="middle" font-family="{FONT_MONO}" font-size="10.5" fill="{BLUE}">TDI</text>
    <line x1="375" y1="175" x2="430" y2="175" stroke="{BLUE}" stroke-width="2" marker-end="url(#arr-blue)"/>
    <text x="402" y="168" text-anchor="middle" font-family="{FONT_MONO}" font-size="10" fill="{BLUE}">TDO→</text>
    <path d="M 550 175 L 568 175 L 568 308 L 180 308" fill="none" stroke="{TEAL}" stroke-width="2" marker-end="url(#arr-teal)"/>
    <text x="380" y="325" text-anchor="middle" font-family="{FONT_MONO}" font-size="11" fill="{TEAL}">TDO（接力回传到调试器）</text>

    <!-- TCK/TMS 走芯片下方总线，避免穿过文字 -->
    <line x1="180" y1="280" x2="490" y2="280" stroke="{AMBER}" stroke-width="1.6" stroke-dasharray="4,3"/>
    <line x1="300" y1="280" x2="300" y2="270" stroke="{AMBER}" stroke-width="1.5"/>
    <line x1="475" y1="280" x2="475" y2="270" stroke="{AMBER}" stroke-width="1.5"/>
    <text x="218" y="276" text-anchor="middle" font-family="{FONT_MONO}" font-size="10" fill="{AMBER}">TCK</text>
    <line x1="180" y1="294" x2="508" y2="294" stroke="{RED}" stroke-width="1.6" stroke-dasharray="4,3"/>
    <line x1="330" y1="294" x2="330" y2="270" stroke="{RED}" stroke-width="1.5"/>
    <line x1="508" y1="294" x2="508" y2="270" stroke="{RED}" stroke-width="1.5"/>
    <text x="218" y="291" text-anchor="middle" font-family="{FONT_MONO}" font-size="10" fill="{RED}">TMS</text>

    <!-- 边界扫描说明框 -->
    <rect x="65" y="346" width="490" height="314" rx="8" fill="{SLATE_LT}" stroke="{BORDER}"/>
    <text x="86" y="376" font-family="{FONT_CN}" font-size="13.5" font-weight="700" fill="{NAVY}">JTAG 的两大杀手级能力：</text>
    <text x="86" y="406" font-family="{FONT_CN}" font-size="12" fill="{TEXT}">1. <tspan font-weight="700" fill="{BLUE}">多芯片菊花链</tspan>：一块主板上有 CPU + FPGA + DSP，</text>
    <text x="102" y="428" font-family="{FONT_CN}" font-size="12" fill="{TEXT}">只需引出一个 JTAG 座子就能串起所有芯片调试。</text>
    <text x="86" y="460" font-family="{FONT_CN}" font-size="12" fill="{TEXT}">2. <tspan font-weight="700" fill="{TEAL}">边界扫描（Boundary Scan）</tspan>：把芯片每个外部引脚</text>
    <text x="102" y="482" font-family="{FONT_CN}" font-size="12" fill="{TEXT}">串成一个虚拟移位链，不写固件就能测试 PCB 虚焊/短路！</text>

    <rect x="86" y="510" width="448" height="128" rx="6" fill="{BLUE_LT}" stroke="{BLUE_MD}"/>
    <text x="104" y="536" font-family="{FONT_CN}" font-size="12.5" font-weight="700" fill="{NAVY}">核心信号一览：</text>
    <text x="104" y="560" font-family="{FONT_MONO}" font-size="11.5" fill="{TEXT}">TCK  : 同步测试时钟（调试器提供）</text>
    <text x="104" y="582" font-family="{FONT_MONO}" font-size="11.5" fill="{TEXT}">TMS  : 模式选择（驱动 16 状态 TAP 状态机跳转）</text>
    <text x="104" y="604" font-family="{FONT_MONO}" font-size="11.5" fill="{TEXT}">TDI/O: 串行数据输入 / 输出（串联移位寄存器）</text>
    <text x="104" y="626" font-family="{FONT_MONO}" font-size="11.5" fill="{SLATE}">TRST : 可选复位引脚（连续5拍 TMS=1 也能软复位）</text>
    '''

    # 右卡：ARM SWD
    body += card(605, 88, 565, 600, "B. ARM SWD（Serial Wire Debug）：仅需 2 根线的极简神器", TEAL)
    body += f'''
    <rect x="640" y="150" width="150" height="110" rx="8" fill="{TEAL_LT}" stroke="{TEAL}" stroke-width="2"/>
    <text x="715" y="198" text-anchor="middle" font-family="{FONT_CN}" font-size="13.5" font-weight="700" fill="{NAVY}">ST-Link / DAPLink</text>
    <text x="715" y="220" text-anchor="middle" font-family="{FONT_CN}" font-size="11" fill="{TEAL}">USB 转 SWD 调试器</text>

    <rect x="980" y="150" width="150" height="110" rx="8" fill="{BLUE_LT}" stroke="{BLUE}" stroke-width="2"/>
    <text x="1055" y="198" text-anchor="middle" font-family="{FONT_CN}" font-size="13.5" font-weight="700" fill="{NAVY}">Cortex-M MCU</text>
    <text x="1055" y="220" text-anchor="middle" font-family="{FONT_MONO}" font-size="11" fill="{BLUE}">DP → AHB-AP → 内存</text>

    <line x1="790" y1="184" x2="980" y2="184" stroke="{TEAL}" stroke-width="2.6" marker-end="url(#arr-teal)"/>
    <text x="885" y="176" text-anchor="middle" font-family="{FONT_MONO}" font-size="11.5" font-weight="700" fill="{TEAL}">SWCLK (单向时钟)</text>
    <line x1="790" y1="224" x2="980" y2="224" stroke="{AMBER}" stroke-width="2.6" marker-start="url(#arr-amber)" marker-end="url(#arr-amber)"/>
    <text x="885" y="242" text-anchor="middle" font-family="{FONT_MONO}" font-size="11.5" font-weight="700" fill="{AMBER}">SWDIO (双向半双工)</text>
    <text x="885" y="280" text-anchor="middle" font-family="{FONT_CN}" font-size="11" fill="{SLATE}">+ GND + VCC参考 + 可选 NRST(救砖神器)</text>

    <!-- SWD 典型一次读/写数据包 -->
    <text x="640" y="314" font-family="{FONT_CN}" font-size="13.5" font-weight="700" fill="{NAVY}">SWD 一次 32 位寄存器传输包结构：</text>
    '''
    pkts = [
        ("Header\n8 bit", "主机发请求", 110, BLUE, BLUE_LT),
        ("Trn", "换向", 42, SLATE, SLATE_LT),
        ("ACK\n3 bit", "OK/WAIT", 68, GREEN, GREEN_LT),
        ("Data Payload\n32 bit (LSB先)", "读或写 1 个字", 172, AMBER, AMBER_LT),
        ("P\n1b", "奇偶", 44, PURPLE, PURPLE_LT),
        ("Trn", "换向", 42, SLATE, SLATE_LT),
    ]
    px = 640
    for title, sub, pw, col, bgc in pkts:
        body += f'<rect x="{px}" y="334" width="{pw}" height="68" rx="4" fill="{bgc}" stroke="{col}" stroke-width="1.6"/>'
        lines = title.split("\n")
        if len(lines) == 2:
            body += f'<text x="{px+pw/2}" y="362" text-anchor="middle" font-family="{FONT_MONO}" font-size="11" font-weight="700" fill="{col}">{lines[0]}</text>'
            body += f'<text x="{px+pw/2}" y="381" text-anchor="middle" font-family="{FONT_MONO}" font-size="10.5" fill="{col}">{lines[1]}</text>'
        else:
            body += f'<text x="{px+pw/2}" y="372" text-anchor="middle" font-family="{FONT_MONO}" font-size="10.5" font-weight="700" fill="{col}">{lines[0]}</text>'
        body += f'<text x="{px+pw/2}" y="420" text-anchor="middle" font-family="{FONT_CN}" font-size="10" fill="{SLATE}">{sub}</text>'
        px += pw + 4

    body += f'''
    <rect x="640" y="452" width="490" height="208" rx="6" fill="{AMBER_LT}" stroke="{AMBER}" stroke-width="1.3"/>
    <text x="660" y="480" font-family="{FONT_CN}" font-size="13" font-weight="700" fill="{AMBER}">新手救砖秘籍：SWD 突然连不上了怎么办？</text>
    <text x="660" y="510" font-family="{FONT_CN}" font-size="12" fill="{TEXT}">常见原因：代码把 <tspan font-family="{FONT_MONO}" font-weight="700">PA13/PA14 (SWDIO/SWCLK)</tspan> 误配成了</text>
    <text x="660" y="532" font-family="{FONT_CN}" font-size="12" fill="{TEXT}">普通 GPIO、芯片进入了深度休眠低功耗模式、或主时钟配崩。</text>
    <text x="660" y="566" font-family="{FONT_CN}" font-size="12" font-weight="700" fill="{GREEN}">✅ 标准救砖三步法（Connect Under Reset）：</text>
    <text x="660" y="592" font-family="{FONT_CN}" font-size="11.8" fill="{TEXT}">1. 手按住板子 <tspan font-family="{FONT_MONO}">NRST</tspan> 复位键不松（让芯片停在刚上电默认态）；</text>
    <text x="660" y="616" font-family="{FONT_CN}" font-size="11.8" fill="{TEXT}">2. 电脑点击“下载 / 全片擦除”；</text>
    <text x="660" y="640" font-family="{FONT_CN}" font-size="11.8" fill="{TEXT}">3. 瞬间松开复位键，趁错误代码还没运行前夺回控制权！</text>
    '''
    return svg_wrap(w, h, body)


# ==============================================================================
# 图10：速率-距离对数象限 + 信号完整性畸变
# ==============================================================================
def make_ch10() -> str:
    w, h = 1200, 740
    body = header(w, "图 10-1  主流嵌入式协议“速率—距离”分布象限与典型信号完整性畸变", "选型看懂全局权衡，调试看懂方波为什么会“变圆”或“长尖刺”")

    # 左卡：对数坐标散点图
    body += card(30, 88, 630, 620, "A. 典型速率 vs 传输距离对数象限图（工程经验范围）", BLUE)
    ox, oy, pw, ph = 115, 625, 495, 455
    # 网格
    dists = [("0.1m", 0), ("1m", 1), ("10m", 2), ("100m", 3), ("1km", 4)]
    speeds = [("10k", 0), ("100k", 1), ("1M", 2), ("10M", 3), ("100M", 4), ("500M+", 5)]
    for lbl, i in dists:
        xx = ox + i * (pw / 4)
        body += f'<line x1="{xx}" y1="{oy-ph}" x2="{xx}" y2="{oy}" stroke="#E2E8F0" stroke-dasharray="3,4"/>'
        body += f'<text x="{xx}" y="{oy+20}" text-anchor="middle" font-family="{FONT_MONO}" font-size="11" fill="{SLATE}">{lbl}</text>'
    for lbl, j in speeds:
        yy = oy - j * (ph / 5)
        body += f'<line x1="{ox}" y1="{yy}" x2="{ox+pw}" y2="{yy}" stroke="#E2E8F0" stroke-dasharray="3,4"/>'
        body += f'<text x="{ox-10}" y="{yy+4}" text-anchor="end" font-family="{FONT_MONO}" font-size="11" fill="{SLATE}">{lbl}</text>'
    body += f'<line x1="{ox}" y1="{oy}" x2="{ox+pw+15}" y2="{oy}" stroke="{NAVY}" stroke-width="2" marker-end="url(#arr-blue)"/>'
    body += f'<line x1="{ox}" y1="{oy}" x2="{ox}" y2="{oy-ph-15}" stroke="{NAVY}" stroke-width="2" marker-end="url(#arr-blue)"/>'
    body += f'<text x="{ox+pw/2}" y="{oy+46}" text-anchor="middle" font-family="{FONT_CN}" font-size="12.5" font-weight="700" fill="{NAVY}">典型可靠传输距离（对数刻度）</text>'
    body += f'<text x="58" y="{oy-ph/2}" text-anchor="middle" transform="rotate(-90 58 {oy-ph/2})" font-family="{FONT_CN}" font-size="12.5" font-weight="700" fill="{NAVY}">常见比特率 bps（对数刻度）</text>'

    bubbles = [
        (0.5, 0.25, "1-Wire", "16kbps", AMBER, 30),
        (0.7, 1.35, "I2C", "100k~1M", TEAL, 34),
        (0.45, 3.1, "SPI/QSPI", "10~100M", BLUE, 40),
        (0.55, 2.25, "I2S", "1~12M", PURPLE, 28),
        (0.95, 1.65, "UART TTL", "9.6k~1M", BLUE_MD, 32),
        (2.15, 0.9, "RS-232", "≤115k", SLATE, 28),
        (3.75, 1.2, "RS-485", "≤10M/1.2km", GREEN, 42),
        (2.65, 2.05, "CAN/FD", "0.5~5M", RED, 38),
        (1.65, 4.45, "USB 2.0", "480Mbps", "#0284C7", 36),
    ]
    for dx, sy, name, sub, col, rad in bubbles:
        cx = ox + dx * (pw / 4)
        cy = oy - sy * (ph / 5)
        body += f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{rad}" fill="{col}" opacity="0.16" stroke="{col}" stroke-width="2"/>'
        body += f'<text x="{cx:.1f}" y="{cy-2:.1f}" text-anchor="middle" font-family="{FONT_MONO}" font-size="11.5" font-weight="700" fill="{col}">{name}</text>'
        body += f'<text x="{cx:.1f}" y="{cy+13:.1f}" text-anchor="middle" font-family="{FONT_CN}" font-size="9.5" fill="{TEXT}">{sub}</text>'

    # 右卡：信号完整性畸变
    body += card(680, 88, 490, 620, "B. 现实世界的信号长什么样？（理想 vs 畸变）", RED)
    # 1 理想方波
    body += f'''
    <text x="708" y="156" font-family="{FONT_CN}" font-size="13" font-weight="700" fill="{GREEN}">1. 理想数字方波（课本里的童话）</text>
    <path d="M 708 242 L 770 242 L 770 176 L 970 176 L 970 242 L 1130 242" fill="none" stroke="{GREEN}" stroke-width="3"/>
    <text x="920" y="264" text-anchor="middle" font-family="{FONT_CN}" font-size="11.5" fill="{SLATE}">瞬间垂直跃变，零延迟、零过冲、零抖动</text>
    <line x1="708" y1="286" x2="1140" y2="286" stroke="{BORDER}"/>
    '''
    # 2 RC 边沿变缓
    body += f'''
    <text x="708" y="318" font-family="{FONT_CN}" font-size="13" font-weight="700" fill="{AMBER}">2. RC 充电边沿变缓（上拉太大 / 寄生电容太大）</text>
    <path d="M 708 408 L 770 408 Q 795 344 895 342 L 970 342 Q 995 406 1085 408 L 1130 408" fill="none" stroke="{AMBER}" stroke-width="3"/>
    <path d="M 708 408 L 770 408 L 770 342 L 970 342 L 970 408 L 1130 408" fill="none" stroke="{SLATE}" stroke-width="1" stroke-dasharray="4,4"/>
    <text x="920" y="432" text-anchor="middle" font-family="{FONT_CN}" font-size="11.5" fill="{AMBER}">像“鲨鱼鳍”爬坡慢 → 来不及到 VIH 就被采样，通信全错！</text>
    <text x="920" y="452" text-anchor="middle" font-family="{FONT_CN}" font-size="11" fill="{SLATE}">对策：减小 I2C 上拉电阻 Rp、缩短走线、降低速率</text>
    <line x1="708" y1="472" x2="1140" y2="472" stroke="{BORDER}"/>
    '''
    # 3 过冲与振铃
    body += f'''
    <text x="708" y="504" font-family="{FONT_CN}" font-size="13" font-weight="700" fill="{RED}">3. 过冲与振铃（长线阻抗失配 / 缺匹配电阻）</text>
    <path d="M 708 606 L 770 606 L 776 518 L 792 560 L 806 530 L 820 550 L 836 538 L 855 542 L 970 542 L 976 632 L 992 590 L 1006 618 L 1020 598 L 1036 608 L 1130 606" fill="none" stroke="{RED}" stroke-width="2.8"/>
    <line x1="708" y1="542" x2="1130" y2="542" stroke="{SLATE}" stroke-width="1" stroke-dasharray="4,4"/>
    <text x="782" y="514" font-family="{FONT_CN}" font-size="10.5" font-weight="700" fill="{RED}">过冲尖峰</text>
    <text x="920" y="658" text-anchor="middle" font-family="{FONT_CN}" font-size="11.5" fill="{RED}">反弹电压可能击穿引脚，振铃导致误触发假时钟沿！</text>
    <text x="920" y="678" text-anchor="middle" font-family="{FONT_CN}" font-size="11" fill="{SLATE}">对策：高速 SPI 源端串 22~33Ω 阻尼电阻；CAN/485 两端并 120Ω</text>
    '''
    return svg_wrap(w, h, body)


# ==============================================================================
# 图11：4 大经典故障波形图鉴
# ==============================================================================
def make_ch11() -> str:
    w, h = 1200, 740
    body = header(w, "图 11-1  逻辑分析仪与示波器 4 大经典协议故障波形图鉴", "调不通的时候别瞎改代码！把探头夹上去，看一眼波形真相立刻立减 90% 排查时间")

    # 故障 1
    body += card(30, 88, 555, 295, "故障 1：UART 波特率偏差 → 采样点逐步滑移乱码", RED)
    body += f'''
    <text x="54" y="148" font-family="{FONT_CN}" font-size="11.5" fill="{TEAL}">正确 115200bps 采样点：</text>
    <path d="M 54 195 L 94 195 L 94 160 L 146 160 L 146 195 L 250 195 L 250 160 L 302 160 L 302 195 L 406 195 L 406 160 L 550 160" fill="none" stroke="{TEAL}" stroke-width="2.4"/>
    <text x="54" y="232" font-family="{FONT_CN}" font-size="11.5" fill="{RED}">实际偏慢约 8%（红点逐渐撞上边沿采错！）：</text>
    <path d="M 54 280 L 94 280 L 94 245 L 154 245 L 154 280 L 274 280 L 274 245 L 334 245 L 334 280 L 454 280 L 454 245 L 550 245" fill="none" stroke="{NAVY}" stroke-width="2.4"/>
    '''
    for k in range(8):
        sx = 120 + k * 52
        col = GREEN if k < 4 else RED
        body += f'<line x1="{sx}" y1="160" x2="{sx}" y2="210" stroke="{col}" stroke-width="1.1" stroke-dasharray="2,3" opacity="0.65"/>'
        body += f'<line x1="{sx}" y1="242" x2="{sx}" y2="292" stroke="{col}" stroke-width="1.2" stroke-dasharray="2,3"/>'
        body += f'<circle cx="{sx}" cy="262" r="4" fill="{col}"/>'
    body += f'<rect x="54" y="308" width="506" height="54" rx="5" fill="{RED_LT}" stroke="{RED}" stroke-width="1"/>'
    body += f'<text x="68" y="330" font-family="{FONT_CN}" font-size="11.5" fill="{TEXT}">诊断：前几个字节或低位偶尔对，后面全乱码或帧错误。</text>'
    body += f'<text x="68" y="350" font-family="{FONT_CN}" font-size="11.5" font-weight="700" fill="{TEAL}">对策：在逻辑分析仪里实测最窄脉宽 T，反算真实波特率 = 1 / T！</text>'

    # 故障 2
    body += card(615, 88, 555, 295, "故障 2：I2C 缺上拉或阻值过大 → 严重锯齿波", AMBER)
    body += f'''
    <text x="639" y="148" font-family="{FONT_CN}" font-size="11.5" fill="{AMBER}">示波器实测 SDA / SCL（阻值 47kΩ 过大，根本爬不到高电平阈值）：</text>
    <line x1="639" y1="176" x2="1145" y2="176" stroke="{GREEN}" stroke-width="1.3" stroke-dasharray="5,4"/>
    <text x="1142" y="170" text-anchor="end" font-family="{FONT_MONO}" font-size="10.5" fill="{GREEN}">VIH = 0.7×VDD (2.31V)</text>
    <path d="M 639 278 L 690 278 Q 710 218 750 202 L 750 278 Q 775 215 820 198 L 820 278 Q 845 218 890 200 L 890 278 Q 915 215 960 198 L 960 278 Q 985 215 1030 198 L 1030 278 Q 1060 215 1130 192" fill="none" stroke="{AMBER}" stroke-width="2.8"/>
    <text x="890" y="294" text-anchor="middle" font-family="{FONT_CN}" font-size="11" fill="{RED}">始终没摸到绿虚线 VIH → 从机一个字节也收不到，全程 NACK！</text>
    <rect x="639" y="308" width="506" height="54" rx="5" fill="{AMBER_LT}" stroke="{AMBER}" stroke-width="1"/>
    <text x="653" y="330" font-family="{FONT_CN}" font-size="11.5" fill="{TEXT}">诊断：100kHz 下能通，一升到 400kHz 就彻底丢设备或死锁。</text>
    <text x="653" y="350" font-family="{FONT_CN}" font-size="11.5" font-weight="700" fill="{TEAL}">对策：将外部上拉换成 2.2kΩ~4.7kΩ（禁用弱至 40kΩ 的内部上拉）。</text>
    '''

    # 故障 3
    body += card(30, 412, 555, 295, "故障 3：SPI CPHA 模式配反 → 字节稳定右移/左移 1 位", BLUE)
    body += f'''
    <text x="54" y="472" font-family="{FONT_MONO}" font-size="11.5" fill="{TEAL}">SCLK (CPOL=0):</text>
    <path d="M 164 484 L 194 484 L 194 452 L 228 452 L 228 484 L 262 484 L 262 452 L 296 452 L 296 484 L 330 484 L 330 452 L 364 452 L 364 484 L 398 484 L 398 452 L 432 452 L 432 484 L 466 484" fill="none" stroke="{TEAL}" stroke-width="2.2"/>
    <text x="54" y="532" font-family="{FONT_MONO}" font-size="11.5" fill="{BLUE}">MISO 实际数据:</text>
    <rect x="194" y="510" width="68" height="32" fill="{BLUE_LT}" stroke="{BLUE}"/><text x="228" y="531" text-anchor="middle" font-family="{FONT_MONO}" font-size="12" font-weight="700">1</text>
    <rect x="262" y="510" width="68" height="32" fill="#FFFFFF" stroke="{BORDER}"/><text x="296" y="531" text-anchor="middle" font-family="{FONT_MONO}" font-size="12">0</text>
    <rect x="330" y="510" width="68" height="32" fill="{BLUE_LT}" stroke="{BLUE}"/><text x="364" y="531" text-anchor="middle" font-family="{FONT_MONO}" font-size="12" font-weight="700">1</text>
    <rect x="398" y="510" width="68" height="32" fill="#FFFFFF" stroke="{BORDER}"/><text x="432" y="531" text-anchor="middle" font-family="{FONT_MONO}" font-size="12">0</text>

    <text x="54" y="582" font-family="{FONT_CN}" font-size="11.5" fill="{RED}">● 正确 Mode 0 采到：0xAA（1010...）</text>
    <text x="54" y="606" font-family="{FONT_CN}" font-size="11.5" fill="{AMBER}">● 误配 Mode 1 采到：0x55（0101...，刚好全部错开半拍/1位！）</text>
    <rect x="54" y="630" width="506" height="54" rx="5" fill="{BLUE_LT}" stroke="{BLUE_MD}" stroke-width="1"/>
    <text x="68" y="652" font-family="{FONT_CN}" font-size="11.5" fill="{TEXT}">诊断：读出的 WHO_AM_I / Flash ID 数值永远恰好是正解的 2 倍或 1/2。</text>
    <text x="68" y="672" font-family="{FONT_CN}" font-size="11.5" font-weight="700" fill="{TEAL}">对策：核对器件手册时序图，确认是 Mode 0 还是 Mode 3，立即修正 CPHA。</text>
    '''

    # 故障 4
    body += card(615, 412, 555, 295, "故障 4：未共地 / 485 方向切换过早 → 浮空鬼影与尾巴截断", PURPLE)
    body += f'''
    <text x="639" y="472" font-family="{FONT_CN}" font-size="11.5" fill="{PURPLE}">现象 A（忘接 GND）：叠加 50Hz 工频大波动，波形上下漂移乱跳：</text>
    <path d="M 639 514 Q 680 470 725 514 T 810 514 T 895 514 T 980 514 T 1065 514 T 1140 514" fill="none" stroke="{PURPLE}" stroke-width="2" opacity="0.55"/>
    <path d="M 639 520 L 660 520 L 660 492 L 690 492 L 690 508 L 725 508 L 725 538 L 760 538 L 760 502 L 800 502 L 800 532 L 850 532 L 850 488 L 910 488 L 910 518 L 1010 518 L 1010 486 L 1090 486 L 1090 526 L 1140 526" fill="none" stroke="{RED}" stroke-width="2"/>

    <text x="639" y="572" font-family="{FONT_CN}" font-size="11.5" fill="{NAVY}">现象 B（RS-485 DE 拉低过早）：发送完缓冲但最后 1 字节还在移位就被掐断！</text>
    <path d="M 639 606 L 710 606 L 710 584 L 940 584 L 940 606 L 1130 606" fill="none" stroke="{AMBER}" stroke-width="2.2"/>
    <text x="825" y="599" text-anchor="middle" font-family="{FONT_CN}" font-size="10.5" fill="{AMBER}">DE 使能（提前关断!）</text>
    <rect x="942" y="588" width="90" height="22" fill="{RED_LT}" stroke="{RED}" stroke-dasharray="3,2"/>
    <text x="987" y="603" text-anchor="middle" font-family="{FONT_CN}" font-size="10" fill="{RED}">末字节被截断</text>

    <rect x="639" y="630" width="506" height="54" rx="5" fill="{PURPLE_LT}" stroke="{PURPLE}" stroke-width="1"/>
    <text x="653" y="652" font-family="{FONT_CN}" font-size="11.5" fill="{TEXT}">诊断：每次发的最后 1~2 字节丢失或校验失败（CRC 错）。</text>
    <text x="653" y="672" font-family="{FONT_CN}" font-size="11.5" font-weight="700" fill="{TEAL}">对策：必须等待串口 <tspan font-family="{FONT_MONO}">TC</tspan>（发送完成）而非 <tspan font-family="{FONT_MONO}">TXE</tspan> 标志后再拉低 DE！</text>
    '''
    return svg_wrap(w, h, body)


def main():
    IMG_DIR.mkdir(parents=True, exist_ok=True)
    BUILD_DIR.mkdir(parents=True, exist_ok=True)

    outputs = {
        BUILD_DIR / "cover.svg": make_cover(),
        IMG_DIR / "ch01_logic_levels_and_io.svg": make_ch01(),
        IMG_DIR / "ch02_uart_frame_and_rs485.svg": make_ch02(),
        IMG_DIR / "ch03_i2c_circuit_and_timing.svg": make_ch03(),
        IMG_DIR / "ch04_spi_topology_and_4modes.svg": make_ch04(),
        IMG_DIR / "ch05_onewire_and_pwm.svg": make_ch05(),
        IMG_DIR / "ch06_can_diff_and_arbitration.svg": make_ch06(),
        IMG_DIR / "ch07_i2s_audio_timing.svg": make_ch07(),
        IMG_DIR / "ch08_usb_nrzi_and_enum.svg": make_ch08(),
        IMG_DIR / "ch09_swd_jtag_debug.svg": make_ch09(),
        IMG_DIR / "ch10_protocol_radar_and_si.svg": make_ch10(),
        IMG_DIR / "ch11_debug_waveforms_diagnosis.svg": make_ch11(),
    }
    for path, content in outputs.items():
        try:
            ET.fromstring(content)
        except ET.ParseError as exc:
            raise ValueError(f"生成的 SVG XML 格式非法 ({path.relative_to(ROOT)}): {exc}") from exc
        path.write_text(content, encoding="utf-8")
        print(f"  [SVG 已生成] {path.relative_to(ROOT)} ({len(content):,} bytes)")
    print(f"全部 {len(outputs)} 幅矢量 SVG 生成完毕！")


if __name__ == "__main__":
    main()
