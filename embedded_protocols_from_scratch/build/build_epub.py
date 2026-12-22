#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
《嵌入式接口协议全解》全书合集 Markdown 与 EPUB 3.0 自动化构建及严格校验脚本
作者：风起先生
"""

import re
import subprocess
import sys
import zipfile
from pathlib import Path

BUILD_DIR = Path(__file__).resolve().parent
ROOT = BUILD_DIR.parent
CHAPTERS_DIR = ROOT / "chapters"
IMAGES_DIR = ROOT / "assets" / "images"
MERMAID_DIR = IMAGES_DIR / "mermaid"
CACHE_DIR = BUILD_DIR / ".epub_media_cache"
DIST_DIR = ROOT / "dist"

sys.path.insert(0, str(BUILD_DIR))
from render_assets import rasterize_svg  # noqa: E402

ORDERED_CHAPTER_FILES = [
    "00_序章_给芯片装上嘴巴和耳朵_为什么要学接口协议.md",
    "01_第1章_数字通信地基_电平与推挽开漏及通信四大维度.md",
    "02_第2章_UART异步串口全解_从摩斯电码到RS232与RS485.md",
    "03_第3章_I2C总线全解_两根线如何玩转127个外设与多主仲裁.md",
    "04_第4章_SPI与QSPI全解_极速全双工与四种CPOL_CPHA模式透视.md",
    "05_第5章_单总线1-Wire与PWM信号_一根线的极限艺术与脉冲调制.md",
    "06_第6章_CAN与CAN-FD工业总线_差分抗干扰与非破坏性逐位仲裁.md",
    "07_第7章_I2S数字音频总线_让芯片精准流淌高保真声音.md",
    "08_第8章_USB协议入门透视_告别玄学的物理层NRZI与枚举全过程.md",
    "09_第9章_SWD与JTAG调试接口_芯片的手术刀与边界扫描奥秘.md",
    "10_第10章_接口协议横向选型矩阵与高速信号完整性入门.md",
    "11_第11章_实战排错宝典_用万用表与逻辑分析仪和示波器抓出Bug.md",
    "99_附录_常用芯片引脚速查与波特率电阻计算工具箱.md",
]


def prepare_svg_jpg(src_svg: Path) -> str:
    CACHE_DIR.mkdir(parents=True, exist_ok=True)
    out_jpg = CACHE_DIR / f"{src_svg.stem}.jpg"
    if (
        not out_jpg.exists()
        or out_jpg.stat().st_size < 1024
        or out_jpg.stat().st_mtime < src_svg.stat().st_mtime
    ):
        rasterize_svg(src_svg, out_jpg, max_dim=1600, fmt="JPEG", quality=90)
        print(f"  [SVG->JPG] {src_svg.name} -> {out_jpg.name} ({out_jpg.stat().st_size // 1024} KB)")
    else:
        print(f"  [缓存复用] {out_jpg.name} ({out_jpg.stat().st_size // 1024} KB)")
    return out_jpg.relative_to(ROOT).as_posix()


def normalize_github_alerts(text: str) -> str:
    """将 GitHub 风格 > [!WARNING] 等转为 EPUB 阅读器友好中文粗体标签"""
    alert_map = {
        "NOTE": "【说明】",
        "TIP": "【工程技巧】",
        "IMPORTANT": "【重要提示】",
        "WARNING": "【警示】",
        "CAUTION": "【安全红线】",
    }
    def _rep(m: re.Match) -> str:
        return f"> **{alert_map[m.group(1)]}**"
    return re.sub(r"^>\s*\[!(NOTE|TIP|IMPORTANT|WARNING|CAUTION)\]\s*$", _rep, text, flags=re.MULTILINE)


def process_markdown_for_epub(text: str, ch_prefix: str) -> str:
    text = normalize_github_alerts(text)

    # 1. ../assets/images/xxx.svg -> 缓存高清 JPG（去除 alt 避免 Pandoc/阅读器重复题注）
    img_pat = re.compile(r"!\[([^\]]*)\]\(\.\./assets/images/([^)]+)\)")
    def _rep_img(m: re.Match) -> str:
        alt_txt = m.group(1).strip()
        rel = m.group(2).strip()
        src = IMAGES_DIR / rel
        if not src.exists():
            raise FileNotFoundError(f"找不到插图源文件: {src}")
        cached = prepare_svg_jpg(src)
        return f"![{alt_txt}]({cached})"
    text = img_pat.sub(_rep_img, text)

    # 2. ```mermaid ... ``` -> 离线渲染的 assets/images/mermaid/mermaid_{ch}_{idx:02d}.jpg
    m_pat = re.compile(r"```mermaid\s*\r?\n(.*?)\r?\n```", re.DOTALL)
    idx = 0
    def _rep_mermaid(_m: re.Match) -> str:
        nonlocal idx
        idx += 1
        jpg_path = MERMAID_DIR / f"mermaid_{ch_prefix}_{idx:02d}.jpg"
        if not jpg_path.exists():
            raise FileNotFoundError(f"缺少预渲染 Mermaid 位图: {jpg_path}")
        rel = jpg_path.relative_to(ROOT).as_posix()
        return f"![]({rel})"
    text = m_pat.sub(_rep_mermaid, text)
    return text


def process_markdown_for_combined_md(text: str) -> str:
    """生成可供 Markdown 查看器直接浏览的合集版（图片路径修正为 ../assets/images/...）"""
    # chapters/ 下的 ../assets/images/ 正好与 dist/ 同级相对路径一致
    return text


def audit_chapters() -> None:
    print(">>> 校验各章节文件完整性与字数标准...")
    total_nonws = 0
    for fname in ORDERED_CHAPTER_FILES:
        fpath = CHAPTERS_DIR / fname
        if not fpath.exists():
            raise FileNotFoundError(f"缺少章节文件: {fpath}")
        txt = fpath.read_text(encoding="utf-8")
        nonws = len(re.sub(r"\s+", "", txt))
        total_nonws += nonws
        ch_num = fname[:2]
        if ch_num.isdigit() and 1 <= int(ch_num) <= 11 and nonws < 7000:
            raise AssertionError(f"章节 {fname} 非空白字符数 {nonws} 未达到 7,000 字标准！")
        print(f"  - {fname[:28]:<28} : {nonws:>6,} 非空白字符")
    print(f"  => 13 篇正文合计: {total_nonws:,} 非空白字符")


def build_combined_markdowns() -> tuple[Path, Path]:
    DIST_DIR.mkdir(parents=True, exist_ok=True)
    epub_sections = []
    md_sections = []

    print(">>> 合并规范、13 篇正文附录与核心术语词典...")
    # 1. 前置约定（精简为阅读前必读）
    conv_raw = (ROOT / "CONVENTIONS.md").read_text(encoding="utf-8").strip()
    conv_raw = re.sub(r"^# .*", "# 阅读前必读：全书约定与硬件安全红线", conv_raw, count=1)
    epub_sections.append(normalize_github_alerts(conv_raw))
    md_sections.append(conv_raw)

    # 2. 全部 13 篇正文与附录
    for fname in ORDERED_CHAPTER_FILES:
        raw = (CHAPTERS_DIR / fname).read_text(encoding="utf-8").strip()
        ch_prefix = fname[:2]
        epub_sections.append(process_markdown_for_epub(raw, ch_prefix))
        md_sections.append(process_markdown_for_combined_md(raw))

    # 3. 术语词典
    gloss_raw = (ROOT / "GLOSSARY.md").read_text(encoding="utf-8").strip()
    gloss_raw = re.sub(r"^# .*", "# 附录 B：嵌入式接口协议核心术语速查词典", gloss_raw, count=1)
    epub_sections.append(normalize_github_alerts(gloss_raw))
    md_sections.append(gloss_raw)

    # 写入用户阅读版全书合集 MD
    combined_md_path = DIST_DIR / "嵌入式接口协议全解_全书合集.md"
    combined_md_text = "\n\n---\n\n".join(md_sections) + "\n"
    combined_md_path.write_text(combined_md_text, encoding="utf-8")
    print(f"  [OK] 全书合集 Markdown: {combined_md_path} ({len(combined_md_text):,} chars)")

    # 写入 EPUB 构建用临时合集 MD
    tmp_epub_md = BUILD_DIR / ".combined_for_epub.md"
    tmp_epub_md.write_text("\n\n".join(epub_sections) + "\n", encoding="utf-8")
    return combined_md_path, tmp_epub_md


def build_epub(epub_md: Path) -> Path:
    cover_png = BUILD_DIR / "cover.png"
    if not cover_png.exists():
        rasterize_svg(BUILD_DIR / "cover.svg", cover_png, max_dim=1600, fmt="PNG")

    epub_path = DIST_DIR / "嵌入式接口协议全解_风起先生.epub"
    cmd = [
        "pandoc",
        str(epub_md),
        "-o",
        str(epub_path),
        "--from=markdown+tex_math_dollars+pipe_tables+fenced_code_blocks+task_lists-implicit_figures",
        "--to=epub3",
        f"--metadata-file={BUILD_DIR / 'metadata.yaml'}",
        f"--css={BUILD_DIR / 'epub.css'}",
        f"--epub-cover-image={cover_png}",
        "--toc",
        "--toc-depth=2",
        "--epub-chapter-level=1",
        f"--resource-path={ROOT};{CACHE_DIR};{IMAGES_DIR};{MERMAID_DIR};{BUILD_DIR}",
    ]
    print(">>> 调用 Pandoc 构建标准 EPUB 3.0...")
    res = subprocess.run(cmd, cwd=str(ROOT), capture_output=True, text=True, encoding="utf-8")
    if res.returncode != 0:
        print("Pandoc stderr:\n", res.stderr)
        raise RuntimeError(f"Pandoc 构建失败，退出码 {res.returncode}")
    if res.stderr.strip():
        print("Pandoc 提示信息:\n", res.stderr.strip())
    size_mb = epub_path.stat().st_size / (1024 * 1024)
    print(f"  [OK] EPUB 生成成功: {epub_path} ({size_mb:.2f} MB)")
    return epub_path


def verify_epub(epub_path: Path) -> None:
    print(">>> 执行 EPUB 3.0 结构完整性与全位图兼容性校验...")
    with zipfile.ZipFile(epub_path, "r") as zf:
        names = zf.namelist()
        assert "mimetype" in names, "缺少 mimetype"
        assert zf.read("mimetype").decode("ascii").strip() == "application/epub+zip", "mimetype 异常"
        assert "META-INF/container.xml" in names, "缺少 container.xml"

        media_files = sorted([n for n in names if n.startswith("EPUB/media/")])
        svg_media = [n for n in media_files if n.lower().endswith(".svg")]
        xhtml_files = [n for n in names if n.endswith(".xhtml")]

        svg_refs = []
        mermaid_leftovers = []
        for xf in xhtml_files:
            content = zf.read(xf).decode("utf-8", errors="ignore")
            if ".svg" in content:
                svg_refs.append(xf)
            if (
                'class="mermaid"' in content
                or "flowchart LR" in content
                or "flowchart TD" in content
                or "stateDiagram-v2" in content
                or "sequenceDiagram" in content
            ):
                mermaid_leftovers.append(xf)

        expected_media = 1 + 11 + 6  # 1 封面 PNG + 11 正文 SVG->JPG + 6 Mermaid JPG
        print(f"  - 内部 XHTML 文件数: {len(xhtml_files)}")
        print(f"  - 内部嵌入媒体文件数: {len(media_files)} (预期 {expected_media} = 1 封面 + 11 矢量图 JPG + 6 Mermaid JPG)")
        for mf in media_files:
            info = zf.getinfo(mf)
            print(f"      * {mf} ({info.file_size // 1024} KB)")

        if svg_media:
            raise AssertionError(f"残留 SVG 媒体文件: {svg_media}")
        if svg_refs:
            raise AssertionError(f"XHTML 残留 .svg 引用: {svg_refs}")
        if mermaid_leftovers:
            raise AssertionError(f"XHTML 残留未转换 Mermaid 源码: {mermaid_leftovers}")
        if len(media_files) != expected_media:
            raise AssertionError(f"媒体数量不符: 预期 {expected_media}, 实际 {len(media_files)}")

    print(">>> 校验全部通过！全书图片 100% 为位图（0 张 SVG 残留，0 处 Mermaid 源码残留）！")


if __name__ == "__main__":
    try:
        audit_chapters()
        _, epub_md = build_combined_markdowns()
        epub = build_epub(epub_md)
        verify_epub(epub)
    except Exception as exc:
        print(f"[ERROR] 构建失败: {exc}", file=sys.stderr)
        sys.exit(1)
