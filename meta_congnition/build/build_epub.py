#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
《元认知》EPUB 3.0 电子书自动化构建与校验脚本（微信读书全兼容位图版）
作者：风起先生
功能：
  1. 自动将 assets/images/ 下的 7 幅独立矢量 SVG 插图通过本地无头浏览器超采样渲染为高清白底 JPG；
  2. 自动复用 assets/images/mermaid/ 下的 12 幅高清 Mermaid JPG 插图，并在构建缓存中统一做出版级高清瘦身（长边 1600px，不改动任何原图）；
  3. 按出版顺序合并序章、第 1~12 章、附录工具箱、术语表与参考文献库，清理重复自动题注；
  4. 调用 Pandoc 打包为标准 EPUB 3.0（含定制封面、出版级中文 CSS 与多级导航目录）；
  5. 严格校验 EPUB 内部结构、全部 21 幅位图完整嵌入、零 SVG 残留及零代码残留。
"""

import os
import re
import shutil
import subprocess
import sys
import tempfile
import zipfile
from pathlib import Path
from PIL import Image

ROOT = Path(__file__).resolve().parent.parent
CHAPTERS_DIR = ROOT / "chapters"
IMAGES_DIR = ROOT / "assets" / "images"
MERMAID_DIR = IMAGES_DIR / "mermaid"
BUILD_DIR = ROOT / "build"
CACHE_DIR = BUILD_DIR / ".epub_media_cache"
DIST_DIR = ROOT / "dist"

MAX_IMAGE_DIM = 1600
JPEG_QUALITY = 88
SVG_JPEG_QUALITY = 90

ORDERED_CHAPTER_FILES = [
    "00_序章_遇见大脑里的高维观察者.md",
    "01_第1章_元认知的本质.md",
    "02_第2章_大脑的总司令部.md",
    "03_第3章_神经科学的微观密码.md",
    "04_第4章_思考的盲区.md",
    "05_第5章_知行鸿沟与拖延真相.md",
    "06_第6章_习惯的底层开关.md",
    "07_第7章_群体中的清醒者.md",
    "08_第8章_元认知学习法.md",
    "09_第9章_注意力保卫战.md",
    "10_第10章_反拖延与高效执行系统.md",
    "11_第11章_高质量决策指南.md",
    "12_第12章_构建终身元认知系统.md",
    "99_附录_工具箱与延伸阅读.md",
]


def find_headless_browser() -> str:
    """查找本地可用的 Chrome 或 Edge 可执行文件用于 SVG 无损栅格化"""
    candidates = [
        r"C:\Program Files\Google\Chrome\Application\chrome.exe",
        r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe",
        r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
        r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
        shutil.which("chrome"),
        shutil.which("msedge"),
        shutil.which("chromium"),
    ]
    for path in candidates:
        if path and os.path.exists(path):
            return path
    raise RuntimeError("未找到本地 Chrome 或 Edge 浏览器，无法栅格化 SVG 插图。")


def parse_svg_dimensions(svg_text: str) -> tuple[float, float]:
    """解析 SVG 的 viewBox 或 width/height 原始宽高"""
    vb_match = re.search(
        r'viewBox\s*=\s*["\'][\d.\s-]*?\s+([\d.]+)\s+([\d.]+)["\']', svg_text
    )
    if vb_match:
        w, h = float(vb_match.group(1)), float(vb_match.group(2))
        if w > 0 and h > 0:
            return w, h

    w_match = re.search(r'\bwidth\s*=\s*["\']([\d.]+)', svg_text)
    h_match = re.search(r'\bheight\s*=\s*["\']([\d.]+)', svg_text)
    if w_match and h_match:
        w, h = float(w_match.group(1)), float(h_match.group(1))
        if w > 0 and h > 0:
            return w, h

    return 1200.0, 675.0


def rasterize_svg_to_jpg(svg_path: Path, out_jpg: Path, browser_exe: str) -> None:
    """将矢量 SVG 渲染为精确尺寸的高清白底 JPG"""
    svg_text = svg_path.read_text(encoding="utf-8")
    orig_w, orig_h = parse_svg_dimensions(svg_text)
    scale = MAX_IMAGE_DIM / max(orig_w, orig_h)
    target_w = max(1, int(round(orig_w * scale)))
    target_h = max(1, int(round(orig_h * scale)))

    html_doc = f"""<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<style>
  * {{ margin: 0; padding: 0; box-sizing: border-box; }}
  html, body {{ width: 100%; height: 100%; background: #FFFFFF; overflow: hidden; }}
  #stage {{ width: {target_w}px; height: {target_h}px; background: #FFFFFF; overflow: hidden; }}
  #stage > svg {{ width: {target_w}px !important; height: {target_h}px !important; display: block; }}
</style>
</head>
<body>
  <div id="stage">{svg_text}</div>
</body>
</html>
"""
    with tempfile.TemporaryDirectory() as tmp_dir:
        tmp_dir_path = Path(tmp_dir)
        html_path = tmp_dir_path / "render.html"
        png_path = tmp_dir_path / "shot.png"
        html_path.write_text(html_doc, encoding="utf-8")

        # 预留额外窗口余量，避免 Windows 无头窗口底部被标题栏高度吃掉像素
        win_w = target_w + 120
        win_h = target_h + 260
        cmd = [
            browser_exe,
            "--headless=new",
            "--disable-gpu",
            "--no-sandbox",
            "--hide-scrollbars",
            "--force-device-scale-factor=1",
            f"--window-size={win_w},{win_h}",
            f"--screenshot={png_path}",
            html_path.as_uri(),
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="ignore")
        if res.returncode != 0 or not png_path.exists():
            raise RuntimeError(f"无头浏览器渲染 SVG 失败 ({svg_path.name}): {res.stderr}")

        with Image.open(png_path) as im:
            cropped = im.crop((0, 0, target_w, target_h)).convert("RGB")
            cropped.save(out_jpg, format="JPEG", quality=SVG_JPEG_QUALITY, optimize=True)


def optimize_raster_to_jpg(src_path: Path, out_jpg: Path) -> None:
    """将大图等比高清缩放至长边 MAX_IMAGE_DIM 并以高质量白底 JPG 输出"""
    with Image.open(src_path) as im:
        if im.mode in ("RGBA", "LA") or (im.mode == "P" and "transparency" in im.info):
            rgba = im.convert("RGBA")
            bg = Image.new("RGB", rgba.size, (255, 255, 255))
            bg.paste(rgba, mask=rgba.split()[3])
            rgb = bg
        else:
            rgb = im.convert("RGB")

        w, h = rgb.size
        if max(w, h) > MAX_IMAGE_DIM:
            scale = MAX_IMAGE_DIM / max(w, h)
            new_size = (max(1, int(round(w * scale))), max(1, int(round(h * scale))))
            rgb = rgb.resize(new_size, Image.Resampling.LANCZOS)

        rgb.save(out_jpg, format="JPEG", quality=JPEG_QUALITY, optimize=True)


def prepare_cached_jpg(src_path: Path, cache_prefix: str = "") -> str:
    """返回相对于项目根目录 ROOT 的优化后 JPG 路径（带时间戳缓存复用）"""
    if not src_path.exists():
        raise FileNotFoundError(f"找不到插图源文件: {src_path}")

    CACHE_DIR.mkdir(parents=True, exist_ok=True)
    out_name = f"{cache_prefix}{src_path.stem}.jpg"
    out_jpg = CACHE_DIR / out_name

    if (
        out_jpg.exists()
        and out_jpg.stat().st_size > 1024
        and out_jpg.stat().st_mtime >= src_path.stat().st_mtime
    ):
        print(f"  [缓存复用] {out_jpg.name} ({out_jpg.stat().st_size // 1024} KB)")
    else:
        ext = src_path.suffix.lower()
        if ext == ".svg":
            browser_exe = find_headless_browser()
            rasterize_svg_to_jpg(src_path, out_jpg, browser_exe)
            print(f"  [SVG->JPG] {src_path.name} -> {out_jpg.name} ({out_jpg.stat().st_size // 1024} KB)")
        else:
            optimize_raster_to_jpg(src_path, out_jpg)
            print(
                f"  [位图优化] {src_path.name} ({src_path.stat().st_size // 1024} KB) "
                f"-> {out_jpg.name} ({out_jpg.stat().st_size // 1024} KB)"
            )

    return out_jpg.relative_to(ROOT).as_posix()


def process_markdown(text: str, ch_prefix: str) -> str:
    """将章节中的独立插图与 Mermaid 代码块统一映射为构建缓存中的高清 JPG 位图"""
    # 1. 将 ../assets/images/xxx.(svg|jpg|png) 映射为优化后的缓存 JPG
    img_pattern = re.compile(r"!\[([^\]]*)\]\(\.\./assets/images/([^)]+)\)")

    def _replace_asset_img(match: re.Match) -> str:
        alt_text = match.group(1)
        rel_asset = match.group(2).strip()
        src_path = IMAGES_DIR / rel_asset
        cached_rel = prepare_cached_jpg(src_path)
        return f"![{alt_text}]({cached_rel})"

    text = img_pattern.sub(_replace_asset_img, text)

    # 2. 将 Mermaid 代码块映射为 assets/images/mermaid/mermaid_{ch}_{idx}.jpg 的优化缓存版
    mermaid_pattern = re.compile(r"```mermaid\s*\r?\n(.*?)\r?\n```", re.DOTALL)
    idx = 0

    def _replace_mermaid(_match: re.Match) -> str:
        nonlocal idx
        idx += 1
        base_name = f"mermaid_{ch_prefix}_{idx:02d}"
        src_jpg = MERMAID_DIR / f"{base_name}.jpg"
        src_png = MERMAID_DIR / f"{base_name}.png"
        if src_jpg.exists():
            src_file = src_jpg
        elif src_png.exists():
            src_file = src_png
        else:
            raise FileNotFoundError(
                f"缺少已生成的 Mermaid 位图文件: {src_jpg}（请确认该图已生成）"
            )
        cached_rel = prepare_cached_jpg(src_file)
        # 清空旧版多余的“逻辑示意图” alt，只保留正文下方的正式加粗图注
        return f"![]({cached_rel})"

    text = mermaid_pattern.sub(_replace_mermaid, text)
    return text


def build_combined_markdown() -> Path:
    """合并全书所有篇章、附录、术语表与参考文献库"""
    CACHE_DIR.mkdir(parents=True, exist_ok=True)
    DIST_DIR.mkdir(parents=True, exist_ok=True)

    sections = []

    print(">>> 第一步：处理全书 14 篇正文与附录，转换并优化全部插图为高清 JPG...")
    for fname in ORDERED_CHAPTER_FILES:
        fpath = CHAPTERS_DIR / fname
        if not fpath.exists():
            raise FileNotFoundError(f"缺少章节文件: {fpath}")
        ch_prefix = fname[:2]
        raw = fpath.read_text(encoding="utf-8").strip()
        processed = process_markdown(raw, ch_prefix)
        sections.append(processed)

    print(">>> 第二步：整合附录 C（术语表）与参考文献库...")
    glossary_raw = (ROOT / "glossary.md").read_text(encoding="utf-8").strip()
    glossary_raw = re.sub(
        r"^# .*", "# 附录 C：跨学科核心术语速查表", glossary_raw, count=1
    )
    sections.append(glossary_raw)

    ref_raw = (ROOT / "references.md").read_text(encoding="utf-8").strip()
    ref_raw = re.sub(
        r"^# .*", "# 参考文献与经典实验溯源库", ref_raw, count=1
    )
    sections.append(ref_raw)

    combined_text = "\n\n".join(sections) + "\n"
    combined_path = DIST_DIR / "元认知_全书合集.md"
    combined_path.write_text(combined_text, encoding="utf-8")
    print(f">>> 已生成整本合集 Markdown: {combined_path} ({len(combined_text):,} chars)")
    return combined_path


def build_epub(combined_md: Path) -> Path:
    """调用 Pandoc 生成标准 EPUB 3.0 电子书（禁用 implicit_figures 防止重复题注）"""
    epub_path = DIST_DIR / "元认知_大脑的高维观察者_风起先生.epub"
    cmd = [
        "pandoc",
        str(combined_md),
        "-o",
        str(epub_path),
        "--from=markdown+tex_math_dollars+pipe_tables+fenced_code_blocks+task_lists-implicit_figures",
        "--to=epub3",
        f"--metadata-file={BUILD_DIR / 'metadata.yaml'}",
        f"--css={BUILD_DIR / 'epub.css'}",
        f"--epub-cover-image={BUILD_DIR / 'cover.png'}",
        "--toc",
        "--toc-depth=2",
        "--epub-chapter-level=1",
        f"--resource-path={ROOT};{CACHE_DIR};{IMAGES_DIR};{MERMAID_DIR};{BUILD_DIR}",
    ]
    print(">>> 第三步：调用 Pandoc 构建标准 EPUB 3.0...")
    res = subprocess.run(cmd, cwd=str(ROOT), capture_output=True, text=True, encoding="utf-8")
    if res.returncode != 0:
        print("Pandoc stderr:\n", res.stderr)
        raise RuntimeError(f"Pandoc 构建失败，退出码 {res.returncode}")
    if res.stderr.strip():
        print("Pandoc 提示信息:\n", res.stderr.strip())
    size_mb = epub_path.stat().st_size / (1024 * 1024)
    print(f">>> EPUB 生成成功: {epub_path} ({epub_path.stat().st_size:,} bytes / {size_mb:.2f} MB)")
    return epub_path


def verify_epub(epub_path: Path) -> None:
    """自动校验 EPUB 内部结构、21 张位图完整嵌入、零 SVG 残留及零重复题注"""
    print(">>> 第四步：执行微信读书兼容性与完整性校验...")
    with zipfile.ZipFile(epub_path, "r") as zf:
        names = zf.namelist()
        assert "mimetype" in names, "缺少 mimetype 文件"
        assert zf.read("mimetype").decode("ascii").strip() == "application/epub+zip", "mimetype 内容不规范"
        assert "META-INF/container.xml" in names, "缺少 META-INF/container.xml"

        media_files = sorted([n for n in names if n.startswith("EPUB/media/")])
        svg_media = [n for n in media_files if n.lower().endswith(".svg")]
        xhtml_files = [n for n in names if n.endswith(".xhtml")]

        mermaid_leftovers = []
        svg_refs = []
        dup_captions = []

        for xf in xhtml_files:
            content = zf.read(xf).decode("utf-8", errors="ignore")
            if 'class="mermaid"' in content or "flowchart LR" in content or "stateDiagram-v2" in content:
                mermaid_leftovers.append(xf)
            if ".svg" in content:
                svg_refs.append(xf)
            if "逻辑示意图" in content:
                dup_captions.append(xf)

        print(f"  - 内部 XHTML 章节文件数: {len(xhtml_files)}")
        print(f"  - 内部嵌入媒体文件数: {len(media_files)} (预期 21 = 1 封面 + 8 独立插图 JPG + 12 Mermaid JPG)")
        for mf in media_files:
            info = zf.getinfo(mf)
            print(f"      * {mf} ({info.file_size // 1024} KB)")

        if svg_media:
            raise AssertionError(f"检测到残留 SVG 媒体文件（微信读书不兼容）: {svg_media}")
        if svg_refs:
            raise AssertionError(f"检测到 XHTML 中仍引用 .svg 路径: {svg_refs}")
        if mermaid_leftovers:
            raise AssertionError(f"检测到残留未转换的 Mermaid 源码: {mermaid_leftovers}")
        if dup_captions:
            raise AssertionError(f"检测到残留重复的‘逻辑示意图’字样: {dup_captions}")
        if len(media_files) != 21:
            raise AssertionError(f"媒体文件数不符，预期 21，实际 {len(media_files)}")

    size_mb = epub_path.stat().st_size / (1024 * 1024)
    print(
        f">>> 校验全部通过！全书 21 张图片 100% 为位图（0 张 SVG 残留），"
        f"无重复题注，最终体积 {size_mb:.2f} MB，可直接导入微信读书！"
    )


if __name__ == "__main__":
    try:
        combined = build_combined_markdown()
        epub = build_epub(combined)
        verify_epub(epub)
    except Exception as exc:
        print(f"[ERROR] 构建失败: {exc}", file=sys.stderr)
        sys.exit(1)
