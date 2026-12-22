#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
使用本地 Chrome/Edge 无头浏览器将 SVG 矢量图精准栅格化为高清位图
"""

import os
import re
import shutil
import subprocess
import tempfile
from pathlib import Path
from PIL import Image

ROOT = Path(__file__).resolve().parent.parent
IMG_DIR = ROOT / "assets" / "images"
BUILD_DIR = ROOT / "build"
CACHE_DIR = BUILD_DIR / ".epub_media_cache"


def find_headless_browser() -> str:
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
    return 1200.0, 740.0


def rasterize_svg(svg_path: Path, out_path: Path, max_dim: int = 1600, fmt: str = "JPEG", quality: int = 90) -> None:
    browser_exe = find_headless_browser()
    svg_text = svg_path.read_text(encoding="utf-8")
    orig_w, orig_h = parse_svg_dimensions(svg_text)
    scale = max_dim / max(orig_w, orig_h)
    tw = max(1, int(round(orig_w * scale)))
    th = max(1, int(round(orig_h * scale)))

    html_doc = f"""<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<style>
  * {{ margin: 0; padding: 0; box-sizing: border-box; }}
  html, body {{ width: 100%; height: 100%; background: #FFFFFF; overflow: hidden; }}
  #stage {{ width: {tw}px; height: {th}px; background: #FFFFFF; overflow: hidden; }}
  #stage > svg {{ width: {tw}px !important; height: {th}px !important; display: block; }}
</style>
</head>
<body>
  <div id="stage">{svg_text}</div>
</body>
</html>
"""
    with tempfile.TemporaryDirectory() as tmp_dir:
        tmp = Path(tmp_dir)
        hp = tmp / "render.html"
        pp = tmp / "shot.png"
        hp.write_text(html_doc, encoding="utf-8")
        cmd = [
            browser_exe,
            "--headless=new",
            "--disable-gpu",
            "--no-sandbox",
            "--hide-scrollbars",
            "--force-device-scale-factor=1",
            f"--window-size={tw + 120},{th + 260}",
            f"--screenshot={pp}",
            hp.as_uri(),
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="ignore")
        if res.returncode != 0 or not pp.exists():
            raise RuntimeError(f"渲染 SVG 失败 ({svg_path.name}): {res.stderr}")
        out_path.parent.mkdir(parents=True, exist_ok=True)
        with Image.open(pp) as im:
            cropped = im.crop((0, 0, tw, th)).convert("RGB")
            if fmt.upper() == "PNG":
                cropped.save(out_path, format="PNG", optimize=True)
            else:
                cropped.save(out_path, format="JPEG", quality=quality, optimize=True)


def main():
    CACHE_DIR.mkdir(parents=True, exist_ok=True)
    cover_svg = BUILD_DIR / "cover.svg"
    cover_png = BUILD_DIR / "cover.png"
    rasterize_svg(cover_svg, cover_png, max_dim=1600, fmt="PNG")
    print(f"  [封面 PNG] {cover_png.name} ({cover_png.stat().st_size // 1024} KB)")

    for svg in sorted(IMG_DIR.glob("*.svg")):
        out = CACHE_DIR / f"{svg.stem}.jpg"
        rasterize_svg(svg, out, max_dim=1600, fmt="JPEG", quality=90)
        print(f"  [SVG->JPG] {svg.name} -> {out.name} ({out.stat().st_size // 1024} KB)")
    print("全部封面与正文 SVG 渲染完毕！")


if __name__ == "__main__":
    main()
