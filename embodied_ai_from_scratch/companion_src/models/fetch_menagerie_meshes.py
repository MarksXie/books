#!/usr/bin/env python3
"""
可选辅助工具：从 Google DeepMind MuJoCo Menagerie (Apache-2.0) 拉取官方 SO-ARM100 STL 外观网格。
说明：
  本书默认使用的 `so100_tabletop.xml` 是 100% 自包含的几何原语高精度模型，无需运行本脚本即可直接跑通全书所有章节实验！
  如果您在完成全书学习后，希望欣赏 3D 打印舵机外壳的精细外观渲染网格，可按需运行本脚本将官方外观资产下载至 `models/menagerie_so100/`。
"""

from __future__ import annotations

import argparse
import pathlib
import urllib.request

MENAGERIE_BASE_URL = (
    "https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/main/trs_so_arm100/"
)
FILES_TO_FETCH = [
    "so_arm100.xml",
    "scene.xml",
    "LICENSE",
    "README.md",
]


def download_menagerie_metadata(dest_dir: pathlib.Path) -> None:
    dest_dir.mkdir(parents=True, exist_ok=True)
    for rel_path in FILES_TO_FETCH:
        target = dest_dir / rel_path
        target.parent.mkdir(parents=True, exist_ok=True)
        url = MENAGERIE_BASE_URL + rel_path
        print(f"[fetch] 正在下载 {url} -> {target}")
        urllib.request.urlretrieve(url, target)
    print(
        f"\n[完成] SO-ARM100 官方描述文件已保存至: {dest_dir}\n"
        "提示：如需完整二进制 STL 网格，可执行:\n"
        "  git clone --filter=blob:none --sparse https://github.com/google-deepmind/mujoco_menagerie.git\n"
        "  cd mujoco_menagerie && git sparse-checkout set trs_so_arm100"
    )


def main() -> None:
    parser = argparse.ArgumentParser(description="拉取 MuJoCo Menagerie SO-ARM100 参考模型描述文件")
    parser.add_argument(
        "--dest",
        type=pathlib.Path,
        default=pathlib.Path(__file__).resolve().parent / "menagerie_so100",
        help="保存目标路径",
    )
    args = parser.parse_args()
    download_menagerie_metadata(args.dest)


if __name__ == "__main__":
    main()
