#!/usr/bin/env python3
"""扫描 Robots/<robot>/<node>/node.cmake 与 Boards/<board>/board.cmake 生成 CMakePresets.json。"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PRESETS_PATH = ROOT / "CMakePresets.json"
BOARDS_DIR = ROOT / "Boards"
ROBOTS_DIR = ROOT / "Robots"
BUILD_TYPES = ("Debug", "Release")

BOARD_VAR_RE = re.compile(r'set\(\s*JF_TARGET_BOARD\s+"?([A-Za-z0-9_.-]+)"?\s*\)')
TOOLCHAIN_VAR_RE = re.compile(r'set\(\s*JF_BOARD_TOOLCHAIN\s+"?([^"\s)]+)"?\s*\)')


def parse_board_toolchains() -> dict[str, str]:
    boards: dict[str, str] = {}
    if not BOARDS_DIR.is_dir():
        return boards

    for board_dir in sorted(p for p in BOARDS_DIR.iterdir() if p.is_dir()):
        meta = board_dir / "board.cmake"
        if not meta.is_file():
            continue
        text = meta.read_text(encoding="utf-8")
        match = TOOLCHAIN_VAR_RE.search(text)
        if not match:
            raise ValueError(f"{meta.relative_to(ROOT)} 缺少 JF_BOARD_TOOLCHAIN 声明")
        boards[board_dir.name] = match.group(1)

    return boards


def discover_nodes(board_toolchains: dict[str, str]) -> list[tuple[str, str, str, str]]:
    nodes: list[tuple[str, str, str, str]] = []
    if not ROBOTS_DIR.is_dir():
        return nodes

    for robot_dir in sorted(p for p in ROBOTS_DIR.iterdir() if p.is_dir()):
        for node_dir in sorted(p for p in robot_dir.iterdir() if p.is_dir()):
            meta = node_dir / "node.cmake"
            if not meta.is_file():
                continue
            text = meta.read_text(encoding="utf-8")
            match = BOARD_VAR_RE.search(text)
            if not match:
                raise ValueError(f"{meta.relative_to(ROOT)} 缺少 JF_TARGET_BOARD 声明")
            board = match.group(1)
            if board not in board_toolchains:
                raise ValueError(
                    f"{meta.relative_to(ROOT)} 绑定了未知板卡 '{board}'，"
                    f"请先创建 Boards/{board}/board.cmake"
                )
            nodes.append((robot_dir.name, node_dir.name, board, board_toolchains[board]))

    return nodes


def make_presets(nodes: list[tuple[str, str, str, str]]) -> dict:
    configure_presets: list[dict] = [
        {
            "name": "base",
            "hidden": True,
            "generator": "Ninja",
            "binaryDir": "${sourceDir}/build/${presetName}",
        },
        {
            "name": "host-tests",
            "inherits": "base",
            "cacheVariables": {
                "CMAKE_BUILD_TYPE": "Debug",
                "JF_BUILD_HOST_TESTS": "ON",
            },
        },
    ]
    build_presets: list[dict] = [
        {"name": "host-tests", "configurePreset": "host-tests"},
    ]
    test_presets: list[dict] = [
        {
            "name": "host-tests",
            "configurePreset": "host-tests",
            "output": {"outputOnFailure": True},
        }
    ]

    for robot, node, board, toolchain in nodes:
        for build_type in BUILD_TYPES:
            name = f"{robot}-{node}-{board}-{build_type}"
            configure_presets.append(
                {
                    "name": name,
                    "inherits": "base",
                    "toolchainFile": f"${{sourceDir}}/Boards/{board}/{toolchain}",
                    "cacheVariables": {
                        "CMAKE_BUILD_TYPE": build_type,
                        "ACTIVE_ROBOT": robot,
                        "ACTIVE_NODE": node,
                    },
                }
            )
            build_presets.append({"name": name, "configurePreset": name})

    return {
        "version": 3,
        "configurePresets": configure_presets,
        "buildPresets": build_presets,
        "testPresets": test_presets,
    }


def encode_presets(data: dict) -> str:
    return json.dumps(data, indent=4, ensure_ascii=False) + "\n"


def read_normalized(path: Path) -> str:
    if not path.is_file():
        return ""
    return path.read_text(encoding="utf-8").replace("\r\n", "\n")


def main() -> int:
    parser = argparse.ArgumentParser(description="生成并校验 JustFrame 的 CMakePresets.json")
    parser.add_argument(
        "--check",
        action="store_true",
        help="若 CMakePresets.json 与扫描结果不一致则返回非零退出码",
    )
    args = parser.parse_args()

    try:
        board_toolchains = parse_board_toolchains()
        nodes = discover_nodes(board_toolchains)
    except ValueError as exc:
        print(f"[ERROR] {exc}", file=sys.stderr)
        return 1

    generated = encode_presets(make_presets(nodes))

    if args.check:
        if read_normalized(PRESETS_PATH) != generated:
            print("CMakePresets.json 已过期，请运行 python scripts/generate_cmake_presets.py", file=sys.stderr)
            return 1
        return 0

    PRESETS_PATH.write_text(generated, encoding="utf-8", newline="\n")
    print(f"已生成 {PRESETS_PATH.relative_to(ROOT)}：1 个主机测试预设 + {len(nodes) * len(BUILD_TYPES)} 个固件预设。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
