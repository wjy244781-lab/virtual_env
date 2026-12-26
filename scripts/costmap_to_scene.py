#!/usr/bin/python3
"""把 optimize_costmap.json 转换为 VirtualEnv 的场景和启动配置。"""

import argparse
import json
import math
import os
from itertools import chain, groupby
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MAP = ROOT / "map/map/cost_map/optimize_costmap.json"
TEMPLATE = ROOT / "configs/simulator.yaml"
HEADER = "# 由 scripts/costmap_to_scene.py 生成，重新运行会更新本文件。\n"


def rectangles(grid):
    """合并连续行中起止列相同的障碍段，返回左闭右开的栅格范围。"""
    active = {}
    # 末尾的空行用于结束延伸到地图边界的矩形。
    for y, row in enumerate(chain(grid, [[]])):
        current = {}
        x = 0
        for value, cells in groupby(row):
            end = x + sum(1 for _ in cells)
            if value == 100:
                current[x, end] = active.pop((x, end), y)
            x = end
        for (left, right), bottom in active.items():
            yield left, bottom, right, y
        active = current


def convert(data, height, config):
    bounds = data["grid_bound"]
    xmin, ymin = bounds["x_min"], bounds["y_min"]
    width, depth = bounds["x_max"] - xmin, bounds["y_max"] - ymin
    grid = [[cell["probability"] for cell in row] for row in data["grid_info"]]
    if width <= 0 or depth <= 0 or len(grid) != depth or any(len(row) != width for row in grid):
        raise ValueError("grid_info 的尺寸与 grid_bound 不匹配")
    if any(p not in (-1, 0, 100) for row in grid for p in row):
        raise ValueError("需要未膨胀的栅格地图，probability 应为 -1、0 或 100")
    # JSON 中的单精度 0.1 会被展开为 0.10000000149011612。
    res = float(f"{data['resolution']:.7g}")
    if not math.isfinite(res) or res <= 0 or not math.isfinite(height) or height <= 0:
        raise ValueError("分辨率和障碍物高度必须是有限正数")

    # T_w_body 与栅格共用地图平面坐标系，行号沿 +Y 递增。
    if not data.get("T_w_body"):
        raise ValueError("缺少用于设置初始位姿的 T_w_body 轨迹")
    first = data["T_w_body"][0]
    x, y, yaw = first["t"]["a"], first["t"]["b"], first["yaw"]
    if not all(math.isfinite(v) for v in (x, y, yaw)):
        raise ValueError("初始位姿必须是有限数值")
    col, row = math.floor(x / res) - xmin, math.floor(y / res) - ymin
    if not (0 <= col < width and 0 <= row < depth and grid[row][col] == 0):
        raise ValueError("T_w_body 首帧未落在空闲格，请检查坐标系和分辨率")
    config["initial"] = {"xyz": [x, y, config["initial"]["xyz"][2]],
                         "rpy_deg": [0, 0, math.degrees(yaw)]}

    def box(name, x0, y0, x1, y1, z, h):
        cx = (xmin + (x0 + x1) / 2) * res
        cy = (ymin + (y0 + y1) / 2) * res
        return {"name": name, "type": "box", "xyz": [round(cx, 9), round(cy, 9), z],
                "size": [round((x1 - x0) * res, 9), round((y1 - y0) * res, 9), h]}

    floor = box("floor", 0, 0, width, depth, -0.1, 0.2)
    floor.update(color=[1, 1, 1], reflectivity=0.25)
    objects = [floor]
    for i, rect in enumerate(rectangles(grid), 1):
        objects.append(box(f"wall_{i}", *rect, height / 2, height))
    return objects


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=DEFAULT_MAP, help="二维代价地图 JSON")
    parser.add_argument("--scene", type=Path, help="场景输出路径，默认 scenes/<输入文件名>.yaml")
    parser.add_argument("--config", type=Path, help="配置输出路径，默认 configs/<输入文件名>.yaml")
    parser.add_argument("--height", type=float, default=3.0, help="障碍物高度，单位米，默认 3")
    args = parser.parse_args()
    name = args.input.stem + ".yaml"
    scene = (args.scene or ROOT / "scenes" / name).resolve()
    config = (args.config or ROOT / "configs" / name).resolve()
    try:
        if scene == config:
            raise ValueError("场景和配置不能使用同一路径")
        for path in (scene, config):
            if path.exists():
                with path.open(encoding="utf-8") as stream:
                    if stream.readline() != HEADER:
                        raise ValueError(f"为保留已有文件，请指定其他输出路径 {path}")

        with args.input.open(encoding="utf-8") as stream:
            data = json.load(stream)
        settings = yaml.safe_load(TEMPLATE.read_text(encoding="utf-8"))
        settings["scene"] = os.path.relpath(scene, config.parent)
        objects = convert(data, args.height, settings)

        scene.parent.mkdir(parents=True, exist_ok=True)
        config.parent.mkdir(parents=True, exist_ok=True)
        with scene.open("w", encoding="utf-8") as stream:
            stream.write(HEADER + "objects:\n")
            for obj in objects:
                stream.write("  - " + yaml.safe_dump(obj, default_flow_style=True,
                                                     sort_keys=False, width=200))
        config.write_text(HEADER + yaml.safe_dump(settings, sort_keys=False, default_flow_style=None),
                          encoding="utf-8")
    except (OSError, ValueError, KeyError, TypeError, IndexError, yaml.YAMLError) as exc:
        parser.error(str(exc))

    print(f"已生成地面和 {len(objects) - 1} 个障碍物，场景保存在 {scene}")
    print(f"启动配置保存在 {config}")


if __name__ == "__main__":
    main()
