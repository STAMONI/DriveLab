#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""生成地图预览图：CAD 原图、栅格地图（带米制网格/标注）、CAD 与地图对照图。"""
from __future__ import annotations

import os
import re
import sys
import tempfile
from pathlib import Path

os.environ.setdefault("MPLCONFIGDIR", tempfile.mkdtemp(prefix="mplcfg-"))

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle

try:
    import ezdxf
    from ezdxf import path as ezpath
except ImportError:  # pragma: no cover
    sys.exit("缺少依赖 ezdxf，请先: pip install ezdxf pillow numpy matplotlib")

CJK_CANDIDATES = [
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
    "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc",
]
CJK = next((f for f in CJK_CANDIDATES if os.path.exists(f)), None)
FP_TITLE = FontProperties(fname=CJK, size=15) if CJK else FontProperties(size=15)
FP_TXT = FontProperties(fname=CJK, size=8) if CJK else FontProperties(size=8)
FP_SMALL = FontProperties(fname=CJK, size=7) if CJK else FontProperties(size=7)

OCC_HANDLES = [Rectangle((0, 0), 1, 1, fc=(1, 1, 1), ec="#666"),
               Rectangle((0, 0), 1, 1, fc=(0.10, 0.10, 0.10), ec="#666"),
               Rectangle((0, 0), 1, 1, fc=(0.81, 0.81, 0.81), ec="#666")]
OCC_LABELS = ["可通行 free (254)", "障碍 occupied (0)", "未知 unknown (205)"]

LAYER_LABELS = {
    "ROAD_EDGE": "道路边缘",
    "LANE_LINE": "车道线",
    "STOP_LINE": "停止线",
    "CROSSWALK": "斑马线",
    "PARKING_LINE": "停车位线",
    "DIRECTION": "方向箭头",
}


def flatten(entity, tol=0.1):
    t = entity.dxftype()
    if t == "LWPOLYLINE":
        try:
            p = ezpath.make_path(entity)
            pts = [(v.x, v.y) for v in p.flattening(tol)]
        except Exception:
            pts = [(q[0], q[1]) for q in entity.get_points("xy")]
        if entity.closed and pts[0] != pts[-1]:
            pts.append(pts[0])
        return np.asarray(pts, float)
    if t == "LINE":
        s, e = entity.dxf.start, entity.dxf.end
        return np.asarray([(s.x, s.y), (e.x, e.y)], float)
    if t == "SOLID":
        v = [entity.dxf.vtx0, entity.dxf.vtx1, entity.dxf.vtx2, entity.dxf.vtx3]
        return np.asarray([(v[i].x, v[i].y) for i in (0, 1, 3, 2)], float)
    return np.zeros((0, 2))


def load_dxf(dxf_path):
    doc = ezdxf.readfile(str(dxf_path))
    msp = doc.modelspace()
    data = {k: [] for k in ("ROAD_EDGE", "LANE_LINE", "STOP_LINE",
                            "CROSSWALK", "PARKING_LINE", "DIRECTION")}
    labels = []
    for e in msp:
        lay = e.dxf.layer
        if lay in data and e.dxftype() in ("LWPOLYLINE", "LINE", "SOLID"):
            data[lay].append((e, flatten(e)))
        elif lay in ("ZONE_TEXT", "SHEET") and e.dxftype() == "TEXT":
            data.setdefault("TEXT", []).append(e)
    return data


def read_map(pgm_path: Path, yaml_path: Path):
    from PIL import Image
    arr = np.array(Image.open(pgm_path))
    txt = yaml_path.read_text(encoding="utf-8")
    res = float(re.search(r"resolution:\s*([0-9.]+)", txt).group(1))
    org = [float(v) for v in re.search(r"origin:\s*\[([^\]]+)\]", txt).group(1).split(",")]
    return arr, res, (org[0], org[1])


def rgb_view(arr):
    rgb = np.zeros((*arr.shape, 3), np.float32)
    rgb[arr == 254] = (1, 1, 1)
    rgb[arr == 0] = (0.10, 0.10, 0.10)
    rgb[(arr != 254) & (arr != 0)] = (0.81, 0.81, 0.81)
    return rgb


def draw_occupancy(ax, arr, res, origin, title, labels=(), annotate=True,
                   show_grid=True, legend=True):
    ox, oy = origin
    h, w = arr.shape
    ext = [ox, ox + w * res, oy, oy + h * res]
    ax.imshow(rgb_view(arr), origin="upper", extent=ext, interpolation="nearest",
              zorder=1)
    ax.set_xlim(ox, ox + w * res)
    ax.set_ylim(oy, oy + h * res)
    ax.set_aspect("equal")
    if show_grid:
        ax.set_xticks(np.arange(0, 8, 1))
        ax.set_yticks(np.arange(0, 5, 1))
        ax.set_xticks(np.arange(0, 8, 0.5), minor=True)
        ax.set_yticks(np.arange(0, 5, 0.5), minor=True)
        ax.grid(which="major", color="#2f6f9f", lw=0.6, alpha=0.55, zorder=2)
        ax.grid(which="minor", color="#2f6f9f", lw=0.3, alpha=0.25, zorder=2)
        ax.tick_params(labelsize=7)
    ax.set_xlabel("x [m]", fontsize=8)
    ax.set_ylabel("y [m]", fontsize=8)
    ax.set_title(title, fontproperties=FP_TITLE, pad=10)

    # 场地范围虚线框
    ax.add_patch(Rectangle((0, 0), 7.0, 4.2, fill=False, ec="#e03c3c", lw=0.8,
                           ls=(0, (5, 4)), zorder=3))

    for (txt, x, y) in labels:
        ax.text(x / 100.0, y / 100.0, txt, fontproperties=FP_SMALL,
                color="#1a1a1a", ha="center", va="center", zorder=6,
                bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none",
                          alpha=0.72))

    if annotate:
        # 总尺寸：写在图幅外扩的灰边里（不裁切、不压线）
        ax.text(3.5, 4.262, "7.00 m", fontproperties=FP_SMALL, ha="center",
                va="center", color="#333", zorder=6)
        ax.text(7.062, 2.1, "4.20 m", fontproperties=FP_SMALL, ha="center",
                va="center", rotation=90, color="#333", zorder=6)
        # 车道宽度：取货点A(岛1)与障碍训练区(岛2)之间的竖向车道
        ax.annotate("", xy=(1.75, 2.75), xytext=(2.55, 2.75),
                    arrowprops=dict(arrowstyle="<->", color="#0a6e2f", lw=1.0,
                                    shrinkA=0, shrinkB=0))
        ax.text(2.15, 2.82, "车道 0.80 m", fontproperties=FP_SMALL,
                ha="center", va="bottom", color="#0a6e2f", zorder=6)

    if legend:
        ax.legend(OCC_HANDLES, OCC_LABELS, loc="upper center",
                  bbox_to_anchor=(0.5, -0.11), ncol=3, frameon=False,
                  prop=FP_SMALL, handlelength=1.6, columnspacing=2.0)


def draw_cad(ax, data, title, show_labels=True, legend=True):
    style = {
        "ROAD_EDGE": ("#111111", 1.6, True),
        "LANE_LINE": ("#1f9e3a", 1.4, False),
        "STOP_LINE": ("#d40000", 1.2, True),
        "CROSSWALK": ("#00989c", 1.0, True),
        "PARKING_LINE": ("#7a2bbf", 1.0, False),
        "DIRECTION": ("#e08a00", 1.0, True),
    }
    for lay, items in data.items():
        if lay not in style:
            continue
        color, lw, filled = style[lay]
        for e, pts in items:
            if len(pts) < 2:
                continue
            if filled and e.dxftype() == "SOLID":
                ax.fill(pts[:, 0] / 100.0, pts[:, 1] / 100.0, color=color,
                        lw=0, zorder=3)
            else:
                ax.plot(pts[:, 0] / 100.0, pts[:, 1] / 100.0, color=color,
                        lw=lw, zorder=3,
                        solid_capstyle="round", solid_joinstyle="round")
    if show_labels:
        for e in data.get("TEXT", []):
            if e.dxf.layer != "ZONE_TEXT":
                continue
            if not (0 <= e.dxf.insert.x <= 700 and 0 <= e.dxf.insert.y <= 420):
                continue  # 场地外注释（如“预留区”）不属于场地，不画
            ax.text(e.dxf.insert.x / 100.0, e.dxf.insert.y / 100.0, e.dxf.text,
                    fontproperties=FP_SMALL, fontsize=7, color="#444",
                    ha="center", va="center", zorder=5)
    ax.set_xlim(-0.15, 7.15)
    ax.set_ylim(-0.15, 4.35)
    ax.set_aspect("equal")
    ax.set_xticks(np.arange(0, 8, 1))
    ax.set_yticks(np.arange(0, 5, 1))
    ax.grid(color="#bbbbbb", lw=0.4, ls=":", alpha=0.7)
    ax.tick_params(labelsize=7)
    ax.set_xlabel("x [m]", fontsize=8)
    ax.set_ylabel("y [m]", fontsize=8)
    ax.set_title(title, fontproperties=FP_TITLE, pad=10)
    if legend:
        handles = [Line2D([], [], color=c, lw=lw) for c, lw, _ in style.values()]
        ax.legend(handles, [LAYER_LABELS.get(k, k) for k in style],
                  loc="upper center", bbox_to_anchor=(0.5, -0.13), ncol=3,
                  fontsize=7, prop=FP_SMALL, frameon=False, columnspacing=1.2,
                  handlelength=1.6)


def main():
    here = Path(__file__).resolve().parents[1]
    if len(sys.argv) > 1:
        dxf_path = Path(sys.argv[1])
    else:  # 优先用包内自带的 DXF，其次兼容旧位置（包目录上一级）
        local = here / "车道平面图.dxf"
        dxf_path = local if local.exists() else here.parent / "车道平面图.dxf"
    maps_dir = here / "maps"
    out_dir = here / "preview"
    out_dir.mkdir(parents=True, exist_ok=True)

    data = load_dxf(dxf_path)
    labels = [(e.dxf.text, e.dxf.insert.x, e.dxf.insert.y)
              for e in data.get("TEXT", []) if e.dxf.layer == "ZONE_TEXT"
              and 0 <= e.dxf.insert.x <= 700 and 0 <= e.dxf.insert.y <= 420]

    base_pgm, base_yaml = maps_dir / "lane_map.pgm", maps_dir / "lane_map.yaml"
    mark_pgm, mark_yaml = maps_dir / "lane_map_markings.pgm", maps_dir / "lane_map_markings.yaml"

    # 1) 原图
    fig, ax = plt.subplots(figsize=(14, 8.4), dpi=150)
    draw_cad(ax, data, "车道及道路标线平面图 · CAD 原始几何（单位 m，按 1:100 由 cm 换算）")
    fig.tight_layout()
    fig.savefig(out_dir / "dxf_original.png", facecolor="white")
    plt.close(fig)

    # 2) 导航底图
    if base_pgm.exists():
        arr, res, origin = read_map(base_pgm, base_yaml)
        fig, ax = plt.subplots(figsize=(13, 8.2), dpi=150)
        draw_occupancy(
            ax, arr, res, origin,
            f"lane_map — Nav2 静态地图   {arr.shape[1]}×{arr.shape[0]} px · "
            f"{res:.2f} m/px · origin=({origin[0]:.2f},{origin[1]:.2f})",
            labels=labels)
        fig.tight_layout()
        fig.savefig(out_dir / "lane_map_preview.png", facecolor="white")
        plt.close(fig)

    # 3) 含标线版本
    if mark_pgm.exists():
        arr, res, origin = read_map(mark_pgm, mark_yaml)
        fig, ax = plt.subplots(figsize=(13, 8.2), dpi=150)
        draw_occupancy(
            ax, arr, res, origin,
            f"lane_map_markings — 叠加道路标线   {arr.shape[1]}×{arr.shape[0]} px · "
            f"{res:.2f} m/px",
            labels=labels)
        fig.tight_layout()
        fig.savefig(out_dir / "lane_map_markings_preview.png", facecolor="white")
        plt.close(fig)

    # 4) 对照图
    if base_pgm.exists():
        arr, res, origin = read_map(base_pgm, base_yaml)
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(18, 6.4), dpi=150)
        draw_cad(ax1, data, "CAD 原始图纸", show_labels=True, legend=False)
        draw_occupancy(ax2, arr, res, origin, "栅格化结果 lane_map", labels=labels,
                       annotate=False, show_grid=False, legend=False)
        fig.legend(OCC_HANDLES, OCC_LABELS, loc="lower center", ncol=3,
                   frameon=False, prop=FP_SMALL, handlelength=1.6,
                   columnspacing=2.0)
        fig.tight_layout(rect=(0, 0.06, 1, 1))
        fig.savefig(out_dir / "cad_vs_map.png", facecolor="white")
        plt.close(fig)

    print("previews written to", out_dir)


if __name__ == "__main__":
    main()