#!/usr/bin/env python3
"""Plot the fixed M3 gully audit. Only verified trajectories go on the map."""
import argparse
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PatchCollection
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Patch, Rectangle


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input-json", type=Path, required=True)
    parser.add_argument("--output-png", type=Path, required=True)
    args = parser.parse_args()
    data = json.loads(args.input_json.read_text(encoding="utf-8"))
    edges = {edge["id"]: edge for edge in data["edges"]}
    metrics = data["metrics"]
    res = data["map"]["resolution"]
    ink, go, back, unknown, blocked = "#192D3D", "#007A60", "#2758B0", "#A55A04", "#B33436"
    fig = plt.figure(figsize=(12.2, 7.45), facecolor="white")
    fig.text(.062, .932, "XYθ   /   Round trips at a blind bend", fontsize=21, color=ink, weight="bold")
    fig.text(.062, .889, "M3    •    SYNTHETIC_CONSTRUCTED    /    "
             f"{metrics['round_trip_feasible_count']} of {metrics['total_candidates']} candidates verified"
             f"    /    {metrics['filtered_by_return_check_count']} rejected on return",
             fontsize=11, color="#465F70")
    ax = fig.add_axes([.06, .118, .61, .72])
    ax.set(xlim=(-4.85, 5.5), ylim=(-3.1, 5.15), aspect="equal",
           xlabel="World x (m)", ylabel="World y (m)")
    ax.set_facecolor("#F5F8FA")
    ax.grid(color="#DEE6EA", lw=.65)
    ax.set_axisbelow(True)
    ax.tick_params(labelsize=9, colors="#546776", length=0)
    for spine in ax.spines.values():
        spine.set_color("#D4DFE5")

    def cells(xy, color):
        squares = [Rectangle((x - res / 2, y - res / 2), res, res) for x, y in xy]
        ax.add_collection(PatchCollection(squares, facecolor=color, linewidth=0,
                                          antialiased=False, zorder=2))

    cells(data["obstacle_cells"], "#425769")
    cells([(c["x"], c["y"]) for c in data["true_k_cells"]], "#FFD27A")
    anchor = data["nodes"][0]
    px, py = anchor["x"], anchor["y"]
    ax.add_patch(Circle((px, py), data["map"]["footprint_radius"], fill=False, ls=":",
                        ec="#72879B", lw=1.4, zorder=4))
    ax.scatter(px, py, s=80, color=ink, zorder=7)
    ax.text(px - .45, py + .12, "P", weight="bold", color=ink, fontsize=12)
    names = {101: ("A", "Open ground"), 102: ("B", "Side view"),
             103: ("Q", "Beyond the bend"), 104: ("C", "Enclosed pocket")}
    labels = {101: (-.4, -.4), 102: (-.4, .18), 103: (-.42, .18), 104: (-.43, .12)}
    panel = fig.add_axes([.705, .134, .274, .69])
    panel.set(xlim=(0, 1), ylim=(0, 1))
    panel.axis("off")
    panel.text(0, .975, "EDGE AUDIT", color=ink, weight="bold", fontsize=11)
    for index, audit in enumerate(data["audits"]):
        vid = audit["viewpoint_id"]
        letter, title = names[vid]
        edge = edges[audit["outbound_edge_id"]]
        x, y = audit["target"]
        color = go if audit["round_trip_feasible"] else unknown if audit["resolvable_for_m4"] else blocked
        symbol = "↔" if audit["round_trip_feasible"] else "→"
        top = .885 - index * .226
        panel.plot([0, .97], [top + .045] * 2, color="#D5E0E6", lw=1)
        panel.text(0, top - .014, f"P {symbol} {letter}    {title}", color=color, weight="bold", fontsize=12.5)
        if audit["round_trip_feasible"]:
            for path, shade, style in [(edge, go, "-"), (edges[audit["return_edge_id"]], back, "--")]:
                xs, ys, _ = zip(*path["trajectory"])
                ax.plot(xs, ys, lw=3 if style == "-" else 1.85, color=shade, ls=style, zorder=5)
            x, y, yaw = edge["trajectory"][-1]
            ax.annotate("", (x + .42 * math.cos(yaw), y + .42 * math.sin(yaw)), (x, y),
                        arrowprops=dict(arrowstyle="-|>", lw=1.8, color=go), zorder=7)
            detail = (f"Out {audit['outbound_seconds']:.2f} s    /    Back {audit['return_seconds']:.2f} s"
                      f"\n{audit['return_mode'].replace('_', ' ').title()}")
        elif audit["resolvable_for_m4"]:
            mx, my = zip(*edge["missing_cells"])
            ax.scatter(mx, my, s=7, color=unknown, linewidth=0, zorder=5)
            ax.text(min(mx) - .06, min(my) - .37, "K", color=unknown, fontsize=12, weight="bold")
            detail = f"Deferred for observation\n{audit['missing_cell_count']} missing cells in K"
        else:
            detail = "Blocked by known obstacles\nNo verified outbound path"
        panel.text(0, top - .067, detail, va="top", linespacing=1.5, color=ink, fontsize=10.5)
        ax.scatter(x, y, s=78, color=color, edgecolor="white", linewidth=1.25, zorder=8)
        dx, dy = labels[vid]
        ax.text(x + dx, y + dy, letter, color=color, fontsize=12, weight="bold", zorder=9)
    fig.legend(handles=[Line2D([], [], color=go, lw=2.6, label="Verified outbound"),
                        Line2D([], [], color=back, ls="--", lw=2, label="Verified return"),
                        Patch(facecolor="#425769", label="Known obstacle"),
                        Patch(facecolor="#FFD27A", label="Missing ground"),
                        Line2D([], [], marker=".", ls="", color=unknown, label="Extracted cells")],
               frameon=False, ncol=5, loc="lower center", bbox_to_anchor=(.5, .012), fontsize=10)
    args.output_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.output_png, dpi=160)
    plt.close(fig)
    print(f"Saved {args.output_png.name}")


if __name__ == "__main__":
    main()
