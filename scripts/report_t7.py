#!/usr/bin/env python3
"""Validate the paired T7 runs and produce portable CSV, SVG and Markdown."""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
from statistics import median
from xml.sax.saxutils import escape

POLICIES = {"outbound": "仅去程", "return": "往返检查", "area": "面积补扫",
            "direction": "方向补扫", "max8": "最大值消融"}
SCENES = {
    "bend": ("弯后可通", {"hidden": "尚未观测", "open": "确认可通"}),
    "cliff": ("断坎阻断", {"hidden": "尚未观测", "cliff": "确认断坎"}),
    "persistent": ("持续遮挡", {"hidden": "补扫前", "still_hidden": "无新增证据"}),
    "turn": ("转向受阻", {"hidden": "正常朝向", "low_ne": "东北向低分", "bypass": "出现绕路"}),
    "reverse": ("原路倒车", {"initial": "同向衔接", "opposite_yaw": "反向衔接"}),
    "detour": ("替代回路", {"initial": "原退路可用", "island": "新增孤障"}),
    "cut": ("旧退路失效", {"initial": "原退路可用", "sealed": "退路封闭"}),
    "empty": ("无候选", {"initial": "有候选", "empty": "清空候选"}),
    "budget": ("搜索超时", {"initial": "正常预算", "two_expansions": "限两次扩展"}),
    "archive": ("历史快照", {"mixed_turn_stop": "混合转向停车"}),
}
LABELS = {
    "A": ("A", "#dcecfb", "#184b80"), "B+": ("已有 B", "#c1eee4", "#075e50"),
    "ring+": ("环带 B", "#c1eee4", "#075e50"), "Q": ("Q", "#ebdffc", "#5c3883"),
    "V": ("V", "#e6eef3", "#39566b"), "none": ("停选", "#feebda", "#994613"),
    "exit": ("出口", "#dcf1df", "#146538"), "exit+": ("出口兼补扫", "#dcf1df", "#146538"),
}


def require(ok, message):
    if not ok:
        raise ValueError(message)


def validate(data):
    frames = data["frames"]
    order = [(s, e) for s, (_, names) in SCENES.items() for e in names]
    require([(f["scene"], f["event"]) for f in frames] == order, "missing/reordered frames")
    require(data["schema"] == 1 and data["decisions"] == len(order) * len(POLICIES)
            and not data["failures"], "incomplete or failed T7 run")
    for f in frames:
        key = f["scene"], f["event"]
        raw = f["input"]
        source = "HISTORICAL_MIXED_TURN_STOP" if key[0] == "archive" else "SYNTHETIC_CONSTRUCTED"
        require(raw["source"] == source, f"bad data provenance in {key}")
        require(f["t6_expected"] == f["t6_actual"], f"T6 mismatch in {key}")
        require([r["policy"] for r in f["results"]] == list(POLICIES), f"unpaired {key}")
        for r in f["results"]:
            require(r["passed"] and r["expected"] == r["actual"] and not r["errors"],
                    f"decision mismatch in {key}")
            require(r["raw_count"] == len(raw["candidates"]) and r["pool"] == len(r["scores"])
                    and r["eligible"] == sum(c["eligible"] for c in r["scores"]), f"pool {key}")
            require(r["ablation"] == (r["policy"] == "max8"), f"ablation flag in {key}")
            require(math.isfinite(r["decision_ms"]) and r["decision_ms"] >= 0, f"time {key}")
            require(r["audits"] == f["results"][0]["audits"], f"formal M3 changed in {key}")
            require(r["outbound"] - r["round_trip"] == r["filtered_by_return_check_count"],
                    f"return accounting in {key}")
            require(sum(c["selected"] for c in r["scores"]) == int(r["actual"] != "none"),
                    f"selected count in {key}")
            for c in r["scores"]:
                if c["eligible"]:
                    value = (c["G"] + c["lambda"] * c["r"] * c["N"]) / c["total_s"]
                    require(math.isclose(c["score"], value, rel_tol=1e-8), f"score in {key}")
    require(frames[0]["input"] == frames[2]["input"] == frames[6]["input"],
            "pre-reveal maps differ")
    require(frames[4]["input"] == frames[5]["input"], "persistent map changed")
    before, after = (dict(frames[i]["input"]) for i in (6, 7))
    after["operations"] = list(after["operations"])
    change = after["operations"].pop(-2)  # the mound is painted last
    require(before == after and change == ["observed_channel", 1.4, 3.7, -1.1, 1.35, 1, .15],
            "single-channel intervention changed other inputs")
    return frames


def write_csv(path, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def tabulate(frames, out):
    rows = []
    for f in frames:
        for r in f["results"]:
            selected = next((c for c in r["scores"] if c["selected"]), {})
            flat = {k: v for k, v in r.items() if not isinstance(v, list)}
            rows.append(dict(scene=f["scene"], frame=f["frame"], event=f["event"],
                             source=f["input"]["source"], **flat,
                             **{k: selected.get(k) for k in ("G", "r", "N", "score", "total_s")}))
    write_csv(out / "decisions.csv", rows)
    totals = []
    for policy in POLICIES:
        group = [r for r in rows if r["policy"] == policy]
        times = sorted(r["decision_ms"] for r in group)
        totals.append(dict(policy=policy, decisions=len(group), passed=sum(r["passed"] for r in group),
                           **{k: sum(r[k] for r in group) for k in
                              ("raw_count", "pool", "eligible", "filtered_by_return_check_count",
                               "filtered_in_policy", "timeouts", "tier2_queries")},
                           supplement=sum(r["actual"].endswith("+") for r in group),
                           no_target=sum(r["actual"] == "none" for r in group),
                           median_ms=round(median(times), 3),
                           p95_ms=round(times[math.ceil(len(times) * .95) - 1], 3),
                           max_ms=round(max(times), 3), above_350ms=sum(v > 350 for v in times)))
    write_csv(out / "strategy_summary.csv", totals)
    return totals


def label(x, y, text, size=17, fill="#163047", anchor="start", weight=400):
    return (f'<text x="{x}" y="{y}" font-size="{size}" fill="{fill}" '
            f'text-anchor="{anchor}" font-weight="{weight}">{escape(str(text))}</text>')


def svg(path, height, title, subtitle, body):
    header = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1100 {height}" '
              f'width="1100" height="{height}" font-family="Microsoft YaHei, Noto Sans CJK SC, sans-serif">',
              f'<title>{escape(title)}</title>', '<rect width="100%" height="100%" fill="#fafcfd"/>',
              '<rect width="8" height="96" fill="#087b74"/>', label(32, 42, title, 28, weight=700),
              label(33, 76, subtitle, 16, "#53697b")]
    path.write_text("\n".join(header + body + ["</svg>", ""]), encoding="utf-8")


def charts(frames, totals, out):
    cells = [label(32, 128, "场景", weight=700), label(160, 128, "当前输入", weight=700)]
    for col, name in enumerate(POLICIES.values()):
        cells.append(label(375 + col * 155, 128, name, 17, anchor="middle", weight=700))
    for i, f in enumerate(frames):
        y = 148 + i * 38
        scene, events = SCENES[f["scene"]]
        if f["frame"] == 0:
            cells.extend([f'<path d="M32 {y-4}H1070" stroke="#dbe4ea"/>',
                          label(32, y + 22, scene, 17, weight=700)])
        cells.append(label(160, y + 22, events[f["event"]], 16, "#42586c"))
        for j, r in enumerate(f["results"]):
            text, bg, fg = LABELS[r["actual"]]
            x = 375 + j * 155
            cells.extend([f'<rect x="{x-73}" y="{y}" width="146" height="31" rx="5" fill="{bg}"/>',
                          label(x, y + 22, text, 16, fg, "middle", 600)])
    cells += [label(32, 938, "A 为普通点，B 为补观测点，Q 在弯后，V 为走廊目标。环带 B 由算法自动采出。", 16),
              label(32, 965, "历史快照只有一个测试出口。面积组把同一出口兼作补扫点。停选表示本轮无目标。", 16)]
    svg(out / "choices.svg", 990, "相同地图下，各策略选了哪里？",
        "九类构造序列及一帧历史地图  /  第五列仅在估计补扫收益时取八方向最高分", cells)

    # Show all measurements. The small vertical offsets prevent coincident
    # times from concealing one another. Use log1p so zero is representable.
    upper = max(1000, max(r["max_ms"] for r in totals) * 1.15)
    scale = lambda v: round(180 + 674 * math.log1p(v) / math.log1p(upper), 2)
    dots = []
    for tick in (0, 1, 10, 100, 350, 1000, 3000, 10000):
        if tick > upper:
            continue
        x = scale(tick)
        color = "#a43f18" if tick == 350 else "#d8e2e9"
        dots += [f'<path d="M{x} 133V457" stroke="{color}" stroke-dasharray="4 3"/>',
                 label(x, 122, tick, 15, "#a43f18" if tick == 350 else "#52677a", "middle")]
    dots.extend([label(931, 122, "中位数", 15, anchor="middle"), label(1034, 122, "最大值", 15, anchor="middle")])
    for j, row in enumerate(totals):
        y = 166 + 64 * j
        dots += [label(32, y+6, POLICIES[row["policy"]], weight=600),
                 f'<path d="M180 {y}H854" stroke="#c9d6df"/>',
                 label(931, y+6, f'{row["median_ms"]:.1f}', 17, anchor="middle"),
                 label(1034, y+6, f'{row["max_ms"]:.1f}', 17, anchor="middle")]
        for i, f in enumerate(frames):
            v = f["results"][j]["decision_ms"]
            color = "#b74419" if v > 350 else "#087b74"
            desc = f'{SCENES[f["scene"]][0]} / {SCENES[f["scene"]][1][f["event"]]}  {v:.3f} ms'
            dots.append(f'<circle cx="{scale(v)}" cy="{y + (i % 5 - 2) * 7}" r="4.4" '
                        f'fill="{color}" fill-opacity=".78"><title>{escape(desc)}</title></circle>')
    dots.append(label(32, 496, "横轴按 log(1 + 毫秒) 缩放。每点为一帧决策，橙色表示超过 350 ms 的参考线。", 16))
    svg(out / "latency.svg", 524, "离线选点耗时分布（毫秒）",
        "包括正式路网、收益估计与选点，不计入编译、读图、额外复核或文件写入", dots)


def analysis(frames, totals, out):
    def chosen(event, method):
        f = next(f for f in frames if f["scene"] == "turn" and f["event"] == event)
        row = next(r for r in f["results"] if r["policy"] == method)
        return next(c for c in row["scores"] if c["selected"])

    initial = chosen("hidden", "direction")
    low = chosen("low_ne", "direction")
    ablated = chosen("low_ne", "max8")
    area = chosen("low_ne", "area")
    metadata = frames[-1]["input"]
    timing = "\n".join(
        f'| {POLICIES[t["policy"]]} | {t["passed"]}/{t["decisions"]} | {t["raw_count"]} | '
        f'{t["pool"]} | {t["eligible"]} | {t["filtered_in_policy"]} | {t["timeouts"]} | '
        f'{t["median_ms"]:.2f} | {t["p95_ms"]:.2f} | {t["max_ms"]:.2f} | {t["above_350ms"]} |'
        for t in totals)
    guards = sum(f["t6_actual"] != "not_requested" for f in frames)
    text = f"""# T7 离线选点对照与方向消融

九类构造序列共 19 帧，加一帧历史停车地图。四种策略和一种收益消融分别使用每帧同一份地图、起点、候选和规划预算。100 次决策均符合对应策略的预期，另有 {guards} 次 T6 离线检查。通过表示与预期一致，不能当作任务成功率。

![各策略逐帧选点](choices.svg)

## 方向信息改变了哪个决定

弯前最初看不见缺测区 K。只计去程和只加往返的两组都选普通点 A。方向组在已验证的环带上选择 B，坐标为 ({initial['xy'][0]:.2f}, {initial['xy'][1]:.2f}) m，可见比例 {initial['r']:.3f}，潜在新增收益 {initial['N']:.0f}，得分 {initial['score']:.3f}。两个候选 Q 共用的表面点和前沿点各自去重。

只将已观测弯道入口的东北向分数从 0.92 降到 0.15，正式路网中两个 Q 均因转向受阻被拒。方向组转选 A，得分 {low['score']:.3f}。最大值消融仍给 B 估出 {ablated['N']:.0f} 的新增收益，面积组仍给 B 估出 {area['N']:.0f} 的面积代理值。两组都选 B。五组的正式路网判定相同，八方向取最大值只影响收益估计。东侧出现已知绕路后，方向组直接选 Q，面积组仍选择补扫。

弯后可通与断坎两组的初始输入逐项相同。下一帧确认可通时五组均选 Q，确认断坎时均选 A。持续遮挡序列只开放已有视点，补扫后缺测没有减少，三种补扫策略均抑制原位重试并转选 A。

## 退路与拒止

- 同向衔接的窄槽中，原路倒车可行，往返检查额外筛除 0 个候选。只把旧路所需的衔接朝向改为反向后，车可退到位置却无法原地转回，四种要求往返的策略各筛除同一个候选。仅去程组仍选 V。后者也计算了 M3 往返诊断，但不将其用于筛选。
- 孤障切断旧退路时，复核上一帧轨迹找到已知绕路。封闭目标侧后，短段仍通，完整退路无替代，T6 撤销输出。空候选和仅允许两次扩展分别触发无候选和搜索超时，两者都没有保留旧路径。

## 计算代价

| 策略 | 符合预期 | 输入候选 | 评分池 | 合格 | 实际退路筛除 | M3 超时 | 中位 ms | P95 ms | 最大 ms | 超过 350 ms |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
{timing}

![各策略决策耗时](latency.svg)

每组 20 次，P95 取排序后第 19 次。候选统计按帧累计，评分池含额外环带候选。M3 超时按原始候选统计。350 ms 仅为线上周期参考值。每组均调用同一 M3→M4→M5 接口，基线为 M5 的仅去程代理，包含共用的路网诊断开销，未计时原生 ROS 2 TARE。每帧按列顺序各运行一次，机器负载会影响耗时。

## 可复查的输入和限制

- 构造数据均标为 `SYNTHETIC_CONSTRUCTED`。各序列从同一锚点重评，地图按预定帧更新，不根据选点推演车辆运动。序列内各策略分别维护承诺与补扫记忆。地图以 140×140、0.1 m、全已测且八方向 0.92 初始化。JSON 中的 operations 按顺序记录操作、x 和 y 的上下界、通道和值。弯道足迹半径 0.5 m，走廊 0.45 m，历史快照 0.6 m，概率门槛均为 0.5。
- 统一使用 λ = 0.5、观测时间 1.5 s。面积基线沿用 T5 对照的每缺测格 8 个代理单位，量值不能直接解释为真实新增覆盖。弯道用显式掩码，关闭神经上下文恢复，最多评估 1 个簇、2 个环带点。弯道离线搜索上限 30,000 次扩展，每次搜索最多 3 s，专测超时的帧另限两次扩展。这些设置不修改线上参数。
- 历史输入为固定源码提交 b97d0fa 下的 `docs/fixes/fixtures/mixed_turn_stop.txt`。共 {metadata['rows']}×{metadata['cols']} 格，{metadata['observed']} 格物理已测，{metadata['valid']} 格模型有效。沿用旧 ROS 测试的八方向全零规则重建 {metadata['occupied']} 格占据。原始占据、高程、真实视点和覆盖编号均缺失。沿用起点向东 2 m 的出口查询，补入单个评分标记、平地高程假设并关闭环带采样。五种策略均验证同一出口可往返，面积组还将其识别为补扫点。此帧只能检验历史出口和门禁，不能验证补扫收益。
- 本轮未启动仿真、实车或硬件，未测闭环覆盖率、返航率，也没有验证线上实时性。

[每帧输入及轨迹](offline_regression_results.json) · [100 行明细](decisions.csv) · [策略统计](strategy_summary.csv) · [编译命令与输入哈希](test_report.json)
"""
    (out / "analysis.md").write_text(text, encoding="utf-8")


def generate(out):
    data = json.loads((out / "offline_regression_results.json").read_text(encoding="utf-8"))
    frames = validate(data)
    totals = tabulate(frames, out)
    charts(frames, totals, out)
    analysis(frames, totals, out)
    print("[PASS] T7 paired decisions, score checks and reports")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    generate(parser.parse_args().directory)
