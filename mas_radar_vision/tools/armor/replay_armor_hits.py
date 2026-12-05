# -*- coding: utf-8 -*-
"""用已采集的 hits.csv 本地验证装甲加固收益。

从 mas_radar_vision 运行 python3 -m tools.armor.replay_armor_hits --help 查看参数。
一次输入对应一个连续实验或模拟小局，elapsed_s 必须从小到大。实验先验另用 --prior 指定。
输入直接使用 record_armor_hits.py 的 CSV。状态为 projectile_hit 的记录进入回放。
可人工补充 base_damage 列，表示未乘装甲区域倍率前、已考虑其他增益的伤害。
缺少该列时统一用 --base-damage，默认 1 表示归一化伤害单位。

每次用历史观测预测。当前接收时刻生成的请求只从后续时刻生效，整组命中计分后再更新模型。
时间采用电脑接收时间，转发延迟和物理命中时刻需要后续实测。
batch 仅用于离线统计有效批次数。只有标注了真实受击批次的记录才计入该指标。
默认使用网格统计。可用 --kde-mm 横向核宽 竖向核宽，在同一数据上对照分箱高斯 KDE。
用 --eval-circles 指定固定评价圆 CSV，列为 name,x_mm,y_mm,radius_mm。
评价圆在回放开始前给定，使用原始坐标确定实际入圆结果。选点和减伤使用各自策略。

模拟条件：每满 60 秒获得一次机会；--eligible-at 明确指定己方命中资格生效时刻；
半径由 --radius-mm 或 --radius-schedule 给定。schedule CSV 包含 time_s,radius_mm，
第一项 time_s 必须为 0。时间均为本模拟小局的秒数，--match-offset 为采集起点偏移。
请求在 --apply-delay 秒后按成功处理。换点仅在预计覆盖增益超过 --min-gain 时发生。
默认的权重、半衰期等参数仅供启动回放，结果中的 settings 会完整记录这些假设。

输出 trace.csv 记录逐发收益与决策依据，summary.json 汇总收益与剔除原因。
该结果为相同命中序列下的规则伤害估计；实际回血、战亡截断、对手反应尚需实机验证。
"""

import argparse
import csv
import json
import math
import sys
from datetime import datetime, timezone
from itertools import groupby
from pathlib import Path
from time import perf_counter

PROJECT_DIR = Path(__file__).resolve().parents[2]
if __package__ in (None, ""):
    sys.path.insert(0, str(PROJECT_DIR))

from radar.decision.fortify import ArmorHitModel


def load_hits(path, width, height, default_damage, duplicates):
    """检查采集表，返回有效命中及剔除统计。未知或非法数据留下明确计数。"""
    hits = []
    skipped = {"other_status": 0, "repeat_previous": 0, "outside_board": 0}
    last_time = -1.0
    with path.open(encoding="utf-8-sig", newline="") as file:
        reader = csv.DictReader(file)
        required = {"elapsed_s", "status", "x_mm", "y_mm"}
        if not required.issubset(reader.fieldnames or []):
            raise ValueError(f"{path} 缺少 elapsed_s/status/x_mm/y_mm 列")
        for line_number, row in enumerate(reader, 2):
            try:
                now = float(row["elapsed_s"])
                if not math.isfinite(now) or now < 0 or now < last_time:
                    raise ValueError("时间无效或发生倒退，请按连续小局拆分文件")
                last_time = now
                if row["status"] != "projectile_hit":
                    skipped["other_status"] += 1
                    continue
                repeated = row.get("repeat_previous", "").lower() in ("true", "1")
                if repeated and duplicates == "drop":
                    skipped["repeat_previous"] += 1
                    continue
                x = float(row["x_mm"])
                y = float(row["y_mm"])
                damage_text = row.get("base_damage", "").strip()
                damage = default_damage
                if damage_text:
                    damage = float(damage_text)
                if not all(math.isfinite(value) for value in (x, y, damage)) or damage <= 0:
                    raise ValueError("坐标须为有限数值，base_damage 须大于 0")
                if not 0 <= x <= width or not 0 <= y <= height:
                    skipped["outside_board"] += 1
                    continue
                hits.append({"time": now, "x": x, "y": y, "damage": damage,
                             "line": line_number, "batch": row.get("batch") or "",
                             "armor_id": row.get("armor_id", ""),
                             "hit_sequence": row.get("hit_sequence", "")})
            except ValueError as exc:
                raise ValueError(f"{path} 第 {line_number} 行：{exc}") from exc
    if not hits:
        raise ValueError(f"{path} 没有可用的弹丸命中记录，剔除统计 {skipped}")
    return hits, skipped


def load_radii(args):
    """读取指定的半径轨迹，半径变化会同时作用于已有圆与候选圆。"""
    if args.radius_schedule is None:
        return [(0.0, args.radius_mm)]
    radii = []
    with args.radius_schedule.open(encoding="utf-8-sig", newline="") as file:
        for row in csv.DictReader(file):
            now    = float(row["time_s"])
            radius = float(row["radius_mm"])
            if not math.isfinite(now) or not math.isfinite(radius) or now < 0 or radius <= 0:
                raise ValueError("半径表的时间须非负，半径须为正，均须为有限数值")
            if radii and now <= radii[-1][0]:
                raise ValueError("半径表时间必须严格递增")
            radii.append((now, radius))
    if not radii or radii[0][0] != 0:
        raise ValueError("半径表必须从 time_s=0 开始")
    return radii


def load_eval_circles(path, width, height):
    """读取事先指定的评价圆，圆心与半径均使用板面毫米坐标。"""
    circles = {}
    with path.open(encoding="utf-8-sig", newline="") as file:
        reader = csv.DictReader(file)
        if not {"name", "x_mm", "y_mm", "radius_mm"}.issubset(reader.fieldnames or []):
            raise ValueError(f"{path} 缺少 name/x_mm/y_mm/radius_mm 列")
        for line, row in enumerate(reader, 2):
            name = (row["name"] or "").strip()
            try:
                if not name or name in circles:
                    raise ValueError("圆名称须非空且唯一")
                x = float(row["x_mm"] or "")
                y = float(row["y_mm"] or "")
                radius = float(row["radius_mm"] or "")
                if not all(math.isfinite(value) for value in (x, y, radius)):
                    raise ValueError("圆心和半径须为有限数值")
                if not 0 <= x <= width or not 0 <= y <= height or radius <= 0:
                    raise ValueError("圆心须位于板面内，半径须为正")
                circles[name] = ((x, y), radius)
            except ValueError as exc:
                raise ValueError(f"{path} 第 {line} 行：{exc}") from exc
    if not circles:
        raise ValueError(f"{path} 没有固定评价圆")
    return circles


def effective_batches(batch_history, half_life):
    """按已标注批次计算 ESS。同一批的多条记录只构成一个批次权重。"""
    if not batch_history:
        return None
    latest = max(time for time, _ in batch_history.values())
    # 所有权重同时衰减时，ESS 不变。用最近批次时间作基准，避免长时间空闲导致下溢。
    weights = [weight * 2 ** (-(latest - time) / half_life)
               for time, weight in batch_history.values()]
    return sum(weights) ** 2 / sum(weight * weight for weight in weights)


def in_circle(hit, center, radius):
    """用原始坐标判断命中是否在圆内。"""
    distance_squared = (hit["x"] - center[0]) ** 2 + (hit["y"] - center[1]) ** 2
    return distance_squared <= radius * radius


def replay(model, hits, args, radii, eval_circles=None):
    """逐时刻执行本地规则模拟，返回逐发记录和累计结果。"""
    rows = []
    center = None
    pending = None
    requests = 0
    radius_index = 0
    baseline_total = 0.0
    policy_total   = 0.0
    extra_damage_hits = 0
    coverage_error = 0.0
    search_time    = 0.0
    time_groups    = 0
    batch_history  = {}
    unlabeled_hits = 0
    last_observed_at = None
    eval_circles = eval_circles or {}
    fixed_errors = dict.fromkeys(eval_circles, 0.0)
    fixed_hit_damage = dict.fromkeys(eval_circles, 0.0)

    # ===== 1. 同一接收时刻的命中共同计分，整组计分后才能用于下一次预测 =====
    for elapsed, samples in groupby(hits, key=lambda hit: hit["time"]):
        samples = list(samples)
        now = elapsed + args.match_offset
        model.advance(now)
        while radius_index + 1 < len(radii) and radii[radius_index + 1][0] <= now:
            radius_index += 1
        radius = radii[radius_index][1]
        if pending is not None and pending[0] <= now:
            center = pending[1]
            pending = None

        # ===== 2. 用历史概率图比较首次开启或换点收益 =====
        search_start = perf_counter()
        prediction = model.distribution()
        candidate, coverage, old_coverage, prior_share, live_weight = model.best_circle(
            radius, center, prediction=prediction
        )
        search_time += perf_counter() - search_start
        fixed_predictions = {}
        for name, (eval_center, eval_radius) in eval_circles.items():
            fixed_predictions[name] = model.coverage(prediction[0], eval_center, eval_radius)
        time_groups += 1
        batch_ess = effective_batches(batch_history, model.half_life)
        observation_age = None
        if last_observed_at is not None:
            observation_age = now - last_observed_at

        chances = max(0, int(now // 60) - requests)
        action = "hold"
        if pending is not None:
            action = "waiting"
        elif now < args.eligible_at:
            action = "not_eligible"
        elif chances <= 0 or requests >= 255:
            action = "no_chance"
        elif live_weight < args.min_live_weight:
            action = "insufficient_observation_weight"
        else:
            reference = old_coverage
            if center is None:
                reference = 0.5
            gain = coverage - reference
            if gain > args.min_gain and candidate != center:
                requests += 1
                chances -= 1
                # 本组触发的请求只能在后续时刻生效，零延迟也留到下一组处理。
                pending = (now + args.apply_delay, candidate)
                action = "request"

        # ===== 3. 用原始落点计算真实圆覆盖，避免网格近似直接进入计分 =====
        observations = []
        for hit in samples:
            multiplier = 1.0
            if center is not None:
                multiplier = 1.5
                if in_circle(hit, center, radius):
                    multiplier = 0.5
            baseline = hit["damage"]
            damage   = baseline * multiplier
            candidate_hit = int(in_circle(hit, candidate, radius))
            coverage_error += baseline * (coverage - candidate_hit) ** 2
            # 两个模型对照时，固定圆的真实入圆结果只由原始落点和圆参数确定。
            for name, (eval_center, eval_radius) in eval_circles.items():
                fixed_hit = int(in_circle(hit, eval_center, eval_radius))
                fixed_errors[name] += baseline * (fixed_predictions[name] - fixed_hit) ** 2
                fixed_hit_damage[name] += baseline * fixed_hit
            baseline_total += baseline
            policy_total += damage
            if damage > baseline:
                extra_damage_hits += 1
            row = {"time_s": now, "source_line": hit["line"], "batch": hit["batch"],
                   "armor_id": hit["armor_id"], "hit_sequence": hit["hit_sequence"],
                   "x_mm": hit["x"], "y_mm": hit["y"], "radius_mm": radius,
                   "center_x": "", "center_y": "", "action": action,
                   "candidate_x": candidate[0], "candidate_y": candidate[1],
                   "predicted_coverage": coverage, "old_predicted_coverage": old_coverage,
                   "candidate_hit": candidate_hit,
                   "prior_share": prior_share, "prior_trust": math.exp(model.log_prior_trust),
                   "live_weight": live_weight, "batch_ess": batch_ess,
                   "observation_age_s": observation_age, "requests": requests, "chances_left": chances,
                   "base_damage": baseline, "policy_damage": damage,
                   "saved_damage": baseline - damage}
            if center is not None:
                row["center_x"], row["center_y"] = center
            rows.append(row)
            observations.append((hit["x"], hit["y"], baseline))

        # ===== 4. 整组计分后更新模型与批次统计 =====
        model.observe(observations)
        last_observed_at = now
        for hit in samples:
            batch = hit["batch"].strip()
            if batch.casefold() in ("", "unknown", "continuous"):
                unlabeled_hits += 1
                continue
            previous_time, previous_weight = batch_history.get(batch, (now, 0.0))
            remaining = previous_weight * 2 ** (-(now - previous_time) / model.half_life)
            batch_history[batch] = (now, remaining + hit["damage"])

    summary = {"hits": len(hits), "requests": requests, "baseline_damage": baseline_total,
               "policy_damage": policy_total, "saved_damage": baseline_total - policy_total,
               "saved_fraction": (baseline_total - policy_total) / baseline_total,
               "extra_damage_hits": extra_damage_hits, "pending_at_end": pending is not None,
               "coverage_brier_score": coverage_error / baseline_total,
               "mean_circle_search_ms": 1000 * search_time / time_groups,
               "batch_ess": effective_batches(batch_history, model.half_life),
               "labeled_batches": len(batch_history), "unlabeled_hits": unlabeled_hits,
               "final_prior_trust": math.exp(model.log_prior_trust)}
    if eval_circles:
        # 所有圆使用同一批命中。先按伤害对每个圆计分，再对各圆等权平均。
        summary["fixed_circle_brier_score"] = sum(fixed_errors.values()) / baseline_total / len(eval_circles)
        summary["fixed_circle_scores"] = {}
        for name, (eval_center, eval_radius) in eval_circles.items():
            summary["fixed_circle_scores"][name] = {
                "x_mm": eval_center[0], "y_mm": eval_center[1], "radius_mm": eval_radius,
                "brier_score": fixed_errors[name] / baseline_total,
                "observed_coverage": fixed_hit_damage[name] / baseline_total,
            }
    return rows, summary


def read_args():
    """尺寸和规则输入须显式给出，统计参数的默认值仅供实验起步。"""
    ap = argparse.ArgumentParser(description="装甲加固离线收益回放", epilog=__doc__)
    ap.add_argument("--input", type=Path, required=True, help="一个连续实验的 hits.csv")
    ap.add_argument("--prior", type=Path, nargs="*", default=[], help="独立实验的 hits.csv")
    ap.add_argument("--eval-circles", type=Path, help="固定评价圆 CSV，列为 name,x_mm,y_mm,radius_mm")
    ap.add_argument("--width-mm", type=float, required=True)
    ap.add_argument("--height-mm", type=float, required=True)
    radius = ap.add_mutually_exclusive_group(required=True)
    radius.add_argument("--radius-mm", type=float, help="整段回放使用的模拟半径")
    radius.add_argument("--radius-schedule", type=Path, help="time_s,radius_mm 格式的半径轨迹")
    ap.add_argument("--eligible-at", type=float, required=True, help="模拟己方命中资格生效时间，秒")
    ap.add_argument("--match-offset", type=float, default=0, help="采集开始时的模拟小局时间，秒")
    ap.add_argument("--grid-mm", type=float, default=5, help="网格间距，待精度对照验证")
    ap.add_argument("--kde-mm", type=float, nargs=2, metavar=("X", "Y"),
                    help="启用分箱高斯 KDE，分别指定横向、竖向核宽（mm）")
    ap.add_argument("--half-life", type=float, default=30, help="实战权重半衰期，秒，待标定")
    ap.add_argument("--prior-mass", type=float, default=5, help="实验先验初始权重，待标定")
    ap.add_argument("--learning-rate", type=float, default=0.1, help="先验评分更新速率，待标定")
    ap.add_argument("--min-live-weight", type=float, default=5, help="决策前最低实战权重，待标定")
    ap.add_argument("--min-gain", type=float, default=0.05, help="覆盖比例增益门槛，待标定")
    ap.add_argument("--apply-delay", type=float, default=0, help="模拟请求成功生效延迟，秒")
    ap.add_argument("--base-damage", type=float, default=1, help="缺少 base_damage 列时的统一伤害")
    ap.add_argument("--duplicates", choices=("drop", "keep"), default="drop",
                    help="连续重复候选的处理方式，默认剔除并计数")
    ap.add_argument("--output", type=Path, default=PROJECT_DIR / "logs" / "armor_replay")
    args = ap.parse_args()
    positive = [args.width_mm, args.height_mm, args.grid_mm, args.half_life, args.base_damage]
    if args.radius_mm is not None:
        positive.append(args.radius_mm)
    if args.kde_mm is not None:
        positive.extend(args.kde_mm)
    nonnegative = [args.eligible_at, args.match_offset, args.prior_mass, args.learning_rate,
                   args.min_live_weight, args.min_gain, args.apply_delay]
    if any(not math.isfinite(value) or value <= 0 for value in positive):
        ap.error("尺寸、半径、网格、KDE 核宽、半衰期和基础伤害必须为正的有限数值")
    if any(not math.isfinite(value) or value < 0 for value in nonnegative):
        ap.error("时间偏移、资格时间、延迟及权重参数必须为非负有限数值")
    if args.min_gain >= 1:
        ap.error("覆盖比例增益门槛须小于 1")
    return args


def main():
    args = read_args()
    try:
        # ===== 1. 验证输入，先加载独立实验集 =====
        model = ArmorHitModel(args.width_mm, args.height_mm, args.grid_mm,
                              args.half_life, args.prior_mass, args.learning_rate,
                              bandwidth=args.kde_mm)
        prior_paths = set()
        prior_skipped = {}
        for path in args.prior:
            if path.samefile(args.input):
                raise ValueError("回放输入不能同时作为实验先验")
            if path.resolve() in prior_paths:
                raise ValueError("实验先验文件重复指定")
            prior_paths.add(path.resolve())
            samples, skipped = load_hits(path, args.width_mm, args.height_mm,
                                         args.base_damage, args.duplicates)
            prior_skipped[str(path)] = skipped
            for hit in samples:
                model.add_prior(hit["x"], hit["y"], hit["damage"])
        hits, skipped = load_hits(args.input, args.width_mm, args.height_mm,
                                  args.base_damage, args.duplicates)
        radii = load_radii(args)
        eval_circles = None
        if args.eval_circles is not None:
            eval_circles = load_eval_circles(args.eval_circles, args.width_mm, args.height_mm)
        rows, summary = replay(model, hits, args, radii, eval_circles)

        # ===== 2. 创建独立结果目录，保存假设、剔除统计与逐发收益 =====
        name = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
        folder = args.output.resolve() / name
        folder.mkdir(parents=True, exist_ok=False)
        with (folder / "trace.csv").open("x", newline="", encoding="utf-8-sig") as file:
            writer = csv.DictWriter(file, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        settings = vars(args).copy()
        settings["input"] = str(args.input.resolve())
        settings["prior"] = [str(path.resolve()) for path in args.prior]
        settings["output"] = str(folder)
        settings["radius_schedule"] = None
        if args.radius_schedule is not None:
            settings["radius_schedule"] = str(args.radius_schedule.resolve())
        if args.eval_circles is not None:
            settings["eval_circles"] = str(args.eval_circles.resolve())
        summary.update(settings=settings, skipped=skipped, prior_skipped=prior_skipped,
                       radius_schedule=radii,
                       interpretation="相同命中序列下的规则伤害估计，统计参数尚待标定")
        (folder / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"有效命中 {summary['hits']}，模拟请求 {summary['requests']} 次")
        print(f"默认伤害 {summary['baseline_damage']:.3f}，策略伤害 {summary['policy_damage']:.3f}")
        print(f"估计减伤 {summary['saved_damage']:.3f}，比例 {summary['saved_fraction']:.2%}")
        print(f"候选圆 Brier 分数 {summary['coverage_brier_score']:.4f}，"
              f"平均选点 {summary['mean_circle_search_ms']:.2f} ms")
        if eval_circles:
            print(f"固定圆 Brier 分数 {summary['fixed_circle_brier_score']:.4f}")
        print(f"结果目录 {folder}")
    except (OSError, ValueError, KeyError) as exc:
        print(f"回放失败。{exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
