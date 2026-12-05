"""验证离线加固的数据时序、先验适应与规则计分。

在 mas_radar_vision 运行 python3 -m unittest discover -s tools/armor/tests。
尺寸和伤害值均为合成测试条件。
"""

import csv
import json
import math
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
from unittest.mock import patch

from radar.decision.fortify import ArmorHitModel
from tools.armor.replay_armor_hits import load_hits, main, replay


def settings(**changes):
    result = dict(match_offset=60, eligible_at=60, min_live_weight=1,
                  min_gain=0, apply_delay=0)
    result.update(changes)
    return SimpleNamespace(**result)


def sample(now, x=20, y=20, damage=1, batch="test"):
    return dict(time=now, x=x, y=y, damage=damage, line=2,
                batch=batch, armor_id="0", hit_sequence="1")


class ArmorReplayTests(unittest.TestCase):
    def model(self):
        return ArmorHitModel(100, 80, 5, 30, 5, 0.5)

    def test_prior_conflict_and_idle_do_not_restore_trust(self):
        model = self.model()
        for _ in range(30):
            model.add_prior(20, 20)
        for now in range(30):
            model.advance(now)
            model.observe([(80, 60, 1)])
        trust = model.log_prior_trust
        self.assertLess(trust, -1)
        center, _, _, _, _ = model.best_circle(15)
        self.assertLessEqual(math.dist(center, (80, 60)), 15)
        old_mass = model.live.sum()
        old_share = model.distribution()[1]
        model.advance(59)
        self.assertAlmostEqual(model.live.sum(), old_mass / 2)
        self.assertEqual(model.log_prior_trust, trust)
        self.assertLessEqual(model.distribution()[1], old_share)
        self.assertAlmostEqual(model.distribution()[0].sum(), 1)

    def model_after_idle(self):
        # 三格从左到右分别支持先验、中性和支持近期图。
        model = ArmorHitModel(30, 10, 10, 30, 10, 0.05 / math.log(4))
        model.add_prior(5, 5)
        model.advance(0)
        model.observe([(25, 5, 64)])
        for now in (30, 60):
            model.advance(now)
            model.observe([(25, 5, 32)])
        model.advance(240)
        return model

    def test_one_hit_after_idle_does_not_restore_prior_weight(self):
        for x, expected_change in [(25, -0.05), (15, 0.0), (5, 0.05)]:
            with self.subTest(x=x):
                model = self.model_after_idle()
                trust = model.log_prior_trust
                _, old_share, old_live = model.distribution()
                # 由先验占比 S / (L + S + 1) 反推实际参与融合的权重 S。
                old_strength = old_share * (old_live + 1) / (1 - old_share)

                model.observe([(x, 5, 1)])

                _, share, live = model.distribution()
                strength = share * (live + 1) / (1 - share)
                self.assertAlmostEqual(model.log_prior_trust - trust, expected_change)
                self.assertAlmostEqual(strength, old_strength * math.exp(max(0, expected_change)))
                self.assertLess(share, old_share)

    def test_further_support_gradually_recovers_prior_weight(self):
        model = self.model_after_idle()
        model.observe([(5, 5, 1)])
        for now in (240.1, 240.2, 240.3):
            model.advance(now)
            old_strength = model.prior_strength
            old_trust = model.log_prior_trust

            model.observe([(5, 5, 0.1)])

            change = model.log_prior_trust - old_trust
            cap = model.prior_mass * math.exp(model.log_prior_trust)
            self.assertGreater(change, 0)
            self.assertGreater(model.prior_strength, old_strength)
            self.assertAlmostEqual(model.prior_strength, old_strength * math.exp(change))
            self.assertLess(model.prior_strength, cap)

    def test_no_future_data_and_no_same_timestamp_leakage(self):
        hits = [sample(0) for _ in range(20)]
        rows, summary = replay(self.model(), hits, settings(), [(0, 15)])
        self.assertEqual(summary["requests"], 0)
        self.assertTrue(all(row["policy_damage"] == 1 for row in rows))
        # 两条前缀相同的记录，不受后续不同落点影响。
        prefix = [sample(0, damage=10), sample(1, damage=10)]
        first, _ = replay(self.model(), prefix + [sample(2, 90, 70)], settings(), [(0, 15)])
        second, _ = replay(self.model(), prefix + [sample(2, 10, 10)], settings(), [(0, 15)])
        self.assertEqual(first[:2], second[:2])

    def test_zero_delay_does_not_protect_hits_at_request_time(self):
        hits = [sample(0, damage=20), sample(1, damage=20), sample(1, damage=20), sample(2, damage=20)]
        rows, summary = replay(self.model(), hits, settings(), [(0, 15)])
        self.assertEqual(rows[1]["action"], "request")
        self.assertEqual(rows[2]["action"], "request")
        self.assertEqual([row["policy_damage"] for row in rows], [20, 20, 20, 10])
        self.assertEqual(summary["requests"], 1)
        self.assertEqual(summary["saved_damage"], 10)
        predicted_error = sum(row["base_damage"] * (row["candidate_hit"] - row["predicted_coverage"]) ** 2
                              for row in rows)
        self.assertAlmostEqual(summary["coverage_brier_score"], predicted_error / 80)

    def test_fixed_circle_scores_use_same_events_for_grid_and_kde(self):
        circles = {"left": ((22.5, 22.5), 0.5), "right": ((77.5, 62.5), 0.5)}
        hits = [sample(0, 22.5, 22.5), sample(0, 77.5, 62.5, damage=3)]

        # 两条记录同一时刻到达，预测都应来自初始均匀分布。每个圆只罩住一格。
        _, summary = replay(self.model(), hits, settings(), [(0, 15)], circles)
        probability = 1 / 320
        left_error = ((1 - probability) ** 2 + 3 * probability ** 2) / 4
        right_error = (probability ** 2 + 3 * (1 - probability) ** 2) / 4
        self.assertAlmostEqual(summary["fixed_circle_scores"]["left"]["brier_score"], left_error)
        self.assertAlmostEqual(summary["fixed_circle_scores"]["right"]["brier_score"], right_error)
        self.assertAlmostEqual(summary["fixed_circle_brier_score"], (left_error + right_error) / 2)

        hits.extend([sample(1, 22.5, 22.5), sample(2, 22.5, 22.5)])
        rows, grid = replay(self.model(), hits, settings(), [(0, 15)], circles)
        default_rows, default = replay(self.model(), hits, settings(), [(0, 15)])
        self.assertEqual(rows, default_rows)
        self.assertEqual(grid["saved_damage"], default["saved_damage"])
        self.assertNotIn("fixed_circle_brier_score", default)
        kde_model = ArmorHitModel(100, 80, 5, 30, 5, 0.5, bandwidth=(7, 3))
        _, kde = replay(kde_model, hits, settings(), [(0, 15)], circles)
        for name in circles:
            self.assertEqual(grid["fixed_circle_scores"][name]["observed_coverage"],
                             kde["fixed_circle_scores"][name]["observed_coverage"])
        self.assertNotAlmostEqual(grid["fixed_circle_brier_score"], kde["fixed_circle_brier_score"])

    def test_effective_batches_use_labels_and_track_observation_age(self):
        hits = [sample(0, batch="burst_a"), sample(0, batch="burst_a"),
                sample(30, batch="burst_b"), sample(60, batch="continuous")]
        rows, summary = replay(self.model(), hits, settings(), [(0, 15)])
        self.assertIsNone(rows[0]["batch_ess"])
        self.assertIsNone(rows[1]["batch_ess"])
        self.assertEqual(rows[2]["batch_ess"], 1)
        self.assertAlmostEqual(rows[3]["batch_ess"], 2)
        self.assertEqual(rows[3]["observation_age_s"], 30)
        self.assertAlmostEqual(summary["batch_ess"], 2)
        self.assertEqual(summary["labeled_batches"], 2)
        self.assertEqual(summary["unlabeled_hits"], 1)

    def test_kde_spreads_edge_samples_and_preserves_mass(self):
        grid = ArmorHitModel(23, 17, 5, 30, 5, 0.5)
        kde = ArmorHitModel(23, 17, 5, 30, 5, 0.5, bandwidth=(7, 2))
        for model in (grid, kde):
            model.add_prior(23, 17, 3)
            model.observe([(0, 0, 4)])
            self.assertAlmostEqual(model.distribution()[0].sum(), 1)

        cell = kde.cell(0, 0)
        adjacent_x = (cell[0], cell[1] + 1)
        self.assertEqual(grid._smooth_counts(grid.live)[adjacent_x], 0)
        smoothed = kde._smooth_counts(kde.live)
        self.assertGreater(smoothed[adjacent_x], smoothed[cell[0] + 1, cell[1]])
        self.assertAlmostEqual(smoothed.sum(), 4)
        self.assertAlmostEqual(kde._smooth_counts(kde.prior).sum(), 3)

    def test_damage_delay_and_radius_change(self):
        hits = [sample(0, damage=20), sample(1, damage=20), sample(4, damage=20),
                sample(5, 90, 70, damage=20), sample(6, 90, 70, damage=20)]
        rows, summary = replay(self.model(), hits, settings(apply_delay=2), [(0, 15), (66, 200)])
        self.assertEqual(rows[1]["action"], "request")
        self.assertEqual(rows[1]["policy_damage"], 20)
        self.assertEqual(rows[2]["policy_damage"], 10)
        self.assertEqual(rows[3]["policy_damage"], 30)
        self.assertEqual(rows[4]["policy_damage"], 10)
        self.assertEqual(summary["requests"], 1)
        self.assertEqual(summary["saved_damage"], 10)

    def test_eligibility_is_independent_of_received_hit_count(self):
        hits = [sample(t, damage=10) for t in range(20)]
        _, summary = replay(self.model(), hits, settings(eligible_at=1000), [(0, 15)])
        self.assertEqual(summary["requests"], 0)
        _, summary = replay(self.model(), hits, settings(match_offset=0, eligible_at=0), [(0, 15)])
        self.assertEqual(summary["requests"], 0)

    def test_invalid_group_does_not_partially_update_model(self):
        model = self.model()
        with self.assertRaises(ValueError):
            model.observe([(20, 20, 1), (-1, 20, 1)])
        self.assertEqual(model.live.sum(), 0)
        model.advance(10)
        with self.assertRaises(ValueError):
            model.advance(9)
        with self.assertRaises(ValueError):
            model.best_circle(float("nan"))

    def test_csv_and_cli_outputs(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            path = root / "hits.csv"
            with path.open("w", newline="", encoding="utf-8-sig") as file:
                writer = csv.writer(file)
                writer.writerow(["elapsed_s", "status", "x_mm", "y_mm", "repeat_previous", "base_damage"])
                writer.writerow([0, "other_damage", 20, 20, False, 10])
                writer.writerow([1, "projectile_hit", -1, 20, False, 10])
                writer.writerow([2, "projectile_hit", 20, 20, False, 10])
                writer.writerow([2, "projectile_hit", 20, 20, True, 10])
                writer.writerow([3, "projectile_hit", 20, 20, False, 10])
            hits, skipped = load_hits(path, 100, 80, 1, "drop")
            self.assertEqual(len(hits), 2)
            self.assertEqual(skipped, dict(other_status=1, repeat_previous=1, outside_board=1))
            circles = root / "eval_circles.csv"
            circles.write_text("name,x_mm,y_mm,radius_mm\nleft,20,20,10\nright,80,60,10\n", encoding="utf-8")
            argv = ["replay", "--input", str(path), "--width-mm", "100", "--height-mm", "80",
                    "--radius-mm", "15", "--eligible-at", "60", "--match-offset", "60", "--kde-mm", "7", "3",
                    "--eval-circles", str(circles), "--output", str(root / "output")]
            with patch("sys.argv", argv):
                self.assertEqual(main(), 0)
            output = next((root / "output").iterdir())
            summary = json.loads((output / "summary.json").read_text(encoding="utf-8"))
            self.assertEqual(summary["hits"], 2)
            self.assertEqual(summary["baseline_damage"], 20)
            self.assertEqual(summary["policy_damage"], 20)
            self.assertEqual(summary["settings"]["kde_mm"], [7, 3])
            self.assertIsNone(summary["batch_ess"])
            self.assertEqual(summary["fixed_circle_scores"]["left"]["observed_coverage"], 1)
            self.assertEqual(summary["fixed_circle_scores"]["right"]["observed_coverage"], 0)
            self.assertTrue((output / "trace.csv").exists())
            with patch("sys.argv", argv + ["--prior", str(path)]):
                self.assertEqual(main(), 1)
            path.write_text("elapsed_s,status,x_mm,y_mm\n2,projectile_hit,20,20\n1,projectile_hit,20,20\n", encoding="utf-8")
            with self.assertRaises(ValueError):
                load_hits(path, 100, 80, 1, "drop")


if __name__ == "__main__":
    unittest.main()
