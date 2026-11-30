#!/usr/bin/env python3
"""Qualify a candidate against a locked batch of driving trials."""

import argparse
import csv
import json
import math
import sys
from dataclasses import dataclass
from decimal import Decimal, InvalidOperation
from fractions import Fraction
from pathlib import Path
from statistics import median


COLUMNS = ("case_id", "direction", "challenge", "trial_seconds", "completed", "contact", "parked")
PARKING_CHALLENGES = {"obstacle", "parking"}
CHALLENGES = {"open"} | PARKING_CHALLENGES
FLAGS = {"0": False, "false": False, "1": True, "true": True}
TIME_RATIO_LIMIT = Fraction(7, 10)
CaseKey = tuple[str, str, str]


@dataclass(frozen=True)
class Trial:
    seconds: Fraction
    compliant: bool


def parse_trial(row: dict[str, str]) -> tuple[CaseKey, Trial]:
    if None in row or any(value is None for value in row.values()):
        raise ValueError("数据列数与表头不一致")
    values = {column: row[column].strip() for column in COLUMNS}
    missing = [column for column, value in values.items() if not value]
    if missing:
        raise ValueError("缺少值 " + ", ".join(missing))

    direction = values["direction"].lower()
    if direction not in {"cw", "ccw"}:
        raise ValueError("direction 必须为 cw 或 ccw")
    challenge = values["challenge"].lower()
    if challenge not in CHALLENGES:
        raise ValueError("challenge 必须为 open、obstacle 或 parking")

    try:
        seconds = Decimal(values["trial_seconds"])
        if not 0 < float(seconds) < math.inf:
            raise ValueError
    except (InvalidOperation, ValueError) as error:
        raise ValueError("trial_seconds 必须为有限正十进制秒数") from error

    flags = {}
    for column in ("completed", "contact", "parked"):
        value = values[column].lower()
        if value not in FLAGS:
            raise ValueError(f"{column} 必须为 0、1、false 或 true")
        flags[column] = FLAGS[value]
    compliant = flags["completed"] and not flags["contact"]
    if challenge in PARKING_CHALLENGES:
        compliant = compliant and flags["parked"]
    return (values["case_id"], direction, challenge), Trial(Fraction(seconds), compliant)


def read_trials(path: Path, expected_trials: int) -> dict[CaseKey, Trial]:
    trials = {}
    try:
        with path.open(encoding="utf-8-sig", newline="") as stream:
            reader = csv.DictReader(stream, strict=True)
            headers = reader.fieldnames or []
            if len(set(headers)) != len(headers):
                raise ValueError(f"{path} 表头有重复列名")
            missing = [column for column in COLUMNS if column not in headers]
            if missing:
                raise ValueError(f"{path} 表头缺少 " + ", ".join(missing))
            for row in reader:
                try:
                    key, trial = parse_trial(row)
                    if key in trials:
                        raise ValueError(f"重复试验键 {key!r}")
                except ValueError as error:
                    raise ValueError(f"{path} 第 {reader.line_num} 行 {error}") from error
                trials[key] = trial
    except (OSError, UnicodeError, csv.Error) as error:
        raise ValueError(f"无法读取 {path} 的 CSV 数据（{error}）") from error
    if len(trials) != expected_trials:
        raise ValueError(f"{path} 应含 {expected_trials} 次锁定试验，实有 {len(trials)} 次")
    return trials


def decimal_text(value: Fraction) -> str:
    return str(Decimal(value.numerator) / Decimal(value.denominator))


def qualify(baseline: dict[CaseKey, Trial], candidate: dict[CaseKey, Trial]) -> dict:
    missing = baseline.keys() - candidate.keys()
    extra = candidate.keys() - baseline.keys()
    if missing or extra:
        raise ValueError(f"试验键与锁定批次不符。候选缺 {len(missing)} 项 {sorted(missing)[:3]!r}，多 {len(extra)} 项 {sorted(extra)[:3]!r}")

    total = len(baseline)
    minimum = (95 * total + 99) // 100
    baseline_count = sum(trial.compliant for trial in baseline.values())
    candidate_count = sum(trial.compliant for trial in candidate.values())
    paired = [(trial.seconds, candidate[key].seconds) for key, trial in baseline.items()
              if trial.compliant and candidate[key].compliant]
    timing = {
        "status": "not_compared",
        "paired_trials": len(paired),
        "pairing": "相同试验键且两组均合规完赛",
        "ratio_denominator": "同一配对集的基线中位秒数",
        "maximum_candidate_to_baseline_ratio": 0.7,
    }
    result = {
        "scope": "CSV 赛道试验的合规完赛率和配对中位用时",
        "locked_trials": total,
        "minimum_compliant_completions": minimum,
        "baseline": {"compliant_completions": baseline_count, "completion_rate": baseline_count / total},
        "candidate": {"compliant_completions": candidate_count, "completion_rate": candidate_count / total},
        "candidate_meets_completion_threshold": candidate_count >= minimum,
        "candidate_at_least_baseline_completion_rate": candidate_count >= baseline_count,
        "paired_timing": timing,
    }
    if candidate_count < minimum:
        return {**result, "status": "fail", "reason": "候选合规完赛数低于 95% 门槛"}
    if baseline_count < minimum:
        return {**result, "status": "awaiting_baseline", "reason": "基线合规完赛数低于同一门槛，速度结论待基线证据"}
    if candidate_count < baseline_count:
        return {**result, "status": "fail", "reason": "候选合规完赛率低于基线"}

    baseline_median = median(seconds[0] for seconds in paired)
    candidate_median = median(seconds[1] for seconds in paired)
    ratio = candidate_median / baseline_median
    timing.update(
        status="compared",
        baseline_median_seconds=decimal_text(baseline_median),
        candidate_median_seconds=decimal_text(candidate_median),
        candidate_to_baseline_ratio=decimal_text(ratio),
    )
    if ratio <= TIME_RATIO_LIMIT:
        return {**result, "status": "pass", "reason": "合规完赛与配对中位用时均达标"}
    return {**result, "status": "fail", "reason": "候选的配对中位用时超过基线的 70%"}


def main() -> int:
    parser = argparse.ArgumentParser(
        description="按同一批预先锁定的真车试验记录判定放行结果。",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""CSV 必填列
  case_id        预先记录的试验标识。与 direction、challenge 一起构成唯一键
  direction      cw 或 ccw
  challenge      open、obstacle 或 parking。后两项要求停入
  trial_seconds  从起跑到本试验结束的秒数。失败试验也必须填写有限正十进制值
  completed      跑完整个规定赛程
  contact        本次有触碰
  parked         本次停入规定区域

三个布尔列均使用 0、1、false 或 true。合规完赛要求 completed=true、
contact=false，且 obstacle 和 parking 同时要求 parked=true。

两份 CSV 必须完整覆盖同一锁定批次，默认各 100 次。两组分别以整批为分母，
至少 95% 合规，且候选合规率不低于基线，才计算共同合规完赛组的中位用时。
以该配对集内的基线中位用时为速度比较分母，候选中位用时至多为其 70%。

退出码 0 为放行通过，1 为未达到放行条件或待基线证据，2 为输入无效。""",
    )
    parser.add_argument("baseline", type=Path, help="基线 CSV，包含预先锁定的完整试验键")
    parser.add_argument("candidate", type=Path, help="候选 CSV，每个基线试验键各有一条记录")
    parser.add_argument("--expected-trials", type=int, default=100, metavar="N",
                        help="每份 CSV 的预先锁定试验数，默认 100")
    args = parser.parse_args()
    if args.expected_trials < 1:
        parser.error("--expected-trials 必须为正整数")
    try:
        baseline = read_trials(args.baseline, args.expected_trials)
        candidate = read_trials(args.candidate, args.expected_trials)
        result = qualify(baseline, candidate)
    except ValueError as error:
        print(f"输入无效，{error}", file=sys.stderr)
        return 2
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0 if result["status"] == "pass" else 1


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
    raise SystemExit(main())
