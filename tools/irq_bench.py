#!/usr/bin/env python3
import argparse
import subprocess
import time
from pathlib import Path

from a733_counter import read_counter


SIM_SRC = Path(__file__).with_name("a733_quad_sim.c")
SIM_BIN = Path.home() / ".cache" / "a733_quad_sim"


def parse_delay_list(value: str) -> list[int]:
    delays = []
    for part in value.split(","):
        part = part.strip()
        if not part:
            continue
        delay = int(part)
        if delay < 0:
            raise argparse.ArgumentTypeError("delay-us values must be >= 0")
        delays.append(delay)
    if not delays:
        raise argparse.ArgumentTypeError("at least one delay-us value is required")
    return delays


def run(args: list[str]) -> subprocess.CompletedProcess[str]:
    return subprocess.run(args, check=True, text=True, capture_output=True)


def build_simulator() -> None:
    if not SIM_SRC.exists():
        raise FileNotFoundError(SIM_SRC)
    SIM_BIN.parent.mkdir(parents=True, exist_ok=True)
    run(["gcc", "-O2", "-Wall", "-Wextra", "-o", str(SIM_BIN), str(SIM_SRC)])


def read_irq_total() -> int | None:
    total = 0
    matched = False
    for line in Path("/proc/interrupts").read_text().splitlines():
        if "a733-enc-" not in line:
            continue
        matched = True
        fields = line.split(":", 1)[1].split()
        for field in fields:
            if not field.isdigit():
                break
            total += int(field)
    return total if matched else None


def print_result(fields: dict[str, object]) -> None:
    print(" ".join(f"{key}={value}" for key, value in fields.items()), flush=True)


def bench_once(args: argparse.Namespace, delay_us: int, repeat: int) -> dict[str, object]:
    before = read_counter(args.counter_dir)
    irq_before = read_irq_total()
    command = [
        str(SIM_BIN),
        "--chip",
        args.chip,
        "--a-line",
        str(args.a_line),
        "--b-line",
        str(args.b_line),
        "--cycles",
        str(args.cycles),
        "--delay-us",
        str(delay_us),
    ]
    if args.reverse:
        command.append("--reverse")
    if args.busy_wait:
        command.append("--busy-wait")

    start = time.monotonic()
    run(command)
    elapsed = time.monotonic() - start
    after = read_counter(args.counter_dir)
    irq_after = read_irq_total()

    expected_delta = args.cycles * 4 * (-1 if args.reverse else 1)
    count_delta = after.count - before.count
    invalid_delta = after.invalid_transitions - before.invalid_transitions
    irq_delta = None if irq_before is None or irq_after is None else irq_after - irq_before
    elapsed = max(elapsed, 1e-9)

    result = {
        "delay_us": delay_us,
        "repeat": repeat,
        "cycles": args.cycles,
        "expected_delta": expected_delta,
        "count_delta": count_delta,
        "error": count_delta - expected_delta,
        "missed_edges": abs(expected_delta) - abs(count_delta),
        "invalid_delta": invalid_delta,
        "irq_delta": "missing" if irq_delta is None else irq_delta,
        "elapsed_s": f"{elapsed:.6f}",
        "expected_rate_s": f"{abs(expected_delta) / elapsed:.2f}",
        "count_rate_s": f"{abs(count_delta) / elapsed:.2f}",
    }
    print_result(result)
    return result


def print_summary(delay_us: int, results: list[dict[str, object]]) -> None:
    errors = [int(result["error"]) for result in results]
    missed = [int(result["missed_edges"]) for result in results]
    invalid = [int(result["invalid_delta"]) for result in results]
    irq_values = [result["irq_delta"] for result in results if result["irq_delta"] != "missing"]
    irq_deltas = [int(value) for value in irq_values]
    expected_rates = [float(result["expected_rate_s"]) for result in results]
    count_rates = [float(result["count_rate_s"]) for result in results]
    print_result(
        {
            "summary_delay_us": delay_us,
            "repeats": len(results),
            "error_min": min(errors),
            "error_max": max(errors),
            "missed_min": min(missed),
            "missed_max": max(missed),
            "missed_total": sum(missed),
            "invalid_min": min(invalid),
            "invalid_max": max(invalid),
            "invalid_total": sum(invalid),
            "irq_delta_min": "missing" if not irq_deltas else min(irq_deltas),
            "irq_delta_max": "missing" if not irq_deltas else max(irq_deltas),
            "expected_rate_min_s": f"{min(expected_rates):.2f}",
            "expected_rate_max_s": f"{max(expected_rates):.2f}",
            "count_rate_min_s": f"{min(count_rates):.2f}",
            "count_rate_max_s": f"{max(count_rates):.2f}",
        }
    )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--chip", default="/dev/gpiochip0")
    parser.add_argument("--a-line", type=int, default=99)
    parser.add_argument("--b-line", type=int, default=100)
    parser.add_argument("--counter-dir", type=Path, default=Path("/sys/kernel/a733_chassis_counter"))
    parser.add_argument("--cycles", type=int, default=1000)
    parser.add_argument("--delay-us", type=parse_delay_list, default=parse_delay_list("1000,500,200,100,50"))
    parser.add_argument("--repeat", type=int, default=1)
    parser.add_argument("--summary", action="store_true")
    parser.add_argument("--busy-wait", action="store_true")
    parser.add_argument("--reverse", action="store_true")
    args = parser.parse_args()

    if args.cycles <= 0:
        raise SystemExit("--cycles must be > 0")
    if args.repeat <= 0:
        raise SystemExit("--repeat must be > 0")

    build_simulator()
    for delay_us in args.delay_us:
        results = []
        for repeat in range(1, args.repeat + 1):
            results.append(bench_once(args, delay_us, repeat))
        if args.summary and len(results) > 1:
            print_summary(delay_us, results)


if __name__ == "__main__":
    main()
