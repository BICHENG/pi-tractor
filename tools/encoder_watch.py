#!/usr/bin/env python3
import argparse
import subprocess
import time


STEP = {
    (0, 1): 1,
    (1, 3): 1,
    (3, 2): 1,
    (2, 0): 1,
    (0, 2): -1,
    (2, 3): -1,
    (3, 1): -1,
    (1, 0): -1,
}


def read_initial(chip: str, a_line: int, b_line: int, bias: str) -> tuple[int, int]:
    proc = subprocess.run(
        ["gpioget", "-B", bias, chip, str(a_line), str(b_line)],
        check=True,
        text=True,
        capture_output=True,
    )
    values = proc.stdout.split()
    if len(values) != 2:
        raise RuntimeError(f"unexpected gpioget output: {proc.stdout!r}")
    return int(values[0]), int(values[1])


def watch(args: argparse.Namespace) -> int:
    a, b = read_initial(args.chip, args.a_line, args.b_line, args.bias)
    state = (a << 1) | b
    position = 0
    invalid = 0
    a_edges = 0
    b_edges = 0

    cmd = [
        "timeout",
        f"{args.seconds:g}",
        "gpiomon",
        "-b",
        "-B",
        args.bias,
        "-F",
        "%o %e",
        args.chip,
        str(args.a_line),
        str(args.b_line),
    ]
    print(
        f"chip={args.chip} A={args.a_line} B={args.b_line} bias={args.bias} seconds={args.seconds:g}",
        flush=True,
    )
    print(f"initial A={a} B={b}", flush=True)

    started = time.monotonic()
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, text=True, bufsize=1)
    assert proc.stdout is not None
    for line in proc.stdout:
        parts = line.split()
        if len(parts) != 2:
            continue
        offset, event = int(parts[0]), int(parts[1])
        if offset == args.a_line:
            a = event
            a_edges += 1
        elif offset == args.b_line:
            b = event
            b_edges += 1
        else:
            continue

        new_state = (a << 1) | b
        if new_state != state:
            delta = STEP.get((state, new_state))
            if delta is None:
                invalid += 1
            else:
                position += delta
            state = new_state

    status = proc.wait()
    elapsed = time.monotonic() - started
    total_edges = a_edges + b_edges
    counts_per_rev = args.pulses_per_rev * 4
    revs = position / counts_per_rev if counts_per_rev else 0
    print(
        " ".join(
            [
                f"edges={total_edges}",
                f"A={a_edges}",
                f"B={b_edges}",
                f"position={position}",
                f"invalid={invalid}",
                f"rate={total_edges / elapsed:.2f}/s",
                f"revolutions={revs:.4f}",
            ]
        ),
        flush=True,
    )
    if status not in (0, 124):
        return status
    return 0


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--chip", default="gpiochip0")
    parser.add_argument("--a-line", type=int, default=140)
    parser.add_argument("--b-line", type=int, default=141)
    parser.add_argument("--seconds", type=float, default=30)
    parser.add_argument("--bias", choices=["as-is", "disable", "pull-down", "pull-up"], default="as-is")
    parser.add_argument("--pulses-per-rev", type=float, default=12)
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error("--seconds must be > 0")
    if args.pulses_per_rev <= 0:
        parser.error("--pulses-per-rev must be > 0")
    raise SystemExit(watch(args))


if __name__ == "__main__":
    main()
