#!/usr/bin/env python3
from dataclasses import dataclass
from pathlib import Path


COUNTER_DIR = Path("/sys/kernel/a733_chassis_counter")


@dataclass(frozen=True)
class CounterState:
    count: int
    direction: int
    invalid_transitions: int
    last_state: int
    a_edges: int
    b_edges: int
    last_edge_ns: int


def _parse_snapshot(text: str) -> dict[str, int]:
    return {key: int(value) for key, value in (part.split("=", 1) for part in text.split())}


def read_counter(counter_dir: Path = COUNTER_DIR) -> CounterState:
    fields = _parse_snapshot((counter_dir / "snapshot").read_text())
    return CounterState(
        count=fields["count"],
        direction=fields["direction"],
        invalid_transitions=fields["invalid_transitions"],
        last_state=fields["last_state"],
        a_edges=fields["a_edges"],
        b_edges=fields["b_edges"],
        last_edge_ns=fields["last_edge_ns"],
    )


def main() -> None:
    state = read_counter()
    print(
        " ".join(
            (
                f"count={state.count}",
                f"direction={state.direction}",
                f"invalid_transitions={state.invalid_transitions}",
                f"last_state={state.last_state}",
                f"a_edges={state.a_edges}",
                f"b_edges={state.b_edges}",
                f"last_edge_ns={state.last_edge_ns}",
            )
        )
    )


if __name__ == "__main__":
    main()
