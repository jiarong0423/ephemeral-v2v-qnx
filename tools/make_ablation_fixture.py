#!/usr/bin/env python3
"""make_ablation_fixture.py OUT.tsv - writes the SYNTHETIC fixture for tools/ablation_table.py (12 trials per arm, 2 boots).

The numbers are invented so that the table can be checked by hand. They are a fixture, NOT evidence, and the file says so
in its first line; ablation_table.py prints that marking in the table.
"""
import sys

ROWS = {
    "gate_kill": ("gate_dead", [2, 3, 4, 4, 5, 5, 5, 6, 6, 7, 9, 12]),
    "gate_kill_expiry": ("permit_expired", [390, 410, 430, 440, 445, 448, 452, 460, 470, 480, 490, 500]),
    "gate_kill_nottl": ("-", [-1] * 12),
    "gate_hang": ("permit_expired", [480, 490, 495, 500, 505, 508, 512, 515, 520, 530, 540, 560]),
    "gate_stop": ("permit_expired", [470, 480, 490, 500, 505, 510, 514, 520, 525, 530, 545, 555]),
}


def text():
    lines = ["# FIXTURE synthetic data, not evidence (tools/make_ablation_fixture.py)",
             "row\tboot\ttrial\treason\tonset_to_brake_ms\tonset_to_safe_ms"]
    for row, (reason, values) in ROWS.items():
        for i, v in enumerate(values):
            lines.append(f"{row}\t{1 + i // 6}\t{i % 6}\t{reason}\t{v}\t{v + 300 if v >= 0 else -1}")
    return "\n".join(lines) + "\n"


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit("usage: make_ablation_fixture.py OUT.tsv")
    with open(sys.argv[1], "w", encoding="utf-8") as handle:
        handle.write(text())
