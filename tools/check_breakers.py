#!/usr/bin/env python3
"""Check data/breakers.csv for problems before a build.

The simulation reads the CSV at start-up, so this script is only a fast way to validate edits,
for example after transcribing the real breaker panels from photographs.
"""
import collections
import csv
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
BUSES = {"HOT", "LCONV", "RCONV", "LNC", "RNC", "LEMER", "REMER"}
PANELS = {"L CB", "R CB", "L JB", "R JB"}
BASES = {"named", "load", "inferred"}


def main() -> int:
    errors = []
    seen = set()
    totals = collections.Counter()
    with open(ROOT / "data" / "breakers.csv", newline="", encoding="utf-8") as handle:
        rows = list(csv.DictReader(line for line in handle if not line.startswith("#")))
    for row in rows:
        name = row["id"]
        if name in seen:
            errors.append(f"{name}: duplicate id")
        seen.add(name)
        for column, allowed in (("bus", BUSES), ("panel", PANELS), ("basis", BASES)):
            if row[column] not in allowed:
                errors.append(f"{name}: unknown {column} {row[column]!r}")
        if float(row["load_amps"]) > float(row["rating_amps"]):
            errors.append(f"{name}: normal load is above the breaker rating")
        totals[row["basis"]] += 1
    for error in errors:
        print("error:", error)
    print(f"{len(rows)} breakers: " + ", ".join(f"{n} {k}" for k, n in sorted(totals.items())))
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
