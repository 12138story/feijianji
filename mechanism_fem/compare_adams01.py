"""Compare four global hinge force magnitudes with the supplied native Adams table.

The .xls source is a tab-separated text export, not an Excel binary workbook.
No sign or component agreement can be inferred from magnitude agreement alone.
Uses Python's standard library only.
"""
import argparse
import csv
import json
import math
from pathlib import Path


def reference_rows(path):
    rows = []
    for line in path.read_text(encoding="utf-8-sig").splitlines():
        fields = line.split()
        if not fields:
            continue
        try:
            values = [float(value) for value in fields]
        except ValueError:
            try:
                float(fields[0])
            except ValueError:
                continue  # Adams title and column labels
            raise ValueError("Malformed numeric reference row")
        if len(values) != 5 or not all(map(math.isfinite, values)):
            raise ValueError("Reference must contain time and exactly four finite magnitudes")
        rows.append(values)
    if not rows:
        raise ValueError("Empty reference")
    return rows


def compare(reference, results, tolerance):
    expected = reference_rows(reference)
    with results.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        columns = ["时间_s", "O_F_N", "P_F_N", "Q_F_N", "R_F_N"]
        if reader.fieldnames != columns:
            raise ValueError("Unexpected result columns")
        actual = [[float(row[key]) for key in columns] for row in reader]
    if len(actual) != len(expected):
        raise ValueError("Different number of sample times")
    maximum = [0.0] * 4
    worst_time = [0.0] * 4
    previous = -math.inf
    for ref, out in zip(expected, actual):
        if not all(map(math.isfinite, out)):
            raise ValueError("Non-finite output")
        if ref[0] <= previous or abs(ref[0] - out[0]) > 1e-10:
            raise ValueError("Time axes differ or reference times are not strictly increasing")
        previous = ref[0]
        for i in range(4):
            error = abs(ref[i + 1] - out[i + 1])
            if error > maximum[i]:
                maximum[i] = error
                worst_time[i] = ref[0]
    return {
        "reference": str(reference.resolve()),
        "results": str(results.resolve()),
        "samples": len(expected),
        "compared_values": 4 * len(expected),
        "start_time_s": expected[0][0],
        "end_time_s": expected[-1][0],
        "absolute_tolerance_N": tolerance,
        "max_absolute_error_N": dict(zip("OPQR", maximum)),
        "worst_time_s": dict(zip("OPQR", worst_time)),
        "passed": max(maximum) <= tolerance,
        "scope": "Only the four supplied Adams JOINT Element_Force.Mag columns; "
                 "does not verify signed components or drive torque.",
    }


def main():
    project = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference", type=Path,
                        default=project / "data/adams01/四点铰链反力数据.xls")
    parser.add_argument("--results", type=Path,
                        default=project / "build/fourbar_cpp/03_铰链合力.csv")
    parser.add_argument("--tolerance", type=float, default=1e-7,
                        help="Absolute force tolerance, N; source has seven significant digits")
    args = parser.parse_args()
    if not math.isfinite(args.tolerance) or args.tolerance <= 0:
        parser.error("tolerance must be finite and positive")
    report = compare(args.reference, args.results, args.tolerance)
    target = args.results.parent / "adams01_comparison.json"
    target.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
