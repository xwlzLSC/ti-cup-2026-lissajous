"""Verify exported file bytes, and optionally compare their original workspace copies."""
from __future__ import annotations

import argparse
import csv
import hashlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-root", type=Path)
    args = parser.parse_args()
    with (ROOT / "docs/SOURCE_MANIFEST.csv").open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    failures = []
    adjusted = []
    for row in rows:
        target = ROOT / row["exported"]
        expected = row.get("exported_sha256") or row["sha256"]
        if not target.is_file() or digest(target) != expected:
            failures.append(row["exported"])
        if expected != row["sha256"]:
            adjusted.append(row["exported"])
        if args.source_root:
            source = args.source_root / row["source"]
            if not source.is_file() or digest(source) != row["sha256"]:
                failures.append("original: " + row["source"])
    print(f"Snapshot: {len(rows)} files; {len(adjusted)} documented test-only adjustments; {len(failures)} mismatches")
    for failure in failures:
        print("MISMATCH:", failure)
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
