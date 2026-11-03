"""Replay external captured_events through the current CV-R24 coarse estimator.

Input frames are diagnostic captures, not a continuous timed measurement block.
No serial port is opened and no waveform command is emitted.
"""
from __future__ import annotations

import argparse
import copy
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "raspberry_pi_vision"))
import cv2
import numpy as np
import task5_cv_single as cv


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--width-code", type=int, choices=range(4), required=True)
    parser.add_argument("--output", type=Path, default=ROOT / "build" / "replay.json")
    args = parser.parse_args()
    files = sorted(args.root.rglob("original.png"))
    if not files:
        raise SystemExit("No original.png frames found")
    config = copy.deepcopy(cv.DEFAULT_CONFIG)
    cv.enforce_r17_runtime_contract(config)
    controller = cv.AutoLissajousController(config, object(), object())
    controller._coarse_width_code = args.width_code
    controller._coarse_observations = []
    width = controller.frequency.WIDTHS_US[args.width_code]
    rows = []
    for path in files:
        frame = cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            rows.append({"file": path.relative_to(args.root).as_posix(), "error": "unreadable image"})
            continue
        try:
            result = cv.process_frame(frame, (640, 512), 32, None, width, False, args.width_code)
            observation = cv.coarse_observation_from_points(
                result.points, raw_turn_count=cv.count_raw_turning_bands(result.trace_mask))
            controller._coarse_observations.append(observation)
            rows.append({"file": path.relative_to(args.root).as_posix(),
                         "points": len(result.points), "raw_frequency_hz": float(result.frequency_hz)})
        except (ValueError, RuntimeError) as exc:
            controller._coarse_observations.append(cv.CoarseFrameObservation(0, (), (), 0.0))
            rows.append({"file": path.relative_to(args.root).as_posix(), "error": str(exc)})
    summary = controller._coarse_summary()
    data = {"build": cv.TASK5_CV_BUILD_TAG, "frame_count": len(files),
            "width_code": args.width_code, "width_us": width,
            "summary": {"accepted": summary.accepted, "frequency_hz": summary.frequency_hz,
                        "median_point_count": summary.median_point_count,
                        "valid_frame_ratio": summary.valid_frame_ratio,
                        "period_cv": summary.period_cv, "reason": summary.reason},
            "limitations": "Unordered diagnostic frames; no ground-truth source frequency or duration metadata.",
            "frames": rows}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({key: value for key, value in data.items() if key != "frames"}, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
