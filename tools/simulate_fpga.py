"""Run existing self-checking RTL benches in Vivado XSim, requiring explicit PASS."""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import re
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "fpga/PhasedArrayUltrasonic.srcs/sources_1/new"
BENCH = ROOT / "fpga/PhasedArrayUltrasonic.srcs/sim_1/new"
ACTIVE = ("top.v", "adda_data_path.v", "adc_monitor_capture.v", "lissajous_uart_cmd.v",
          "lissajous_auto_uart_cmd.v", "lissajous_auto_wave.v", "lissajous_sine_lut.v",
          "wave_uart_frame_tx.v", "uart_rx.v", "uart_tx.v")
DEFAULT_BENCHES = ("tb_task5_probe_timing", "tb_task5_uart_probe_sequence", "tb_task5_ack_tx",
                   "tb_task5_key_timing", "tb_task5_standby", "tb_adda_data_path_fix",
                   "tb_task1_phase_calibrator", "tb_task3_low_frequency", "tb_task3_phase_alignment", "tb_top_closed_loop",
                   "tb_ad_da_uart")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--vivado-bin", default=os.environ.get("VIVADO_BIN"))
    parser.add_argument("--bench", nargs="+", choices=DEFAULT_BENCHES, default=DEFAULT_BENCHES)
    parser.add_argument("--timeout", type=int, default=180)
    args = parser.parse_args()
    env = os.environ.copy()
    if args.vivado_bin:
        env["PATH"] = str(Path(args.vivado_bin)) + os.pathsep + env.get("PATH", "")
    executables = {name: shutil.which(name, path=env.get("PATH")) for name in ("xvlog", "xelab", "xsim")}
    if not all(executables.values()):
        raise SystemExit("XSim tools not found; set --vivado-bin / VIVADO_BIN.")
    vivado_root = Path(executables["xvlog"]).resolve().parents[1]
    glbl = vivado_root / "data/verilog/src/glbl.v"
    if not glbl.is_file():
        raise SystemExit("Missing Vivado global simulation source: " + str(glbl))
    build = ROOT / "build" / "xsim"
    build.mkdir(parents=True, exist_ok=True)
    script = build / "run_all.tcl"
    script.write_text("run all\nquit\n", encoding="ascii")
    failed = []
    for bench in args.bench:
        directory = build / bench
        directory.mkdir(exist_ok=True)
        commands = [
            [executables["xvlog"], "--work", "xil_defaultlib",
             *[(SOURCE / name).as_posix() for name in ACTIVE], glbl.as_posix(),
             (BENCH / (bench + ".v")).as_posix()],
            [executables["xelab"], "-L", "unisims_ver", "xil_defaultlib." + bench,
             "xil_defaultlib.glbl", "-s", "snapshot"],
            [executables["xsim"], "snapshot", "-tclbatch", script.as_posix()],
        ]
        text = ""
        try:
            for command in commands:
                result = subprocess.run(command, cwd=directory, env=env, timeout=args.timeout,
                                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                        text=True, errors="replace")
                text += result.stdout
                if result.returncode:
                    raise RuntimeError("Simulator exit code " + str(result.returncode))
            if re.search(r"\bFAIL(?:ED)?\b|\bFATAL\b", text) or "PASS:" not in text:
                raise RuntimeError("Self-check failed or missing PASS marker")
            print(bench + ": PASS", flush=True)
        except (RuntimeError, subprocess.TimeoutExpired) as exc:
            failed.append(bench)
            text += "\n" + str(exc)
            print(bench + ": FAIL - " + str(exc), flush=True)
        (directory / "result.txt").write_text(text, encoding="utf-8")
    print(f"XSim: {len(args.bench) - len(failed)} passed, {len(failed)} failed")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
