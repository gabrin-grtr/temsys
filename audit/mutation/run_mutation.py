#!/usr/bin/env python3
"""Run targeted semantic mutation testing on an isolated copy of the repository.

Copies the repository into `--work-dir/mut_repo`, applies one semantic fault at
a time across core, signal, filter, observer, attitude, and controller kernels,
rebuilds only the affected audit binary, and records whether the verification
suite kills each mutant.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Any


MUTANTS = [
    {
        "id": "M01_att_math_quat_sign",
        "file": "core/include/att_math.h",
        "target": "q->q1 = (sr * cp * cy) - (cr * sp * sy);",
        "replacement": "q->q1 = (sr * cp * cy) + (cr * sp * sy);",
        "suite": "audit_stage1",
    },
    {
        "id": "M02_sig_utils_welford_delta",
        "file": "sig_utils/src/sig_utils.c",
        "target": "s->m2 += delta * delta2;",
        "replacement": "s->m2 += delta * delta + ((temsys_real_t)0.0 * delta2);",
        "suite": "audit_stage2",
    },
    {
        "id": "M03_sig_spectral_fft_sign",
        "file": "sig_spectral/src/sig_spectral.c",
        "target": "re[v_idx] = re[u_idx] - vr;",
        "replacement": "re[v_idx] = re[u_idx] + vr;",
        "suite": "audit_stage2",
    },
    {
        "id": "M04_flt_ema_alpha_complement",
        "file": "flt_ema/src/flt_ema.c",
        "target": "const temsys_real_t avg = (a * samples[i]) + (((temsys_real_t)1.0 - a) * filter->average[i]);",
        "replacement": "const temsys_real_t avg = (a * samples[i]) + (((temsys_real_t)1.0 + a) * filter->average[i]);",
        "suite": "audit_stage2",
    },
    {
        "id": "M05_flt_lpf_cutoff_denom",
        "file": "flt_lpf/src/flt_lpf.c",
        "target": "filter->alpha[i] = wc_ts / ((temsys_real_t)1.0 + wc_ts);",
        "replacement": "filter->alpha[i] = wc_ts / ((temsys_real_t)2.0 + wc_ts);",
        "suite": "audit_stage2",
    },
    {
        "id": "M06_flt_biquad_a1_sign",
        "file": "flt_biquad/src/flt_biquad.c",
        "target": "st[0] = (c[1] * x) - (c[3] * y) + st[1];",
        "replacement": "st[0] = (c[1] * x) + (c[3] * y) + st[1];",
        "suite": "audit_stage2",
    },
    {
        "id": "M07_flt_notch_q_scale",
        "file": "flt_notch/src/flt_notch.c",
        "target": "const temsys_real_t alpha = TEMSYS_SIN(w0) / ((temsys_real_t)2.0 * q_factor);",
        "replacement": "const temsys_real_t alpha = TEMSYS_SIN(w0) / ((temsys_real_t)4.0 * q_factor);",
        "suite": "audit_stage2",
    },
    {
        "id": "M08_flt_diff_gain_sign",
        "file": "flt_diff/src/flt_diff.c",
        "target": "const temsys_real_t d = (flt->coeff_a * flt->prev_d[i]) + (flt->coeff_b * (inputs[i] - flt->prev_x[i]));",
        "replacement": "const temsys_real_t d = (flt->coeff_a * flt->prev_d[i]) - (flt->coeff_b * (inputs[i] - flt->prev_x[i]));",
        "suite": "audit_stage2",
    },
    {
        "id": "M09_obs_kalman_joseph_drop_krk",
        "file": "obs_kalman/src/obs_kalman.c",
        "target": "temsys_real_t acc = (k[i] * k[j]) * meas_var_r;",
        "replacement": "temsys_real_t acc = (temsys_real_t)0.0;",
        "suite": "audit_stage3",
    },
    {
        "id": "M10_obs_kalman_gate_disable",
        "file": "obs_kalman/src/obs_kalman.c",
        "target": "if (obs->gate_sigma_sq > (temsys_real_t)0.0 && ((y * y) > (obs->gate_sigma_sq * s))) {",
        "replacement": "if (false && obs->gate_sigma_sq > (temsys_real_t)0.0 && ((y * y) > (obs->gate_sigma_sq * s))) {",
        "suite": "audit_stage3",
    },
    {
        "id": "M11_att_mahony_ki_sign",
        "file": "att_mahony/src/att_mahony.c",
        "target": "ahrs->integral_fb_x += ahrs->two_ki * half_ex * ahrs->dt;",
        "replacement": "ahrs->integral_fb_x -= ahrs->two_ki * half_ex * ahrs->dt;",
        "suite": "audit_stage3",
    },
    {
        "id": "M12_ctrl_pid_antiwindup_off",
        "file": "ctrl_pid/src/ctrl_pid.c",
        "target": "if (!blocked_hi && !blocked_lo) {",
        "replacement": "if (true || (!blocked_hi && !blocked_lo)) {",
        "suite": "audit_stage3",
    },
    {
        "id": "M13_ctrl_imc_k2_sign",
        "file": "ctrl_imc/src/ctrl_imc.c",
        "target": "dev->k2[ch] = half_dt_term - ratio_term;",
        "replacement": "dev->k2[ch] = half_dt_term + ratio_term;",
        "suite": "audit_stage3",
    },
    {
        "id": "M14_ctrl_leadlag_a1_sign",
        "file": "ctrl_leadlag/src/ctrl_leadlag.c",
        "target": "temsys_real_t u = (ctrl->b0 * inputs[i]) + (ctrl->b1 * ctrl->prev_in[i]) - (ctrl->a1 * ctrl->prev_out[i]);",
        "replacement": "temsys_real_t u = (ctrl->b0 * inputs[i]) + (ctrl->b1 * ctrl->prev_in[i]) + (ctrl->a1 * ctrl->prev_out[i]);",
        "suite": "audit_stage3",
    },
    {
        "id": "M15_sim_rls_err_sign",
        "file": "sim/src/sim_rls.c",
        "target": "rls->theta[i] += k[i] * err;",
        "replacement": "rls->theta[i] -= k[i] * err;",
        "suite": "audit_stage3",
    },
    {
        "id": "M16_obs_ekf_potter_sign",
        "file": "obs_ekf/src/obs_ekf.c",
        "target": "return obs_ekf_potter_update(ekf, measurement - h_pred, h_row, meas_std_r);",
        "replacement": "return obs_ekf_potter_update(ekf, h_pred - measurement, h_row, meas_std_r);",
        "suite": "audit_stage3",
    },
    {
        "id": "M17_obs_kalman_delayed_replay",
        "file": "obs_kalman/src/obs_kalman.c",
        "target": "obs_kalman_predict_step(obs, slot[0]);",
        "replacement": "(void)slot[0];",
        "suite": "audit_stage3",
    },
    {
        "id": "M18_obs_ekf_givens_sign",
        "file": "obs_ekf/src/obs_ekf.c",
        "target": "row_b[j] = (-s * aj) + (c * bj);",
        "replacement": "row_b[j] = (s * aj) + (c * bj);",
        "suite": "audit_stage3",
    },
]


def run_cmd(cmd: list[str], cwd: Path | None = None, timeout: int = 120) -> dict[str, Any]:
    proc = subprocess.run(cmd, cwd=str(cwd) if cwd else None, capture_output=True, text=True, timeout=timeout)
    return {"returncode": proc.returncode, "stdout": proc.stdout, "stderr": proc.stderr}


def parse_total_fails(stdout: str) -> int:
    total = 0
    for line in stdout.splitlines():
        if line.startswith("[SUMMARY]"):
            for tok in line.split("|"):
                tok = tok.strip()
                if tok.startswith("fail="):
                    total += int(tok.split("=")[1])
    return total


def main() -> int:
    parser = argparse.ArgumentParser(description="Run isolated mutation testing")
    parser.add_argument("--repo-root", type=Path, required=True)
    parser.add_argument("--work-dir", type=Path, required=True)
    parser.add_argument("--out-json", type=Path, required=True)
    args = parser.parse_args()

    repo_root = args.repo_root.resolve()
    work_dir = args.work_dir.resolve()
    mut_repo = work_dir / "mut_repo"
    bdir = work_dir / "mut_build"
    if mut_repo.exists():
        shutil.rmtree(mut_repo)
    if bdir.exists():
        shutil.rmtree(bdir)

    shutil.copytree(
        repo_root,
        mut_repo,
        ignore=shutil.ignore_patterns(".git", "build*", "__pycache__"),
    )

    cfg = run_cmd([
        "cmake", "-G", "Ninja", "-S", str(mut_repo / "audit"), "-B", str(bdir),
        "-DAUDIT_USE_DOUBLE=ON", "-DAUDIT_ENABLE_DYNAMIC_ALLOC=OFF",
        "-DCMAKE_BUILD_TYPE=Release",
    ])
    if cfg["returncode"] != 0:
        print("Configure failed:", cfg["stderr"], file=sys.stderr)
        return 1

    bld = run_cmd([
        "cmake", "--build", str(bdir), "--target",
        "audit_stage1", "audit_stage2", "audit_stage3", "-j", str(os.cpu_count() or 4),
    ])
    if bld["returncode"] != 0:
        print("Baseline build failed:", bld["stderr"], file=sys.stderr)
        return 1

    baseline_fails: dict[str, int] = {}
    for suite in ["audit_stage1", "audit_stage2", "audit_stage3"]:
        res = run_cmd([str(bdir / suite)])
        baseline_fails[suite] = parse_total_fails(res["stdout"])

    results: list[dict[str, Any]] = []
    killed = 0
    applicable = 0
    for mut in MUTANTS:
        fpath = mut_repo / mut["file"]
        orig = fpath.read_text(encoding="utf-8")
        if mut["target"] not in orig:
            results.append({"id": mut["id"], "status": "NOT_MATCHED", "file": mut["file"]})
            continue
        applicable += 1
        fpath.write_text(orig.replace(mut["target"], mut["replacement"], 1), encoding="utf-8")
        try:
            mbld = run_cmd(["cmake", "--build", str(bdir), "--target", mut["suite"], "-j", str(os.cpu_count() or 4)])
            if mbld["returncode"] != 0:
                status = "BUILD_ERROR"
                delta = 0
            else:
                mrun = run_cmd([str(bdir / mut["suite"])], timeout=30)
                mfails = parse_total_fails(mrun["stdout"])
                delta = mfails - baseline_fails[mut["suite"]]
                if mrun["returncode"] < 0 or delta > 0:
                    status = "KILLED"
                    killed += 1
                else:
                    status = "SURVIVED"
            results.append({
                "id": mut["id"],
                "file": mut["file"],
                "suite": mut["suite"],
                "status": status,
                "baseline_fails": baseline_fails[mut["suite"]],
                "extra_fails": delta,
            })
        finally:
            fpath.write_text(orig, encoding="utf-8")

    summary = {
        "baseline_fails": baseline_fails,
        "applicable_mutants": applicable,
        "killed_mutants": killed,
        "mutation_score_pct": round(100.0 * killed / applicable, 2) if applicable else 0.0,
        "mutants": results,
    }
    args.out_json.parent.mkdir(parents=True, exist_ok=True)
    args.out_json.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"[MUT] Killed {killed}/{applicable} ({summary['mutation_score_pct']}%)", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
