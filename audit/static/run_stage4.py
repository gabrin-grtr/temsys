#!/usr/bin/env python3
"""Run Stage 4 real-time latency, reproducibility, vectorization, complexity, and gcov coverage."""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Any


def run_cmd(cmd: list[str], cwd: Path | None = None, timeout: int = 300) -> dict[str, Any]:
    proc = subprocess.run(cmd, cwd=str(cwd) if cwd else None, capture_output=True, text=True, timeout=timeout)
    return {"returncode": proc.returncode, "stdout": proc.stdout, "stderr": proc.stderr}


def parse_bench_output(stdout: str) -> list[dict[str, Any]]:
    rows = []
    for line in stdout.splitlines():
        if not line.startswith("BENCH|"):
            continue
        parts = line.split("|")
        row: dict[str, Any] = {"kernel": parts[1].strip(), "mode": parts[2].strip()}
        for item in parts[3:]:
            k, v = item.split("=", 1)
            row[k.strip()] = v.strip() if k.strip() == "cksum" else float(v.strip())
        rows.append(row)
    return rows


def measure_complexity(repo_root: Path) -> list[dict[str, Any]]:
    """Compute approximate McCabe cyclomatic complexity and line counts per function across all C sources."""
    funcs: list[dict[str, Any]] = []
    decision_re = re.compile(r"\b(?:if|for|while|case)\b|\?|&&|\|\|")
    for src in sorted(repo_root.glob("*/src/*.c")):
        if src.parts[0].startswith(("build", "audit")):
            continue
        rel = src.relative_to(repo_root).as_posix()
        text = src.read_text(encoding="utf-8")
        # Strip block and line comments before counting branch tokens.
        clean = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
        clean = re.sub(r"//[^\n]*", "", clean)
        lines = clean.splitlines()
        i = 0
        while i < len(lines):
            m = re.match(r"^(?:static\s+)?[a-zA-Z_][a-zA-Z0-9_\s\*]*\b([a-zA-Z_][a-zA-Z0-9_]*)\s*\([^;]*$", lines[i])
            if m and not re.match(r"^\s*(?:if|for|while|switch|return|else)\b", lines[i]):
                fname = m.group(1)
                start_line = i + 1
                depth = 0
                found_open = False
                body_lines: list[str] = []
                j = i
                while j < len(lines):
                    ln = lines[j]
                    body_lines.append(ln)
                    depth += ln.count("{") - ln.count("}")
                    if "{" in ln:
                        found_open = True
                    if found_open and depth <= 0:
                        break
                    j += 1
                if found_open:
                    body = "\n".join(body_lines)
                    cc = 1 + len(decision_re.findall(body))
                    funcs.append({
                        "file": rel,
                        "function": fname,
                        "start_line": start_line,
                        "lines": j - i + 1,
                        "cyclomatic_complexity": cc,
                    })
                    i = j + 1
                    continue
            i += 1
    funcs.sort(key=lambda x: (-x["cyclomatic_complexity"], -x["lines"]))
    return funcs


def run_gcov_coverage(repo_root: Path, work_dir: Path) -> dict[str, Any]:
    """Build Stages 1-3 with `--coverage`, execute all three suites, and collect line and branch coverage."""
    bdir = work_dir / "cov_f64"
    if bdir.exists():
        shutil.rmtree(bdir)
    cfg = run_cmd([
        "cmake", "-G", "Ninja", "-S", str(repo_root / "audit"), "-B", str(bdir),
        "-DAUDIT_USE_DOUBLE=ON", "-DAUDIT_ENABLE_DYNAMIC_ALLOC=OFF",
        "-DAUDIT_ENABLE_COVERAGE=ON", "-DCMAKE_BUILD_TYPE=Debug",
    ])
    if cfg["returncode"] != 0:
        return {"ok": False, "stderr": cfg["stderr"][:600]}
    bld = run_cmd([
        "cmake", "--build", str(bdir), "--target",
        "audit_stage1", "audit_stage2", "audit_stage3", "-j", str(os.cpu_count() or 4),
    ])
    if bld["returncode"] != 0:
        return {"ok": False, "stderr": bld["stderr"][:600]}

    for exe in ["audit_stage1", "audit_stage2", "audit_stage3"]:
        run_cmd([str(bdir / exe)], timeout=120)

    # Run gcov -b on every library .gcda inside temsys_sut
    gcov_dir = work_dir / "gcov_tmp"
    gcov_dir.mkdir(parents=True, exist_ok=True)
    files_cov: list[dict[str, Any]] = []
    for gcda in sorted((bdir / "temsys_sut").rglob("*.gcda")):
        res = run_cmd(["gcov", "-b", "-c", str(gcda)], cwd=gcov_dir)
        cur_file = None
        line_pct = None
        line_cnt = 0
        br_pct = None
        br_cnt = 0
        for ln in res["stdout"].splitlines():
            m_f = re.match(r"File '([^']+)'", ln)
            if m_f:
                if cur_file and str(repo_root) in cur_file and "/src/" in cur_file:
                    files_cov.append({
                        "file": Path(cur_file).relative_to(repo_root).as_posix(),
                        "line_pct": line_pct,
                        "lines": line_cnt,
                        "branch_pct": br_pct,
                        "branches": br_cnt,
                    })
                cur_file = m_f.group(1)
                line_pct = br_pct = None
                line_cnt = br_cnt = 0
            m_l = re.match(r"Lines executed:([0-9.]+)% of (\d+)", ln)
            if m_l:
                line_pct, line_cnt = float(m_l.group(1)), int(m_l.group(2))
            m_b = re.match(r"Branches executed:([0-9.]+)% of (\d+)", ln)
            if m_b:
                br_pct, br_cnt = float(m_b.group(1)), int(m_b.group(2))
        if cur_file and str(repo_root) in cur_file and "/src/" in cur_file:
            files_cov.append({
                "file": Path(cur_file).relative_to(repo_root).as_posix(),
                "line_pct": line_pct,
                "lines": line_cnt,
                "branch_pct": br_pct,
                "branches": br_cnt,
            })

    # Deduplicate keeping highest coverage per file
    by_file: dict[str, dict[str, Any]] = {}
    for entry in files_cov:
        f = entry["file"]
        if f not in by_file or (entry["line_pct"] or 0) > (by_file[f]["line_pct"] or 0):
            by_file[f] = entry
    ordered = sorted(by_file.values(), key=lambda x: x["file"])
    tot_lines = sum(x["lines"] for x in ordered)
    cov_lines = sum((x["line_pct"] or 0.0) * x["lines"] / 100.0 for x in ordered)
    tot_br = sum(x["branches"] for x in ordered)
    cov_br = sum((x["branch_pct"] or 0.0) * x["branches"] / 100.0 for x in ordered)
    return {
        "ok": True,
        "total_lines": tot_lines,
        "line_coverage_pct": round(100.0 * cov_lines / tot_lines, 2) if tot_lines else 0.0,
        "total_branches": tot_br,
        "branch_coverage_pct": round(100.0 * cov_br / tot_br, 2) if tot_br else 0.0,
        "per_file": ordered,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Run Stage 4 verification")
    parser.add_argument("--repo-root", type=Path, required=True)
    parser.add_argument("--work-dir", type=Path, required=True)
    parser.add_argument("--out-json", type=Path, required=True)
    args = parser.parse_args()

    repo_root = args.repo_root.resolve()
    work_dir = args.work_dir.resolve()
    work_dir.mkdir(parents=True, exist_ok=True)
    out: dict[str, Any] = {}

    # 1. Latency + optimization reproducibility (-O0 vs -O2 vs -O3) + vectorization report
    print("[S4] 1/3 Latency, subnormal penalty, opt-level reproducibility, and vectorization...", flush=True)
    opt_results: dict[str, Any] = {}
    for opt_name, cflags in [("O0", "-O0"), ("O2", "-O2"), ("O3_vec", "-O3 -fopt-info-vec-optimized")]:
        bdir = work_dir / f"bench_f32_{opt_name}"
        if bdir.exists():
            shutil.rmtree(bdir)
        run_cmd([
            "cmake", "-G", "Ninja", "-S", str(repo_root / "audit"), "-B", str(bdir),
            "-DAUDIT_USE_DOUBLE=OFF", "-DAUDIT_ENABLE_DYNAMIC_ALLOC=OFF",
            f"-DCMAKE_C_FLAGS={cflags}", "-DCMAKE_BUILD_TYPE=Release",
        ])
        bld = run_cmd(["cmake", "--build", str(bdir), "--target", "audit_stage4", "-j", str(os.cpu_count() or 4)])
        vec_lines = [
            ln for ln in (bld["stdout"] + "\n" + bld["stderr"]).splitlines()
            if "optimized: loop vectorized" in ln or "vectorized" in ln
        ]
        exe_res = run_cmd([str(bdir / "audit_stage4")])
        opt_results[opt_name] = {
            "rows": parse_bench_output(exe_res["stdout"]),
            "vectorized_loops": vec_lines[:100],
        }
    out["benchmarks_f32"] = opt_results

    # Compare checksums between O0, O2, and O3_vec
    ck_diff = []
    o0_map = {(r["kernel"], r["mode"]): r["cksum"] for r in opt_results["O0"]["rows"]}
    o2_map = {(r["kernel"], r["mode"]): r["cksum"] for r in opt_results["O2"]["rows"]}
    o3_map = {(r["kernel"], r["mode"]): r["cksum"] for r in opt_results["O3_vec"]["rows"]}
    for key in sorted(o0_map.keys()):
        ck_diff.append({
            "kernel": key[0], "mode": key[1],
            "O0": o0_map[key], "O2": o2_map.get(key), "O3": o3_map.get(key),
            "bit_exact_O0_O2": o0_map[key] == o2_map.get(key),
            "bit_exact_O2_O3": o2_map.get(key) == o3_map.get(key),
        })
    out["opt_reproducibility_f32"] = ck_diff

    # 2. Cyclomatic complexity across all 27 C files
    print("[S4] 2/3 Cyclomatic complexity...", flush=True)
    comp = measure_complexity(repo_root)
    out["complexity_top_25"] = comp[:25]
    out["complexity_over_15"] = [f for f in comp if f["cyclomatic_complexity"] > 15]
    out["total_functions_analyzed"] = len(comp)

    # 3. Structural line and branch coverage via gcov
    print("[S4] 3/3 gcov line and branch coverage...", flush=True)
    out["coverage"] = run_gcov_coverage(repo_root, work_dir)

    args.out_json.parent.mkdir(parents=True, exist_ok=True)
    args.out_json.write_text(json.dumps(out, indent=2), encoding="utf-8")
    print(f"[S4] Complete. JSON written to {args.out_json}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
