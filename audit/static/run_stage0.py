#!/usr/bin/env python3
"""Run Stage 0 static verification against the Temsys repository.

Collects repository inventory, build-matrix diagnostics, single-module
isolation builds, header self-containment checks, dependency DAG validation,
symbol and ABI hygiene, static code/stack/struct footprints, dead-code
elimination checks, freestanding compilation, and storage contract audits.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from collections import defaultdict
from pathlib import Path
from typing import Any


DOUBLE_LIBM_FUNCS = {
    "sin", "cos", "tan", "asin", "acos", "atan", "atan2",
    "sinh", "cosh", "tanh", "asinh", "acosh", "atanh",
    "exp", "exp2", "expm1", "log", "log2", "log10", "log1p",
    "pow", "sqrt", "cbrt", "hypot", "fabs", "floor", "ceil",
    "trunc", "round", "lround", "llround", "rint", "nearbyint",
    "fmod", "remainder", "copysign", "fmin", "fmax", "fma",
    "ldexp", "frexp", "modf", "scalbn",
}

HEAP_FUNCS = {
    "malloc", "calloc", "realloc", "free", "aligned_alloc",
    "posix_memalign", "valloc", "strdup", "strndup",
}

OS_IO_FUNCS = {
    "printf", "fprintf", "sprintf", "snprintf", "vprintf", "vfprintf",
    "puts", "putchar", "fwrite", "fread", "fopen", "fclose", "fflush",
    "exit", "_exit", "abort", "clock_gettime", "gettimeofday", "time",
    "usleep", "sleep", "nanosleep", "getenv", "system",
}

MODULE_PREFIXES = ("temsys_", "sig_", "flt_", "obs_", "att_", "ctrl_", "sim_")


def run_cmd(
    cmd: list[str],
    cwd: Path | None = None,
    env: dict[str, str] | None = None,
    timeout: int = 300,
) -> dict[str, Any]:
    """Execute `cmd` and capture exit status, stdout, and stderr."""
    proc = subprocess.run(
        cmd,
        cwd=str(cwd) if cwd else None,
        env=env,
        capture_output=True,
        text=True,
        timeout=timeout,
    )
    return {
        "cmd": cmd,
        "returncode": proc.returncode,
        "stdout": proc.stdout,
        "stderr": proc.stderr,
    }


def discover_modules(repo_root: Path) -> dict[str, Any]:
    """Inventory library headers, sources, CMake options, and ESP-IDF parity."""
    headers = sorted(
        p.relative_to(repo_root).as_posix()
        for p in repo_root.glob("*/include/*.h")
        if not p.parts[0].startswith(("build", "audit", "."))
    )
    sources = sorted(
        p.relative_to(repo_root).as_posix()
        for p in repo_root.glob("*/src/*.c")
        if not p.parts[0].startswith(("build", "audit", "."))
    )
    modules: dict[str, dict[str, list[str]]] = defaultdict(lambda: {"headers": [], "sources": []})
    for hdr in headers:
        modules[hdr.split("/")[0]]["headers"].append(hdr)
    for src in sources:
        modules[src.split("/")[0]]["sources"].append(src)

    cmake_text = (repo_root / "CMakeLists.txt").read_text(encoding="utf-8")
    idf_srcs: list[str] = []
    idf_incs: list[str] = []
    m_idf = re.search(r"idf_component_register\((.*?)\)", cmake_text, re.S)
    if m_idf:
        block = m_idf.group(1)
        m_s = re.search(r"SRCS(.*?)INCLUDE_DIRS", block, re.S)
        m_i = re.search(r"INCLUDE_DIRS(.*)", block, re.S)
        if m_s:
            idf_srcs = re.findall(r'"([^"]+)"', m_s.group(1))
        if m_i:
            idf_incs = re.findall(r'"([^"]+)"', m_i.group(1))

    lib_srcs = sorted(s for s in sources if not s.startswith("sim/"))
    lib_incs = sorted({f"{h.split('/')[0]}/include" for h in headers if not h.startswith("sim/")})
    build_options = sorted(re.findall(r"option\((TEMSYS_BUILD_[A-Z0-9_]+)\s+", cmake_text))

    return {
        "modules": dict(sorted(modules.items())),
        "header_count": len(headers),
        "source_count": len(sources),
        "headers": headers,
        "sources": sources,
        "cmake_module_options": build_options,
        "esp_idf_parity": {
            "idf_srcs_missing_from_repo": sorted(set(idf_srcs) - set(lib_srcs)),
            "repo_lib_srcs_missing_from_idf": sorted(set(lib_srcs) - set(idf_srcs)),
            "idf_incs_missing_from_repo": sorted(set(idf_incs) - set(lib_incs)),
            "repo_lib_incs_missing_from_idf": sorted(set(lib_incs) - set(idf_incs)),
        },
    }


def check_baseline(repo_root: Path) -> dict[str, Any]:
    """Record Git revision metadata and available host toolchain binaries."""
    head = run_cmd(["git", "rev-parse", "HEAD"], cwd=repo_root)["stdout"].strip()
    branch = run_cmd(["git", "rev-parse", "--abbrev-ref", "HEAD"], cwd=repo_root)["stdout"].strip()
    tools = {}
    for tool in [
        "gcc", "g++", "clang", "clang++", "arm-none-eabi-gcc",
        "cmake", "ninja", "clang-tidy", "cppcheck", "scan-build",
        "pahole", "gdb", "nm", "objdump", "size", "readelf",
        "perf", "valgrind", "gcov", "llvm-cov", "doxygen", "python3", "octave",
    ]:
        resolved = shutil.which(tool)
        tools[tool] = resolved if resolved else "MISSING"
    gcc_ver = run_cmd(["gcc", "--version"])["stdout"].splitlines()[0]
    return {
        "commit": head,
        "branch": branch,
        "gcc_version": gcc_ver,
        "tools": tools,
    }


def check_doxygen(repo_root: Path, work_dir: Path) -> dict[str, Any]:
    """Run Doxygen with strict warning flags into `work_dir`."""
    if not shutil.which("doxygen"):
        return {"status": "SKIPPED", "reason": "doxygen not found"}
    doxy_dir = work_dir / "doxygen_out"
    doxy_dir.mkdir(parents=True, exist_ok=True)
    doxy_cfg = work_dir / "Doxyfile.audit"
    orig = (repo_root / "Doxyfile").read_text(encoding="utf-8")
    # Enable XML output so Doxygen executes full undocumented-symbol passes without writing HTML into the repo.
    doxy_cfg.write_text(
        orig
        + f"\nOUTPUT_DIRECTORY = {doxy_dir}\n"
        + "GENERATE_HTML = NO\nGENERATE_LATEX = NO\nGENERATE_XML = YES\n"
        + "WARN_IF_UNDOCUMENTED = YES\nWARN_IF_DOC_ERROR = YES\nWARN_NO_PARAMDOC = YES\n",
        encoding="utf-8",
    )
    res = run_cmd(["doxygen", str(doxy_cfg)], cwd=repo_root)
    warnings = [ln for ln in res["stderr"].splitlines() if ln.strip()]
    return {
        "returncode": res["returncode"],
        "warning_count": len(warnings),
        "warnings": warnings[:200],
    }


def parse_compiler_warnings(output: str) -> dict[str, Any]:
    """Group compiler warnings from combined build logs by flag and source file."""
    warning_lines: list[str] = []
    by_flag: dict[str, int] = defaultdict(int)
    by_file: dict[str, int] = defaultdict(int)
    for line in output.splitlines():
        if ": warning:" in line:
            warning_lines.append(line)
            m_flag = re.search(r"\[-W([^\]]+)\]", line)
            flag = f"-W{m_flag.group(1)}" if m_flag else "unclassified"
            by_flag[flag] += 1
            m_file = re.match(r"^([^:]+):\d+:", line)
            if m_file:
                by_file[m_file.group(1)] += 1
    return {
        "warning_count": len(warning_lines),
        "by_flag": dict(sorted(by_flag.items(), key=lambda kv: (-kv[1], kv[0]))),
        "by_file": dict(sorted(by_file.items(), key=lambda kv: (-kv[1], kv[0]))),
        "lines": warning_lines,
    }


def run_build_matrix(repo_root: Path, work_dir: Path, matrix_path: Path) -> dict[str, Any]:
    """Configure and build every profile defined in `matrix_path`."""
    matrix = json.loads(matrix_path.read_text(encoding="utf-8"))
    results: dict[str, Any] = {}
    for cfg in matrix["configurations"]:
        cid = cfg["id"]
        bdir = work_dir / "builds" / cid
        if bdir.exists():
            shutil.rmtree(bdir)
        bdir.mkdir(parents=True)
        cmake_cmd = [
            "cmake", "-G", "Ninja",
            "-S", str(repo_root),
            "-B", str(bdir),
            *cfg["cmake_args"],
        ]
        if cfg.get("extra_c_flags"):
            cmake_cmd.append(f"-DCMAKE_C_FLAGS={cfg['extra_c_flags']}")
        cfg_res = run_cmd(cmake_cmd, cwd=repo_root)
        if cfg_res["returncode"] != 0:
            results[cid] = {
                "configure_ok": False,
                "build_ok": False,
                "configure_stderr": cfg_res["stderr"],
                "configure_stdout": cfg_res["stdout"],
            }
            continue
        bld_res = run_cmd(
            ["cmake", "--build", str(bdir), "-j", str(os.cpu_count() or 4)],
            cwd=repo_root,
        )
        combined = bld_res["stdout"] + "\n" + bld_res["stderr"]
        warn_info = parse_compiler_warnings(combined)
        error_lines = [ln for ln in combined.splitlines() if ": error:" in ln]
        results[cid] = {
            "configure_ok": True,
            "build_ok": bld_res["returncode"] == 0,
            "returncode": bld_res["returncode"],
            "warning_count": warn_info["warning_count"],
            "warnings_by_flag": warn_info["by_flag"],
            "warnings_by_file": warn_info["by_file"],
            "warning_lines": warn_info["lines"][:500],
            "error_lines": error_lines[:100],
            "build_dir": str(bdir),
        }
    return results


def run_isolated_module_builds(
    repo_root: Path,
    work_dir: Path,
    mod_options: list[str],
) -> dict[str, Any]:
    """Build each CMake module option individually with all sibling modules disabled."""
    lib_opts = [o for o in mod_options if o != "TEMSYS_BUILD_SIM"]
    results: dict[str, Any] = {}
    for target_opt in lib_opts:
        bdir = work_dir / "isolated" / target_opt
        if bdir.exists():
            shutil.rmtree(bdir)
        args = [
            "cmake", "-G", "Ninja", "-S", str(repo_root), "-B", str(bdir),
            "-DBUILD_TESTING=OFF", "-DTEMSYS_BUILD_SIM=OFF",
            "-DTEMSYS_STRICT_WARNINGS=ON",
        ]
        for opt in lib_opts:
            args.append(f"-D{opt}={'ON' if opt == target_opt else 'OFF'}")
        cfg = run_cmd(args, cwd=repo_root)
        if cfg["returncode"] != 0:
            results[target_opt] = {"ok": False, "stage": "configure", "stderr": cfg["stderr"][:1000]}
            continue
        bld = run_cmd(["cmake", "--build", str(bdir), "-j", str(os.cpu_count() or 4)], cwd=repo_root)
        results[target_opt] = {
            "ok": bld["returncode"] == 0,
            "stage": "build",
            "stderr": (bld["stdout"] + "\n" + bld["stderr"])[:1000] if bld["returncode"] != 0 else "",
        }
        shutil.rmtree(bdir, ignore_errors=True)

    bdir = work_dir / "isolated" / "SIM_ONLY"
    args = [
        "cmake", "-G", "Ninja", "-S", str(repo_root), "-B", str(bdir),
        "-DBUILD_TESTING=OFF", "-DTEMSYS_BUILD_SIM=ON", "-DTEMSYS_STRICT_WARNINGS=ON",
    ] + [f"-D{opt}=OFF" for opt in lib_opts]
    cfg = run_cmd(args, cwd=repo_root)
    if cfg["returncode"] != 0:
        results["SIM_ONLY"] = {"ok": False, "stage": "configure", "stderr": cfg["stderr"][:1000]}
    else:
        bld = run_cmd(["cmake", "--build", str(bdir), "-j", str(os.cpu_count() or 4)], cwd=repo_root)
        results["SIM_ONLY"] = {
            "ok": bld["returncode"] == 0,
            "stage": "build",
            "stderr": (bld["stdout"] + "\n" + bld["stderr"])[:1000] if bld["returncode"] != 0 else "",
        }
    shutil.rmtree(bdir, ignore_errors=True)
    return results


def check_header_self_containment(
    repo_root: Path,
    work_dir: Path,
    headers: list[str],
) -> dict[str, Any]:
    """Compile each public header as the sole `#include` in C99 and C++17 translation units."""
    inc_dirs = sorted({str(repo_root / Path(h).parent) for h in headers})
    inc_flags = [f"-I{d}" for d in inc_dirs]
    hdir = work_dir / "headers_test"
    hdir.mkdir(parents=True, exist_ok=True)

    profiles = [
        ("c99_f32_static", "gcc", ".c", [
            "-std=c99", "-pedantic-errors", "-Wall", "-Wextra",
            "-Wstrict-prototypes", "-Wundef", "-Wdouble-promotion", "-Werror",
            "-DTEMSYS_USE_DOUBLE=0", "-DTEMSYS_ENABLE_DYNAMIC_ALLOC=0",
            "-DTEMSYS_ENABLE_SAFETY_CHECKS=1", "-DTEMSYS_ENABLE_DIAGNOSTICS=1",
        ]),
        ("c99_f64_dynamic", "gcc", ".c", [
            "-std=c99", "-pedantic-errors", "-Wall", "-Wextra",
            "-Wstrict-prototypes", "-Wundef", "-Werror",
            "-DTEMSYS_USE_DOUBLE=1", "-DTEMSYS_ENABLE_DYNAMIC_ALLOC=1",
            "-DTEMSYS_ENABLE_SAFETY_CHECKS=1", "-DTEMSYS_ENABLE_DIAGNOSTICS=1",
        ]),
        ("cpp17_f32_static", "g++", ".cpp", [
            "-std=c++17", "-pedantic-errors", "-Wall", "-Wextra", "-Werror",
            "-DTEMSYS_USE_DOUBLE=0", "-DTEMSYS_ENABLE_DYNAMIC_ALLOC=0",
            "-DTEMSYS_ENABLE_SAFETY_CHECKS=1", "-DTEMSYS_ENABLE_DIAGNOSTICS=1",
        ]),
        ("cpp17_f64_dynamic", "g++", ".cpp", [
            "-std=c++17", "-pedantic-errors", "-Wall", "-Wextra", "-Werror",
            "-DTEMSYS_USE_DOUBLE=1", "-DTEMSYS_ENABLE_DYNAMIC_ALLOC=1",
            "-DTEMSYS_ENABLE_SAFETY_CHECKS=1", "-DTEMSYS_ENABLE_DIAGNOSTICS=1",
        ]),
    ]

    results: dict[str, Any] = {}
    for hdr in headers:
        htext = (repo_root / hdr).read_text(encoding="utf-8")
        has_extern_c = 'extern "C"' in htext and "__cplusplus" in htext
        has_func_decls = bool(
            re.search(
                r"^\s*(?:temsys_status_t|temsys_real_t|void|int|size_t|bool|float|double|"
                r"uint\d+_t|int\d+_t|[a-z0-9_]+_t\s*\*?)\s+[a-z][a-z0-9_]*\s*\(",
                htext,
                re.M,
            )
        )
        entry: dict[str, Any] = {
            "has_extern_c_guard": has_extern_c,
            "has_func_decls": has_func_decls,
            "profiles": {},
        }
        for pname, comp, ext, flags in profiles:
            src = hdir / f"test_{hdr.replace('/', '_')}_{pname}{ext}"
            obj = hdir / f"test_{hdr.replace('/', '_')}_{pname}.o"
            src.write_text(f'#include "{Path(hdr).name}"\n', encoding="utf-8")
            res = run_cmd([comp, *flags, *inc_flags, "-c", str(src), "-o", str(obj)])
            entry["profiles"][pname] = {
                "ok": res["returncode"] == 0,
                "stderr": res["stderr"].strip()[:600] if res["returncode"] != 0 else "",
            }
        results[hdr] = entry
    return results


def analyze_dependency_dag(repo_root: Path, inv: dict[str, Any]) -> dict[str, Any]:
    """Extract inter-module `#include` edges, detect cycles, and cross-check CMake links."""
    header_owner = {Path(h).name: h.split("/")[0] for h in inv["headers"]}
    edges: dict[str, set[str]] = defaultdict(set)
    header_edges: dict[str, set[str]] = defaultdict(set)
    sys_includes: dict[str, set[str]] = defaultdict(set)

    for rel in inv["headers"] + inv["sources"]:
        mod = rel.split("/")[0]
        is_hdr = rel.endswith(".h")
        text = (repo_root / rel).read_text(encoding="utf-8")
        for inc in re.findall(r'^\s*#\s*include\s+"([^"]+)"', text, re.M):
            bname = Path(inc).name
            if bname in header_owner and header_owner[bname] != mod:
                edges[mod].add(header_owner[bname])
                if is_hdr:
                    header_edges[mod].add(header_owner[bname])
        for sinc in re.findall(r"^\s*#\s*include\s+<([^>]+)>", text, re.M):
            sys_includes[mod].add(sinc)

    nodes = sorted(inv["modules"].keys())
    color = {n: 0 for n in nodes}
    cycles: list[list[str]] = []

    def dfs(u: str, stack: list[str]) -> None:
        color[u] = 1
        stack.append(u)
        for v in sorted(edges.get(u, ())):
            if color[v] == 1:
                cycles.append(stack[stack.index(v) :] + [v])
            elif color[v] == 0:
                dfs(v, stack)
        stack.pop()
        color[u] = 2

    for node in nodes:
        if color[node] == 0:
            dfs(node, [])

    cmake_deps: dict[str, list[str]] = {}
    undeclared_deps: dict[str, list[str]] = {}
    for mod in nodes:
        cm = repo_root / mod / "CMakeLists.txt"
        if not cm.exists():
            continue
        txt = cm.read_text(encoding="utf-8")
        linked = set(re.findall(r"temsys::([a-z0-9_]+)", txt))
        for blk in re.findall(r"target_link_libraries\((.*?)\)", txt, re.S):
            for other in nodes:
                if other != mod and re.search(rf"\b{re.escape(other)}\b", blk):
                    linked.add(other)
        cmake_deps[mod] = sorted(linked)
        missing = sorted(edges.get(mod, set()) - linked)
        if missing:
            undeclared_deps[mod] = missing

    layer_violations: list[str] = []
    if edges.get("core"):
        layer_violations.append(f"core depends on: {sorted(edges['core'])}")
    for mod, deps in edges.items():
        if mod != "sim" and "sim" in deps:
            layer_violations.append(f"{mod} depends on sim")

    return {
        "nodes": nodes,
        "edges": {k: sorted(v) for k, v in sorted(edges.items())},
        "header_edges": {k: sorted(v) for k, v in sorted(header_edges.items())},
        "cycles": cycles,
        "is_dag": len(cycles) == 0,
        "layer_violations": layer_violations,
        "cmake_declared_deps": cmake_deps,
        "undeclared_cmake_deps": undeclared_deps,
        "system_includes_by_module": {k: sorted(v) for k, v in sorted(sys_includes.items())},
    }


def audit_symbols_and_footprint(
    build_dir_f32: Path,
    build_dir_f64: Path,
) -> dict[str, Any]:
    """Audit exported/undefined symbols, object section sizes, and `-fstack-usage` bounds."""
    def inspect_build(bdir: Path, is_double: bool, is_static: bool) -> dict[str, Any]:
        archives = sorted(bdir.rglob("*.a"))
        shared_libs = sorted(bdir.rglob("*.so"))
        obj_files = sorted(bdir.rglob("*.c.o"))
        su_files = sorted(bdir.rglob("*.su"))

        sym_report: dict[str, Any] = {}
        bad_prefix_syms: list[dict[str, str]] = []
        mutable_globals: list[dict[str, str]] = []
        heap_refs: list[dict[str, str]] = []
        double_libm_refs: list[dict[str, str]] = []
        os_io_refs: list[dict[str, str]] = []

        for lib in archives + shared_libs:
            name = lib.name
            is_sim = "sim" in name or "studio" in name
            nm_def = run_cmd(["nm", "--defined-only", "-P", str(lib)])["stdout"]
            nm_undef = run_cmd(["nm", "-u", "-P", str(lib)])["stdout"]

            exported: list[str] = []
            for line in nm_def.splitlines():
                parts = line.split()
                if len(parts) < 2 or parts[0].endswith(":"):
                    continue
                sym, stype = parts[0], parts[1]
                if sym.startswith((".", "_", "__")):
                    continue
                if stype in ("T", "D", "B", "R", "G", "S", "C", "W"):
                    exported.append(f"{stype}:{sym}")
                    if not sym.startswith(MODULE_PREFIXES):
                        bad_prefix_syms.append({"lib": name, "type": stype, "symbol": sym})
                if stype in ("D", "d", "B", "b", "C", "G", "g", "S", "s"):
                    mutable_globals.append({"lib": name, "type": stype, "symbol": sym})

            undef_syms: set[str] = set()
            for line in nm_undef.splitlines():
                parts = line.split()
                if not parts or parts[0].endswith(":"):
                    continue
                sym = parts[0].split("@")[0]
                undef_syms.add(sym)
                if is_static and sym in HEAP_FUNCS:
                    heap_refs.append({"lib": name, "symbol": sym})
                if (not is_double) and (not is_sim) and sym in DOUBLE_LIBM_FUNCS:
                    double_libm_refs.append({"lib": name, "symbol": sym})
                if (not is_sim) and sym in OS_IO_FUNCS:
                    os_io_refs.append({"lib": name, "symbol": sym})

            sym_report[name] = {
                "exported_count": len(exported),
                "exported_symbols": exported,
                "undefined_external": sorted(
                    s for s in undef_syms if not s.startswith(("_", "__", "."))
                ),
            }

        sizes: list[dict[str, Any]] = []
        for obj in obj_files:
            res = run_cmd(["size", "-B", str(obj)])["stdout"].splitlines()
            if len(res) >= 2:
                cols = res[1].split()
                if len(cols) >= 4:
                    text_b, data_b, bss_b = int(cols[0]), int(cols[1]), int(cols[2])
                    res_a = run_cmd(["size", "-A", str(obj)])["stdout"]
                    rodata_b = sum(
                        int(p[1])
                        for ln in res_a.splitlines()
                        if len(p := ln.split()) >= 2 and p[0].startswith(".rodata")
                    )
                    sizes.append({
                        "object": obj.name,
                        "text_plus_rodata": text_b,
                        "rodata": rodata_b,
                        "text_only": text_b - rodata_b,
                        "data": data_b,
                        "bss": bss_b,
                    })

        stack_entries: list[dict[str, Any]] = []
        dynamic_stack: list[dict[str, Any]] = []
        for su in su_files:
            for line in su.read_text(encoding="utf-8", errors="replace").splitlines():
                parts = line.strip().split("\t")
                if len(parts) >= 3:
                    loc_fn, byte_str, kind = parts[0], parts[1], parts[2]
                    nbytes = int(byte_str) if byte_str.isdigit() else -1
                    entry = {"location_func": loc_fn, "bytes": nbytes, "kind": kind}
                    stack_entries.append(entry)
                    if kind != "static":
                        dynamic_stack.append(entry)
        stack_entries.sort(key=lambda x: -x["bytes"])

        return {
            "symbol_report": sym_report,
            "bad_prefix_symbols": bad_prefix_syms,
            "mutable_globals": mutable_globals,
            "heap_references_in_static": heap_refs,
            "double_libm_in_float32": double_libm_refs,
            "os_io_in_lib": os_io_refs,
            "object_sizes": sorted(sizes, key=lambda x: -x["text_plus_rodata"]),
            "total_lib_text_rodata": sum(x["text_plus_rodata"] for x in sizes if not x["object"].startswith("sim_")),
            "total_lib_data": sum(x["data"] for x in sizes if not x["object"].startswith("sim_")),
            "total_lib_bss": sum(x["bss"] for x in sizes if not x["object"].startswith("sim_")),
            "stack_top_30": stack_entries[:30],
            "stack_over_512": [e for e in stack_entries if e["bytes"] > 512],
            "stack_over_2048": [e for e in stack_entries if e["bytes"] > 2048],
            "dynamic_or_bounded_stack": dynamic_stack,
            "total_su_functions": len(stack_entries),
        }

    return {
        "f32_static_Os": inspect_build(build_dir_f32, is_double=False, is_static=True),
        "f64_dynamic_Os": inspect_build(build_dir_f64, is_double=True, is_static=False),
    }


def audit_struct_padding(
    work_dir: Path,
    build_dir_f32: Path,
    build_dir_f64: Path,
) -> dict[str, Any]:
    """Query DWARF debug info via GDB `ptype /o` to measure struct sizes, padding, and storage overhead."""
    if not shutil.which("gdb"):
        return {"status": "SKIPPED", "reason": "gdb not found"}

    pdir = work_dir / "struct_padding"
    pdir.mkdir(parents=True, exist_ok=True)
    out: dict[str, Any] = {}

    for prof_name, bdir in [("f32_static", build_dir_f32), ("f64_dynamic", build_dir_f64)]:
        objs = sorted(bdir.rglob("*.c.o"))
        seen_types: dict[str, dict[str, Any]] = {}
        storage_comparisons: list[dict[str, Any]] = []

        for obj in objs:
            ires = run_cmd(["gdb", "-batch", "-ex", "info types", str(obj)])
            type_names: set[str] = set()
            for line in ires["stdout"].splitlines():
                line = line.strip()
                m_td = re.match(r"^(?:\d+:\s+)?typedef\s+.*\s+([a-z][a-z0-9_]*_t)\s*;$", line)
                if m_td and m_td.group(1).startswith(MODULE_PREFIXES):
                    type_names.add(m_td.group(1))
                m_st = re.match(r"^(?:\d+:\s+)?struct\s+([a-z][a-z0-9_]*_t)\s*;$", line)
                if m_st and m_st.group(1).startswith(MODULE_PREFIXES):
                    type_names.add(f"struct {m_st.group(1)}")

            to_query = sorted(t for t in type_names if t not in seen_types)
            if not to_query:
                continue

            gscript = pdir / f"gdb_{prof_name}_{obj.stem}.gdb"
            cmds = []
            for tname in to_query:
                cmds.append(f'printf "===TYPE:{tname}===\\n"')
                cmds.append(f"ptype /o {tname}")
            gscript.write_text("\n".join(cmds) + "\n", encoding="utf-8")
            gres = run_cmd(["gdb", "-batch", "-x", str(gscript), str(obj)])

            parts = re.split(r"===TYPE:([^=]+)===\n", gres["stdout"])
            for i in range(1, len(parts), 2):
                tname = parts[i].strip()
                blk = parts[i + 1]
                if "/* total size (bytes):" not in blk:
                    continue
                # Nested unions emit their own size banner before the enclosing struct total.
                tot_matches = re.findall(r"/\* total size \(bytes\):\s*(\d+)\s*\*/", blk)
                total_sz = int(tot_matches[-1]) if tot_matches else 0
                holes = [int(x) for x in re.findall(r"/\* XXX\s+(\d+)-byte (?:hole|padding)\s*\*/", blk)]
                pad_bytes = sum(holes)
                seen_types[tname] = {
                    "object": obj.name,
                    "type": tname,
                    "size_bytes": total_sz,
                    "padding_bytes": pad_bytes,
                    "padding_pct": round(100.0 * pad_bytes / total_sz, 2) if total_sz > 0 else 0.0,
                    "holes": holes,
                }

        for tname, info in sorted(seen_types.items()):
            if tname.endswith("_storage_t"):
                base = tname[: -len("_storage_t")]
                internal = f"struct {base}_t"
                if internal in seen_types:
                    int_sz = seen_types[internal]["size_bytes"]
                    stor_sz = info["size_bytes"]
                    overhead = stor_sz - int_sz
                    storage_comparisons.append({
                        "module_base": base,
                        "storage_type": tname,
                        "storage_size_bytes": stor_sz,
                        "internal_size_bytes": int_sz,
                        "overhead_bytes": overhead,
                        "overhead_pct": round(100.0 * overhead / stor_sz, 2) if stor_sz > 0 else 0.0,
                    })

        all_structs = sorted(seen_types.values(), key=lambda x: (-x["padding_bytes"], -x["size_bytes"]))
        out[prof_name] = {
            "ok": True,
            "struct_count": len(all_structs),
            "structs_with_padding": [s for s in all_structs if s["padding_bytes"] > 0],
            "storage_vs_internal": sorted(storage_comparisons, key=lambda x: -x["overhead_bytes"]),
            "all_structs": all_structs,
        }
    return out


def test_dce_isolation(repo_root: Path, work_dir: Path, build_dir_f32: Path) -> dict[str, Any]:
    """Verify `--gc-sections` eliminates unreferenced modules when linking against all archives."""
    ddir = work_dir / "dce_test"
    ddir.mkdir(parents=True, exist_ok=True)
    src = ddir / "dce_ema.c"
    exe = ddir / "dce_ema"
    src.write_text(
        '#include "flt_ema.h"\n'
        "int main(void) {\n"
        "    flt_ema_storage_t storage;\n"
        "    temsys_real_t buf[FLT_EMA_BUFFER_SIZE(1)];\n"
        "    flt_ema_config_t cfg = FLT_EMA_CONFIG_DEFAULT(1u, (temsys_real_t)0.2, buf);\n"
        "    flt_ema_handle_t ema = NULL;\n"
        "    if (flt_ema_init(&storage, &cfg, &ema) != TEMSYS_OK) return 1;\n"
        "    temsys_real_t y = (temsys_real_t)0;\n"
        "    if (flt_ema_process_scalar(ema, (temsys_real_t)1.0, &y) != TEMSYS_OK) return 2;\n"
        "    return (y > (temsys_real_t)0) ? 0 : 3;\n"
        "}\n",
        encoding="utf-8",
    )
    libs = sorted(str(p) for p in build_dir_f32.rglob("*.a") if "sim" not in p.name)
    inc_flags = [
        f"-I{repo_root / 'core' / 'include'}",
        f"-I{repo_root / 'flt_ema' / 'include'}",
    ]
    res = run_cmd([
        "gcc", "-std=c99", "-Os", "-ffunction-sections", "-fdata-sections",
        "-DTEMSYS_USE_DOUBLE=0", "-DTEMSYS_ENABLE_DYNAMIC_ALLOC=0",
        "-DTEMSYS_ENABLE_SAFETY_CHECKS=1", "-DTEMSYS_ENABLE_DIAGNOSTICS=1",
        *inc_flags, str(src), "-Wl,--start-group", *libs, "-Wl,--end-group",
        "-lm", "-Wl,--gc-sections", "-o", str(exe),
    ])
    if res["returncode"] != 0:
        return {"ok": False, "stderr": res["stderr"][:1000]}
    nm_out = run_cmd(["nm", "--defined-only", "-P", str(exe)])["stdout"]
    temsys_syms = [
        f"{p[1]}:{p[0]}"
        for line in nm_out.splitlines()
        if len(p := line.split()) >= 2 and p[0].startswith(MODULE_PREFIXES)
    ]
    unrelated = [s for s in temsys_syms if not s.split(":")[1].startswith(("flt_ema_", "temsys_"))]
    size_out = run_cmd(["size", "-B", str(exe)])["stdout"]
    run_res = run_cmd([str(exe)])
    return {
        "ok": True,
        "run_returncode": run_res["returncode"],
        "linked_temsys_symbols": sorted(temsys_syms),
        "unrelated_module_symbols": sorted(unrelated),
        "size_output": size_out.strip(),
    }


def test_freestanding_and_preprocessed_includes(repo_root: Path, inv: dict[str, Any]) -> dict[str, Any]:
    """Check preprocessed header dependencies in static mode and `-ffreestanding` compilation."""
    inc_dirs = sorted({str(repo_root / Path(h).parent) for h in inv["headers"]})
    inc_flags = [f"-I{d}" for d in inc_dirs]
    lib_sources = [s for s in inv["sources"] if not s.startswith("sim/")]
    stdlib_in_static: list[str] = []
    freestanding_failures: list[dict[str, str]] = []

    with tempfile.TemporaryDirectory() as td:
        for rel in lib_sources:
            src_path = repo_root / rel
            priv_inc = src_path.parent
            mres = run_cmd([
                "gcc", "-std=c99", "-M",
                "-DTEMSYS_USE_DOUBLE=0", "-DTEMSYS_ENABLE_DYNAMIC_ALLOC=0",
                "-DTEMSYS_ENABLE_SAFETY_CHECKS=1", "-DTEMSYS_ENABLE_DIAGNOSTICS=1",
                f"-I{priv_inc}", *inc_flags, str(src_path),
            ])
            if "stdlib.h" in mres["stdout"]:
                stdlib_in_static.append(rel)

            obj = Path(td) / (Path(rel).stem + ".o")
            fres = run_cmd([
                "gcc", "-std=c99", "-ffreestanding", "-Os", "-Wall", "-Wextra",
                "-DTEMSYS_USE_DOUBLE=0", "-DTEMSYS_ENABLE_DYNAMIC_ALLOC=0",
                "-DTEMSYS_ENABLE_SAFETY_CHECKS=1", "-DTEMSYS_ENABLE_DIAGNOSTICS=1",
                f"-I{priv_inc}", *inc_flags, "-c", str(src_path), "-o", str(obj),
            ])
            if fres["returncode"] != 0:
                freestanding_failures.append({"source": rel, "stderr": fres["stderr"][:400]})

    return {
        "lib_sources_checked": len(lib_sources),
        "stdlib_included_in_static_mode": stdlib_in_static,
        "freestanding_failures": freestanding_failures,
    }


def audit_storage_contracts(repo_root: Path) -> dict[str, Any]:
    """Verify static assertions on `*_storage_t` check `bytes[]` payload size and flag byte-array casts."""
    broken_asserts: list[dict[str, str]] = []
    valid_asserts: list[dict[str, str]] = []
    byte_casts: list[dict[str, str]] = []

    for path in sorted(repo_root.glob("*/src/*")):
        if path.suffix not in (".c", ".h") or path.parts[0].startswith(("build", "audit")):
            continue
        rel = path.relative_to(repo_root).as_posix()
        txt = path.read_text(encoding="utf-8")
        for idx, line in enumerate(txt.splitlines(), 1):
            if "storage->bytes" in line and "(void *)" in line:
                byte_casts.append({"location": f"{rel}:{idx}", "code": line.strip()})
            if "TEMSYS_STATIC_ASSERT" in line and "_storage_t" in line:
                if "->bytes" in line:
                    valid_asserts.append({"location": f"{rel}:{idx}", "code": line.strip()})
                else:
                    broken_asserts.append({"location": f"{rel}:{idx}", "code": line.strip()})

    return {
        "storage_bytes_casts": byte_casts,
        "valid_payload_asserts": valid_asserts,
        "outer_struct_asserts_bug": broken_asserts,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Run Stage 0 static verification")
    parser.add_argument("--repo-root", type=Path, required=True)
    parser.add_argument("--work-dir", type=Path, required=True)
    parser.add_argument("--out-json", type=Path, required=True)
    args = parser.parse_args()

    repo_root = args.repo_root.resolve()
    work_dir = args.work_dir.resolve()
    work_dir.mkdir(parents=True, exist_ok=True)
    matrix_path = repo_root / "audit" / "manifest" / "matrix.json"

    report: dict[str, Any] = {}
    print("[S0] 1/9 Baseline and inventory...", flush=True)
    report["baseline"] = check_baseline(repo_root)
    report["inventory"] = discover_modules(repo_root)

    print("[S0] 2/9 Doxygen check...", flush=True)
    report["doxygen"] = check_doxygen(repo_root, work_dir)

    print("[S0] 3/9 Build matrix (14 configurations)...", flush=True)
    report["build_matrix"] = run_build_matrix(repo_root, work_dir, matrix_path)

    print("[S0] 4/9 Single-module isolated builds (21 configurations)...", flush=True)
    report["isolated_modules"] = run_isolated_module_builds(
        repo_root, work_dir, report["inventory"]["cmake_module_options"]
    )

    print("[S0] 5/9 Header self-containment (32 headers x 4 profiles)...", flush=True)
    report["header_self_containment"] = check_header_self_containment(
        repo_root, work_dir, report["inventory"]["headers"]
    )

    print("[S0] 6/9 Dependency DAG, symbols, footprint, and struct layout...", flush=True)
    report["dependency_dag"] = analyze_dependency_dag(repo_root, report["inventory"])
    b_f32 = Path(report["build_matrix"]["M13_mcu_footprint_Os_stack_usage"]["build_dir"])
    b_f64 = Path(report["build_matrix"]["M14_mcu_footprint_f64_Os_stack_usage"]["build_dir"])
    report["symbols_and_footprint"] = audit_symbols_and_footprint(b_f32, b_f64)
    report["struct_padding"] = audit_struct_padding(work_dir, b_f32, b_f64)

    print("[S0] 7/9 Dead-code elimination (--gc-sections)...", flush=True)
    report["dce_isolation"] = test_dce_isolation(repo_root, work_dir, b_f32)

    print("[S0] 8/9 Freestanding compilation and preprocessed includes...", flush=True)
    report["freestanding_mcu"] = test_freestanding_and_preprocessed_includes(
        repo_root, report["inventory"]
    )

    print("[S0] 9/9 Storage static assertion and aliasing contracts...", flush=True)
    report["storage_contracts"] = audit_storage_contracts(repo_root)

    args.out_json.parent.mkdir(parents=True, exist_ok=True)
    args.out_json.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"[S0] Complete. JSON written to {args.out_json}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
