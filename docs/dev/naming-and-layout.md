# Naming and Layout

All modules follow the prefix registry and consistent naming rules below.

## Prefix Registry

| Prefix | Base Term | Shared Role |
| :--- | :--- | :--- |
| `sig` | signal | Stateless helpers, statistics, voting, event detection, and block spectral analysis |
| `flt` | filter | Causal sample-by-sample filtering |
| `obs` | observer | State observers with explicit predict and update steps |
| `att` | attitude | 3D orientation estimators using `att_quat_t` and `att_euler_t` |
| `ctrl` | control | Controllers, compensators, and setpoint profile generators |
| `sim` | simulation | Host simulation, metrics, identification, and ABI bridge |

Prefixes are lowercase, three to four letters, and based on standard engineering abbreviations. Update this table when introducing a new prefix.

## Directory Layout

Each algorithm module (`sig_*`, `flt_*`, `obs_*`, `att_*`, and `ctrl_*`) contains:

* `CMakeLists.txt` supporting both standalone CMake and ESP-IDF
* `idf_component.yml` synchronized with the repository version
* `include/<module>.h`
* `src/<module>.c`
* `test/test_host/` with `CMakeLists.txt` and `test_<module>_host.c`
* `README.md`

The host-only `sim/` directory omits `idf_component.yml`, groups multiple `sim_*.h` and `sim_*.c` components, and keeps its tests in `sim/test/`.

## Symbol Symmetry

* Public functions: `<prefix>_<module>_<action>()`
* Public types: `<prefix>_<module>_<name>_t`
* Public macros: `<PREFIX>_<MODULE>_<NAME>`
