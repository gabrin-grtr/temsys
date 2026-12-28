# Naming and Layout

All modules follow a closed prefix registry and uniform symbol symmetry.

## Prefix Registry

| Prefix | Base Term | Shared Role |
| :--- | :--- | :--- |
| `sig` | signal | Stateless helpers, statistics, voting, event detection, and block spectral analysis |
| `flt` | filter | Causal sample-by-sample filtering |
| `obs` | observer | State observers with explicit predict and update steps |
| `att` | attitude | 3D orientation estimators using `att_quat_t` and `att_euler_t` |
| `ctrl` | control | Controllers, compensators, and setpoint profile generators |
| `sim` | simulation | Host simulation, metrics, identification, and ABI bridge |

Prefixes are lowercase, three to four letters, and chosen from established engineering abbreviations without ambiguous consonant dropping. New prefixes require approval before adding modules.

## Directory Layout

Each module contains:

* `CMakeLists.txt` supporting both standalone CMake and ESP-IDF
* `idf_component.yml` synchronized with the repository version
* `include/<module>.h`
* `src/<module>.c`
* `test/test_host/` with `CMakeLists.txt` and `test_<module>_host.c`
* `README.md`

## Symbol Symmetry

* Public functions: `<prefix>_<module>_<action>()`
* Public types: `<prefix>_<module>_<name>_t`
* Public macros: `<PREFIX>_<MODULE>_<NAME>`
