# Documentation Standards

## API Reference

* Document function signatures, units, ranges, and return values in public `.h` files for Doxygen.
* Link to header files or generated Doxygen docs from Markdown guides instead of repeating full prototypes.
* Focus each Markdown file on a single topic and audience.

## Formatting

* Write repository documentation in English with Title Case headings and clear, direct prose.
* Use the unit symbols and compound notation from [Units and Conventions](../user/units.md) in plain text inside Markdown tables and in square brackets inside C header comments (`[meas]`, `[ctrl/meas]`, `[sig/s²]`).
* Reserve the `Unit` column for physical units, signal-dependent symbols, counts, or `dimensionless`. Use `—` for non-physical configuration fields such as enums or nested structs.
* Use standard Markdown math blocks for equations in guides.

## Suggested Module README Sections

Omit any section that does not apply to a given module.

1. Summary
2. Mathematical Model
3. Storage
4. Parameters
5. Constraints
6. Core Functions
7. Minimal Example
