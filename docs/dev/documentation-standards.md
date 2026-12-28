# Documentation Standards

## Single Source of Truth

* Document exact function signatures, parameter units, domains, and return values inside public `.h` files for Doxygen.
* Do not duplicate full function signatures in Markdown files.
* Keep each Markdown file focused on one audience and one topic.

## Style Rules

* Use English with Title Case headings, the Oxford comma, and plain direct verbs.
* Place periods and commas inside quotation marks.
* Keep prose free of decorative banners, version echoes inside source comments, speculative guarantees, and filler adjectives.
* Avoid stacking multiple parenthetical clauses, semicolons, or slashes in one comment or bullet; use separate sentences or tables instead.
* Specify whether `*_BUFFER_SIZE` macros return element counts or byte counts.
* Keep equations compatible with GitHub-flavored Markdown: avoid `\operatorname`, unescaped underscores, raw pipes, and `\,` thin spaces inside math blocks.
* Never use LaTeX syntax in GitHub release notes.

## Module README Order

Every module `README.md` uses the following decoupled sections in order:

1. Summary
2. Mathematical Model (when applicable)
3. Storage
4. Parameters
5. Constraints
6. Core Functions
7. Minimal Example
