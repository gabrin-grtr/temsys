# Release Process

Temsys follows Semantic Versioning (`MAJOR.MINOR.PATCH`).

## Workflow

```mermaid
flowchart LR
    Feat[feat/* branch] --> Verify[Run verification builds]
    Verify --> Merge[Merge --no-ff into main]
    Merge --> Tag[Annotated tag vX.Y.Z]
    Tag --> Push[Push main and tag]
    Push --> Release[GitHub Release]
```

## Checklist

1. Synchronize version numbers across `core/include/temsys_config.h`, `CMakeLists.txt`, `Doxyfile`, and every `idf_component.yml`.
2. Add the release entry to `CHANGELOG.md`.
3. Run the verification builds listed in [Testing](testing.md) and confirm zero warnings and passing tests.
4. Merge the feature branch into `main` using `--no-ff`.
5. Create an annotated tag `vX.Y.Z` and push `main` and the tag.
6. Publish the GitHub release using plain Markdown, as GitHub does not render LaTeX in release notes.
