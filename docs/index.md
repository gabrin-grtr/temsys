# Documentation Index

Navigation map organized by reader role.

## Consumers

Read these guides to integrate and operate Temsys as a black-box library:

* [Installation](user/installation.md)
* [Build Options](user/build-options.md)
* [Memory Model](user/memory-model.md)
* [Error Handling](user/error-handling.md)
* [Safety](user/safety.md)
* [Operating Modes](user/operating-modes.md)
* [Selection Guide](user/selection-guide.md)
* [Composition Patterns](user/composition.md)
* [Simulation](user/simulation.md)
* [Limitations](user/limitations.md)

## Maintainers

Read these guides to understand internals, extend modules, and publish releases:

* [Architecture](dev/architecture.md)
* [ABI Bridge](dev/abi-bridge.md)
* [Numerical Methods](dev/numerical-methods.md)
* [Naming and Layout](dev/naming-and-layout.md)
* [Coding Standards](dev/coding-standards.md)
* [Documentation Standards](dev/documentation-standards.md)
* [Building](dev/building.md)
* [Testing](dev/testing.md)
* [Release Process](dev/release-process.md)

## API Reference

Public C signatures, types, units, and macro contracts are documented in the module headers and generated with Doxygen using `Doxyfile`:

```bash
doxygen Doxyfile
```

Generated HTML output is written to `build/doxygen/html/index.html`.

## Agents

* Maintenance agents: [AGENTS.md](../AGENTS.md)
* Consumer agents: [llms.txt](../llms.txt)
