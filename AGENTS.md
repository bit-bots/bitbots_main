# Agent Instructions

## Workspace Overview

This repository contains the Hamburg Bit-Bots software stack for RoboCup
humanoid soccer robots. It contains packages for behavior, motion, navigation,
perception, world modeling, simulation, robot support, shared messages, and
operational tooling. Packages are grouped by capability under `src/`; reusable
or externally maintained projects are imported under `src/lib`.

The stack runs on `bitbots_core`, the team's own runtime (zenoh transport,
protobuf messages, tokio, Python bindings), which replaced ROS 2. It is
implemented in Rust and Python. Rust crates are members of the Cargo workspace in
the repository root, Python packages are used directly from the source tree.
Pixi provides the reproducible development environment. Common foundational
technologies include:

- `bitbots_core`: nodes, topics, services, actions, parameters, tf, clock
  (simulation time), launch, recording, introspection, and the `bb` CLI.
- Protobuf interfaces in `src/bitbots_msgs/proto` (prost in Rust, pyo3 classes
  in Python).
- nalgebra, rayon, and tokio for Rust nodes; numpy and ONNX Runtime in Python.
- Python with pytest, mypy, and Ruff.
- The Dynamic Stack Decider for behavior and state-machine-like control.
- MuJoCo for simulation, viser for the 3D visualization, and `bb-web` for web
  based introspection.
- pre-commit with Ruff and cargo fmt for repository-wide quality checks
  (available through Pixi).

Packages that are not ported from ROS 2 yet are not part of this branch. They
are available at the tag `ros2-migration-basis` (see `docs/migration.md`).

Do not assume every package uses every technology. Inspect the affected
package's manifests and nearby code before choosing tools or patterns.

## Working Principles

- Read the affected package and its surrounding code before editing.
  Prefer established package patterns, helper APIs, and naming conventions.
- Keep changes scoped to the requested behavior.
  Do not perform unrelated refactors or reformat unrelated files.
- Preserve existing user changes in a dirty worktree.
  Never discard or overwrite changes that are unrelated to the task.
- Inspect `Cargo.toml`, `pyproject.toml`, or `package.toml` as applicable before
  changing a package's build, dependencies, or entry points.
- Update documentation, configuration examples, and tests when changing public
  behavior, parameters, interfaces, or developer workflows.
- When working on code comments or documentation, do not write down concrete values,
  as they might change later, thus making the documentation outdated.
  Instead, describe the expected behavior or refer to the relevant code sections.
- Use quaternion helper functions instead of manual math operations.

## Development Environment

This workspace is managed by Pixi. Run development commands through the
repository's Pixi environments; do not invoke `cargo`, `maturin`, the `bb` tools,
or formatters directly from the host shell.

- Use the `default` environment for normal development.
  It contains the `core` and `format` features.
- Use the `format` environment only for formatting-only work.
- Use the `robot` environment only when robot-specific dependencies are needed.
- Prefer `pixi run -e <environment> <command>` over `pixi shell`.
  A persistent shell can become stale after environment changes.
- Use `pixi task list` to inspect available repository tasks.
- The Pixi activation (`scripts/core.plugin.sh`) puts the Python packages of the
  workspace (including the bindings of `bitbots_core`) on `PYTHONPATH`; launched nodes inherit it.

Common commands:

- Build all crates and the Python bindings with `pixi run -e default build`.
- Build a single crate with `pixi run -e default build <crate>`.
- Run all Rust and Python tests with `pixi run -e default test`.
- Run the tests of one crate with `pixi run -e default cargo test -p <crate>` and
  of one Python package with `pixi run -e default python -m pytest <path>`.
- Run formatting and linting with `pixi run -e default format`.
  Review the resulting diff because this task may modify files.
- Run one-off tools with `pixi run -e default <command>`.
- Start the zenoh router needed for discovery between processes with
  `pixi run -e default router`.
- Clean all build artifacts (including `target/`) with `pixi run -e default clean`
  and one crate with `pixi run -e default clean <crate>`.
- Use `pixi clean` only to reset Pixi's local environment data.
  This requires downloading dependencies and rebuilding afterward.

The Pixi environments provide the pinned toolchains, dependencies, activation
variables, and workspace setup used by CI. Direct host commands may use
incompatible installations or incomplete environment state.

## Core Stack

Read `src/bitbots_core/README.md` before writing or porting nodes, and
`docs/migration.md` before porting a package from ROS 2.

- Interfaces are the `.proto` files in `src/bitbots_msgs/proto`. Regenerate the
  Python message modules and stubs with `pixi run -e default msgs` after changing
  them, and rebuild the affected crates and the Python bindings.
- Node logic must use the node clock. Raw OS time is forbidden by `clippy.toml`.
- Parameters are declared statically (`#[derive(Params)]` in Rust, dataclasses
  with `param()` in Python).
- Launch files are `launch/*.launch.yaml` (`bb launch <package> <file>`).
- To port a package, read its original at the tag `ros2-migration-basis`, keep
  its algorithms and behavior, and only replace the ROS 2 interfaces.

## Dependencies

- Search the configured channels first with `pixi search <package>`.
- Determine to which section a dependency belongs to in `pixi.toml`.
- Before adding or moving a dependency, propose the suitable feature and
  environment to the user, explain why, and ask for confirmation. Do not edit
  dependency declarations or regenerate the lockfile until the user confirms.
- Prefer Conda dependencies over PyPI dependencies when a suitable package is
  available on the configured channels.
- Keep version constraints consistent with neighboring entries and explain any
  new pin or upper bound in a comment when it is not self-evident.

## Packages

- Follow the package's existing Rust or Python structure rather than creating a
  new layout.
- Packages are found by their manifest: `Cargo.toml` (Rust crate, also listed as a
  workspace member in the root `Cargo.toml`), `pyproject.toml` (Python package
  with a module of the same name), or `package.toml` (no code, e.g. robot
  descriptions, animations, configuration, launch files).
- Keep manifests, workspace membership, and runtime imports in sync when adding
  or removing dependencies.
- When changing a protobuf interface, identify and rebuild the consumers. Update
  mocks, tests, and documentation that depend on the interface.
- Reuse existing launch patterns and substitutions. Keep launch argument,
  parameter, topic, and namespace names consistent across launch files, config
  files, and parameter declarations.
- When editing or creating launch files, consider whether simulation time
  (`BB_USE_SIM_TIME`, usually from a `sim` argument) has to be passed through.
  Most packages should support simulation time.

## Configuration

- Treat template and default configuration files as the canonical examples.
  Update them together when they describe the same parameter set.
- Preserve robot-specific configuration overrides unless the requested change
  explicitly applies to those robots.
- Do not silently change calibration, joint limits, hardware addresses, network
  settings, or safety thresholds.
- Validate renamed or added parameters against their declarations and all launch
  files that load them.

## Generated Files

- Do not manually edit files marked as generated or files produced in `target/`
  (e.g. the Python message modules and stubs generated by `pixi run msgs`).
- Locate and edit the source schema, parameter definition, model, or generator,
  then regenerate output through the repository's normal tooling.
- Treat lockfiles as generated artifacts, but commit their updates when an
  approved dependency change requires them.
- Before editing large vendored, minified, protocol-generated, or model files,
  verify that they are intended source files and not generator output.

## Testing and Validation

- Start with the narrowest relevant package build and test commands. Broaden
  validation when changing shared libraries, interfaces, launch behavior, or
  cross-package contracts.
- Add or update focused tests for bug fixes and behavioral changes.
- Run formatting after code changes and inspect all formatter modifications.
- Report commands that could not be run and the concrete reason.
- Identify tests that require a robot, simulator, GPU, camera, audio device,
  network access, or other unavailable hardware. Do not claim these tests passed
  based only on unit-test results.

## Hardware and Deployment Safety

- Do not deploy, start robot processes, enable motors, command motion, play
  animations, or change hardware state without explicit user approval.
- Do not modify calibration or robot-specific hardware configuration without
  explicit confirmation of the target robot and intended values.
- Prefer simulation or offline validation when it covers the requested behavior.
- Call out commands that can move hardware or affect devices before running
  them, even when the command is wrapped in Pixi.

## Repository Boundaries

- Directories under `src/lib` with a `.gitrepo` file are imported using
  git-subrepo. Treat them as separately maintained upstream projects.
- Avoid modifying imported libraries for a repository-local workaround unless
  the task explicitly requires an upstream library change.
- When an imported library must change, keep the change focused, run that
  library's own tests where available, and note that the corresponding upstream
  repository may need the same change.
- Do not commit build output, logs, caches, downloaded models, or local IDE state
  unless the repository intentionally tracks that artifact.

## Git Conventions

- Make changes on a branch and open a pull request against `main`.
- Prefix branch names with `feature/`, `fix/`, or `refactor/` when applicable.
- Write commit subjects as `<type>: <description>`, using a concise type such as
  `feat`, `fix`, `refactor`, `docs`, `test`, or `chore`.
- Explain why a non-obvious change is needed in the commit body or pull request
  description.
- Keep commits focused and do not include unrelated formatter or generated-file
  churn.

## Dynamic Stack Decider

Several robot behaviors use the Dynamic Stack Decider (DSD). Read
`src/lib/dynamic_stack_decider/README.md` before changing DSD behavior or syntax.

- DSD behavior files form a tree: decisions use `$Decision`, actions use
  `@Action`, and `-->` marks the behavior entry point.
- Implement decisions and actions as Python classes in the package's `*_dsd`
  directory, following nearby elements and their shared blackboard APIs.
- Keep decision result strings consistent with branches in the corresponding
  `.dsd` file. Decision results conventionally use uppercase names.
- Validate DSD changes with the package's parsing test, such as
  `test_dsd_valid.py`, e.g.
  `pixi run -e default python -m pytest src/bitbots_motion/bitbots_hcm/test`.
