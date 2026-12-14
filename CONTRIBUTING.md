# Contributing to srf-engine

Thank you for helping out! srf-engine is the core library of the srf framework (`srf_engine::srf_engine`). It is part of the srf family of repositories
(a ROS 2–style C++20 robotics framework that needs no ROS) published by the
[dooboostore-robotics](https://github.com/dooboostore-robotics) organization.

The srf repositories are developed together in
[srf-examples](https://github.com/dooboostore-robotics/srf-examples), where each one is a git submodule under `libs/`.
You can work in this repository on its own, or inside that workspace:

```bash
git clone --recurse-submodules https://github.com/dooboostore-robotics/srf-examples.git
cd srf-examples/libs/srf-engine
```

Please read and follow our [Code of Conduct](CODE_OF_CONDUCT.md).

## Getting the code

srf-engine has no srf dependencies of its own.

```bash
git clone https://github.com/dooboostore-robotics/srf-engine.git
cd srf-engine
```

## Building and running the tests

Requirements: CMake ≥ 3.25, a C++20 compiler (GCC 12+ / Clang 15+), Ninja (optional), zlib.

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build
ctest --test-dir build --output-on-failure
```

The unit tests are `srf_engine_tests` (`tests/`). To check for data races or memory errors, configure a separate build
directory with `-DSRF_SANITIZE=thread` (or `address`, `undefined`). Benchmarks (`srf_perf`) are
built by default when srf-engine is the top-level project; turn them off with `-DSRF_BUILD_BENCH=OFF`. If you change
something on a hot path (topics, executor, peer network), include `srf_perf` numbers before and after in the PR — see
[`benchmarks/README.md`](benchmarks/README.md).

Other srf repositories (srf, srf-nav, srf-manipulation, srf-viz, srf-simulator, the drivers) build against this one, so a change to a public
header can break them: build the repos that use what you changed before opening the PR.

Tests use srf-engine's small test framework (`tests/test_framework.hpp` in srf-engine): write a test with
`SRF_TEST(name) { ... }` and check with `CHECK(...)`, `CHECK_EQ(...)`, `CHECK_NEAR(...)` and friends. Tests are
registered with CTest, so `ctest --test-dir build` runs them all.

## Coding style

- C++20. Builds must stay free of warnings with `-Wall -Wextra -Wpedantic`.
- Formatting follows [`.clang-format`](.clang-format) (Google-based, 2-space indent, 120 columns). Format only the
  lines you change — for example with `git clang-format` — and do not reformat whole files in a feature PR.
- [`.editorconfig`](.editorconfig) sets UTF-8, LF line endings and indentation for editors that support it.
- Write comments, documentation, commit messages and PR descriptions in English.
- Keep it simple: prefer the C++ standard library, and do not add a new dependency without discussing it in an
  issue first.

## Commits and pull requests

- Keep pull requests small and focused: one change per PR. Open an issue first for larger changes, so the design
  can be agreed before the code is written.
- Add or update tests for every logic change, and make sure the build and all tests pass locally.
- Update the documentation ([`docs/`](docs/)) and [`CHANGELOG.md`](CHANGELOG.md) (under `[Unreleased]`) in the
  same PR when behavior, options or public API change.
- Write commit subjects in the imperative mood, about 72 characters at most. A `type(scope):` prefix such as
  `feat(net):` or `fix(tf):` is common in this project's history.
- If a change also needs changes in other srf repositories, link the related PRs to each other.
- Fill in the pull request template: what changed, how you tested it, and the checklist.

## Reporting bugs and requesting features

Use [GitHub issues](https://github.com/dooboostore-robotics/srf-engine/issues/new/choose). For a bug, include the steps to
reproduce, what you expected and what happened, your OS, compiler and CMake versions, the commit you built, and the
relevant log output. Search the existing issues first.

Please do **not** report security vulnerabilities in public issues — see [SECURITY.md](SECURITY.md).

## Documentation

[`docs/`](docs/) — core concepts ([`docs/README.md`](docs/README.md)), built-in nodes ([`docs/nodes/`](docs/nodes/)), control, peer networking and benchmarks.

## License

By contributing, you agree that your contributions are licensed under the [MIT License](LICENSE) of this repository.
