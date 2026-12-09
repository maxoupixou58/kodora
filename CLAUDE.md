# CLAUDE.md — Kodora

Guidance for Claude (and any contributor) working on this repository.
Full context: [VISION.md](VISION.md) and [ROADMAP.md](ROADMAP.md).

## What Kodora is

An open-source, simpler alternative to ROS 2: from a fresh laptop to a moving
robot in five minutes, Windows first. Rust core, CLI and simulator; users
write Python (later also visual blocks). Zenoh transport. ROS 2
interoperability instead of reimplementing its ecosystem. License Apache-2.0.

Primary users right now: students. Every change is judged against one
question: **does it keep the first five minutes simple?**

## Architecture

> To be completed after the MVP plan (step 4) is validated.

Planned building blocks:

- `kodora-core` (Rust): nodes, pub/sub, message serialization, transport
  (Zenoh behind an internal interface).
- `kodora-cli` (Rust): the `kodora` command, alias `kd` (`new`, `run`,
  `doctor`, …).
- `kodora-py` (Rust + PyO3): the `kodora` Python package.
- Later: `kodora-sim` (Rust, 2D), web UI, ROS 2 interop.

## Commands

```bash
cargo fmt --all                                    # format Rust
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace --exclude kodora-py         # Rust tests (kodora-py is tested via pytest)
uv sync                                            # build the Rust extension + install the package in .venv
uv run pytest                                      # Python tests
uv run ruff check . && uv run ruff format --check .
uv run kd --help                                   # try the CLI
```

`uv sync` rebuilds the extension automatically when Rust files change
(`[tool.uv] cache-keys` in `pyproject.toml`). CI runs all of the above on
Windows and Linux (`.github/workflows/ci.yml`).

## Working rules

1. **One feature = tests + one commit.** No feature is done without tests.
   Commit messages follow Conventional Commits (`feat:`, `fix:`, `docs:`,
   `test:`, `refactor:`, `ci:`, `chore:`).
2. **CI must stay green on Windows and Linux.** Never assume a Unix
   environment: use `std::path`/`pathlib`, no shell-specific scripts in the
   core, no hard-coded `/` separators.
3. **Stay within the current milestone** of ROADMAP.md. Ideas for later go to
   the roadmap or an issue, not into the code.
4. **Errors are part of the product.** Every user-facing error says what
   happened, why, and how to fix it.
5. **No new dependency without a reason** stated in the commit message.
6. **The maintainer is learning Rust.** When writing or changing Rust code,
   prefer clear, idiomatic code over clever code, and explain non-obvious
   Rust (ownership, lifetimes, traits, async) in the conversation.
7. **Language**: code, comments, docs, commits and issues in English.
   Conversations with the maintainer in French.

## Code conventions

### Rust

- Edition 2024, stable toolchain.
- `cargo fmt` and `cargo clippy -D warnings` clean.
- Libraries: no `unwrap()`/`expect()` outside tests; errors with `thiserror`,
  `anyhow` only in the CLI binary.
- Public items have doc comments; examples in docs are tested (doctests).
- Unit tests next to the code (`#[cfg(test)]`), integration tests in
  `tests/`.

### Python

- Python 3.11+.
- Type hints on all public functions; `ruff` for lint and format; `pytest`
  for tests.
- The Python API must feel native: dataclasses, decorators, snake_case, no
  leaked Rust concepts.

## Out of scope (do not build)

Hard real-time, safety certification, microcontrollers, reimplementing
Nav2/MoveIt, our own 3D simulator, our own transport protocol. See
VISION.md §7.
