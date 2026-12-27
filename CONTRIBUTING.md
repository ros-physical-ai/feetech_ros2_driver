# Contributing to feetech_ros2_driver

This guide exists to save everyone's time.

## The One Rule

**You must understand your code.** If you cannot explain what your changes do, why they are needed, and how they affect the driver without an AI tool, your PR will be closed.

Using AI to help write code is fine. Submitting AI-generated slop without understanding or testing it is not.

## AI Usage Policy

- **Disclose AI usage.** State which tool you used (e.g. Claude Code, Cursor, Codex) and the extent of its involvement in the PR description.
- **Human-in-the-loop is mandatory.** Every line of code and text you submit must be reviewed, understood, and edited by you.
- **Write in your own voice.** Keep issues and PR descriptions short and concrete. If it does not fit on one screen, it is probably too long. Do not paste unedited LLM essays.
- **No drive-by AI PRs.** Low-effort, speculative, or untested AI PRs will be closed without review. Repeat offenders will be blocked.

## Before Opening an Issue

- Search existing issues and PRs first.
- Use one of the issue templates.
- Keep it short, concrete, and reproducible. Include your ROS 2 distro and servo model.

## Before Opening a Pull Request

- **Open an issue first** for new features, new servo models, protocol changes, or refactors, and wait for alignment before writing large changes. Small, obvious bug fixes can go straight to a PR.
- **Test on real hardware** whenever changing serial protocol, servo registers, EEPROM writes, or `ros2_control` behavior. Clearly state the servo model, ROS 2 distro, and what you observed. If a change is compile-only, say so explicitly.
- **Keep PRs focused.** One fix or feature per PR. Do not mix unrelated cleanups or refactors.
- **Match CI checks** (see [Developers Guide](doc/developer.md)):
  - Run formatting checks: `pre-commit run --all-files` (or `pixi run -e lint lint`).
  - Build cleanly with warnings as errors: `-DWARNINGS_AS_ERRORS=ON` on supported ROS 2 distros (Humble, Jazzy).
- **Do not edit `CHANGELOG.rst`.** Maintainers update the changelog on release.
