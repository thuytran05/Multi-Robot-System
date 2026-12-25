---
name: run-benchmark
description: Workflow: Execute reproducible multi-robot performance and traffic benchmarks across profiles and record metrics.
---

# Workflow Skill: /run-benchmark

> **Invocation:** Invoke directly in Antigravity via `/run-benchmark` (Antigravity implements reusable workflows as Skills under `.agents/skills/<name>/SKILL.md`).

## Steps
1. Confirm acceptance criteria in `docs/TEST_REPORT.md`.
2. Run `scripts/run_benchmark.py` with fixed `TASK_SEED` across `dev_1`, `standard_5`, `scale_10`, `stress_20`.
3. Store raw + summary JSON/Markdown results with commit SHA and separate Gazebo vs lightweight results.

## Completion Gate
- [ ] All commands executed with captured output (no assumptions).
- [ ] Relevant `.agents/context/` files updated if state changed.
