---
name: qa-testing
description: Design and execute automated unit, integration, multi-robot, traffic, battery, API, E2E, and regression tests.
---

# Skill: qa-testing

## Scope
`tests/`, `scripts/validate_tf.py`, `scripts/run_benchmark.py`, and all 15 mandatory test scenarios.

## Procedure
1. Define acceptance criteria before executing any test run.
2. Execute automated tests inside the isolated Docker environment.
3. Capture real logs, seeds, commit SHA, and measured KPIs.
4. Record honest PASS/PARTIAL/FAIL/BLOCKED status in `.agents/context/TEST_STATUS.md` and `docs/TEST_REPORT.md`.

## Output Standards
- Passing automated test suite
- Evidence-backed `docs/TEST_REPORT.md`

## Verification Checklist
- [ ] All 15 mandatory scenarios executed
- [ ] Zero fabricated logs
- [ ] Regression suite clean
