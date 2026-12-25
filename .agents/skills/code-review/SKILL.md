---
name: code-review
description: Perform structured engineering review of ROS 2, Python, TypeScript, Docker, and configuration changes before milestone commits.
---

# Skill: code-review

## Scope
Correctness, safety, namespace/TF isolation, dependency pinning, code quality, and rule compliance.

## Procedure
1. Inspect `git diff` and `git status` for unintended files, secrets, or hard-coded values.
2. Check compliance against all 16 rules in `.agents/rules/`.
3. Verify unit/integration tests pass after the final edit.
4. Confirm context docs (`PROGRESS.md`, `DECISIONS.md`, `TEST_STATUS.md`) are updated.

## Output Standards
- Clean review checklist before commit

## Verification Checklist
- [ ] No secrets or build artifacts staged
- [ ] All 16 rules respected
- [ ] Tests re-run after last change
