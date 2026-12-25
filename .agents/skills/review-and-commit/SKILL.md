---
name: review-and-commit
description: Workflow: Review changes against all 16 rules, verify tests, update context, and create milestone Git commit.
---

# Workflow Skill: /review-and-commit

> **Invocation:** Invoke directly in Antigravity via `/review-and-commit` (Antigravity implements reusable workflows as Skills under `.agents/skills/<name>/SKILL.md`).

## Steps
1. Verify `git status`, `git diff`, and `git remote -v`.
2. Ensure no secrets or build artifacts are staged.
3. Commit with English Conventional Commit message and push to `thuytran05/Multi-Robot-System` when authorized.

## Completion Gate
- [ ] All commands executed with captured output (no assumptions).
- [ ] Relevant `.agents/context/` files updated if state changed.
