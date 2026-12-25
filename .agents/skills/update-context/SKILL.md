---
name: update-context
description: Workflow: Synchronize all persistent project context files after completing a milestone or decision.
---

# Workflow Skill: /update-context

> **Invocation:** Invoke directly in Antigravity via `/update-context` (Antigravity implements reusable workflows as Skills under `.agents/skills/<name>/SKILL.md`).

## Steps
1. Update `PROGRESS.md`, `TEST_STATUS.md`, `DECISIONS.md`, `KNOWN_ISSUES.md`, and `HANDOVER.md` with factual evidence and commit SHA.

## Completion Gate
- [ ] All commands executed with captured output (no assumptions).
- [ ] Relevant `.agents/context/` files updated if state changed.
