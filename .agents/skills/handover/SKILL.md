---
name: handover
description: Workflow: Finalize Vietnamese installation guide (30 sections), test report, and engineering handover package.
---

# Workflow Skill: /handover

> **Invocation:** Invoke directly in Antigravity via `/handover` (Antigravity implements reusable workflows as Skills under `.agents/skills/<name>/SKILL.md`).

## Steps
1. Verify all 30 sections in `docs/INSTALLATION.md` against actual scripts/Makefile.
2. Finalize `docs/TEST_REPORT.md`, `docs/HANDOVER.md`, and `README.md`.
3. Perform final clean-state check and report exact verified scope.

## Completion Gate
- [ ] All commands executed with captured output (no assumptions).
- [ ] Relevant `.agents/context/` files updated if state changed.
