---
name: design-architecture
description: Workflow: Define or refine system architecture, coordinate frames, interfaces, and ADRs.
---

# Workflow Skill: /design-architecture

> **Invocation:** Invoke directly in Antigravity via `/design-architecture` (Antigravity implements reusable workflows as Skills under `.agents/skills/<name>/SKILL.md`).

## Steps
1. Review `REQUIREMENTS.md` and `ARCHITECTURE.md`.
2. Verify single-source-of-truth layout and Sim2Real interface parity.
3. Record key choices in `.agents/context/DECISIONS.md`.

## Completion Gate
- [ ] All commands executed with captured output (no assumptions).
- [ ] Relevant `.agents/context/` files updated if state changed.
