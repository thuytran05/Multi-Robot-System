---
name: audit-legacy
description: Workflow: Audit legacy repository thuytran05/ws in read-only mode and classify reusable components.
---

# Workflow Skill: /audit-legacy

> **Invocation:** Invoke directly in Antigravity via `/audit-legacy` (Antigravity implements reusable workflows as Skills under `.agents/skills/<name>/SKILL.md`).

## Steps
1. Shallow-clone legacy repo to an isolated scratch path outside the workspace (never edit legacy repo).
2. Inspect package licenses, URDF, EKF, Gazebo, Nav2, and DevContainer.
3. Update `.agents/context/LEGACY_AUDIT.md` with REUSE/ADAPT/REPLACE/EXCLUDE decisions.

## Completion Gate
- [ ] All commands executed with captured output (no assumptions).
- [ ] Relevant `.agents/context/` files updated if state changed.
