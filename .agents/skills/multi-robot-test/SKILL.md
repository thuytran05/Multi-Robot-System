---
name: multi-robot-test
description: Workflow: Launch N-robot profile (default 5), verify namespace/TF isolation and concurrent goal execution.
---

# Workflow Skill: /multi-robot-test

> **Invocation:** Invoke directly in Antigravity via `/multi-robot-test` (Antigravity implements reusable workflows as Skills under `.agents/skills/<name>/SKILL.md`).

## Steps
1. Launch `standard_5` profile via configuration.
2. Validate TF trees and topic isolation for `robot_01..robot_05`.
3. Dispatch concurrent goals and verify zero collisions and full completion.

## Completion Gate
- [ ] All commands executed with captured output (no assumptions).
- [ ] Relevant `.agents/context/` files updated if state changed.
