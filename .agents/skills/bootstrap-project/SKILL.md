---
name: bootstrap-project
description: Workflow: Initialize project structure, verify Git remote, host isolation, Antigravity configs, and Docker foundation.
---

# Workflow Skill: /bootstrap-project

> **Invocation:** Invoke directly in Antigravity via `/bootstrap-project` (Antigravity implements reusable workflows as Skills under `.agents/skills/<name>/SKILL.md`).

## Steps
1. Run read-only host check (`scripts/check_environment.sh`).
2. Verify `git remote -v` points solely to `thuytran05/Multi-Robot-System`.
3. Confirm `.agents/` rules, skills, context, and templates are present.
4. Build and smoke-test Docker environment (`make build`).

## Completion Gate
- [ ] All commands executed with captured output (no assumptions).
- [ ] Relevant `.agents/context/` files updated if state changed.
