---
name: docker-devops
description: Manage isolated Docker images, Compose services, Dev Container, and Makefile automation.
---

# Skill: docker-devops

## Scope
`docker/`, `.devcontainer/`, `.env.example`, and `Makefile` with strict host project isolation.

## Procedure
1. Enforce `COMPOSE_PROJECT_NAME=warehouse_amr_system`, dedicated bridge network, dedicated volumes, and non-conflicting ports/domain ID.
2. Never touch co-existing host containers or run prune commands.
3. Provide single-command build (`make build`) and start (`make up`) workflows.
4. Test clean build and restart lifecycle.

## Output Standards
- Reproducible Dockerfiles, Compose stack, and Makefile

## Verification Checklist
- [ ] Co-existing containers unaffected
- [ ] Non-privileged execution
- [ ] Clean start/stop/restart verified
