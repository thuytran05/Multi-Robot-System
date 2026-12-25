---
name: backend-development
description: Build and test the FastAPI + WebSocket fleet backend with ROS 2 bridge and pluggable storage.
---

# Skill: backend-development

## Scope
`backend/` REST API, WebSocket live stream, ROS 2 DDS bridge, in-memory state + JSONL file persistence (`StorageBackend`).

## Procedure
1. Expose REST endpoints for fleet, robots, tasks, traffic, charging, stations, logs, analytics, settings, and control actions.
2. Stream real-time state updates over `/ws` with bounded refresh rate (e.g., 5 Hz).
3. Bind to localhost (`127.0.0.1:18080`) for safe local development.
4. Test all endpoints and WebSocket payloads with `pytest` + `httpx`.

## Output Standards
- FastAPI backend with typed Pydantic schemas
- Passing API & WebSocket tests

## Verification Checklist
- [ ] Zero fabricated demo data in live mode
- [ ] Pluggable StorageBackend interface
- [ ] Real ROS 2 control commands verified
