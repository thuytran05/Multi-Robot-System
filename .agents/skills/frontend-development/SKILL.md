---
name: frontend-development
description: Build the commercial-style React + TypeScript AMR Control Center dashboard across all 9 required pages.
---

# Skill: frontend-development

## Scope
`frontend/` UI: Overview, Live Map, Robot Management, Task Management, Traffic Management, Charging Management, Analytics, Event Logs, Settings.

## Procedure
1. Consume real REST and WebSocket data from `backend/`.
2. Render interactive 2D Live Map (warehouse layout, robots with heading/ID/state, active routes, destinations, stations, chargers, traffic holds/blocked zones).
3. Wire real controls (create/cancel/pause/resume task, priority, auto-gen toggle, Stop Robot, Stop Fleet, simulation controls); clearly disable unsupported controls.
4. Verify TypeScript check (`tsc --noEmit`) and production build (`npm run build`).

## Output Standards
- Compiled React + TypeScript dashboard served on port `15173`

## Verification Checklist
- [ ] All 9 pages implemented
- [ ] Zero fake buttons or hard-coded telemetry
- [ ] Clean build & zero runtime console errors
