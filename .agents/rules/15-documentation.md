# Rule 15: Documentation
- Maintain a single comprehensive Vietnamese `README.md` at the repository root as the sole user-facing documentation (consolidating architecture, specs, requirements, blank-machine installation, daily commands, GitHub updates, Dashboard guide, testing/evaluation, troubleshooting, directory map, and Sim2Real hardware roadmap).
- Do NOT create redundant phase Markdown reports or scattered user docs on `main`; keep visual evidence in `docs/assets/` and raw benchmark JSONs in `benchmarks/results/`.
- Every shell command in `README.md` MUST correspond to an actual verified Makefile target, script, or Docker Compose service.
- Never claim cross-machine verification unless executed on a second physical machine; explicitly state exact verification scope (e.g., isolated clean-checkout with Docker image cache).
