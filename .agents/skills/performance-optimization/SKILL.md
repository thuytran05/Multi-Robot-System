---
name: performance-optimization
description: Profile and tune multi-robot simulation CPU, RAM, RTF, and DDS bandwidth across 1/5/10/20 robot profiles.
---

# Skill: performance-optimization

## Scope
Simulation profiles (`dev_1`, `standard_5`, `scale_10`, `stress_20`), headless mode, sensor/costmap/controller rates.

## Procedure
1. Measure real CPU %, RAM MiB, Gazebo RTF, and message rates using `scripts/run_benchmark.py`.
2. Optimize sensor update rates, costmap resolution, and headless rendering without compromising safety or kinematics.
3. Clearly separate Gazebo physics benchmark results from lightweight simulation results.
4. Document exact hardware bottlenecks for ThinkPad P15 Gen 2.

## Output Standards
- Profile configs and measured benchmark tables in `benchmarks/` and `docs/TEST_REPORT.md`

## Verification Checklist
- [ ] 5 robots stable in Gazebo
- [ ] Honest 10 & 20 robot scale measurements
- [ ] No safety degradation
