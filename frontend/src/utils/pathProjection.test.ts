import assert from 'node:assert/strict';
import test from 'node:test';
import {
  computeCumulativeArcLengths,
  projectPointOntoSegment,
  RouteProgressTracker,
  type Point2D,
} from './pathProjection.ts';

test('projectPointOntoSegment projects smoothly along sparse corridor without snapping to endpoints', () => {
  // Sparse 8m corridor from (10, 2) to (18, 2); robot at (12.5, 2.05) — closer to start (2.5m) than end (5.5m)
  const res = projectPointOntoSegment(12.5, 2.05, 10, 2, 18, 2);
  assert.ok(Math.abs(res.projX - 12.5) < 1e-6);
  assert.ok(Math.abs(res.projY - 2.0) < 1e-6);
  assert.ok(Math.abs(res.t - 2.5 / 8.0) < 1e-6);
  assert.ok(Math.abs(res.dist - 0.05) < 1e-6);
});

test('long straight corridor with sparse waypoints shrinks monotonically with zero backward pull', () => {
  const tracker = new RouteProgressTracker();
  const route: Point2D[] = [
    [3.2, 2.7],
    [10.5, 2.7], // 7.3m sparse segment
    [18.0, 2.7], // 7.5m sparse segment
    [32.8, 2.7], // 14.8m sparse segment
  ];
  const totalLen = computeCumulativeArcLengths(route).at(-1)!;

  let prevRemaining = totalLen + 1;
  for (let x = 3.5; x <= 32.0; x += 0.8) {
    const out = tracker.computeRemainingPath('robot_01:rmf', route, [x, 2.72], 'TASK-1:1');
    assert.equal(out.deviated, false);
    assert.ok(out.points.length >= 2, `Expected valid remaining path at x=${x}`);
    // First point must match robot X (never pulled backwards toward previous sparse waypoint!)
    assert.ok(out.points[0][0] >= x - 0.05, `Path pulled behind robot at x=${x}: firstX=${out.points[0][0]}`);
    assert.ok(out.points[1][0] >= x - 0.05, `Second point behind robot at x=${x}: secondX=${out.points[1][0]}`);
    // Remaining arc length must shrink strictly monotonically
    assert.ok(out.remainingLength <= prevRemaining + 1e-6);
    prevRemaining = out.remainingLength;
  }
});

test('90-degree corner transition preserves continuous remaining path without corner snap-back', () => {
  const tracker = new RouteProgressTracker();
  const cornerRoute: Point2D[] = [
    [3.2, 2.7],
    [3.2, 15.0],
    [18.0, 15.0],
  ];

  // Approach corner
  const r1 = tracker.computeRemainingPath('robot_02:rmf', cornerRoute, [3.2, 13.5], 'TASK-2:1');
  assert.equal(r1.points.length, 3); // robot -> corner (3.2, 15) -> end (18, 15)
  assert.ok(Math.abs(r1.points[1][0] - 3.2) < 0.05 && Math.abs(r1.points[1][1] - 15.0) < 0.05);

  // Just past 90-degree corner (heading +X)
  const r2 = tracker.computeRemainingPath('robot_02:rmf', cornerRoute, [4.6, 15.02], 'TASK-2:1');
  assert.equal(r2.deviated, false);
  // Corner (3.2, 15.0) must now be trimmed away — all remaining X >= 4.55!
  for (const [px] of r2.points) {
    assert.ok(px >= 4.55, `Corner vertex leaked behind robot: px=${px}`);
  }
  assert.ok(r2.arcS > r1.arcS);
});

test('self-intersecting route picks earliest branch initially and does not prematurely jump across intersection', () => {
  const tracker = new RouteProgressTracker();
  // Figure-like loop intersecting itself at (10, 10)
  const selfCross: Point2D[] = [
    [5, 10],
    [15, 10], // crosses (10, 10) at arcS = 5.0
    [15, 15],
    [10, 15],
    [10, 5],  // crosses (10, 10) again at arcS = 25.0
  ];

  // Starting near (9.8, 10.0) on first pass -> must select earliest branch (~4.8m), NOT 25m!
  const first = tracker.computeRemainingPath('robot_03:rmf', selfCross, [9.8, 10.0], 'TASK-3:1');
  assert.ok(first.arcS >= 4.5 && first.arcS <= 5.2, `Expected earliest branch ~4.8, got ${first.arcS}`);
  assert.ok(first.remainingLength > 20.0);

  // Passing right through intersection (10.0, 10.0) heading East -> stays on first branch (~5.0m)!
  const atCross = tracker.computeRemainingPath('robot_03:rmf', selfCross, [10.0, 10.0], 'TASK-3:1');
  assert.ok(atCross.arcS >= 4.9 && atCross.arcS <= 5.5, `Jumped to wrong loop branch: ${atCross.arcS}`);
});

test('new path version (replan or new task) resets progress cleanly without retaining stale segments', () => {
  const tracker = new RouteProgressTracker();
  const routeV1: Point2D[] = [
    [5, 10],
    [25, 10],
  ];
  // Advance to x = 20 on version 1
  const v1 = tracker.computeRemainingPath('robot_04:nav2', routeV1, [20, 10], 'TASK-4:1');
  assert.ok(Math.abs(v1.arcS - 15.0) < 0.1);

  // Receive new replanned Nav2 path (version 2) starting from robot's current pose (20, 10) back west
  const routeV2: Point2D[] = [
    [20, 10],
    [12, 10],
    [12, 18],
  ];
  const v2 = tracker.computeRemainingPath('robot_04:nav2', routeV2, [20, 10], 'TASK-4:2');
  assert.ok(v2.arcS < 0.1, `Expected reset to 0 on new path version, got ${v2.arcS}`);
  assert.ok(Math.abs(v2.remainingLength - 16.0) < 0.2);
});

test('off-path deviation guard hides stale route instead of drawing fake bridge across obstacles', () => {
  const tracker = new RouteProgressTracker();
  const staleRoute: Point2D[] = [
    [2, 2],
    [20, 2],
  ];
  // Robot is 4m away (across a storage rack)
  const res = tracker.computeRemainingPath('robot_05:rmf', staleRoute, [10, 6.5], 'TASK-5:1');
  assert.equal(res.deviated, true);
  assert.equal(res.points.length, 0);
});

test('legitimate robot reversal/recovery allows controlled progress rollback when moving back >0.75m', () => {
  const tracker = new RouteProgressTracker();
  const route: Point2D[] = [
    [0, 0],
    [10, 0],
  ];
  // Advance forward to x=6
  const fwd = tracker.computeRemainingPath('robot_01:nav2', route, [6, 0], 'TASK-6:1');
  assert.ok(Math.abs(fwd.arcS - 6.0) < 0.1);

  // Small 0.15m localization jitter backward -> monotonic clamp holds at 6.0 (no jittery pull!)
  const jitter = tracker.computeRemainingPath('robot_01:nav2', route, [5.85, 0], 'TASK-6:1');
  assert.ok(jitter.arcS >= 5.99);

  // Genuine recovery backup of 1.5m to x=4.5 -> rollback triggers cleanly!
  const backup = tracker.computeRemainingPath('robot_01:nav2', route, [4.5, 0], 'TASK-6:1');
  assert.ok(Math.abs(backup.arcS - 4.5) < 0.15, `Expected rollback to ~4.5, got ${backup.arcS}`);
});

test('arrival within 0.12m clears remaining path cleanly', () => {
  const tracker = new RouteProgressTracker();
  const route: Point2D[] = [
    [0, 0],
    [10, 0],
  ];
  const arrived = tracker.computeRemainingPath('robot_01:rmf', route, [9.95, 0.01], 'TASK-7:1');
  assert.equal(arrived.points.length, 0);
  assert.equal(arrived.deviated, false);
});

test('partial RMF itinerary extended to mission destination shrinks smoothly across waypoint updates', () => {
  const tracker = new RouteProgressTracker();
  const routeV1: Point2D[] = [
    [3.2, 9.0],
    [18.0, 9.0],
    [32.8, 9.0],
    [32.8, 3.6],
    [34.5, 3.6],
  ];
  const r1 = tracker.computeRemainingPath('robot_01:rmf', routeV1, [10.0, 9.0], 'TASK-1:SORTING_A:1');
  assert.ok(r1.points.length >= 4);
  assert.deepEqual(r1.points[r1.points.length - 1], [34.5, 3.6]);

  const routeV2: Point2D[] = [
    [18.0, 9.0],
    [32.8, 9.0],
    [32.8, 3.6],
    [34.5, 3.6],
  ];
  const r2 = tracker.computeRemainingPath('robot_01:rmf', routeV2, [22.0, 9.0], 'TASK-1:SORTING_A:2');
  assert.ok(r2.points[0][0] >= 21.9 && r2.points[0][0] <= 22.1);
  assert.deepEqual(r2.points[r2.points.length - 1], [34.5, 3.6]);
});

test('mission leg switch from pickup (INBOUND_1) to dropoff (SORTING_A) resets route cleanly', () => {
  const tracker = new RouteProgressTracker();
  const pickupLeg: Point2D[] = [
    [5.0, 2.7],
    [3.2, 2.7],
    [3.2, 4.5],
    [1.5, 4.5],
  ];
  const dropoffLeg: Point2D[] = [
    [1.5, 4.5],
    [3.2, 4.5],
    [3.2, 9.0],
    [32.8, 9.0],
    [32.8, 3.6],
    [34.5, 3.6],
  ];
  const p1 = tracker.computeRemainingPath('robot_02:rmf', pickupLeg, [3.2, 3.5], 'TASK-2:INBOUND_1:1');
  assert.deepEqual(p1.points[p1.points.length - 1], [1.5, 4.5]);

  const p2 = tracker.computeRemainingPath('robot_02:rmf', dropoffLeg, [1.6, 4.5], 'TASK-2:SORTING_A:2');
  assert.ok(p2.arcS < 0.5, `Expected arcS reset near 0 on leg switch, got ${p2.arcS}`);
  assert.equal(p2.deviated, false);
  assert.deepEqual(p2.points[p2.points.length - 1], [34.5, 3.6]);
});
