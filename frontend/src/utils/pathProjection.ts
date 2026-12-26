/**
 * Continuous Polyline Segment Projection & Monotonic Arc-Length Remaining Path Engine.
 *
 * Solves Phase 7.3 P0 (route lagging / pulling backward behind moving robots):
 *   - Projects the robot's exact per-frame rendered pose onto polyline SEGMENTS (not nearest vertex!).
 *   - Tracks cumulative arc-length progress per (robotId, layer) keyed by path fingerprint/version.
 *   - Enforces monotonic forward advance along the same path version (preventing jumps at sparse
 *     waypoints, 90-degree corners, or self-intersecting loops), while gracefully allowing rollback
 *     if the robot legitimately reverses/recovers or receives a new replanned path.
 *   - Enforces a deviation guard so stale/off-path routes never draw fake lines across obstacles.
 */

export type Point2D = readonly [number, number];

export interface SegmentProjection {
  segmentIndex: number;
  t: number; // [0, 1] along segment
  projX: number;
  projY: number;
  dist: number;
  arcS: number;
}

export interface RemainingPathResult {
  points: Array<[number, number]>;
  arcS: number;
  totalLength: number;
  remainingLength: number;
  deviationM: number;
  deviated: boolean;
}

export interface ProjectionOptions {
  /** Max perpendicular distance before hiding stale/off-path route (default 1.8m) */
  maxDeviationM?: number;
  /** Max distance from robot to projected point to anchor start directly at robot center (default 0.45m) */
  anchorThresholdM?: number;
  /** Remaining distance below which route is considered finished and hidden (default 0.12m) */
  arrivalClearM?: number;
  /** Forward search window around previous arc-length on same path version (default 4.5m) */
  forwardWindowM?: number;
  /** Small backward tolerance before checking global reversal/recovery (default 0.35m) */
  backwardToleranceM?: number;
  /** Deviation threshold above which full-path recovery search is triggered (default 0.75m) */
  recoveryTriggerDistM?: number;
}

const DEFAULT_OPTS: Required<ProjectionOptions> = {
  maxDeviationM: 1.8,
  anchorThresholdM: 0.45,
  arrivalClearM: 0.12,
  forwardWindowM: 4.5,
  backwardToleranceM: 0.35,
  recoveryTriggerDistM: 0.75,
};

/** Compute cumulative arc lengths along a polyline: cum[0] = 0, cum[i] = sum of segments 0..i-1. */
export function computeCumulativeArcLengths(pts: readonly Point2D[]): number[] {
  const cum: number[] = new Array(pts.length);
  if (pts.length === 0) return cum;
  cum[0] = 0;
  for (let i = 1; i < pts.length; i++) {
    cum[i] = cum[i - 1] + Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]);
  }
  return cum;
}

/** Project point (px, py) onto line segment A(ax, ay) -> B(bx, by). */
export function projectPointOntoSegment(
  px: number,
  py: number,
  ax: number,
  ay: number,
  bx: number,
  by: number,
): { projX: number; projY: number; t: number; dist: number; segLen: number } {
  const dx = bx - ax;
  const dy = by - ay;
  const lenSq = dx * dx + dy * dy;
  if (lenSq < 1e-10) {
    return { projX: ax, projY: ay, t: 0, dist: Math.hypot(px - ax, py - ay), segLen: 0 };
  }
  const t = Math.max(0, Math.min(1, ((px - ax) * dx + (py - ay) * dy) / lenSq));
  const projX = ax + t * dx;
  const projY = ay + t * dy;
  return {
    projX,
    projY,
    t,
    dist: Math.hypot(px - projX, py - projY),
    segLen: Math.sqrt(lenSq),
  };
}

/** Build a fast deterministic fingerprint for a path version to detect replans & new tasks cleanly. */
export function computePathFingerprint(pts: readonly Point2D[], versionKey: string): string {
  if (pts.length === 0) return `${versionKey}|empty`;
  const first = pts[0];
  const mid = pts[Math.floor(pts.length / 2)];
  const last = pts[pts.length - 1];
  return [
    versionKey,
    pts.length,
    first[0].toFixed(2),
    first[1].toFixed(2),
    mid[0].toFixed(2),
    mid[1].toFixed(2),
    last[0].toFixed(2),
    last[1].toFixed(2),
  ].join('|');
}

/** Find best projection onto segments intersecting arc-length range [minS, maxS]. */
function findBestProjectionInRange(
  pts: readonly Point2D[],
  cum: readonly number[],
  rx: number,
  ry: number,
  minS: number,
  maxS: number,
  preferEarliestTie = false,
): SegmentProjection | null {
  let best: SegmentProjection | null = null;
  const tieEps = 0.08;

  for (let i = 0; i < pts.length - 1; i++) {
    const segStartS = cum[i];
    const segEndS = cum[i + 1];
    if (segEndS < minS || segStartS > maxS) continue;

    const p = projectPointOntoSegment(rx, ry, pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1]);
    const arcS = segStartS + p.t * p.segLen;
    if (arcS < minS - 1e-4 || arcS > maxS + 1e-4) continue;

    const cand: SegmentProjection = {
      segmentIndex: i,
      t: p.t,
      projX: p.projX,
      projY: p.projY,
      dist: p.dist,
      arcS,
    };

    if (!best) {
      best = cand;
    } else if (cand.dist < best.dist - tieEps) {
      best = cand;
    } else if (Math.abs(cand.dist - best.dist) <= tieEps) {
      // On ties (e.g., self-intersecting corridor or sharp vertex), pick earliest arcS on new path
      // or smallest forward jump on existing path
      if (preferEarliestTie) {
        if (cand.arcS < best.arcS) best = cand;
      } else if (cand.dist < best.dist) {
        best = cand;
      }
    }
  }
  return best;
}

/** Interpolate exact [x, y] and segment index at cumulative arc length `targetS`. */
function samplePolylineAtArcS(
  pts: readonly Point2D[],
  cum: readonly number[],
  targetS: number,
): { x: number; y: number; nextVertexIdx: number } {
  const n = pts.length;
  if (targetS <= 0) {
    return { x: pts[0][0], y: pts[0][1], nextVertexIdx: 1 };
  }
  if (targetS >= cum[n - 1]) {
    return { x: pts[n - 1][0], y: pts[n - 1][1], nextVertexIdx: n };
  }
  for (let i = 0; i < n - 1; i++) {
    if (targetS <= cum[i + 1] + 1e-9) {
      const segLen = cum[i + 1] - cum[i];
      const t = segLen > 1e-9 ? Math.max(0, Math.min(1, (targetS - cum[i]) / segLen)) : 0;
      return {
        x: pts[i][0] + t * (pts[i + 1][0] - pts[i][0]),
        y: pts[i][1] + t * (pts[i + 1][1] - pts[i][1]),
        nextVertexIdx: i + 1,
      };
    }
  }
  return { x: pts[n - 1][0], y: pts[n - 1][1], nextVertexIdx: n };
}

interface TrackedProgress {
  fingerprint: string;
  arcS: number;
}

/**
 * Stateful tracker storing monotonic progress per `(robotId:layer)` key across frames.
 */
export class RouteProgressTracker {
  private readonly state = new Map<string, TrackedProgress>();

  clearKey(key: string): void {
    this.state.delete(key);
  }

  clearRobot(robotId: string): void {
    const prefix = `${robotId}:`;
    for (const k of Array.from(this.state.keys())) {
      if (k.startsWith(prefix)) this.state.delete(k);
    }
  }

  clearAll(): void {
    this.state.clear();
  }

  computeRemainingPath(
    key: string,
    rawPts: readonly Point2D[],
    robotPose: Point2D,
    versionKey: string,
    options?: ProjectionOptions,
  ): RemainingPathResult {
    const opts = { ...DEFAULT_OPTS, ...(options || {}) };

    if (!rawPts || rawPts.length < 2) {
      this.state.delete(key);
      return { points: [], arcS: 0, totalLength: 0, remainingLength: 0, deviationM: 0, deviated: false };
    }

    const cum = computeCumulativeArcLengths(rawPts);
    const totalLength = cum[cum.length - 1];
    if (totalLength < 0.05) {
      this.state.delete(key);
      return { points: [], arcS: 0, totalLength, remainingLength: 0, deviationM: 0, deviated: false };
    }

    const [rx, ry] = robotPose;
    const fp = computePathFingerprint(rawPts, versionKey);
    const prev = this.state.get(key);

    let chosenArcS: number;
    let deviationM: number;

    if (!prev || prev.fingerprint !== fp) {
      // New path version (RMF replan, new Nav2 plan, or new task): global projection preferring earliest branch
      const globalBest = findBestProjectionInRange(rawPts, cum, rx, ry, 0, totalLength, true);
      if (!globalBest) {
        return { points: [], arcS: 0, totalLength, remainingLength: 0, deviationM: Infinity, deviated: true };
      }
      chosenArcS = globalBest.arcS;
      deviationM = globalBest.dist;
    } else {
      // Same path version: search local window around previous progress for monotonic advance
      const winMin = Math.max(0, prev.arcS - opts.backwardToleranceM);
      const winMax = Math.min(totalLength, prev.arcS + opts.forwardWindowM);
      const localBest = findBestProjectionInRange(rawPts, cum, rx, ry, winMin, winMax, false);

      if (localBest && localBest.dist <= opts.recoveryTriggerDistM) {
        // Monotonic forward advance (prevents backward pulling at sparse waypoints & corners)
        chosenArcS = Math.max(prev.arcS, localBest.arcS);
        // Recompute distance to the actual clamped monotonic point
        const clampedPt = samplePolylineAtArcS(rawPts, cum, chosenArcS);
        deviationM = Math.hypot(rx - clampedPt.x, ry - clampedPt.y);
      } else {
        // Robot deviated significantly or is reversing/recovering -> check full polyline cleanly
        const globalBest = findBestProjectionInRange(rawPts, cum, rx, ry, 0, totalLength, true);
        if (
          globalBest &&
          (!localBest || globalBest.dist < localBest.dist - 0.30) &&
          globalBest.dist <= opts.maxDeviationM
        ) {
          chosenArcS = globalBest.arcS;
          deviationM = globalBest.dist;
        } else if (localBest) {
          chosenArcS = Math.max(prev.arcS, localBest.arcS);
          deviationM = localBest.dist;
        } else {
          chosenArcS = prev.arcS;
          deviationM = Infinity;
        }
      }
    }

    this.state.set(key, { fingerprint: fp, arcS: chosenArcS });

    if (deviationM > opts.maxDeviationM) {
      return {
        points: [],
        arcS: chosenArcS,
        totalLength,
        remainingLength: Math.max(0, totalLength - chosenArcS),
        deviationM,
        deviated: true,
      };
    }

    const remainingLength = Math.max(0, totalLength - chosenArcS);
    if (remainingLength < opts.arrivalClearM) {
      return {
        points: [],
        arcS: chosenArcS,
        totalLength,
        remainingLength,
        deviationM,
        deviated: false,
      };
    }

    const startSample = samplePolylineAtArcS(rawPts, cum, chosenArcS);
    const out: Array<[number, number]> = [];

    // Seamless anchor to robot center ONLY when robot is close to path (never bridge through obstacles!)
    if (deviationM <= opts.anchorThresholdM) {
      out.push([rx, ry]);
      if (Math.hypot(startSample.x - rx, startSample.y - ry) >= 0.06) {
        out.push([startSample.x, startSample.y]);
      }
    } else {
      out.push([startSample.x, startSample.y]);
    }

    for (let i = startSample.nextVertexIdx; i < rawPts.length; i++) {
      const vx = rawPts[i][0];
      const vy = rawPts[i][1];
      const last = out[out.length - 1];
      if (!last || Math.hypot(vx - last[0], vy - last[1]) >= 0.03) {
        out.push([vx, vy]);
      }
    }

    if (out.length < 2) {
      return { points: [], arcS: chosenArcS, totalLength, remainingLength, deviationM, deviated: false };
    }

    return {
      points: out,
      arcS: chosenArcS,
      totalLength,
      remainingLength,
      deviationM,
      deviated: false,
    };
  }
}
