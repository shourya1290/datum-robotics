export interface Point2D {
  readonly x: number;
  readonly y: number;
}

export type StabilityStatus = 'stable' | 'marginal' | 'unstable';

export interface SupportStability {
  readonly hull: readonly Point2D[];
  readonly com: Point2D;
  /** Signed distance in metres: positive inside hull, negative outside. */
  readonly marginMetres: number;
  readonly status: StabilityStatus;
}

const MARGINAL_THRESHOLD_M = 0.03;

/** Monotone chain 2D convex hull in counter-clockwise order. */
export function convexHull2D(points: readonly Point2D[]): Point2D[] {
  if (points.length <= 1) return [...points];
  const sorted = [...points].sort((a, b) => (a.x !== b.x ? a.x - b.x : a.y - b.y));

  const cross = (o: Point2D, a: Point2D, b: Point2D): number =>
    (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);

  const lower: Point2D[] = [];
  for (const p of sorted) {
    while (lower.length >= 2) {
      const a = lower[lower.length - 2];
      const b = lower[lower.length - 1];
      if (a && b && cross(a, b, p) <= 0) lower.pop();
      else break;
    }
    lower.push(p);
  }

  const upper: Point2D[] = [];
  for (let i = sorted.length - 1; i >= 0; i--) {
    const p = sorted[i];
    if (!p) continue;
    while (upper.length >= 2) {
      const a = upper[upper.length - 2];
      const b = upper[upper.length - 1];
      if (a && b && cross(a, b, p) <= 0) upper.pop();
      else break;
    }
    upper.push(p);
  }

  lower.pop();
  upper.pop();
  return [...lower, ...upper];
}

function pointToSegmentDist(p: Point2D, a: Point2D, b: Point2D): number {
  const vx = b.x - a.x;
  const vy = b.y - a.y;
  const lenSq = vx * vx + vy * vy;
  if (lenSq < 1e-12) return Math.hypot(p.x - a.x, p.y - a.y);
  const t = Math.min(1, Math.max(0, ((p.x - a.x) * vx + (p.y - a.y) * vy) / lenSq));
  return Math.hypot(p.x - (a.x + t * vx), p.y - (a.y + t * vy));
}

/**
 * Compute support polygon convex hull and signed distance (in metres) from
 * the CoM projection to the nearest polygon edge.
 */
export function computeSupportStability(
  stanceFeet: readonly Point2D[],
  com: Point2D,
): SupportStability {
  const hull = convexHull2D(stanceFeet);

  if (hull.length === 0) {
    return { hull, com, marginMetres: -1, status: 'unstable' };
  }
  if (hull.length === 1) {
    const p = hull[0] as Point2D;
    const dist = -Math.hypot(com.x - p.x, com.y - p.y);
    return { hull, com, marginMetres: dist, status: 'unstable' };
  }
  if (hull.length === 2) {
    const a = hull[0] as Point2D;
    const b = hull[1] as Point2D;
    const dist = -pointToSegmentDist(com, a, b);
    return { hull, com, marginMetres: dist, status: 'unstable' };
  }

  // For a CCW convex polygon, point is inside iff all edge cross products >= 0
  let inside = true;
  let minDist = Infinity;
  for (let i = 0; i < hull.length; i++) {
    const a = hull[i] as Point2D;
    const b = hull[(i + 1) % hull.length] as Point2D;
    const cross = (b.x - a.x) * (com.y - a.y) - (b.y - a.y) * (com.x - a.x);
    if (cross < 0) inside = false;
    const d = pointToSegmentDist(com, a, b);
    if (d < minDist) minDist = d;
  }

  const marginMetres = inside ? minDist : -minDist;
  const status: StabilityStatus =
    marginMetres < 0
      ? 'unstable'
      : marginMetres < MARGINAL_THRESHOLD_M
        ? 'marginal'
        : 'stable';

  return { hull, com, marginMetres, status };
}
