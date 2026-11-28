/** Tuning values for the world and the solver. All lengths in meters, times in seconds. */
export interface SolverSettings {
  /** Velocity iterations per (sub)step. */
  velocityIterations: number;
  /** Split-impulse position iterations per (sub)step. */
  positionIterations: number;
  /** Number of substeps each call to step() is split into. */
  substeps: number;
  /** Fraction of the contact penetration removed per step (split impulse). */
  baumgarte: number;
  /** Penetration that is allowed without correction. Keeps resting contacts stable. */
  linearSlop: number;
  /** Cap on the correction speed used to remove penetration. */
  maxBiasVelocity: number;
  /** Approach speed below which restitution is ignored. */
  restitutionThreshold: number;
  /** Base speculative contact distance. */
  speculativeDistance: number;
  /** Cap on the speculative distance from motion. */
  maxSpeculativeDistance: number;
  warmStarting: boolean;
  /** Joint position error correction factor (Baumgarte, applied in the velocity solve). */
  jointBaumgarte: number;
  allowSleep: boolean;
  /** Time a body must stay slow before its island may sleep. */
  timeToSleep: number;
  sleepLinearVelocity: number;
  sleepAngularVelocity: number;
  /** Speed limits that keep a bad setup from blowing up. */
  maxLinearSpeed: number;
  maxAngularSpeed: number;
  /** Margin added on each side of broadphase AABBs. */
  aabbMargin: number;
}

export function defaultSettings(): SolverSettings {
  return {
    velocityIterations: 10,
    positionIterations: 4,
    substeps: 1,
    baumgarte: 0.2,
    linearSlop: 0.005,
    maxBiasVelocity: 4,
    restitutionThreshold: 1,
    speculativeDistance: 0.02,
    maxSpeculativeDistance: 20,
    warmStarting: true,
    jointBaumgarte: 0.2,
    allowSleep: true,
    timeToSleep: 0.5,
    sleepLinearVelocity: 0.05,
    sleepAngularVelocity: 0.05,
    maxLinearSpeed: 400,
    maxAngularSpeed: 100,
    aabbMargin: 0.1,
  };
}
