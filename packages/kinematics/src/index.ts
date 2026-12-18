export {
  clamp,
  degToRad,
  radToDeg,
  wrapAngle,
  type JointLimit,
  type Quat,
  type Vec3,
} from './math.js';
export {
  mat4FromAxisAngle,
  mat4FromRpyXyz,
  mat4FromTranslation,
  mat4Identity,
  mat4Mul,
  mat4Position,
  mat4ToQuat,
  mat4TransformPoint,
  mat4TransformVector,
  rotationErrorVec,
  type Mat4,
} from './transform.js';
export {
  clampJointAngles,
  forwardKinematics,
  type ChainJoint,
  type FkFrame,
  type FkResult,
  type JointType,
  type SerialChain,
} from './fk.js';
export {
  createHexapodLegChain,
  createQuadrupedLegChain,
  solveHexapodLegIk,
  solveQuadrupedLegIk,
  type HexapodLegDims,
  type LegIkResult,
  type QuadrupedLegDims,
} from './leg-ik.js';
export {
  create4DofArmChain,
  create5DofArmChain,
  create6DofArmChain,
  createScaraChain,
  solve4DofArmIk,
  solve5DofArmIk,
  solveScaraIk,
  type ArmIkResult,
  type ArticulatedArmDims,
  type ScaraDims,
} from './arm-ik.js';
export { computeJacobian, type JacobianMetrics } from './jacobian.js';
export {
  ORIENTATION_ERROR_WEIGHT,
  SINGULARITY_MANIPULABILITY_THRESHOLD,
  solveDampedLeastSquares,
  type DlsOptions,
  type DlsResult,
} from './dls.js';
export {
  solveHumanoidLegIk,
  type HumanoidLegAngles,
  type HumanoidLegIkResult,
} from './humanoid-ik.js';
export {
  planCartesianLinePath,
  planJointQuinticPath,
  type PathType,
  type PlannedTrajectory,
} from './planner.js';
