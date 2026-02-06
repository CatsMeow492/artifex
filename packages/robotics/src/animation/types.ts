/**
 * Animation types for SequenceAnimator API
 */

// ============================================================================
// Core Pose Types
// ============================================================================

/** 3D position [x, y, z] in meters */
export type Position = [number, number, number]

/** Orientation as quaternion [x, y, z, w] or euler [roll, pitch, yaw] */
export type Orientation = [number, number, number, number] | [number, number, number]

/** Cartesian pose with position and orientation */
export interface Pose {
  position: Position
  orientation?: Orientation
}

/** Joint configuration as array of joint values */
export type JointConfig = number[]

// ============================================================================
// Motion Options
// ============================================================================

export interface MoveOptions {
  /** Maximum velocity (units/sec or rad/sec) */
  maxVelocity?: number
  /** Maximum acceleration (units/sec² or rad/sec²) */
  maxAcceleration?: number
  /** Interpolation method */
  interpolation?: 'linear' | 'cubic' | 'quintic'
  /** Collision checking enabled */
  checkCollision?: boolean
  /** Timeout in milliseconds */
  timeout?: number
}

export interface PathOptions extends MoveOptions {
  /** Blend radius at waypoints for smoother motion */
  blendRadius?: number
  /** Maintain constant velocity through waypoints */
  constantVelocity?: boolean
}

export interface ApproachOptions extends MoveOptions {
  /** Approach vector direction */
  approachDirection?: Position
  /** Distance to offset from target along approach vector */
  approachDistance?: number
}

export interface GraspOptions {
  /** Gripping force in Newtons */
  force?: number
  /** Maximum gripper width */
  maxWidth?: number
  /** Grasp timeout in milliseconds */
  timeout?: number
}

// ============================================================================
// Trajectory Types
// ============================================================================

export interface TrajectoryPoint {
  /** Time from start in seconds */
  time: number
  /** Joint positions */
  positions: JointConfig
  /** Joint velocities (optional) */
  velocities?: JointConfig
  /** Joint accelerations (optional) */
  accelerations?: JointConfig
}

export interface Trajectory {
  /** Name/identifier */
  name?: string
  /** Duration in seconds */
  duration: number
  /** Trajectory points */
  points: TrajectoryPoint[]
}

// ============================================================================
// Sequence Types
// ============================================================================

export type SequenceStepType = 
  | 'home'
  | 'moveTo'
  | 'moveJoints'
  | 'approach'
  | 'followPath'
  | 'grasp'
  | 'release'
  | 'wait'

export interface BaseSequenceStep {
  type: SequenceStepType
  id?: string
}

export interface HomeStep extends BaseSequenceStep {
  type: 'home'
}

export interface MoveToStep extends BaseSequenceStep {
  type: 'moveTo'
  pose: Pose
  options?: MoveOptions
}

export interface MoveJointsStep extends BaseSequenceStep {
  type: 'moveJoints'
  joints: JointConfig
  options?: MoveOptions
}

export interface ApproachStep extends BaseSequenceStep {
  type: 'approach'
  pose: Pose
  options?: ApproachOptions
}

export interface FollowPathStep extends BaseSequenceStep {
  type: 'followPath'
  waypoints: Pose[]
  options?: PathOptions
}

export interface GraspStep extends BaseSequenceStep {
  type: 'grasp'
  force?: number
  options?: GraspOptions
}

export interface ReleaseStep extends BaseSequenceStep {
  type: 'release'
}

export interface WaitStep extends BaseSequenceStep {
  type: 'wait'
  duration: number
}

export type SequenceStep = 
  | HomeStep
  | MoveToStep
  | MoveJointsStep
  | ApproachStep
  | FollowPathStep
  | GraspStep
  | ReleaseStep
  | WaitStep

// ============================================================================
// Result Types
// ============================================================================

export type SequenceErrorType = 
  | 'unreachable'
  | 'collision'
  | 'timeout'
  | 'gripper_failure'
  | 'joint_limit'
  | 'cancelled'
  | 'unknown'

export interface SequenceError {
  type: SequenceErrorType
  message: string
  step?: number
  pose?: Pose
  details?: Record<string, unknown>
}

export interface SequenceResult {
  success: boolean
  completedSteps: number
  totalSteps: number
  duration: number
  error?: SequenceError
}

export interface StepResult {
  success: boolean
  trajectory?: Trajectory
  error?: SequenceError
}

// ============================================================================
// Robot Types
// ============================================================================

export type RobotType = 'arm' | 'mobile' | 'quadruped' | 'humanoid' | 'unknown'

export interface JointInfo {
  name: string
  type: 'revolute' | 'prismatic' | 'fixed'
  limits?: {
    lower?: number
    upper?: number
    velocity?: number
    effort?: number
  }
  axis?: Position
}

export interface Robot {
  name: string
  type: RobotType
  joints: JointInfo[]
  homePosition: JointConfig
  /** Tool center point offset from end effector */
  tcpOffset?: Pose
  /** Whether robot has a gripper */
  hasGripper?: boolean
  /** Gripper max width */
  gripperMaxWidth?: number
}

// ============================================================================
// Executor Types
// ============================================================================

export interface ExecutorContext {
  robot: Robot
  currentJoints: JointConfig
  simulation?: SimulationInterface
}

export interface SimulationInterface {
  step(dt: number): void
  setJoints(joints: JointConfig): void
  getJoints(): JointConfig
  checkCollision(): boolean
  setGripperWidth(width: number): void
  getGripperWidth(): number
  getGripperForce(): number
}

// ============================================================================
// IK Types (Phase 1 integration)
// ============================================================================

export interface IKSolution {
  joints: JointConfig
  isValid: boolean
  fitness?: number
}

export interface IKSolver {
  solve(pose: Pose, currentJoints?: JointConfig): IKSolution[]
  getReachability?(pose: Pose): { reachable: boolean; distance?: number }
}
