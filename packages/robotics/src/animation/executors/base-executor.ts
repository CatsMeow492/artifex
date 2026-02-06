/**
 * BaseExecutor - Abstract base class for robot-type specific executors
 */

import {
  RobotType,
  Pose,
  JointConfig,
  Trajectory,
  ExecutorContext,
  MoveOptions,
  PathOptions,
  GraspOptions
} from '../types'
import { TrajectoryPlanner } from '../trajectory-planner'

export abstract class BaseExecutor {
  protected planner: TrajectoryPlanner
  protected cancelled: boolean = false

  constructor() {
    this.planner = new TrajectoryPlanner()
  }

  /**
   * Get the robot type this executor handles
   */
  abstract getType(): RobotType

  /**
   * Plan trajectory to Cartesian pose
   */
  abstract planMoveTo(
    context: ExecutorContext,
    pose: Pose,
    options?: MoveOptions
  ): Promise<Trajectory>

  /**
   * Plan trajectory to joint configuration
   */
  abstract planMoveJoints(
    context: ExecutorContext,
    joints: JointConfig,
    options?: MoveOptions
  ): Promise<Trajectory>

  /**
   * Plan trajectory through waypoints
   */
  abstract planFollowPath(
    context: ExecutorContext,
    waypoints: Pose[],
    options?: PathOptions
  ): Promise<Trajectory>

  /**
   * Plan trajectory to home position
   */
  abstract planHome(context: ExecutorContext): Promise<Trajectory>

  /**
   * Execute grasp operation
   */
  abstract executeGrasp(
    context: ExecutorContext,
    force?: number,
    options?: GraspOptions
  ): Promise<boolean>

  /**
   * Execute release operation
   */
  abstract executeRelease(context: ExecutorContext): Promise<void>

  /**
   * Execute a planned trajectory
   */
  async execute(
    context: ExecutorContext,
    trajectory: Trajectory,
    options?: MoveOptions
  ): Promise<void> {
    this.cancelled = false

    for (const point of trajectory.points) {
      if (this.cancelled) {
        throw new Error('Motion cancelled')
      }

      if (context.simulation) {
        context.simulation.setJoints(point.positions)
        context.simulation.step(point.time)

        if (options?.checkCollision && context.simulation.checkCollision()) {
          throw new Error('Collision detected')
        }
      }

      context.currentJoints = [...point.positions]
    }
  }

  /**
   * Cancel current motion
   */
  cancel(): void {
    this.cancelled = true
  }
}
