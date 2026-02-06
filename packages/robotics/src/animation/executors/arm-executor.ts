/**
 * ArmExecutor - Executor for serial manipulators
 */

import {
  RobotType,
  Pose,
  JointConfig,
  Trajectory,
  ExecutorContext,
  MoveOptions,
  PathOptions,
  GraspOptions,
  IKSolver
} from '../types'
import { BaseExecutor } from './base-executor'
import { createSolver } from '../../kinematics/solver-factory'

export class ArmExecutor extends BaseExecutor {
  private ikSolver?: IKSolver

  getType(): RobotType {
    return 'arm'
  }

  async planMoveTo(
    context: ExecutorContext,
    pose: Pose,
    options?: MoveOptions
  ): Promise<Trajectory> {
    // Get IK solver for this robot
    const solver = this.getSolver(context)
    
    // Solve IK
    const solutions = solver.solve(pose, context.currentJoints)
    
    if (solutions.length === 0 || !solutions[0].isValid) {
      throw new Error(`Pose unreachable: IK failed for position [${pose.position.join(', ')}]`)
    }

    // Select best solution (closest to current)
    const targetJoints = this.selectBestSolution(solutions, context.currentJoints)

    // Validate joint limits
    this.validateJointLimits(context, targetJoints)

    // Plan trajectory
    return this.planMoveJoints(context, targetJoints, options)
  }

  async planMoveJoints(
    context: ExecutorContext,
    joints: JointConfig,
    options?: MoveOptions
  ): Promise<Trajectory> {
    // Validate joint count
    if (joints.length !== context.robot.joints.length) {
      throw new Error(`Joint count mismatch: expected ${context.robot.joints.length}, got ${joints.length}`)
    }

    // Validate joint limits
    this.validateJointLimits(context, joints)

    // Get joint velocity limits
    const jointVelocityLimits = context.robot.joints.map(j => j.limits?.velocity ?? 3.0)

    // Choose interpolation method
    const interpolation = options?.interpolation ?? 'cubic'

    switch (interpolation) {
      case 'linear':
        return this.planner.interpolateLinear(context.currentJoints, joints, {
          maxVelocity: options?.maxVelocity,
          maxAcceleration: options?.maxAcceleration,
          jointVelocityLimits
        })
      case 'quintic':
        return this.planner.interpolateQuintic(context.currentJoints, joints, {
          maxVelocity: options?.maxVelocity,
          maxAcceleration: options?.maxAcceleration,
          jointVelocityLimits
        })
      case 'cubic':
      default:
        return this.planner.interpolateCubic(context.currentJoints, joints, {
          maxVelocity: options?.maxVelocity,
          maxAcceleration: options?.maxAcceleration,
          jointVelocityLimits
        })
    }
  }

  async planFollowPath(
    context: ExecutorContext,
    waypoints: Pose[],
    options?: PathOptions
  ): Promise<Trajectory> {
    if (waypoints.length === 0) {
      return { duration: 0, points: [] }
    }

    // Convert waypoints to joint configurations
    const solver = this.getSolver(context)
    const jointWaypoints: JointConfig[] = []
    let currentJoints = [...context.currentJoints]

    for (const waypoint of waypoints) {
      const solutions = solver.solve(waypoint, currentJoints)
      
      if (solutions.length === 0 || !solutions[0].isValid) {
        throw new Error(`Waypoint unreachable: position [${waypoint.position.join(', ')}]`)
      }

      const targetJoints = this.selectBestSolution(solutions, currentJoints)
      jointWaypoints.push(targetJoints)
      currentJoints = targetJoints
    }

    // Plan path through joint waypoints
    return this.planner.planPath(jointWaypoints, {
      maxVelocity: options?.maxVelocity,
      maxAcceleration: options?.maxAcceleration,
      blendRadius: options?.blendRadius,
      constantVelocity: options?.constantVelocity
    })
  }

  async planHome(context: ExecutorContext): Promise<Trajectory> {
    return this.planMoveJoints(context, context.robot.homePosition)
  }

  async executeGrasp(
    context: ExecutorContext,
    force?: number,
    options?: GraspOptions
  ): Promise<boolean> {
    if (!context.robot.hasGripper) {
      return false
    }

    if (context.simulation) {
      // Close gripper gradually
      const steps = 10
      const maxWidth = context.robot.gripperMaxWidth || 0.08
      
      for (let i = 0; i < steps; i++) {
        const width = maxWidth * (1 - (i + 1) / steps)
        context.simulation.setGripperWidth(width)
        context.simulation.step(0.01)
      }

      // Check if grasp was successful (force detected)
      // Return true if gripper closed (indicates grasp attempt)
      const finalWidth = context.simulation.getGripperWidth()
      return finalWidth < maxWidth * 0.5 // Closed more than halfway
    }

    return true
  }

  async executeRelease(context: ExecutorContext): Promise<void> {
    if (!context.robot.hasGripper) {
      return
    }

    if (context.simulation) {
      const maxWidth = context.robot.gripperMaxWidth || 0.08
      context.simulation.setGripperWidth(maxWidth)
      context.simulation.step(0.01)
    }
  }

  // ===========================================================================
  // Private Methods
  // ===========================================================================

  private getSolver(context: ExecutorContext): IKSolver {
    if (!this.ikSolver) {
      this.ikSolver = createSolver(context.robot)
    }
    return this.ikSolver
  }

  private selectBestSolution(
    solutions: { joints: JointConfig; isValid: boolean; fitness?: number }[],
    currentJoints: JointConfig
  ): JointConfig {
    // Filter valid solutions
    const validSolutions = solutions.filter(s => s.isValid)
    
    if (validSolutions.length === 0) {
      throw new Error('No valid IK solutions')
    }

    // Find solution closest to current configuration
    let bestSolution = validSolutions[0]
    let bestDistance = this.jointDistance(bestSolution.joints, currentJoints)

    for (let i = 1; i < validSolutions.length; i++) {
      const dist = this.jointDistance(validSolutions[i].joints, currentJoints)
      if (dist < bestDistance) {
        bestDistance = dist
        bestSolution = validSolutions[i]
      }
    }

    return bestSolution.joints
  }

  private jointDistance(a: JointConfig, b: JointConfig): number {
    return a.reduce((sum, val, i) => sum + Math.abs(val - b[i]), 0)
  }

  private validateJointLimits(context: ExecutorContext, joints: JointConfig): void {
    for (let i = 0; i < joints.length; i++) {
      const limits = context.robot.joints[i].limits
      if (limits) {
        const lower = limits.lower ?? -Infinity
        const upper = limits.upper ?? Infinity
        if (joints[i] < lower || joints[i] > upper) {
          throw new Error(
            `Joint ${i} (${context.robot.joints[i].name}) value ${joints[i].toFixed(3)} ` +
            `exceeds limits [${lower.toFixed(3)}, ${upper.toFixed(3)}]`
          )
        }
      }
    }
  }
}
