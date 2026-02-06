/**
 * SequenceAnimator - High-level motion primitive API
 * 
 * Provides a unified interface for controlling any robot type
 * through intuitive motion primitives and fluent sequence building.
 */

import { EventEmitter } from 'events'
import {
  Robot,
  RobotType,
  Pose,
  JointConfig,
  MoveOptions,
  PathOptions,
  GraspOptions,
  SimulationInterface,
  SequenceStep,
  Trajectory
} from './types'
import { SequenceBuilder, SequenceExecutor } from './sequence-builder'
import { TrajectoryPlanner } from './trajectory-planner'
import { BaseExecutor, createExecutor } from './executors'
import { createSolver } from '../kinematics/solver-factory'

export class SequenceAnimator extends EventEmitter implements SequenceExecutor {
  private robot: Robot
  private simulation?: SimulationInterface
  private executor: BaseExecutor
  private planner: TrajectoryPlanner
  private currentJoints: JointConfig
  private gripperClosed: boolean = false
  private moving: boolean = false
  private cancelled: boolean = false

  constructor(robot: Robot, simulation?: SimulationInterface) {
    super()
    this.robot = robot
    this.simulation = simulation
    this.currentJoints = [...robot.homePosition]
    this.planner = new TrajectoryPlanner()
    this.executor = createExecutor(robot.type)

    // Initialize simulation if provided
    if (simulation) {
      simulation.setJoints(this.currentJoints)
    }
  }

  // ===========================================================================
  // State Accessors
  // ===========================================================================

  getRobotType(): RobotType {
    return this.robot.type
  }

  getCurrentJoints(): JointConfig {
    return [...this.currentJoints]
  }

  getCurrentPose(): Pose {
    // Compute forward kinematics to get current pose
    // For now, return a placeholder
    return { position: [0, 0, 0] }
  }

  isGripperClosed(): boolean {
    return this.gripperClosed
  }

  isMoving(): boolean {
    return this.moving
  }

  isCancelled(): boolean {
    return this.cancelled
  }

  // ===========================================================================
  // Motion Primitives
  // ===========================================================================

  /**
   * Move to a Cartesian pose
   */
  async moveTo(pose: Pose, options?: MoveOptions): Promise<void> {
    this.cancelled = false
    this.moving = true
    this.emit('motionStart', { type: 'moveTo', pose })

    try {
      const context = this.createContext()
      const trajectory = await this.executor.planMoveTo(context, pose, options)
      await this.executeTrajectory(trajectory, options)
      this.emit('motionComplete', { type: 'moveTo', pose })
    } catch (e) {
      this.emit('motionError', e)
      throw e
    } finally {
      this.moving = false
    }
  }

  /**
   * Move to joint configuration
   */
  async moveJoints(joints: JointConfig, options?: MoveOptions): Promise<void> {
    this.cancelled = false
    this.moving = true
    this.emit('motionStart', { type: 'moveJoints', joints })

    try {
      // Validate joint count
      if (joints.length !== this.robot.joints.length) {
        throw new Error(`Joint count mismatch: expected ${this.robot.joints.length}, got ${joints.length}`)
      }

      // Validate joint limits
      for (let i = 0; i < joints.length; i++) {
        const limits = this.robot.joints[i].limits
        if (limits) {
          const lower = limits.lower ?? -Infinity
          const upper = limits.upper ?? Infinity
          if (joints[i] < lower || joints[i] > upper) {
            throw new Error(`Joint ${i} value ${joints[i]} exceeds limits [${lower}, ${upper}]`)
          }
        }
      }

      const context = this.createContext()
      const trajectory = await this.executor.planMoveJoints(context, joints, options)
      await this.executeTrajectory(trajectory, options)
      this.emit('motionComplete', { type: 'moveJoints', joints })
    } catch (e) {
      this.emit('motionError', e)
      throw e
    } finally {
      this.moving = false
    }
  }

  /**
   * Follow a path through waypoints
   */
  async followPath(waypoints: Pose[], options?: PathOptions): Promise<void> {
    if (waypoints.length === 0) return

    this.cancelled = false
    this.moving = true
    this.emit('motionStart', { type: 'followPath', waypoints })

    try {
      const context = this.createContext()
      const trajectory = await this.executor.planFollowPath(context, waypoints, options)
      await this.executeTrajectory(trajectory, options)
      this.emit('motionComplete', { type: 'followPath', waypoints })
    } catch (e) {
      this.emit('motionError', e)
      throw e
    } finally {
      this.moving = false
    }
  }

  /**
   * Close gripper to grasp object
   */
  async grasp(force?: number, options?: GraspOptions): Promise<boolean> {
    if (!this.robot.hasGripper) {
      return false
    }

    this.emit('motionStart', { type: 'grasp', force })

    try {
      const context = this.createContext()
      const success = await this.executor.executeGrasp(context, force, options)
      this.gripperClosed = true
      
      if (this.simulation) {
        this.simulation.setGripperWidth(0.01) // Nearly closed
      }

      this.emit('motionComplete', { type: 'grasp', success })
      return success
    } catch (e) {
      this.emit('motionError', e)
      throw e
    }
  }

  /**
   * Open gripper to release object
   */
  async release(): Promise<void> {
    if (!this.robot.hasGripper) {
      return
    }

    this.emit('motionStart', { type: 'release' })

    try {
      const context = this.createContext()
      await this.executor.executeRelease(context)
      this.gripperClosed = false

      if (this.simulation) {
        this.simulation.setGripperWidth(this.robot.gripperMaxWidth || 0.08)
      }

      this.emit('motionComplete', { type: 'release' })
    } catch (e) {
      this.emit('motionError', e)
      throw e
    }
  }

  /**
   * Return to home position
   */
  async home(): Promise<void> {
    this.cancelled = false
    this.moving = true
    this.emit('motionStart', { type: 'home' })

    try {
      const context = this.createContext()
      const trajectory = await this.executor.planHome(context)
      await this.executeTrajectory(trajectory)
      this.currentJoints = [...this.robot.homePosition]
      this.emit('motionComplete', { type: 'home' })
    } catch (e) {
      this.emit('motionError', e)
      throw e
    } finally {
      this.moving = false
    }
  }

  /**
   * Stop all motion immediately
   */
  stop(): void {
    this.cancelled = true
    this.executor.cancel()
  }

  // ===========================================================================
  // Sequence Builder
  // ===========================================================================

  /**
   * Create a fluent sequence builder
   */
  createSequence(): SequenceBuilder {
    return new SequenceBuilder(this)
  }

  // ===========================================================================
  // SequenceExecutor Implementation
  // ===========================================================================

  async executeStep(step: SequenceStep): Promise<void> {
    switch (step.type) {
      case 'home':
        await this.home()
        break
      case 'moveTo':
        await this.moveTo(step.pose, step.options)
        break
      case 'moveJoints':
        await this.moveJoints(step.joints, step.options)
        break
      case 'approach':
        await this.executeApproach(step.pose, step.options)
        break
      case 'followPath':
        await this.followPath(step.waypoints, step.options)
        break
      case 'grasp':
        await this.grasp(step.force, step.options)
        break
      case 'release':
        await this.release()
        break
      case 'wait':
        await this.wait(step.duration)
        break
    }
  }

  emitStepComplete(step: SequenceStep, stepNumber: number): void {
    this.emit('stepComplete', { step, stepNumber })
  }

  // ===========================================================================
  // Private Methods
  // ===========================================================================

  private createContext() {
    return {
      robot: this.robot,
      currentJoints: [...this.currentJoints],
      simulation: this.simulation
    }
  }

  private async executeTrajectory(trajectory: Trajectory, options?: MoveOptions): Promise<void> {
    const checkCollision = options?.checkCollision ?? false
    const timeout = options?.timeout

    const startTime = Date.now()

    for (const point of trajectory.points) {
      if (this.cancelled) {
        throw new Error('Motion cancelled')
      }

      // Check timeout
      if (timeout && (Date.now() - startTime) > timeout) {
        throw new Error('Motion timeout')
      }

      // Update joint positions
      this.currentJoints = [...point.positions]

      if (this.simulation) {
        this.simulation.setJoints(this.currentJoints)
        
        try {
          this.simulation.step(point.time)
        } catch (e) {
          // Ignore step errors unless collision checking enabled
          if (checkCollision) throw e
        }

        // Check collisions
        if (checkCollision && this.simulation.checkCollision()) {
          throw new Error('Collision detected during motion')
        }
      }

      // Small delay for simulation
      await this.microDelay()
    }
  }

  private async executeApproach(pose: Pose, options?: any): Promise<void> {
    const approachDistance = options?.approachDistance ?? 0.05
    const approachDirection = options?.approachDirection ?? [0, 0, 1]

    // Calculate approach pose
    const approachPose: Pose = {
      position: [
        pose.position[0] + approachDirection[0] * approachDistance,
        pose.position[1] + approachDirection[1] * approachDistance,
        pose.position[2] + approachDirection[2] * approachDistance
      ],
      orientation: pose.orientation
    }

    await this.moveTo(approachPose, options)
  }

  private async wait(ms: number): Promise<void> {
    return new Promise(resolve => setTimeout(resolve, ms))
  }

  private async microDelay(): Promise<void> {
    return new Promise(resolve => setImmediate(resolve))
  }
}
