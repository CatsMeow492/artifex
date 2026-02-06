/**
 * SequenceBuilder - Fluent API for building motion sequences
 */

import {
  Pose,
  JointConfig,
  MoveOptions,
  ApproachOptions,
  PathOptions,
  GraspOptions,
  SequenceStep,
  SequenceResult,
  SequenceError
} from './types'

export interface ExecuteOptions {
  /** Stop on first error (default: true) */
  stopOnError?: boolean
}

export class SequenceBuilder {
  private steps: SequenceStep[] = []
  private executor: SequenceExecutor

  constructor(executor: SequenceExecutor) {
    this.executor = executor
  }

  /**
   * Return to home position
   */
  home(): this {
    this.steps.push({ type: 'home' })
    return this
  }

  /**
   * Move to a Cartesian pose
   */
  moveTo(pose: Pose, options?: MoveOptions): this {
    this.steps.push({ type: 'moveTo', pose, options })
    return this
  }

  /**
   * Move to joint configuration
   */
  moveJoints(joints: JointConfig, options?: MoveOptions): this {
    this.steps.push({ type: 'moveJoints', joints, options })
    return this
  }

  /**
   * Approach a target pose with offset
   */
  approach(pose: Pose, options?: ApproachOptions): this {
    this.steps.push({ type: 'approach', pose, options })
    return this
  }

  /**
   * Follow a path through waypoints
   */
  followPath(waypoints: Pose[], options?: PathOptions): this {
    this.steps.push({ type: 'followPath', waypoints, options })
    return this
  }

  /**
   * Close gripper to grasp
   */
  grasp(force?: number, options?: GraspOptions): this {
    this.steps.push({ type: 'grasp', force, options })
    return this
  }

  /**
   * Open gripper to release
   */
  release(): this {
    this.steps.push({ type: 'release' })
    return this
  }

  /**
   * Wait for specified duration
   */
  wait(ms: number): this {
    this.steps.push({ type: 'wait', duration: ms })
    return this
  }

  /**
   * Execute the sequence
   */
  async execute(options: ExecuteOptions = {}): Promise<SequenceResult> {
    const stopOnError = options.stopOnError ?? true
    const startTime = Date.now()
    let completedSteps = 0
    let error: SequenceError | undefined

    for (const step of this.steps) {
      try {
        await this.executor.executeStep(step)
        completedSteps++
        this.executor.emitStepComplete(step, completedSteps)
      } catch (e: any) {
        error = this.parseError(e, completedSteps)
        
        if (stopOnError) {
          break
        }
        completedSteps++
      }

      // Check if cancelled
      if (this.executor.isCancelled()) {
        error = {
          type: 'cancelled',
          message: 'Sequence was cancelled',
          step: completedSteps
        }
        break
      }
    }

    const duration = Date.now() - startTime

    return {
      success: completedSteps === this.steps.length && !error,
      completedSteps,
      totalSteps: this.steps.length,
      duration,
      error
    }
  }

  private parseError(e: any, step: number): SequenceError {
    const message = e.message || 'Unknown error'

    if (message.includes('unreachable') || message.includes('IK')) {
      return { type: 'unreachable', message, step }
    }
    if (message.includes('collision')) {
      return { type: 'collision', message, step }
    }
    if (message.includes('timeout')) {
      return { type: 'timeout', message, step }
    }
    if (message.includes('gripper')) {
      return { type: 'gripper_failure', message, step }
    }
    if (message.includes('limit')) {
      return { type: 'joint_limit', message, step }
    }

    return { type: 'unknown', message, step }
  }
}

/**
 * Interface for sequence execution (implemented by SequenceAnimator)
 */
export interface SequenceExecutor {
  executeStep(step: SequenceStep): Promise<void>
  isCancelled(): boolean
  emitStepComplete(step: SequenceStep, stepNumber: number): void
}
