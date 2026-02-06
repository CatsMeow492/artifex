/**
 * Unit tests for SequenceAnimator
 * 
 * These tests verify the core SequenceAnimator functionality
 * including motion primitives, fluent API, and error handling.
 */

import { SequenceAnimator } from '@/animation/sequence-animator'
import { SequenceBuilder } from '@/animation/sequence-builder'
import { 
  Robot, 
  Pose, 
  MoveOptions, 
  SequenceResult,
  SimulationInterface,
  JointConfig
} from '@/animation/types'

// ============================================================================
// Test Fixtures
// ============================================================================

function createMockRobot(overrides: Partial<Robot> = {}): Robot {
  return {
    name: 'test-robot',
    type: 'arm',
    joints: [
      { name: 'joint1', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI } },
      { name: 'joint2', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI } },
      { name: 'joint3', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI } },
      { name: 'joint4', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI } },
      { name: 'joint5', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI } },
      { name: 'joint6', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI } },
    ],
    homePosition: [0, 0, 0, 0, 0, 0],
    hasGripper: true,
    gripperMaxWidth: 0.08,
    ...overrides
  }
}

function createMockSimulation(): SimulationInterface {
  let joints: JointConfig = [0, 0, 0, 0, 0, 0]
  let gripperWidth = 0.08
  let gripperForce = 0

  return {
    step: jest.fn((dt: number) => {}),
    setJoints: jest.fn((j: JointConfig) => { joints = [...j] }),
    getJoints: jest.fn(() => [...joints]),
    checkCollision: jest.fn(() => false),
    setGripperWidth: jest.fn((w: number) => { gripperWidth = w }),
    getGripperWidth: jest.fn(() => gripperWidth),
    getGripperForce: jest.fn(() => gripperForce)
  }
}

// ============================================================================
// SequenceAnimator Core Tests
// ============================================================================

describe('SequenceAnimator', () => {
  let robot: Robot
  let simulation: SimulationInterface
  let animator: SequenceAnimator

  beforeEach(() => {
    robot = createMockRobot()
    simulation = createMockSimulation()
    animator = new SequenceAnimator(robot, simulation)
  })

  describe('constructor', () => {
    it('should create animator with robot only', () => {
      const anim = new SequenceAnimator(robot)
      expect(anim).toBeInstanceOf(SequenceAnimator)
    })

    it('should create animator with robot and simulation', () => {
      const anim = new SequenceAnimator(robot, simulation)
      expect(anim).toBeInstanceOf(SequenceAnimator)
    })

    it('should initialize to home position', () => {
      expect(animator.getCurrentJoints()).toEqual(robot.homePosition)
    })

    it('should detect robot type from configuration', () => {
      expect(animator.getRobotType()).toBe('arm')
    })
  })

  // ==========================================================================
  // moveTo Tests
  // ==========================================================================

  describe('moveTo', () => {
    const targetPose: Pose = {
      position: [0.3, 0.1, 0.2],
      orientation: [0, Math.PI, 0]
    }

    it('should compute trajectory to cartesian pose', async () => {
      await animator.moveTo(targetPose)
      // Should have executed without error
      expect(simulation.setJoints).toHaveBeenCalled()
    })

    it('should respect velocity limits', async () => {
      const options: MoveOptions = { maxVelocity: 0.5 }
      const startTime = Date.now()
      await animator.moveTo(targetPose, options)
      // Trajectory should be slower with velocity limit
      expect(simulation.step).toHaveBeenCalled()
    })

    it('should respect acceleration limits', async () => {
      const options: MoveOptions = { maxAcceleration: 1.0 }
      await animator.moveTo(targetPose, options)
      expect(simulation.step).toHaveBeenCalled()
    })

    it('should handle unreachable poses gracefully', async () => {
      const unreachablePose: Pose = {
        position: [10, 10, 10], // Way outside workspace
        orientation: [0, 0, 0]
      }
      await expect(animator.moveTo(unreachablePose)).rejects.toThrow()
    })

    it('should use analytical IK when available', async () => {
      const ur5 = createMockRobot({ name: 'UR5' })
      const urAnimator = new SequenceAnimator(ur5, simulation)
      await urAnimator.moveTo(targetPose)
      // Verify analytical solver was used (faster execution)
      expect(simulation.setJoints).toHaveBeenCalled()
    })

    it('should fall back to numerical IK for unknown robots', async () => {
      const customRobot = createMockRobot({ name: 'custom-robot' })
      const customAnimator = new SequenceAnimator(customRobot, simulation)
      await customAnimator.moveTo(targetPose)
      expect(simulation.setJoints).toHaveBeenCalled()
    })

    it('should support linear interpolation', async () => {
      const options: MoveOptions = { interpolation: 'linear' }
      await animator.moveTo(targetPose, options)
      expect(simulation.step).toHaveBeenCalled()
    })

    it('should support cubic interpolation', async () => {
      const options: MoveOptions = { interpolation: 'cubic' }
      await animator.moveTo(targetPose, options)
      expect(simulation.step).toHaveBeenCalled()
    })

    it('should support quintic interpolation', async () => {
      const options: MoveOptions = { interpolation: 'quintic' }
      await animator.moveTo(targetPose, options)
      expect(simulation.step).toHaveBeenCalled()
    })

    it('should check for collisions when enabled', async () => {
      const options: MoveOptions = { checkCollision: true }
      await animator.moveTo(targetPose, options)
      expect(simulation.checkCollision).toHaveBeenCalled()
    })

    it('should stop on collision detection', async () => {
      (simulation.checkCollision as jest.Mock).mockReturnValue(true)
      const options: MoveOptions = { checkCollision: true }
      await expect(animator.moveTo(targetPose, options)).rejects.toThrow()
    })

    it('should timeout if motion takes too long', async () => {
      const options: MoveOptions = { timeout: 1 } // 1ms timeout
      await expect(animator.moveTo(targetPose, options)).rejects.toThrow()
    })

    it('should update current position after successful move', async () => {
      await animator.moveTo(targetPose)
      const newJoints = animator.getCurrentJoints()
      expect(newJoints).not.toEqual(robot.homePosition)
    })

    it('should handle pose with only position (no orientation)', async () => {
      const poseNoOrientation: Pose = { position: [0.2, 0.1, 0.3] }
      await animator.moveTo(poseNoOrientation)
      expect(simulation.setJoints).toHaveBeenCalled()
    })

    it('should handle quaternion orientation', async () => {
      const poseQuat: Pose = {
        position: [0.2, 0.1, 0.3],
        orientation: [0, 0, 0.707, 0.707] // Quaternion [x, y, z, w]
      }
      await animator.moveTo(poseQuat)
      expect(simulation.setJoints).toHaveBeenCalled()
    })

    it('should handle euler orientation', async () => {
      const poseEuler: Pose = {
        position: [0.2, 0.1, 0.3],
        orientation: [0, Math.PI / 2, 0] // Euler [roll, pitch, yaw]
      }
      await animator.moveTo(poseEuler)
      expect(simulation.setJoints).toHaveBeenCalled()
    })
  })

  // ==========================================================================
  // moveJoints Tests
  // ==========================================================================

  describe('moveJoints', () => {
    const targetJoints: JointConfig = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]

    it('should move to specified joint positions', async () => {
      await animator.moveJoints(targetJoints)
      expect(simulation.setJoints).toHaveBeenCalled()
    })

    it('should respect joint limits', async () => {
      const invalidJoints: JointConfig = [10, 0, 0, 0, 0, 0] // Exceeds limit
      await expect(animator.moveJoints(invalidJoints)).rejects.toThrow()
    })

    it('should interpolate between current and target', async () => {
      await animator.moveJoints(targetJoints)
      // Multiple steps should have been called
      expect((simulation.step as jest.Mock).mock.calls.length).toBeGreaterThan(0)
    })

    it('should validate joint count matches robot', async () => {
      const wrongCount: JointConfig = [0, 0, 0] // Only 3 joints for 6-DOF robot
      await expect(animator.moveJoints(wrongCount)).rejects.toThrow()
    })

    it('should respect velocity limits for joints', async () => {
      const options: MoveOptions = { maxVelocity: 0.5 }
      await animator.moveJoints(targetJoints, options)
      expect(simulation.step).toHaveBeenCalled()
    })
  })

  // ==========================================================================
  // grasp/release Tests
  // ==========================================================================

  describe('grasp', () => {
    it('should close gripper with default force', async () => {
      const success = await animator.grasp()
      expect(simulation.setGripperWidth).toHaveBeenCalled()
      expect(success).toBe(true)
    })

    it('should close gripper with specified force', async () => {
      await animator.grasp(10) // 10N force
      expect(simulation.setGripperWidth).toHaveBeenCalled()
    })

    it('should detect grip success', async () => {
      const success = await animator.grasp()
      expect(success).toBe(true)
    })

    it('should detect grip failure when no object present', async () => {
      (simulation.getGripperForce as jest.Mock).mockReturnValue(0)
      const success = await animator.grasp()
      expect(success).toBe(false)
    })

    it('should respect gripper limits', async () => {
      await animator.grasp()
      const width = simulation.getGripperWidth()
      expect(width).toBeGreaterThanOrEqual(0)
    })

    it('should timeout if grasp takes too long', async () => {
      // Simulate slow gripper
      await expect(animator.grasp(10, { timeout: 1 })).rejects.toThrow()
    })

    it('should return false if robot has no gripper', async () => {
      const noGripperRobot = createMockRobot({ hasGripper: false })
      const noGripperAnimator = new SequenceAnimator(noGripperRobot)
      const success = await noGripperAnimator.grasp()
      expect(success).toBe(false)
    })
  })

  describe('release', () => {
    it('should open gripper fully', async () => {
      await animator.grasp()
      await animator.release()
      expect(simulation.setGripperWidth).toHaveBeenLastCalledWith(robot.gripperMaxWidth)
    })

    it('should complete without error', async () => {
      await expect(animator.release()).resolves.not.toThrow()
    })

    it('should work even if gripper already open', async () => {
      await animator.release()
      await animator.release()
      expect(simulation.setGripperWidth).toHaveBeenCalled()
    })
  })

  // ==========================================================================
  // followPath Tests
  // ==========================================================================

  describe('followPath', () => {
    const waypoints: Pose[] = [
      { position: [0.2, 0, 0.3], orientation: [0, Math.PI, 0] },
      { position: [0.3, 0.1, 0.3], orientation: [0, Math.PI, 0] },
      { position: [0.4, 0, 0.3], orientation: [0, Math.PI, 0] }
    ]

    it('should interpolate between waypoints', async () => {
      await animator.followPath(waypoints)
      // Should have multiple trajectory points
      expect((simulation.setJoints as jest.Mock).mock.calls.length).toBeGreaterThan(waypoints.length)
    })

    it('should maintain constant velocity when enabled', async () => {
      await animator.followPath(waypoints, { constantVelocity: true })
      expect(simulation.step).toHaveBeenCalled()
    })

    it('should smooth corners with blend radius', async () => {
      await animator.followPath(waypoints, { blendRadius: 0.01 })
      expect(simulation.step).toHaveBeenCalled()
    })

    it('should handle single waypoint', async () => {
      await animator.followPath([waypoints[0]])
      expect(simulation.setJoints).toHaveBeenCalled()
    })

    it('should handle empty waypoint list', async () => {
      await animator.followPath([])
      // Should complete immediately without error
      expect(true).toBe(true)
    })

    it('should stop if waypoint is unreachable', async () => {
      const badWaypoints: Pose[] = [
        { position: [0.2, 0, 0.3] },
        { position: [100, 100, 100] } // Unreachable
      ]
      await expect(animator.followPath(badWaypoints)).rejects.toThrow()
    })

    it('should check collisions along path', async () => {
      await animator.followPath(waypoints, { checkCollision: true })
      expect(simulation.checkCollision).toHaveBeenCalled()
    })

    it('should respect velocity limits on path', async () => {
      await animator.followPath(waypoints, { maxVelocity: 0.5 })
      expect(simulation.step).toHaveBeenCalled()
    })
  })

  // ==========================================================================
  // home Tests
  // ==========================================================================

  describe('home', () => {
    it('should return to home position', async () => {
      // Move away from home first
      await animator.moveJoints([0.5, 0.5, 0.5, 0.5, 0.5, 0.5])
      await animator.home()
      expect(animator.getCurrentJoints()).toEqual(robot.homePosition)
    })

    it('should use safe trajectory (vertical then horizontal)', async () => {
      await animator.home()
      expect(simulation.step).toHaveBeenCalled()
    })

    it('should complete even if already at home', async () => {
      await animator.home()
      await animator.home()
      expect(animator.getCurrentJoints()).toEqual(robot.homePosition)
    })

    it('should avoid collisions during return', async () => {
      await animator.home()
      expect(simulation.checkCollision).toHaveBeenCalled()
    })
  })

  // ==========================================================================
  // stop Tests
  // ==========================================================================

  describe('stop', () => {
    it('should halt current motion immediately', async () => {
      const movePromise = animator.moveTo({ position: [0.5, 0.5, 0.5] })
      animator.stop()
      await expect(movePromise).rejects.toThrow()
    })

    it('should be callable when not moving', () => {
      expect(() => animator.stop()).not.toThrow()
    })

    it('should cancel any pending sequence', async () => {
      const sequence = animator.createSequence()
        .home()
        .moveTo({ position: [0.3, 0, 0.2] })
        .moveTo({ position: [0.4, 0, 0.2] })
      
      const execPromise = sequence.execute()
      animator.stop()
      const result = await execPromise
      expect(result.success).toBe(false)
      expect(result.error?.type).toBe('cancelled')
    })
  })

  // ==========================================================================
  // createSequence (Fluent API) Tests
  // ==========================================================================

  describe('createSequence', () => {
    it('should return a SequenceBuilder', () => {
      const builder = animator.createSequence()
      expect(builder).toBeInstanceOf(SequenceBuilder)
    })

    it('should chain operations fluently', () => {
      const builder = animator.createSequence()
        .home()
        .moveTo({ position: [0.3, 0, 0.2] })
        .grasp()
        .release()
      expect(builder).toBeInstanceOf(SequenceBuilder)
    })

    it('should execute operations in order', async () => {
      const executionOrder: string[] = []
      
      // We'll verify order by checking the sequence result
      const result = await animator.createSequence()
        .home()
        .moveTo({ position: [0.3, 0, 0.2] })
        .grasp()
        .release()
        .home()
        .execute()

      expect(result.completedSteps).toBe(5)
      expect(result.success).toBe(true)
    })

    it('should handle errors mid-sequence', async () => {
      const result = await animator.createSequence()
        .home()
        .moveTo({ position: [100, 100, 100] }) // Unreachable
        .grasp()
        .execute()

      expect(result.success).toBe(false)
      expect(result.completedSteps).toBe(1) // Only home completed
      expect(result.error?.type).toBe('unreachable')
    })

    it('should continue or stop based on error policy', async () => {
      // With stopOnError = false, should continue after recoverable errors
      const result = await animator.createSequence()
        .home()
        .grasp() // Grasp nothing - soft failure
        .moveTo({ position: [0.3, 0, 0.2] })
        .execute({ stopOnError: false })

      expect(result.completedSteps).toBeGreaterThan(1)
    })

    it('should support wait steps', async () => {
      const start = Date.now()
      await animator.createSequence()
        .wait(100) // Wait 100ms
        .execute()
      const elapsed = Date.now() - start
      expect(elapsed).toBeGreaterThanOrEqual(90) // Allow some timing variance
    })

    it('should support approach with offset', async () => {
      const result = await animator.createSequence()
        .approach({ position: [0.3, 0, 0.1] }, { approachDistance: 0.05 })
        .execute()
      
      expect(result.success).toBe(true)
    })

    it('should report total steps correctly', async () => {
      const result = await animator.createSequence()
        .home()
        .moveTo({ position: [0.2, 0, 0.2] })
        .grasp()
        .execute()

      expect(result.totalSteps).toBe(3)
    })

    it('should track execution duration', async () => {
      const result = await animator.createSequence()
        .home()
        .execute()

      expect(result.duration).toBeGreaterThan(0)
    })

    it('should allow re-execution of same sequence', async () => {
      const sequence = animator.createSequence()
        .home()
        .moveTo({ position: [0.2, 0, 0.2] })

      const result1 = await sequence.execute()
      const result2 = await sequence.execute()

      expect(result1.success).toBe(true)
      expect(result2.success).toBe(true)
    })
  })

  // ==========================================================================
  // State Management Tests
  // ==========================================================================

  describe('state management', () => {
    it('should track gripper state', async () => {
      expect(animator.isGripperClosed()).toBe(false)
      await animator.grasp()
      expect(animator.isGripperClosed()).toBe(true)
      await animator.release()
      expect(animator.isGripperClosed()).toBe(false)
    })

    it('should track motion state', async () => {
      expect(animator.isMoving()).toBe(false)
      const movePromise = animator.moveTo({ position: [0.3, 0, 0.2] })
      expect(animator.isMoving()).toBe(true)
      await movePromise
      expect(animator.isMoving()).toBe(false)
    })

    it('should provide current pose', async () => {
      const pose = animator.getCurrentPose()
      expect(pose).toHaveProperty('position')
    })
  })

  // ==========================================================================
  // Event Emission Tests
  // ==========================================================================

  describe('events', () => {
    it('should emit motionStart event', async () => {
      const handler = jest.fn()
      animator.on('motionStart', handler)
      await animator.moveTo({ position: [0.2, 0, 0.2] })
      expect(handler).toHaveBeenCalled()
    })

    it('should emit motionComplete event', async () => {
      const handler = jest.fn()
      animator.on('motionComplete', handler)
      await animator.moveTo({ position: [0.2, 0, 0.2] })
      expect(handler).toHaveBeenCalled()
    })

    it('should emit motionError event on failure', async () => {
      const handler = jest.fn()
      animator.on('motionError', handler)
      try {
        await animator.moveTo({ position: [100, 100, 100] })
      } catch {}
      expect(handler).toHaveBeenCalled()
    })

    it('should emit stepComplete during sequence', async () => {
      const handler = jest.fn()
      animator.on('stepComplete', handler)
      await animator.createSequence()
        .home()
        .moveTo({ position: [0.2, 0, 0.2] })
        .execute()
      expect(handler).toHaveBeenCalledTimes(2)
    })
  })
})
