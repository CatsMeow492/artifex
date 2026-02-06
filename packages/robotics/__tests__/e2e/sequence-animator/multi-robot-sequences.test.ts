/**
 * E2E tests for Multi-Robot Support
 * 
 * Tests SequenceAnimator across different robot types:
 * - Arm robots (serial manipulators)
 * - Quadrupeds (4-legged)
 * - Mobile bases (wheeled)
 */

import { SequenceAnimator } from '@/animation/sequence-animator'
import { 
  Robot, 
  Pose, 
  SimulationInterface,
  JointConfig,
  RobotType
} from '@/animation/types'

// ============================================================================
// Test Fixtures
// ============================================================================

function createArmRobot(): Robot {
  return {
    name: 'arm-robot',
    type: 'arm',
    joints: [
      { name: 'shoulder_pan', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI } },
      { name: 'shoulder_lift', type: 'revolute', limits: { lower: -Math.PI / 2, upper: Math.PI / 2 } },
      { name: 'elbow', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI } },
      { name: 'wrist_1', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI } },
      { name: 'wrist_2', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI } },
      { name: 'wrist_3', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI } },
    ],
    homePosition: [0, 0, 0, 0, 0, 0],
    hasGripper: true,
    gripperMaxWidth: 0.08
  }
}

function createQuadruped(): Robot {
  const joints = []
  for (const leg of ['fl', 'fr', 'bl', 'br']) {
    joints.push(
      { name: `${leg}_hip_yaw`, type: 'revolute' as const, limits: { lower: -0.5, upper: 0.5 } },
      { name: `${leg}_hip_pitch`, type: 'revolute' as const, limits: { lower: -1.0, upper: 1.0 } },
      { name: `${leg}_knee`, type: 'revolute' as const, limits: { lower: 0, upper: 2.0 } }
    )
  }

  return {
    name: 'quadruped-robot',
    type: 'quadruped',
    joints,
    homePosition: [
      0, 0.5, 1.0,  // FL
      0, 0.5, 1.0,  // FR
      0, 0.5, 1.0,  // BL
      0, 0.5, 1.0   // BR
    ],
    hasGripper: false
  }
}

function createMobileBase(): Robot {
  return {
    name: 'mobile-base',
    type: 'mobile',
    joints: [
      { name: 'left_wheel', type: 'revolute', limits: { velocity: 10.0 } },
      { name: 'right_wheel', type: 'revolute', limits: { velocity: 10.0 } },
    ],
    homePosition: [0, 0],
    hasGripper: false
  }
}

function createMockSimulation(robot: Robot): SimulationInterface {
  let joints = [...robot.homePosition]
  let gripperWidth = robot.gripperMaxWidth || 0

  return {
    step: jest.fn(),
    setJoints: jest.fn((j) => { joints = [...j] }),
    getJoints: jest.fn(() => [...joints]),
    checkCollision: jest.fn(() => false),
    setGripperWidth: jest.fn((w) => { gripperWidth = w }),
    getGripperWidth: jest.fn(() => gripperWidth),
    getGripperForce: jest.fn(() => 5)
  }
}

// ============================================================================
// Multi-Robot E2E Tests
// ============================================================================

describe('Multi-Robot Support', () => {
  // ==========================================================================
  // Arm Robot Tests
  // ==========================================================================

  describe('arm robot', () => {
    it('should animate arm robot', async () => {
      const robot = createArmRobot()
      const simulation = createMockSimulation(robot)
      const animator = new SequenceAnimator(robot, simulation)

      expect(animator.getRobotType()).toBe('arm')

      const result = await animator.createSequence()
        .home()
        .moveTo({ position: [0.3, 0.1, 0.2] })
        .moveTo({ position: [0.4, 0, 0.3] })
        .home()
        .execute()

      expect(result.success).toBe(true)
    })

    it('should support arm-specific operations', async () => {
      const robot = createArmRobot()
      const simulation = createMockSimulation(robot)
      const animator = new SequenceAnimator(robot, simulation)

      // Grasp/release only works for arms with grippers
      await animator.grasp(10)
      await animator.release()

      expect(simulation.setGripperWidth).toHaveBeenCalled()
    })

    it('should use IK for Cartesian movements', async () => {
      const robot = createArmRobot()
      const simulation = createMockSimulation(robot)
      const animator = new SequenceAnimator(robot, simulation)

      await animator.moveTo({ position: [0.3, 0.1, 0.2] })

      // Should have computed joint positions
      expect(simulation.setJoints).toHaveBeenCalled()
    })

    it('should support joint-space movements', async () => {
      const robot = createArmRobot()
      const simulation = createMockSimulation(robot)
      const animator = new SequenceAnimator(robot, simulation)

      await animator.moveJoints([0.5, 0.3, 0.2, 0.1, 0.4, 0.2])

      expect(simulation.setJoints).toHaveBeenCalled()
    })
  })

  // ==========================================================================
  // Quadruped Tests
  // ==========================================================================

  describe('quadruped (walk)', () => {
    it('should animate quadruped', async () => {
      const robot = createQuadruped()
      const simulation = createMockSimulation(robot)
      const animator = new SequenceAnimator(robot, simulation)

      expect(animator.getRobotType()).toBe('quadruped')

      const result = await animator.createSequence()
        .home() // Stand
        .moveTo({ position: [1, 0, 0] }) // Walk forward 1m
        .home()
        .execute()

      expect(result.success).toBe(true)
    })

    it('should generate walk gait', async () => {
      const robot = createQuadruped()
      const simulation = createMockSimulation(robot)
      const animator = new SequenceAnimator(robot, simulation)

      await animator.moveTo({ position: [0.5, 0, 0] })

      // Multiple joint updates for walk cycle
      expect((simulation.setJoints as jest.Mock).mock.calls.length).toBeGreaterThan(10)
    })

    it('should handle turn in place', async () => {
      const robot = createQuadruped()
      const simulation = createMockSimulation(robot)
      const animator = new SequenceAnimator(robot, simulation)

      await animator.moveTo({ 
        position: [0, 0, 0], 
        orientation: [0, 0, Math.PI / 2] 
      })

      expect(simulation.setJoints).toHaveBeenCalled()
    })

    it('should support sit/stand transitions', async () => {
      const robot = createQuadruped()
      const simulation = createMockSimulation(robot)
      const animator = new SequenceAnimator(robot, simulation)

      // Home is standing position
      await animator.home()
      expect(animator.getCurrentJoints()).toEqual(robot.homePosition)
    })

    it('should maintain balance during walk', async () => {
      const robot = createQuadruped()
      const simulation = createMockSimulation(robot)
      const animator = new SequenceAnimator(robot, simulation)

      await animator.moveTo({ position: [1, 0, 0] })

      // All joint values should be valid
      const joints = animator.getCurrentJoints()
      expect(joints.every(j => !isNaN(j))).toBe(true)
    })
  })

  // ==========================================================================
  // Mobile Base Tests
  // ==========================================================================

  describe('mobile base', () => {
    it('should animate mobile base', async () => {
      const robot = createMobileBase()
      const simulation = createMockSimulation(robot)
      const animator = new SequenceAnimator(robot, simulation)

      expect(animator.getRobotType()).toBe('mobile')

      const result = await animator.createSequence()
        .home()
        .moveTo({ position: [2, 0, 0] }) // Drive forward 2m
        .moveTo({ position: [2, 1, 0] }) // Turn and drive
        .home()
        .execute()

      expect(result.success).toBe(true)
    })

    it('should handle differential drive', async () => {
      const robot = createMobileBase()
      const simulation = createMockSimulation(robot)
      const animator = new SequenceAnimator(robot, simulation)

      await animator.moveTo({ position: [1, 0, 0] })

      expect(simulation.setJoints).toHaveBeenCalled()
    })

    it('should handle rotation in place', async () => {
      const robot = createMobileBase()
      const simulation = createMockSimulation(robot)
      const animator = new SequenceAnimator(robot, simulation)

      await animator.moveTo({ 
        position: [0, 0, 0], 
        orientation: [0, 0, Math.PI] // 180 degree turn
      })

      expect(simulation.setJoints).toHaveBeenCalled()
    })

    it('should follow path', async () => {
      const robot = createMobileBase()
      const simulation = createMockSimulation(robot)
      const animator = new SequenceAnimator(robot, simulation)

      await animator.followPath([
        { position: [1, 0, 0] },
        { position: [1, 1, 0] },
        { position: [0, 1, 0] },
        { position: [0, 0, 0] }
      ])

      expect((simulation.setJoints as jest.Mock).mock.calls.length).toBeGreaterThan(4)
    })
  })

  // ==========================================================================
  // Cross-Robot Type Tests
  // ==========================================================================

  describe('cross-robot compatibility', () => {
    it('should use same API for all robot types', async () => {
      const robots = [createArmRobot(), createQuadruped(), createMobileBase()]

      for (const robot of robots) {
        const simulation = createMockSimulation(robot)
        const animator = new SequenceAnimator(robot, simulation)

        // All should support these methods
        expect(typeof animator.moveTo).toBe('function')
        expect(typeof animator.home).toBe('function')
        expect(typeof animator.stop).toBe('function')
        expect(typeof animator.createSequence).toBe('function')
      }
    })

    it('should detect robot type automatically', () => {
      const arm = createArmRobot()
      const quad = createQuadruped()
      const mobile = createMobileBase()

      const armAnimator = new SequenceAnimator(arm)
      const quadAnimator = new SequenceAnimator(quad)
      const mobileAnimator = new SequenceAnimator(mobile)

      expect(armAnimator.getRobotType()).toBe('arm')
      expect(quadAnimator.getRobotType()).toBe('quadruped')
      expect(mobileAnimator.getRobotType()).toBe('mobile')
    })

    it('should handle grasp for non-gripper robots', async () => {
      const quad = createQuadruped()
      const simulation = createMockSimulation(quad)
      const animator = new SequenceAnimator(quad, simulation)

      // Should return false gracefully, not throw
      const success = await animator.grasp()
      expect(success).toBe(false)
    })
  })

  // ==========================================================================
  // Sequence Builder Compatibility
  // ==========================================================================

  describe('sequence builder', () => {
    it('should build sequences for all robot types', async () => {
      const robots = [createArmRobot(), createQuadruped(), createMobileBase()]

      for (const robot of robots) {
        const simulation = createMockSimulation(robot)
        const animator = new SequenceAnimator(robot, simulation)

        const result = await animator.createSequence()
          .home()
          .moveTo({ position: [0.5, 0, 0] })
          .wait(100)
          .home()
          .execute()

        expect(result.totalSteps).toBe(4)
      }
    })

    it('should report correct step completion', async () => {
      const robot = createArmRobot()
      const simulation = createMockSimulation(robot)
      const animator = new SequenceAnimator(robot, simulation)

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
  })
})
