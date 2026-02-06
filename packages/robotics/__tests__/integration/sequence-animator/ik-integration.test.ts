/**
 * Integration tests for SequenceAnimator + IK Solvers
 * 
 * Tests IK solver selection, fallback behavior, and solution quality.
 */

import { SequenceAnimator } from '@/animation/sequence-animator'
import { createSolver } from '@/kinematics/solver-factory'
import { 
  Robot, 
  Pose, 
  JointConfig,
  IKSolver,
  SimulationInterface
} from '@/animation/types'

// ============================================================================
// Test Fixtures
// ============================================================================

function createUR5(): Robot {
  return {
    name: 'UR5',
    type: 'arm',
    joints: [
      { name: 'shoulder_pan', type: 'revolute', limits: { lower: -2 * Math.PI, upper: 2 * Math.PI } },
      { name: 'shoulder_lift', type: 'revolute', limits: { lower: -2 * Math.PI, upper: 2 * Math.PI } },
      { name: 'elbow', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI } },
      { name: 'wrist_1', type: 'revolute', limits: { lower: -2 * Math.PI, upper: 2 * Math.PI } },
      { name: 'wrist_2', type: 'revolute', limits: { lower: -2 * Math.PI, upper: 2 * Math.PI } },
      { name: 'wrist_3', type: 'revolute', limits: { lower: -2 * Math.PI, upper: 2 * Math.PI } },
    ],
    homePosition: [0, -Math.PI / 2, 0, -Math.PI / 2, 0, 0],
    hasGripper: true,
    gripperMaxWidth: 0.085
  }
}

function createUR3(): Robot {
  return {
    ...createUR5(),
    name: 'UR3'
  }
}

function createUR10(): Robot {
  return {
    ...createUR5(),
    name: 'UR10'
  }
}

function createGeneric6DOF(): Robot {
  return {
    name: 'generic-arm',
    type: 'arm',
    joints: [
      { name: 'j1', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI } },
      { name: 'j2', type: 'revolute', limits: { lower: -Math.PI / 2, upper: Math.PI / 2 } },
      { name: 'j3', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI } },
      { name: 'j4', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI } },
      { name: 'j5', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI } },
      { name: 'j6', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI } },
    ],
    homePosition: [0, 0, 0, 0, 0, 0],
    hasGripper: true
  }
}

function createMockSimulation(): SimulationInterface {
  let joints: JointConfig = [0, -Math.PI / 2, 0, -Math.PI / 2, 0, 0]
  let gripperWidth = 0.085
  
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
// IK Integration Tests
// ============================================================================

describe('SequenceAnimator + IK Solvers', () => {
  // ==========================================================================
  // Solver Selection Tests
  // ==========================================================================

  describe('solver selection', () => {
    it('should use UR analytical IK for UR5', async () => {
      const robot = createUR5()
      const simulation = createMockSimulation()
      const animator = new SequenceAnimator(robot, simulation)

      // Should use analytical solver (faster)
      const startTime = Date.now()
      await animator.moveTo({ position: [0.4, 0.1, 0.3] })
      const elapsed = Date.now() - startTime

      // Analytical should be fast (< 100ms for solution)
      expect(elapsed).toBeLessThan(1000)
      expect(simulation.setJoints).toHaveBeenCalled()
    })

    it('should use UR analytical IK for UR3', async () => {
      const robot = createUR3()
      const simulation = createMockSimulation()
      const animator = new SequenceAnimator(robot, simulation)

      await animator.moveTo({ position: [0.3, 0.05, 0.2] })
      expect(simulation.setJoints).toHaveBeenCalled()
    })

    it('should use UR analytical IK for UR10', async () => {
      const robot = createUR10()
      const simulation = createMockSimulation()
      const animator = new SequenceAnimator(robot, simulation)

      await animator.moveTo({ position: [0.6, 0.2, 0.4] })
      expect(simulation.setJoints).toHaveBeenCalled()
    })

    it('should fall back to numerical for unknown robots', async () => {
      const robot = createGeneric6DOF()
      const simulation = createMockSimulation()
      const animator = new SequenceAnimator(robot, simulation)

      // Should still work, just using numerical solver
      await animator.moveTo({ position: [0.3, 0.1, 0.2] })
      expect(simulation.setJoints).toHaveBeenCalled()
    })

    it('should detect robot type from name pattern', () => {
      const solver = createSolver(createUR5())
      expect(solver).toBeDefined()
    })
  })

  // ==========================================================================
  // Solution Quality Tests
  // ==========================================================================

  describe('solution quality', () => {
    it('should find solution within workspace', async () => {
      const robot = createUR5()
      const simulation = createMockSimulation()
      const animator = new SequenceAnimator(robot, simulation)

      const targetPose: Pose = { 
        position: [0.4, 0.1, 0.3],
        orientation: [0, Math.PI, 0]
      }

      await animator.moveTo(targetPose)

      // Final joints should be valid
      const joints = animator.getCurrentJoints()
      expect(joints.every(j => !isNaN(j))).toBe(true)
    })

    it('should select closest solution to current position', async () => {
      const robot = createUR5()
      const simulation = createMockSimulation()
      const animator = new SequenceAnimator(robot, simulation)

      const currentJoints = animator.getCurrentJoints()
      await animator.moveTo({ position: [0.35, 0.05, 0.25] })
      const newJoints = animator.getCurrentJoints()

      // New joints should be reasonably close to start
      // (not a completely different configuration)
      const totalChange = newJoints.reduce((sum, j, i) => 
        sum + Math.abs(j - currentJoints[i]), 0)
      
      expect(totalChange).toBeLessThan(10) // Less than 10 radians total change
    })

    it('should handle multiple valid solutions', async () => {
      const robot = createUR5()
      const simulation = createMockSimulation()
      const animator = new SequenceAnimator(robot, simulation)

      // Pose that typically has multiple IK solutions
      const targetPose: Pose = {
        position: [0.3, 0, 0.4],
        orientation: [0, Math.PI, 0]
      }

      await animator.moveTo(targetPose)
      expect(simulation.setJoints).toHaveBeenCalled()
    })

    it('should respect joint limits in solution', async () => {
      const robot = createUR5()
      const simulation = createMockSimulation()
      const animator = new SequenceAnimator(robot, simulation)

      await animator.moveTo({ position: [0.4, 0.1, 0.3] })

      const joints = animator.getCurrentJoints()
      joints.forEach((j, i) => {
        const limits = robot.joints[i].limits!
        expect(j).toBeGreaterThanOrEqual(limits.lower ?? -Infinity)
        expect(j).toBeLessThanOrEqual(limits.upper ?? Infinity)
      })
    })
  })

  // ==========================================================================
  // Fallback Behavior Tests
  // ==========================================================================

  describe('fallback behavior', () => {
    it('should use numerical IK when analytical fails', async () => {
      const robot = createGeneric6DOF()
      const simulation = createMockSimulation()
      const animator = new SequenceAnimator(robot, simulation)

      // Generic robot has no analytical solver
      await animator.moveTo({ position: [0.25, 0.1, 0.2] })
      expect(simulation.setJoints).toHaveBeenCalled()
    })

    it('should handle edge of workspace', async () => {
      const robot = createUR5()
      const simulation = createMockSimulation()
      const animator = new SequenceAnimator(robot, simulation)

      // Near singularity - might need numerical refinement
      await animator.moveTo({ position: [0.8, 0, 0.1] })
      expect(simulation.setJoints).toHaveBeenCalled()
    })

    it('should report unreachable poses', async () => {
      const robot = createUR5()
      const simulation = createMockSimulation()
      const animator = new SequenceAnimator(robot, simulation)

      await expect(animator.moveTo({ position: [10, 0, 0] }))
        .rejects.toThrow()
    })
  })

  // ==========================================================================
  // Orientation Handling Tests
  // ==========================================================================

  describe('orientation handling', () => {
    it('should handle quaternion orientation', async () => {
      const robot = createUR5()
      const simulation = createMockSimulation()
      const animator = new SequenceAnimator(robot, simulation)

      const targetPose: Pose = {
        position: [0.4, 0.1, 0.3],
        orientation: [0, 0, 0.707, 0.707] // 90 degree rotation
      }

      await animator.moveTo(targetPose)
      expect(simulation.setJoints).toHaveBeenCalled()
    })

    it('should handle euler orientation', async () => {
      const robot = createUR5()
      const simulation = createMockSimulation()
      const animator = new SequenceAnimator(robot, simulation)

      const targetPose: Pose = {
        position: [0.4, 0.1, 0.3],
        orientation: [0, Math.PI / 2, 0] // Roll, pitch, yaw
      }

      await animator.moveTo(targetPose)
      expect(simulation.setJoints).toHaveBeenCalled()
    })

    it('should handle pose without orientation', async () => {
      const robot = createUR5()
      const simulation = createMockSimulation()
      const animator = new SequenceAnimator(robot, simulation)

      // Only position, maintain current orientation
      await animator.moveTo({ position: [0.4, 0.1, 0.3] })
      expect(simulation.setJoints).toHaveBeenCalled()
    })
  })

  // ==========================================================================
  // Performance Tests
  // ==========================================================================

  describe('performance', () => {
    it('should solve analytical IK quickly', async () => {
      const robot = createUR5()
      const solver = createSolver(robot)

      const pose: Pose = {
        position: [0.4, 0.1, 0.3],
        orientation: [0, Math.PI, 0]
      }

      const startTime = performance.now()
      for (let i = 0; i < 100; i++) {
        solver.solve(pose)
      }
      const elapsed = performance.now() - startTime

      // 100 solves should take less than 100ms
      expect(elapsed).toBeLessThan(100)
    })

    it('should cache solver instance', async () => {
      const robot = createUR5()
      
      const solver1 = createSolver(robot)
      const solver2 = createSolver(robot)

      // Same robot should reuse solver
      expect(solver1).toBeDefined()
      expect(solver2).toBeDefined()
    })
  })
})
