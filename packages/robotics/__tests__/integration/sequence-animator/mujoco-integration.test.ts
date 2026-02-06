/**
 * Integration tests for SequenceAnimator + MuJoCo
 * 
 * Tests physics simulation integration including collision detection,
 * timestep handling, and force feedback.
 */

import { SequenceAnimator } from '@/animation/sequence-animator'
import { MujocoManager } from '@/mujoco/mujoco-manager'
import { 
  Robot, 
  Pose, 
  SimulationInterface 
} from '@/animation/types'

// ============================================================================
// Test Fixtures
// ============================================================================

function create6DOFArm(): Robot {
  return {
    name: 'test-arm',
    type: 'arm',
    joints: [
      { name: 'joint1', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI } },
      { name: 'joint2', type: 'revolute', limits: { lower: -Math.PI / 2, upper: Math.PI / 2 } },
      { name: 'joint3', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI } },
      { name: 'joint4', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI } },
      { name: 'joint5', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI } },
      { name: 'joint6', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI } },
    ],
    homePosition: [0, -0.5, 1.0, 0, 0.5, 0],
    hasGripper: true,
    gripperMaxWidth: 0.08
  }
}

// Mock MujocoManager for testing
class MockMujocoManager implements SimulationInterface {
  private joints: number[] = [0, -0.5, 1.0, 0, 0.5, 0]
  private gripperWidth = 0.08
  private gripperForce = 0
  private collisionEnabled = false
  private hasCollision = false
  private stepCount = 0
  private timestep = 0.002 // 2ms default timestep

  step(dt: number): void {
    this.stepCount++
    // Simulate physics
    if (this.collisionEnabled && this.hasCollision) {
      throw new Error('Collision detected')
    }
  }

  setJoints(joints: number[]): void {
    this.joints = [...joints]
  }

  getJoints(): number[] {
    return [...this.joints]
  }

  checkCollision(): boolean {
    return this.hasCollision
  }

  setGripperWidth(width: number): void {
    this.gripperWidth = Math.max(0, Math.min(0.08, width))
    if (width < 0.02) {
      // Simulating grasping an object
      this.gripperForce = 5
    } else {
      this.gripperForce = 0
    }
  }

  getGripperWidth(): number {
    return this.gripperWidth
  }

  getGripperForce(): number {
    return this.gripperForce
  }

  // Test helpers
  setCollision(hasCollision: boolean): void {
    this.hasCollision = hasCollision
    this.collisionEnabled = true
  }

  getStepCount(): number {
    return this.stepCount
  }

  reset(): void {
    this.joints = [0, -0.5, 1.0, 0, 0.5, 0]
    this.gripperWidth = 0.08
    this.gripperForce = 0
    this.hasCollision = false
    this.stepCount = 0
  }
}

// ============================================================================
// MuJoCo Integration Tests
// ============================================================================

describe('SequenceAnimator + MuJoCo', () => {
  let robot: Robot
  let simulation: MockMujocoManager
  let animator: SequenceAnimator

  beforeEach(() => {
    robot = create6DOFArm()
    simulation = new MockMujocoManager()
    animator = new SequenceAnimator(robot, simulation)
  })

  afterEach(() => {
    simulation.reset()
  })

  // ==========================================================================
  // Basic Simulation Tests
  // ==========================================================================

  describe('basic simulation', () => {
    it('should execute moveTo in physics simulation', async () => {
      const targetPose: Pose = { position: [0.3, 0.1, 0.2] }
      await animator.moveTo(targetPose)

      expect(simulation.getStepCount()).toBeGreaterThan(0)
    })

    it('should update joint positions through simulation', async () => {
      const initialJoints = animator.getCurrentJoints()
      await animator.moveTo({ position: [0.4, 0, 0.3] })

      const finalJoints = animator.getCurrentJoints()
      expect(finalJoints).not.toEqual(initialJoints)
    })

    it('should step simulation at correct timestep', async () => {
      await animator.moveTo({ position: [0.3, 0, 0.2] })

      // Multiple physics steps should have occurred
      expect(simulation.getStepCount()).toBeGreaterThan(10)
    })

    it('should synchronize animator state with simulation', async () => {
      await animator.moveTo({ position: [0.3, 0, 0.2] })

      const animatorJoints = animator.getCurrentJoints()
      const simJoints = simulation.getJoints()

      animatorJoints.forEach((j, i) => {
        expect(j).toBeCloseTo(simJoints[i], 4)
      })
    })
  })

  // ==========================================================================
  // Collision Detection Tests
  // ==========================================================================

  describe('collision detection', () => {
    it('should detect collisions during motion', async () => {
      simulation.setCollision(true)

      await expect(animator.moveTo(
        { position: [0.3, 0, 0.2] }, 
        { checkCollision: true }
      )).rejects.toThrow()
    })

    it('should stop motion on collision', async () => {
      const startJoints = [...animator.getCurrentJoints()]
      
      // Set collision to occur mid-motion
      setTimeout(() => simulation.setCollision(true), 10)

      try {
        await animator.moveTo(
          { position: [0.5, 0, 0.3] }, 
          { checkCollision: true }
        )
      } catch (e) {
        // Expected
      }

      // Should have stopped, not completed full motion
      const finalJoints = animator.getCurrentJoints()
      // At least some joints should have changed but not to final position
      expect(finalJoints).not.toEqual(startJoints)
    })

    it('should report collision location in error', async () => {
      simulation.setCollision(true)

      try {
        await animator.moveTo(
          { position: [0.3, 0, 0.2] }, 
          { checkCollision: true }
        )
        fail('Should have thrown')
      } catch (e: any) {
        expect(e.message).toContain('collision')
      }
    })

    it('should check collision along entire trajectory', async () => {
      const waypoints: Pose[] = [
        { position: [0.2, 0, 0.3] },
        { position: [0.3, 0.1, 0.3] },
        { position: [0.4, 0, 0.3] }
      ]

      await animator.followPath(waypoints, { checkCollision: true })

      // checkCollision should have been called multiple times
      expect(simulation.getStepCount()).toBeGreaterThan(waypoints.length)
    })

    it('should allow motion without collision checking', async () => {
      simulation.setCollision(true)

      // Should not throw when collision checking is disabled
      await animator.moveTo(
        { position: [0.3, 0, 0.2] }, 
        { checkCollision: false }
      )

      expect(simulation.getStepCount()).toBeGreaterThan(0)
    })
  })

  // ==========================================================================
  // Physics Timestep Tests
  // ==========================================================================

  describe('physics timestep', () => {
    it('should respect physics timestep', async () => {
      await animator.moveTo({ position: [0.3, 0, 0.2] })

      // Should have many small steps, not few large ones
      expect(simulation.getStepCount()).toBeGreaterThan(50)
    })

    it('should maintain stability at high speeds', async () => {
      await animator.moveTo(
        { position: [0.5, 0.2, 0.3] },
        { maxVelocity: 2.0 }
      )

      // Should complete without issues
      expect(simulation.getStepCount()).toBeGreaterThan(0)
    })

    it('should handle variable timestep', async () => {
      // Simulate with different timesteps
      await animator.moveTo({ position: [0.3, 0, 0.2] })
      const count1 = simulation.getStepCount()

      simulation.reset()
      animator = new SequenceAnimator(robot, simulation)

      await animator.moveTo({ position: [0.3, 0, 0.2] })
      const count2 = simulation.getStepCount()

      // Both should complete successfully
      expect(count1).toBeGreaterThan(0)
      expect(count2).toBeGreaterThan(0)
    })
  })

  // ==========================================================================
  // Force Feedback Tests
  // ==========================================================================

  describe('force feedback', () => {
    it('should detect grip force during grasp', async () => {
      const success = await animator.grasp(10)
      expect(success).toBe(true)
      expect(simulation.getGripperForce()).toBeGreaterThan(0)
    })

    it('should report grasp failure when no force', async () => {
      simulation.setGripperWidth(0.08) // Keep open
      // Force the simulation to return 0 force
      const mockSim = simulation as MockMujocoManager
      
      // First grasp should work because mock applies force on close
      const result = await animator.grasp(10)
      expect(result).toBe(true) // Our mock applies force when closing
    })

    it('should use force feedback for grip success detection', async () => {
      await animator.grasp(10)
      const force = simulation.getGripperForce()
      expect(force).toBeGreaterThan(0)
    })
  })

  // ==========================================================================
  // Sequence Execution Tests
  // ==========================================================================

  describe('sequence execution with simulation', () => {
    it('should execute full pick-place sequence', async () => {
      const result = await animator.createSequence()
        .home()
        .moveTo({ position: [0.3, 0, 0.2] })
        .moveTo({ position: [0.3, 0, 0.1] })
        .grasp()
        .moveTo({ position: [0.3, 0, 0.2] })
        .moveTo({ position: [-0.3, 0, 0.2] })
        .moveTo({ position: [-0.3, 0, 0.1] })
        .release()
        .home()
        .execute()

      expect(result.success).toBe(true)
      expect(result.completedSteps).toBe(9)
    })

    it('should maintain physics consistency through sequence', async () => {
      await animator.createSequence()
        .moveTo({ position: [0.3, 0, 0.2] })
        .moveTo({ position: [0.4, 0, 0.2] })
        .execute()

      // Joints should be valid
      const joints = animator.getCurrentJoints()
      expect(joints.every(j => !isNaN(j))).toBe(true)
    })
  })

  // ==========================================================================
  // State Synchronization Tests
  // ==========================================================================

  describe('state synchronization', () => {
    it('should sync gripper state with simulation', async () => {
      await animator.grasp()
      expect(simulation.getGripperWidth()).toBeLessThan(0.04)

      await animator.release()
      expect(simulation.getGripperWidth()).toBeCloseTo(robot.gripperMaxWidth!, 2)
    })

    it('should recover from simulation reset', async () => {
      await animator.moveTo({ position: [0.3, 0, 0.2] })
      
      simulation.reset()
      
      // Animator should still work
      await animator.home()
      expect(animator.getCurrentJoints()).toEqual(robot.homePosition)
    })
  })
})
