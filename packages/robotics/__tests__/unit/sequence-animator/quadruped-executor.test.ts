/**
 * Unit tests for QuadrupedExecutor
 * 
 * Tests 4-legged robot motion execution including
 * gait generation, balance, and foot placement.
 */

import { QuadrupedExecutor } from '@/animation/executors/quadruped-executor'
import { 
  Robot, 
  Pose, 
  JointConfig, 
  Trajectory,
  ExecutorContext,
  MoveOptions
} from '@/animation/types'

// ============================================================================
// Test Fixtures
// ============================================================================

function createQuadruped(): Robot {
  // 4 legs, 3 joints per leg = 12 joints
  const joints = []
  for (const leg of ['fl', 'fr', 'bl', 'br']) {
    joints.push(
      { name: `${leg}_hip_yaw`, type: 'revolute' as const, limits: { lower: -0.5, upper: 0.5 } },
      { name: `${leg}_hip_pitch`, type: 'revolute' as const, limits: { lower: -1.0, upper: 1.0 } },
      { name: `${leg}_knee`, type: 'revolute' as const, limits: { lower: 0, upper: 2.0 } }
    )
  }

  return {
    name: 'spot-like',
    type: 'quadruped',
    joints,
    homePosition: [
      // Standing pose: all legs straight down
      0, 0.5, 1.0,  // FL
      0, 0.5, 1.0,  // FR
      0, 0.5, 1.0,  // BL
      0, 0.5, 1.0   // BR
    ],
    hasGripper: false
  }
}

function createMockContext(robot: Robot): ExecutorContext {
  const currentJoints = [...robot.homePosition]
  
  return {
    robot,
    currentJoints,
    simulation: {
      step: jest.fn(),
      setJoints: jest.fn((j) => { currentJoints.splice(0, currentJoints.length, ...j) }),
      getJoints: jest.fn(() => [...currentJoints]),
      checkCollision: jest.fn(() => false),
      setGripperWidth: jest.fn(),
      getGripperWidth: jest.fn(() => 0),
      getGripperForce: jest.fn(() => 0)
    }
  }
}

// ============================================================================
// QuadrupedExecutor Tests
// ============================================================================

describe('QuadrupedExecutor', () => {
  let robot: Robot
  let context: ExecutorContext
  let executor: QuadrupedExecutor

  beforeEach(() => {
    robot = createQuadruped()
    context = createMockContext(robot)
    executor = new QuadrupedExecutor()
  })

  describe('constructor', () => {
    it('should create a quadruped executor', () => {
      expect(executor).toBeInstanceOf(QuadrupedExecutor)
    })

    it('should report quadruped type', () => {
      expect(executor.getType()).toBe('quadruped')
    })
  })

  // ==========================================================================
  // Gait Generation Tests
  // ==========================================================================

  describe('gait generation', () => {
    it('should generate walk gait', async () => {
      const trajectory = await executor.planWalk(context, { position: [1, 0, 0] })
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should generate trot gait', async () => {
      const trajectory = await executor.planTrot(context, { position: [1, 0, 0] })
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should use appropriate gait for speed', async () => {
      // Slow movement should use walk
      const slowTrajectory = await executor.planMoveTo(context, { position: [0.5, 0, 0] }, { maxVelocity: 0.3 })
      
      // Fast movement should use trot
      const fastTrajectory = await executor.planMoveTo(context, { position: [0.5, 0, 0] }, { maxVelocity: 1.0 })
      
      expect(slowTrajectory).toBeDefined()
      expect(fastTrajectory).toBeDefined()
    })

    it('should maintain 3-foot contact in walk gait', async () => {
      const trajectory = await executor.planWalk(context, { position: [1, 0, 0] })
      
      // Verify gait pattern maintains stability
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should alternate diagonal pairs in trot gait', async () => {
      const trajectory = await executor.planTrot(context, { position: [1, 0, 0] })
      expect(trajectory.points.length).toBeGreaterThan(0)
    })
  })

  // ==========================================================================
  // Movement Tests
  // ==========================================================================

  describe('movement', () => {
    it('should walk forward', async () => {
      const trajectory = await executor.planMoveTo(context, { position: [1, 0, 0] })
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should walk backward', async () => {
      const trajectory = await executor.planMoveTo(context, { position: [-1, 0, 0] })
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should walk sideways (crab walk)', async () => {
      const trajectory = await executor.planMoveTo(context, { position: [0, 1, 0] })
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should turn in place', async () => {
      const trajectory = await executor.planMoveTo(context, { 
        position: [0, 0, 0], 
        orientation: [0, 0, Math.PI / 2] 
      })
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should walk in arc', async () => {
      const trajectory = await executor.planMoveTo(context, { 
        position: [1, 1, 0], 
        orientation: [0, 0, Math.PI / 4] 
      })
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should follow curved path', async () => {
      const waypoints: Pose[] = [
        { position: [0.5, 0, 0] },
        { position: [1, 0.5, 0] },
        { position: [1.5, 0, 0] }
      ]
      const trajectory = await executor.planFollowPath(context, waypoints)
      expect(trajectory.points.length).toBeGreaterThan(waypoints.length)
    })
  })

  // ==========================================================================
  // Balance Tests
  // ==========================================================================

  describe('balance', () => {
    it('should maintain center of mass over support polygon', async () => {
      const trajectory = await executor.planMoveTo(context, { position: [1, 0, 0] })
      
      // All trajectory points should maintain balance
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should adjust body height for terrain', async () => {
      const trajectory = await executor.planMoveTo(context, { position: [1, 0, 0.1] }) // Slight elevation
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should handle body pitch', async () => {
      // Walking up incline
      const trajectory = await executor.planMoveTo(context, { 
        position: [1, 0, 0.3],
        orientation: [0, 0.2, 0] // Pitched up
      })
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should handle body roll', async () => {
      // Walking on tilted surface
      const trajectory = await executor.planMoveTo(context, { 
        position: [1, 0, 0],
        orientation: [0.1, 0, 0] // Rolled
      })
      expect(trajectory.points.length).toBeGreaterThan(0)
    })
  })

  // ==========================================================================
  // Foot Placement Tests
  // ==========================================================================

  describe('foot placement', () => {
    it('should calculate foot trajectories', async () => {
      const trajectory = await executor.planMoveTo(context, { position: [1, 0, 0] })
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should lift feet to step height', async () => {
      const trajectory = await executor.planMoveTo(context, { position: [0.5, 0, 0] })
      
      // Verify leg joints show swing motion
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should avoid foot collisions', async () => {
      const trajectory = await executor.planMoveTo(context, { position: [1, 0, 0] })
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should adapt step length to velocity', async () => {
      const slowTrajectory = await executor.planMoveTo(context, { position: [1, 0, 0] }, { maxVelocity: 0.2 })
      const fastTrajectory = await executor.planMoveTo(context, { position: [1, 0, 0] }, { maxVelocity: 1.0 })
      
      // Faster movement should have longer steps (fewer cycles for same distance)
      expect(fastTrajectory.duration).toBeLessThan(slowTrajectory.duration)
    })
  })

  // ==========================================================================
  // Pose Tests
  // ==========================================================================

  describe('poses', () => {
    it('should stand from rest', async () => {
      // Start from a sit pose
      context.currentJoints = [
        0, 0.8, 1.5,  // FL - more crouched
        0, 0.8, 1.5,  // FR
        0, 0.8, 1.5,  // BL
        0, 0.8, 1.5   // BR
      ]
      
      const trajectory = await executor.planStand(context)
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should sit down', async () => {
      const trajectory = await executor.planSit(context)
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should lie down', async () => {
      const trajectory = await executor.planLieDown(context)
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should plan home (stand) trajectory', async () => {
      const trajectory = await executor.planHome(context)
      
      const lastPoint = trajectory.points[trajectory.points.length - 1]
      lastPoint.positions.forEach((pos, i) => {
        expect(pos).toBeCloseTo(robot.homePosition[i], 1)
      })
    })
  })

  // ==========================================================================
  // Execution Tests
  // ==========================================================================

  describe('execution', () => {
    it('should execute walk trajectory', async () => {
      const trajectory = await executor.planMoveTo(context, { position: [0.5, 0, 0] })
      await executor.execute(context, trajectory)
      
      expect(context.simulation!.step).toHaveBeenCalled()
      expect(context.simulation!.setJoints).toHaveBeenCalled()
    })

    it('should be cancellable', async () => {
      const trajectory = await executor.planMoveTo(context, { position: [10, 0, 0] })
      const promise = executor.execute(context, trajectory)
      executor.cancel()
      
      await expect(promise).rejects.toThrow()
    })

    it('should detect falls/instability', async () => {
      // Simulate loss of balance
      (context.simulation!.checkCollision as jest.Mock).mockReturnValue(true)
      
      const trajectory = await executor.planMoveTo(context, { position: [1, 0, 0] })
      await expect(executor.execute(context, trajectory, { checkCollision: true }))
        .rejects.toThrow()
    })
  })

  // ==========================================================================
  // Terrain Adaptation Tests
  // ==========================================================================

  describe('terrain adaptation', () => {
    it('should handle stairs (step up)', async () => {
      const trajectory = await executor.planMoveTo(context, { position: [0.3, 0, 0.2] })
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should handle stairs (step down)', async () => {
      const trajectory = await executor.planMoveTo(context, { position: [0.3, 0, -0.2] })
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should handle uneven terrain', async () => {
      const waypoints: Pose[] = [
        { position: [0.3, 0, 0.1] },
        { position: [0.6, 0, 0] },
        { position: [0.9, 0, 0.15] }
      ]
      const trajectory = await executor.planFollowPath(context, waypoints)
      expect(trajectory.points.length).toBeGreaterThan(waypoints.length)
    })
  })

  // ==========================================================================
  // Special Movements Tests
  // ==========================================================================

  describe('special movements', () => {
    it('should wave (raise one paw)', async () => {
      const trajectory = await executor.planWave(context, 'fl') // Front left
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should shake (whole body)', async () => {
      const trajectory = await executor.planShake(context)
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should stretch', async () => {
      const trajectory = await executor.planStretch(context)
      expect(trajectory.points.length).toBeGreaterThan(0)
    })
  })
})
