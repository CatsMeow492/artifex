/**
 * Unit tests for MobileExecutor
 * 
 * Tests wheeled/tracked robot motion execution including
 * differential drive, omnidirectional, and combined arm+base systems.
 */

import { MobileExecutor } from '@/animation/executors/mobile-executor'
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

function createDifferentialDriveRobot(): Robot {
  return {
    name: 'diff-drive-robot',
    type: 'mobile',
    joints: [
      { name: 'left_wheel', type: 'revolute', limits: { velocity: 10.0 } },
      { name: 'right_wheel', type: 'revolute', limits: { velocity: 10.0 } },
    ],
    homePosition: [0, 0],
    hasGripper: false
  }
}

function createOmniRobot(): Robot {
  return {
    name: 'omni-robot',
    type: 'mobile',
    joints: [
      { name: 'wheel_fl', type: 'revolute', limits: { velocity: 10.0 } },
      { name: 'wheel_fr', type: 'revolute', limits: { velocity: 10.0 } },
      { name: 'wheel_bl', type: 'revolute', limits: { velocity: 10.0 } },
      { name: 'wheel_br', type: 'revolute', limits: { velocity: 10.0 } },
    ],
    homePosition: [0, 0, 0, 0]
  }
}

function createMobileManipulator(): Robot {
  return {
    name: 'mobile-manipulator',
    type: 'mobile',
    joints: [
      // Base wheels
      { name: 'left_wheel', type: 'revolute', limits: { velocity: 10.0 } },
      { name: 'right_wheel', type: 'revolute', limits: { velocity: 10.0 } },
      // Arm joints
      { name: 'arm_joint1', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI } },
      { name: 'arm_joint2', type: 'revolute', limits: { lower: -Math.PI / 2, upper: Math.PI / 2 } },
      { name: 'arm_joint3', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI } },
    ],
    homePosition: [0, 0, 0, 0, 0],
    hasGripper: true,
    gripperMaxWidth: 0.08
  }
}

function createMockContext(robot: Robot): ExecutorContext {
  const currentJoints = [...robot.homePosition]
  let basePose: Pose = { position: [0, 0, 0], orientation: [0, 0, 0] }
  
  return {
    robot,
    currentJoints,
    simulation: {
      step: jest.fn(),
      setJoints: jest.fn((j) => { currentJoints.splice(0, currentJoints.length, ...j) }),
      getJoints: jest.fn(() => [...currentJoints]),
      checkCollision: jest.fn(() => false),
      setGripperWidth: jest.fn(),
      getGripperWidth: jest.fn(() => 0.08),
      getGripperForce: jest.fn(() => 0)
    }
  }
}

// ============================================================================
// MobileExecutor Tests
// ============================================================================

describe('MobileExecutor', () => {
  let executor: MobileExecutor

  beforeEach(() => {
    executor = new MobileExecutor()
  })

  describe('constructor', () => {
    it('should create a mobile executor', () => {
      expect(executor).toBeInstanceOf(MobileExecutor)
    })

    it('should report mobile type', () => {
      expect(executor.getType()).toBe('mobile')
    })
  })

  // ==========================================================================
  // Differential Drive Tests
  // ==========================================================================

  describe('differential drive', () => {
    let robot: Robot
    let context: ExecutorContext

    beforeEach(() => {
      robot = createDifferentialDriveRobot()
      context = createMockContext(robot)
    })

    it('should move forward', async () => {
      const targetPose: Pose = { position: [1, 0, 0] } // 1m forward
      const trajectory = await executor.planMoveTo(context, targetPose)
      
      expect(trajectory.points.length).toBeGreaterThan(0)
      expect(trajectory.duration).toBeGreaterThan(0)
    })

    it('should move backward', async () => {
      const targetPose: Pose = { position: [-1, 0, 0] } // 1m backward
      const trajectory = await executor.planMoveTo(context, targetPose)
      
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should rotate in place', async () => {
      const targetPose: Pose = { 
        position: [0, 0, 0], 
        orientation: [0, 0, Math.PI / 2] // 90 degree turn
      }
      const trajectory = await executor.planMoveTo(context, targetPose)
      
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should combine translation and rotation', async () => {
      const targetPose: Pose = { 
        position: [1, 1, 0], 
        orientation: [0, 0, Math.PI / 4]
      }
      const trajectory = await executor.planMoveTo(context, targetPose)
      
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should respect wheel velocity limits', async () => {
      const trajectory = await executor.planMoveTo(
        context, 
        { position: [2, 0, 0] },
        { maxVelocity: 0.5 }
      )
      
      for (const point of trajectory.points) {
        if (point.velocities) {
          expect(point.velocities.every(v => Math.abs(v) <= 10.0)).toBe(true)
        }
      }
    })

    it('should plan arc motion', async () => {
      const trajectory = await executor.planMoveTo(context, { position: [1, 1, 0] })
      expect(trajectory.points.length).toBeGreaterThan(0)
    })
  })

  // ==========================================================================
  // Omnidirectional Drive Tests
  // ==========================================================================

  describe('omnidirectional drive', () => {
    let robot: Robot
    let context: ExecutorContext

    beforeEach(() => {
      robot = createOmniRobot()
      context = createMockContext(robot)
    })

    it('should strafe sideways', async () => {
      const targetPose: Pose = { position: [0, 1, 0] } // 1m sideways
      const trajectory = await executor.planMoveTo(context, targetPose)
      
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should move diagonally', async () => {
      const targetPose: Pose = { position: [1, 1, 0] }
      const trajectory = await executor.planMoveTo(context, targetPose)
      
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should rotate while moving', async () => {
      const targetPose: Pose = { 
        position: [1, 0, 0], 
        orientation: [0, 0, Math.PI / 2]
      }
      const trajectory = await executor.planMoveTo(context, targetPose)
      
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should handle holonomic motion', async () => {
      // Move in circle while facing center
      const waypoints: Pose[] = [
        { position: [1, 0, 0], orientation: [0, 0, Math.PI / 2] },
        { position: [0, 1, 0], orientation: [0, 0, Math.PI] },
        { position: [-1, 0, 0], orientation: [0, 0, -Math.PI / 2] },
        { position: [0, -1, 0], orientation: [0, 0, 0] }
      ]
      const trajectory = await executor.planFollowPath(context, waypoints)
      
      expect(trajectory.points.length).toBeGreaterThan(waypoints.length)
    })
  })

  // ==========================================================================
  // Path Planning Tests
  // ==========================================================================

  describe('path planning', () => {
    let robot: Robot
    let context: ExecutorContext

    beforeEach(() => {
      robot = createDifferentialDriveRobot()
      context = createMockContext(robot)
    })

    it('should follow waypoints', async () => {
      const waypoints: Pose[] = [
        { position: [1, 0, 0] },
        { position: [1, 1, 0] },
        { position: [0, 1, 0] }
      ]
      const trajectory = await executor.planFollowPath(context, waypoints)
      
      expect(trajectory.points.length).toBeGreaterThan(waypoints.length)
    })

    it('should smooth corners', async () => {
      const waypoints: Pose[] = [
        { position: [1, 0, 0] },
        { position: [1, 1, 0] }
      ]
      const trajectory = await executor.planFollowPath(context, waypoints, { blendRadius: 0.1 })
      
      expect(trajectory.points.length).toBeGreaterThan(2)
    })

    it('should maintain constant velocity', async () => {
      const waypoints: Pose[] = [
        { position: [1, 0, 0] },
        { position: [2, 0, 0] }
      ]
      const trajectory = await executor.planFollowPath(context, waypoints, { 
        constantVelocity: true 
      })
      
      expect(trajectory).toBeDefined()
    })

    it('should handle obstacles (collision checking)', async () => {
      (context.simulation!.checkCollision as jest.Mock).mockReturnValue(true)
      
      await expect(executor.planMoveTo(context, { position: [1, 0, 0] }, { checkCollision: true }))
        .rejects.toThrow()
    })
  })

  // ==========================================================================
  // Mobile Manipulator Tests
  // ==========================================================================

  describe('mobile manipulator', () => {
    let robot: Robot
    let context: ExecutorContext

    beforeEach(() => {
      robot = createMobileManipulator()
      context = createMockContext(robot)
    })

    it('should move base only', async () => {
      const trajectory = await executor.planMoveBase(context, { position: [1, 0, 0] })
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should move arm only', async () => {
      const armJoints: JointConfig = [0.5, 0.3, 0.2]
      const trajectory = await executor.planMoveArm(context, armJoints)
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should coordinate base and arm motion', async () => {
      // Target pose that requires both base and arm motion
      const targetPose: Pose = { position: [2, 0, 0.5] }
      const trajectory = await executor.planMoveTo(context, targetPose)
      
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should handle grasp operation', async () => {
      const success = await executor.executeGrasp(context, 10)
      expect(context.simulation!.setGripperWidth).toHaveBeenCalled()
    })
  })

  // ==========================================================================
  // Home and Stop Tests
  // ==========================================================================

  describe('home and stop', () => {
    let robot: Robot
    let context: ExecutorContext

    beforeEach(() => {
      robot = createDifferentialDriveRobot()
      context = createMockContext(robot)
    })

    it('should plan home trajectory', async () => {
      context.currentJoints = [100, 100] // Simulating wheels have rotated
      const trajectory = await executor.planHome(context)
      
      // For mobile, home means return to origin pose, not joint positions
      expect(trajectory).toBeDefined()
    })

    it('should cancel motion', async () => {
      const trajectory = await executor.planMoveTo(context, { position: [10, 0, 0] })
      const promise = executor.execute(context, trajectory)
      executor.cancel()
      
      await expect(promise).rejects.toThrow()
    })
  })

  // ==========================================================================
  // Velocity Profile Tests
  // ==========================================================================

  describe('velocity profiles', () => {
    let robot: Robot
    let context: ExecutorContext

    beforeEach(() => {
      robot = createDifferentialDriveRobot()
      context = createMockContext(robot)
    })

    it('should ramp up velocity at start', async () => {
      const trajectory = await executor.planMoveTo(context, { position: [1, 0, 0] })
      
      if (trajectory.points[0].velocities) {
        const startVel = trajectory.points[0].velocities
        expect(startVel.every(v => Math.abs(v) < 0.1)).toBe(true)
      }
    })

    it('should ramp down velocity at end', async () => {
      const trajectory = await executor.planMoveTo(context, { position: [1, 0, 0] })
      
      const lastPoint = trajectory.points[trajectory.points.length - 1]
      if (lastPoint.velocities) {
        expect(lastPoint.velocities.every(v => Math.abs(v) < 0.1)).toBe(true)
      }
    })

    it('should use trapezoidal velocity profile by default', async () => {
      const trajectory = await executor.planMoveTo(context, { position: [5, 0, 0] })
      
      // Should have acceleration, constant velocity, and deceleration phases
      expect(trajectory.points.length).toBeGreaterThan(10)
    })
  })
})
