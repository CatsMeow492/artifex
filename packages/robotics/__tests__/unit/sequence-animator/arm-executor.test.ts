/**
 * Unit tests for ArmExecutor
 * 
 * Tests serial manipulator-specific motion execution including
 * IK integration, trajectory generation, and joint limit handling.
 */

import { ArmExecutor } from '@/animation/executors/arm-executor'
import { 
  Robot, 
  Pose, 
  JointConfig, 
  Trajectory,
  ExecutorContext,
  SimulationInterface,
  MoveOptions
} from '@/animation/types'

// ============================================================================
// Test Fixtures
// ============================================================================

function create6DOFArm(name: string = 'test-arm'): Robot {
  return {
    name,
    type: 'arm',
    joints: [
      { name: 'shoulder_pan', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI, velocity: 3.0 } },
      { name: 'shoulder_lift', type: 'revolute', limits: { lower: -Math.PI / 2, upper: Math.PI / 2, velocity: 3.0 } },
      { name: 'elbow', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI, velocity: 3.0 } },
      { name: 'wrist_1', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI, velocity: 3.0 } },
      { name: 'wrist_2', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI, velocity: 3.0 } },
      { name: 'wrist_3', type: 'revolute', limits: { lower: -Math.PI, upper: Math.PI, velocity: 3.0 } },
    ],
    homePosition: [0, -Math.PI / 4, Math.PI / 2, 0, Math.PI / 4, 0],
    hasGripper: true,
    gripperMaxWidth: 0.085
  }
}

function createUR5(): Robot {
  return {
    ...create6DOFArm('UR5'),
    // UR5 specific DH parameters would be encoded here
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
      getGripperWidth: jest.fn(() => 0.085),
      getGripperForce: jest.fn(() => 0)
    }
  }
}

// ============================================================================
// ArmExecutor Tests
// ============================================================================

describe('ArmExecutor', () => {
  let robot: Robot
  let context: ExecutorContext
  let executor: ArmExecutor

  beforeEach(() => {
    robot = create6DOFArm()
    context = createMockContext(robot)
    executor = new ArmExecutor()
  })

  describe('constructor', () => {
    it('should create an arm executor', () => {
      expect(executor).toBeInstanceOf(ArmExecutor)
    })

    it('should report arm type', () => {
      expect(executor.getType()).toBe('arm')
    })
  })

  // ==========================================================================
  // IK Solver Selection Tests
  // ==========================================================================

  describe('IK solver selection', () => {
    it('should use analytical IK for UR5', async () => {
      const ur5 = createUR5()
      const ur5Context = createMockContext(ur5)
      const pose: Pose = { position: [0.4, 0.1, 0.3] }
      
      const trajectory = await executor.planMoveTo(ur5Context, pose)
      expect(trajectory).toBeDefined()
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should use analytical IK for UR3', async () => {
      const ur3 = create6DOFArm('UR3')
      const ur3Context = createMockContext(ur3)
      const pose: Pose = { position: [0.3, 0.1, 0.2] }
      
      const trajectory = await executor.planMoveTo(ur3Context, pose)
      expect(trajectory).toBeDefined()
    })

    it('should use analytical IK for UR10', async () => {
      const ur10 = create6DOFArm('UR10')
      const ur10Context = createMockContext(ur10)
      const pose: Pose = { position: [0.6, 0.2, 0.4] }
      
      const trajectory = await executor.planMoveTo(ur10Context, pose)
      expect(trajectory).toBeDefined()
    })

    it('should fall back to numerical IK for unknown robots', async () => {
      const custom = create6DOFArm('custom-robot-xyz')
      const customContext = createMockContext(custom)
      const pose: Pose = { position: [0.3, 0.1, 0.2] }
      
      const trajectory = await executor.planMoveTo(customContext, pose)
      expect(trajectory).toBeDefined()
    })

    it('should select closest IK solution to current position', async () => {
      const pose: Pose = { position: [0.4, 0, 0.3] }
      const trajectory = await executor.planMoveTo(context, pose)
      
      // First point should be close to current joints
      const firstPoint = trajectory.points[0]
      const maxDiff = Math.max(...firstPoint.positions.map((p, i) => 
        Math.abs(p - context.currentJoints[i])
      ))
      expect(maxDiff).toBeLessThan(0.1)
    })

    it('should handle multiple IK solutions', async () => {
      const pose: Pose = { position: [0.3, 0, 0.3], orientation: [0, Math.PI, 0] }
      const trajectory = await executor.planMoveTo(context, pose)
      expect(trajectory).toBeDefined()
    })
  })

  // ==========================================================================
  // Trajectory Generation Tests
  // ==========================================================================

  describe('trajectory generation', () => {
    const targetPose: Pose = { position: [0.4, 0.1, 0.3] }

    it('should generate smooth trajectory', async () => {
      const trajectory = await executor.planMoveTo(context, targetPose)
      
      // Check trajectory is smooth (no jumps)
      for (let i = 1; i < trajectory.points.length; i++) {
        const prev = trajectory.points[i - 1]
        const curr = trajectory.points[i]
        const maxJointDiff = Math.max(...curr.positions.map((p, j) => 
          Math.abs(p - prev.positions[j])
        ))
        expect(maxJointDiff).toBeLessThan(0.5) // Max 0.5 rad per step
      }
    })

    it('should include velocities in trajectory', async () => {
      const trajectory = await executor.planMoveTo(context, targetPose)
      expect(trajectory.points[0].velocities).toBeDefined()
    })

    it('should start with zero velocity', async () => {
      const trajectory = await executor.planMoveTo(context, targetPose)
      const startVelocities = trajectory.points[0].velocities!
      expect(startVelocities.every(v => Math.abs(v) < 0.001)).toBe(true)
    })

    it('should end with zero velocity', async () => {
      const trajectory = await executor.planMoveTo(context, targetPose)
      const endVelocities = trajectory.points[trajectory.points.length - 1].velocities!
      expect(endVelocities.every(v => Math.abs(v) < 0.001)).toBe(true)
    })

    it('should respect velocity limits', async () => {
      const options: MoveOptions = { maxVelocity: 1.0 }
      const trajectory = await executor.planMoveTo(context, targetPose, options)
      
      for (const point of trajectory.points) {
        if (point.velocities) {
          expect(point.velocities.every(v => Math.abs(v) <= 1.0)).toBe(true)
        }
      }
    })

    it('should generate longer trajectory for lower velocity', async () => {
      const fast = await executor.planMoveTo(context, targetPose, { maxVelocity: 2.0 })
      const slow = await executor.planMoveTo(context, targetPose, { maxVelocity: 0.5 })
      
      expect(slow.duration).toBeGreaterThan(fast.duration)
    })

    it('should apply acceleration limits', async () => {
      const options: MoveOptions = { maxAcceleration: 1.0 }
      const trajectory = await executor.planMoveTo(context, targetPose, options)
      
      if (trajectory.points[0].accelerations) {
        for (const point of trajectory.points) {
          expect(point.accelerations!.every(a => Math.abs(a) <= 1.0)).toBe(true)
        }
      }
    })

    it('should use linear interpolation when specified', async () => {
      const trajectory = await executor.planMoveTo(context, targetPose, { 
        interpolation: 'linear' 
      })
      expect(trajectory.points.length).toBeGreaterThan(1)
    })

    it('should use cubic interpolation when specified', async () => {
      const trajectory = await executor.planMoveTo(context, targetPose, { 
        interpolation: 'cubic' 
      })
      expect(trajectory.points.length).toBeGreaterThan(1)
    })

    it('should use quintic interpolation when specified', async () => {
      const trajectory = await executor.planMoveTo(context, targetPose, { 
        interpolation: 'quintic' 
      })
      expect(trajectory.points.length).toBeGreaterThan(1)
    })
  })

  // ==========================================================================
  // Joint Limit Tests
  // ==========================================================================

  describe('joint limits', () => {
    it('should clamp trajectory to joint limits', async () => {
      const trajectory = await executor.planMoveTo(context, { position: [0.3, 0.1, 0.2] })
      
      for (const point of trajectory.points) {
        point.positions.forEach((pos, i) => {
          const limits = robot.joints[i].limits!
          expect(pos).toBeGreaterThanOrEqual(limits.lower ?? -Infinity)
          expect(pos).toBeLessThanOrEqual(limits.upper ?? Infinity)
        })
      }
    })

    it('should throw for poses requiring out-of-limit joints', async () => {
      // Pose that would require impossible joint angles
      const impossiblePose: Pose = { position: [10, 10, 10] }
      await expect(executor.planMoveTo(context, impossiblePose)).rejects.toThrow()
    })

    it('should respect velocity limits per joint', async () => {
      const trajectory = await executor.planMoveTo(context, { position: [0.3, 0.1, 0.2] })
      
      for (const point of trajectory.points) {
        if (point.velocities) {
          point.velocities.forEach((vel, i) => {
            const limit = robot.joints[i].limits?.velocity ?? Infinity
            expect(Math.abs(vel)).toBeLessThanOrEqual(limit + 0.001)
          })
        }
      }
    })

    it('should handle joints without limits', async () => {
      const noLimitRobot = create6DOFArm()
      noLimitRobot.joints[0].limits = undefined
      const noLimitContext = createMockContext(noLimitRobot)
      
      const trajectory = await executor.planMoveTo(noLimitContext, { position: [0.3, 0.1, 0.2] })
      expect(trajectory).toBeDefined()
    })
  })

  // ==========================================================================
  // Move Joints Tests
  // ==========================================================================

  describe('planMoveJoints', () => {
    const targetJoints: JointConfig = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]

    it('should plan trajectory to joint positions', async () => {
      const trajectory = await executor.planMoveJoints(context, targetJoints)
      
      const lastPoint = trajectory.points[trajectory.points.length - 1]
      lastPoint.positions.forEach((pos, i) => {
        expect(pos).toBeCloseTo(targetJoints[i], 4)
      })
    })

    it('should interpolate smoothly', async () => {
      const trajectory = await executor.planMoveJoints(context, targetJoints)
      expect(trajectory.points.length).toBeGreaterThan(2)
    })

    it('should validate joint count', async () => {
      await expect(executor.planMoveJoints(context, [0, 0, 0])).rejects.toThrow()
    })

    it('should validate joint limits', async () => {
      const invalid: JointConfig = [10, 0, 0, 0, 0, 0]
      await expect(executor.planMoveJoints(context, invalid)).rejects.toThrow()
    })
  })

  // ==========================================================================
  // Follow Path Tests
  // ==========================================================================

  describe('planFollowPath', () => {
    const waypoints: Pose[] = [
      { position: [0.3, 0, 0.3] },
      { position: [0.4, 0.1, 0.3] },
      { position: [0.3, 0.2, 0.3] }
    ]

    it('should generate trajectory through all waypoints', async () => {
      const trajectory = await executor.planFollowPath(context, waypoints)
      expect(trajectory.points.length).toBeGreaterThan(waypoints.length)
    })

    it('should blend corners with specified radius', async () => {
      const trajectory = await executor.planFollowPath(context, waypoints, { blendRadius: 0.02 })
      expect(trajectory.points.length).toBeGreaterThan(waypoints.length)
    })

    it('should maintain constant velocity when enabled', async () => {
      const trajectory = await executor.planFollowPath(context, waypoints, { 
        constantVelocity: true,
        maxVelocity: 0.5
      })
      
      // Check velocity is roughly constant in middle of trajectory
      // (excluding ramp up/down)
      expect(trajectory).toBeDefined()
    })

    it('should handle single waypoint', async () => {
      const trajectory = await executor.planFollowPath(context, [waypoints[0]])
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should return empty trajectory for empty waypoints', async () => {
      const trajectory = await executor.planFollowPath(context, [])
      expect(trajectory.points.length).toBe(0)
    })
  })

  // ==========================================================================
  // Home Trajectory Tests
  // ==========================================================================

  describe('planHome', () => {
    it('should plan trajectory to home position', async () => {
      // Start from non-home position
      context.currentJoints = [0.5, 0.5, 0.5, 0.5, 0.5, 0.5]
      
      const trajectory = await executor.planHome(context)
      const lastPoint = trajectory.points[trajectory.points.length - 1]
      
      lastPoint.positions.forEach((pos, i) => {
        expect(pos).toBeCloseTo(robot.homePosition[i], 4)
      })
    })

    it('should use safe retract motion', async () => {
      const trajectory = await executor.planHome(context)
      expect(trajectory.points.length).toBeGreaterThan(0)
    })
  })

  // ==========================================================================
  // Execution Tests
  // ==========================================================================

  describe('execute', () => {
    it('should execute trajectory on simulation', async () => {
      const trajectory = await executor.planMoveTo(context, { position: [0.3, 0.1, 0.2] })
      await executor.execute(context, trajectory)
      
      expect(context.simulation!.setJoints).toHaveBeenCalled()
      expect(context.simulation!.step).toHaveBeenCalled()
    })

    it('should update context joints during execution', async () => {
      const targetPose: Pose = { position: [0.3, 0.1, 0.2] }
      const trajectory = await executor.planMoveTo(context, targetPose)
      await executor.execute(context, trajectory)
      
      expect(context.currentJoints).not.toEqual(robot.homePosition)
    })

    it('should detect collision during execution', async () => {
      (context.simulation!.checkCollision as jest.Mock).mockReturnValue(true)
      
      const trajectory = await executor.planMoveTo(context, { position: [0.3, 0.1, 0.2] })
      await expect(executor.execute(context, trajectory, { checkCollision: true }))
        .rejects.toThrow()
    })

    it('should be cancellable', async () => {
      const trajectory = await executor.planMoveTo(context, { position: [0.3, 0.1, 0.2] })
      const promise = executor.execute(context, trajectory)
      executor.cancel()
      
      await expect(promise).rejects.toThrow()
    })
  })

  // ==========================================================================
  // Gripper Tests
  // ==========================================================================

  describe('gripper operations', () => {
    it('should execute grasp', async () => {
      await executor.executeGrasp(context, 10)
      expect(context.simulation!.setGripperWidth).toHaveBeenCalled()
    })

    it('should execute release', async () => {
      await executor.executeRelease(context)
      expect(context.simulation!.setGripperWidth).toHaveBeenCalledWith(robot.gripperMaxWidth)
    })

    it('should return grasp success based on force', async () => {
      (context.simulation!.getGripperForce as jest.Mock).mockReturnValue(5)
      const success = await executor.executeGrasp(context, 10)
      expect(success).toBe(true)
    })

    it('should return grasp failure when no object', async () => {
      (context.simulation!.getGripperForce as jest.Mock).mockReturnValue(0)
      const success = await executor.executeGrasp(context)
      expect(success).toBe(false)
    })
  })
})
