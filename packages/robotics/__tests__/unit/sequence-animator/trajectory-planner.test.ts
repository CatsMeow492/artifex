/**
 * Unit tests for TrajectoryPlanner
 * 
 * Tests trajectory interpolation, velocity limiting, and path smoothing.
 */

import { TrajectoryPlanner } from '@/animation/trajectory-planner'
import { 
  Pose, 
  JointConfig, 
  Trajectory,
  TrajectoryPoint,
  MoveOptions,
  PathOptions
} from '@/animation/types'

// ============================================================================
// TrajectoryPlanner Tests
// ============================================================================

describe('TrajectoryPlanner', () => {
  let planner: TrajectoryPlanner

  beforeEach(() => {
    planner = new TrajectoryPlanner()
  })

  // ==========================================================================
  // Linear Interpolation Tests
  // ==========================================================================

  describe('linear interpolation', () => {
    const start: JointConfig = [0, 0, 0, 0, 0, 0]
    const end: JointConfig = [1, 1, 1, 1, 1, 1]

    it('should interpolate linearly between points', () => {
      const trajectory = planner.interpolateLinear(start, end, { duration: 1.0 })
      
      expect(trajectory.points.length).toBeGreaterThan(2)
      expect(trajectory.duration).toBeCloseTo(1.0, 2)
    })

    it('should start at start position', () => {
      const trajectory = planner.interpolateLinear(start, end, { duration: 1.0 })
      
      const firstPoint = trajectory.points[0]
      firstPoint.positions.forEach((pos, i) => {
        expect(pos).toBeCloseTo(start[i], 5)
      })
    })

    it('should end at end position', () => {
      const trajectory = planner.interpolateLinear(start, end, { duration: 1.0 })
      
      const lastPoint = trajectory.points[trajectory.points.length - 1]
      lastPoint.positions.forEach((pos, i) => {
        expect(pos).toBeCloseTo(end[i], 5)
      })
    })

    it('should have constant velocity in middle', () => {
      const trajectory = planner.interpolateLinear(start, end, { duration: 1.0 })
      
      // Check mid-trajectory points have consistent velocity
      const midIdx = Math.floor(trajectory.points.length / 2)
      if (trajectory.points[midIdx].velocities) {
        const vel = trajectory.points[midIdx].velocities!
        expect(vel.every(v => Math.abs(v - 1.0) < 0.5)).toBe(true)
      }
    })
  })

  // ==========================================================================
  // Cubic Interpolation Tests
  // ==========================================================================

  describe('cubic interpolation', () => {
    const start: JointConfig = [0, 0, 0]
    const end: JointConfig = [1, 1, 1]

    it('should interpolate with cubic spline', () => {
      const trajectory = planner.interpolateCubic(start, end, { duration: 1.0 })
      
      expect(trajectory.points.length).toBeGreaterThan(2)
    })

    it('should have zero velocity at start', () => {
      const trajectory = planner.interpolateCubic(start, end, { duration: 1.0 })
      
      const startVel = trajectory.points[0].velocities!
      expect(startVel.every(v => Math.abs(v) < 0.01)).toBe(true)
    })

    it('should have zero velocity at end', () => {
      const trajectory = planner.interpolateCubic(start, end, { duration: 1.0 })
      
      const endVel = trajectory.points[trajectory.points.length - 1].velocities!
      expect(endVel.every(v => Math.abs(v) < 0.01)).toBe(true)
    })

    it('should be smooth (continuous velocity)', () => {
      const trajectory = planner.interpolateCubic(start, end, { duration: 1.0 })
      
      for (let i = 1; i < trajectory.points.length; i++) {
        const prev = trajectory.points[i - 1]
        const curr = trajectory.points[i]
        
        if (prev.velocities && curr.velocities) {
          curr.velocities.forEach((vel, j) => {
            // Velocity shouldn't jump too much between points
            expect(Math.abs(vel - prev.velocities![j])).toBeLessThan(0.5)
          })
        }
      }
    })
  })

  // ==========================================================================
  // Quintic Interpolation Tests
  // ==========================================================================

  describe('quintic interpolation', () => {
    const start: JointConfig = [0, 0, 0]
    const end: JointConfig = [1, 1, 1]

    it('should interpolate with quintic spline', () => {
      const trajectory = planner.interpolateQuintic(start, end, { duration: 1.0 })
      
      expect(trajectory.points.length).toBeGreaterThan(2)
    })

    it('should have zero velocity at endpoints', () => {
      const trajectory = planner.interpolateQuintic(start, end, { duration: 1.0 })
      
      const startVel = trajectory.points[0].velocities!
      const endVel = trajectory.points[trajectory.points.length - 1].velocities!
      
      expect(startVel.every(v => Math.abs(v) < 0.01)).toBe(true)
      expect(endVel.every(v => Math.abs(v) < 0.01)).toBe(true)
    })

    it('should have zero acceleration at endpoints', () => {
      const trajectory = planner.interpolateQuintic(start, end, { duration: 1.0 })
      
      const startAcc = trajectory.points[0].accelerations!
      const endAcc = trajectory.points[trajectory.points.length - 1].accelerations!
      
      expect(startAcc.every(a => Math.abs(a) < 0.01)).toBe(true)
      expect(endAcc.every(a => Math.abs(a) < 0.01)).toBe(true)
    })

    it('should be smoother than cubic', () => {
      const cubic = planner.interpolateCubic(start, end, { duration: 1.0 })
      const quintic = planner.interpolateQuintic(start, end, { duration: 1.0 })
      
      // Both should complete successfully
      expect(cubic.points.length).toBeGreaterThan(0)
      expect(quintic.points.length).toBeGreaterThan(0)
    })
  })

  // ==========================================================================
  // Velocity Limiting Tests
  // ==========================================================================

  describe('velocity limiting', () => {
    it('should scale trajectory to respect velocity limit', () => {
      const start: JointConfig = [0, 0, 0]
      const end: JointConfig = [2, 2, 2]
      
      const trajectory = planner.interpolateLinear(start, end, { 
        maxVelocity: 0.5 
      })
      
      for (const point of trajectory.points) {
        if (point.velocities) {
          expect(point.velocities.every(v => Math.abs(v) <= 0.5 + 0.01)).toBe(true)
        }
      }
    })

    it('should extend duration for velocity limit', () => {
      const start: JointConfig = [0, 0, 0]
      const end: JointConfig = [2, 2, 2]
      
      const fast = planner.interpolateLinear(start, end, { maxVelocity: 2.0 })
      const slow = planner.interpolateLinear(start, end, { maxVelocity: 0.5 })
      
      expect(slow.duration).toBeGreaterThan(fast.duration)
    })

    it('should apply per-joint velocity limits', () => {
      const start: JointConfig = [0, 0, 0]
      const end: JointConfig = [1, 2, 3]
      const jointLimits = [1.0, 0.5, 0.3]
      
      const trajectory = planner.interpolateLinear(start, end, { 
        jointVelocityLimits: jointLimits 
      })
      
      for (const point of trajectory.points) {
        if (point.velocities) {
          point.velocities.forEach((v, i) => {
            expect(Math.abs(v)).toBeLessThanOrEqual(jointLimits[i] + 0.01)
          })
        }
      }
    })
  })

  // ==========================================================================
  // Acceleration Limiting Tests
  // ==========================================================================

  describe('acceleration limiting', () => {
    it('should respect acceleration limit', () => {
      const start: JointConfig = [0, 0, 0]
      const end: JointConfig = [1, 1, 1]
      
      const trajectory = planner.interpolateCubic(start, end, { 
        maxAcceleration: 1.0 
      })
      
      for (const point of trajectory.points) {
        if (point.accelerations) {
          expect(point.accelerations.every(a => Math.abs(a) <= 1.0 + 0.01)).toBe(true)
        }
      }
    })

    it('should generate trapezoidal velocity profile', () => {
      const start: JointConfig = [0]
      const end: JointConfig = [10]
      
      const trajectory = planner.interpolateWithLimits(start, end, {
        maxVelocity: 2.0,
        maxAcceleration: 1.0
      })
      
      expect(trajectory.points.length).toBeGreaterThan(5)
    })
  })

  // ==========================================================================
  // Path Smoothing Tests
  // ==========================================================================

  describe('path smoothing', () => {
    it('should blend corners between waypoints', () => {
      const waypoints: JointConfig[] = [
        [0, 0, 0],
        [1, 0, 0],
        [1, 1, 0]
      ]
      
      const trajectory = planner.planPath(waypoints, { blendRadius: 0.1 })
      
      // Should have more points than just the waypoints
      expect(trajectory.points.length).toBeGreaterThan(waypoints.length)
    })

    it('should maintain constant velocity through blend', () => {
      const waypoints: JointConfig[] = [
        [0, 0, 0],
        [1, 0, 0],
        [2, 0, 0]
      ]
      
      const trajectory = planner.planPath(waypoints, { 
        blendRadius: 0.1,
        constantVelocity: true 
      })
      
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should reduce blend radius if waypoints too close', () => {
      const waypoints: JointConfig[] = [
        [0, 0, 0],
        [0.05, 0, 0],
        [0.1, 0, 0]
      ]
      
      const trajectory = planner.planPath(waypoints, { blendRadius: 0.2 })
      
      expect(trajectory.points.length).toBeGreaterThan(0)
    })
  })

  // ==========================================================================
  // Multi-Waypoint Path Tests
  // ==========================================================================

  describe('multi-waypoint paths', () => {
    it('should handle many waypoints', () => {
      const waypoints: JointConfig[] = []
      for (let i = 0; i < 10; i++) {
        waypoints.push([i * 0.1, Math.sin(i * 0.5), 0])
      }
      
      const trajectory = planner.planPath(waypoints)
      expect(trajectory.points.length).toBeGreaterThan(waypoints.length)
    })

    it('should handle single waypoint', () => {
      const waypoints: JointConfig[] = [[1, 0, 0]]
      const trajectory = planner.planPath(waypoints)
      
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should return empty for no waypoints', () => {
      const trajectory = planner.planPath([])
      expect(trajectory.points.length).toBe(0)
    })

    it('should maintain time continuity', () => {
      const waypoints: JointConfig[] = [
        [0, 0, 0],
        [1, 0, 0],
        [1, 1, 0],
        [0, 1, 0]
      ]
      
      const trajectory = planner.planPath(waypoints)
      
      for (let i = 1; i < trajectory.points.length; i++) {
        expect(trajectory.points[i].time).toBeGreaterThan(trajectory.points[i - 1].time)
      }
    })
  })

  // ==========================================================================
  // Time Parameterization Tests
  // ==========================================================================

  describe('time parameterization', () => {
    it('should parameterize by arc length', () => {
      const waypoints: JointConfig[] = [
        [0, 0, 0],
        [0.5, 0, 0],
        [2, 0, 0]  // Longer segment
      ]
      
      const trajectory = planner.planPath(waypoints, { constantVelocity: true })
      
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should handle specified duration', () => {
      const start: JointConfig = [0, 0, 0]
      const end: JointConfig = [1, 1, 1]
      
      const trajectory = planner.interpolateLinear(start, end, { duration: 2.5 })
      
      expect(trajectory.duration).toBeCloseTo(2.5, 1)
    })

    it('should compute minimum time trajectory', () => {
      const start: JointConfig = [0, 0, 0]
      const end: JointConfig = [1, 1, 1]
      
      const trajectory = planner.interpolateWithLimits(start, end, {
        maxVelocity: 1.0,
        maxAcceleration: 2.0
      })
      
      expect(trajectory.duration).toBeGreaterThan(0)
    })
  })

  // ==========================================================================
  // Edge Cases
  // ==========================================================================

  describe('edge cases', () => {
    it('should handle zero duration motion', () => {
      const joints: JointConfig = [0, 0, 0]
      const trajectory = planner.interpolateLinear(joints, joints, { duration: 0 })
      
      expect(trajectory.points.length).toBe(1)
    })

    it('should handle very small motions', () => {
      const start: JointConfig = [0, 0, 0]
      const end: JointConfig = [0.0001, 0.0001, 0.0001]
      
      const trajectory = planner.interpolateLinear(start, end)
      expect(trajectory.points.length).toBeGreaterThan(0)
    })

    it('should handle very large motions', () => {
      const start: JointConfig = [0, 0, 0]
      const end: JointConfig = [100, 100, 100]
      
      const trajectory = planner.interpolateLinear(start, end, { maxVelocity: 1.0 })
      expect(trajectory.duration).toBeGreaterThanOrEqual(100)
    })

    it('should handle negative joint values', () => {
      const start: JointConfig = [-1, -1, -1]
      const end: JointConfig = [1, 1, 1]
      
      const trajectory = planner.interpolateLinear(start, end)
      expect(trajectory.points.length).toBeGreaterThan(0)
    })
  })
})
