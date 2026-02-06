/**
 * TrajectoryPlanner - Path interpolation and velocity limiting
 */

import {
  JointConfig,
  Trajectory,
  TrajectoryPoint,
  MoveOptions
} from './types'

export interface InterpolationOptions {
  duration?: number
  maxVelocity?: number
  maxAcceleration?: number
  jointVelocityLimits?: number[]
}

export interface PathPlanOptions extends InterpolationOptions {
  blendRadius?: number
  constantVelocity?: boolean
}

export class TrajectoryPlanner {
  private defaultTimestep = 0.01 // 10ms

  /**
   * Linear interpolation between start and end
   */
  interpolateLinear(
    start: JointConfig,
    end: JointConfig,
    options: InterpolationOptions = {}
  ): Trajectory {
    const duration = this.computeDuration(start, end, options)
    
    if (duration === 0) {
      return {
        duration: 0,
        points: [{ time: 0, positions: [...start], velocities: start.map(() => 0) }]
      }
    }

    const numPoints = Math.max(2, Math.ceil(duration / this.defaultTimestep))
    const points: TrajectoryPoint[] = []

    for (let i = 0; i <= numPoints; i++) {
      const t = (i / numPoints) * duration
      const alpha = i / numPoints
      
      const positions = start.map((s, j) => s + (end[j] - s) * alpha)
      const velocities = start.map((s, j) => (end[j] - s) / duration)

      points.push({
        time: t,
        positions,
        velocities: this.applyVelocityLimits(velocities, options)
      })
    }

    return { duration, points }
  }

  /**
   * Cubic interpolation (zero velocity at endpoints)
   */
  interpolateCubic(
    start: JointConfig,
    end: JointConfig,
    options: InterpolationOptions = {}
  ): Trajectory {
    const duration = this.computeDuration(start, end, options)
    
    if (duration === 0) {
      return {
        duration: 0,
        points: [{
          time: 0,
          positions: [...start],
          velocities: start.map(() => 0),
          accelerations: start.map(() => 0)
        }]
      }
    }

    const numPoints = Math.max(2, Math.ceil(duration / this.defaultTimestep))
    const points: TrajectoryPoint[] = []

    for (let i = 0; i <= numPoints; i++) {
      const t = (i / numPoints) * duration
      const s = t / duration // Normalized time [0, 1]

      // Cubic polynomial: 3s² - 2s³ (smooth start and end)
      const alpha = 3 * s * s - 2 * s * s * s
      const alphaVel = (6 * s - 6 * s * s) / duration
      const alphaAcc = (6 - 12 * s) / (duration * duration)

      const positions = start.map((startVal, j) => {
        const diff = end[j] - startVal
        return startVal + diff * alpha
      })

      const velocities = start.map((startVal, j) => {
        const diff = end[j] - startVal
        return diff * alphaVel
      })

      const accelerations = start.map((startVal, j) => {
        const diff = end[j] - startVal
        return diff * alphaAcc
      })

      points.push({
        time: t,
        positions,
        velocities: this.applyVelocityLimits(velocities, options),
        accelerations: this.applyAccelerationLimits(accelerations, options)
      })
    }

    return { duration, points }
  }

  /**
   * Quintic interpolation (zero velocity and acceleration at endpoints)
   */
  interpolateQuintic(
    start: JointConfig,
    end: JointConfig,
    options: InterpolationOptions = {}
  ): Trajectory {
    const duration = this.computeDuration(start, end, options)
    
    if (duration === 0) {
      return {
        duration: 0,
        points: [{
          time: 0,
          positions: [...start],
          velocities: start.map(() => 0),
          accelerations: start.map(() => 0)
        }]
      }
    }

    const numPoints = Math.max(2, Math.ceil(duration / this.defaultTimestep))
    const points: TrajectoryPoint[] = []

    for (let i = 0; i <= numPoints; i++) {
      const t = (i / numPoints) * duration
      const s = t / duration // Normalized time [0, 1]

      // Quintic polynomial: 10s³ - 15s⁴ + 6s⁵
      const alpha = 10 * Math.pow(s, 3) - 15 * Math.pow(s, 4) + 6 * Math.pow(s, 5)
      const alphaVel = (30 * Math.pow(s, 2) - 60 * Math.pow(s, 3) + 30 * Math.pow(s, 4)) / duration
      const alphaAcc = (60 * s - 180 * Math.pow(s, 2) + 120 * Math.pow(s, 3)) / (duration * duration)

      const positions = start.map((startVal, j) => {
        const diff = end[j] - startVal
        return startVal + diff * alpha
      })

      const velocities = start.map((startVal, j) => {
        const diff = end[j] - startVal
        return diff * alphaVel
      })

      const accelerations = start.map((startVal, j) => {
        const diff = end[j] - startVal
        return diff * alphaAcc
      })

      points.push({
        time: t,
        positions,
        velocities: this.applyVelocityLimits(velocities, options),
        accelerations: this.applyAccelerationLimits(accelerations, options)
      })
    }

    return { duration, points }
  }

  /**
   * Time-optimal interpolation with velocity and acceleration limits
   */
  interpolateWithLimits(
    start: JointConfig,
    end: JointConfig,
    options: InterpolationOptions = {}
  ): Trajectory {
    const maxVel = options.maxVelocity ?? 1.0
    const maxAcc = options.maxAcceleration ?? 2.0

    // Compute distance for each joint
    const distances = start.map((s, i) => Math.abs(end[i] - s))
    const maxDistance = Math.max(...distances)

    // Trapezoidal velocity profile
    // Time to accelerate to max velocity
    const tAccel = maxVel / maxAcc
    // Distance covered during acceleration/deceleration
    const distAccel = 0.5 * maxAcc * tAccel * tAccel

    let duration: number
    let hasConstantVelocity: boolean

    if (2 * distAccel >= maxDistance) {
      // Triangular profile (no constant velocity phase)
      duration = 2 * Math.sqrt(maxDistance / maxAcc)
      hasConstantVelocity = false
    } else {
      // Trapezoidal profile
      const distConstant = maxDistance - 2 * distAccel
      const tConstant = distConstant / maxVel
      duration = 2 * tAccel + tConstant
      hasConstantVelocity = true
    }

    // Generate trajectory points
    const numPoints = Math.max(10, Math.ceil(duration / this.defaultTimestep))
    const points: TrajectoryPoint[] = []

    for (let i = 0; i <= numPoints; i++) {
      const t = (i / numPoints) * duration
      const alpha = this.trapezoidalProfile(t, duration, maxVel, maxAcc, hasConstantVelocity)

      const positions = start.map((s, j) => s + (end[j] - s) * alpha.position)
      const velocities = start.map((s, j) => (end[j] - s) * alpha.velocity / maxDistance)
      const accelerations = start.map((s, j) => (end[j] - s) * alpha.acceleration / maxDistance)

      points.push({
        time: t,
        positions,
        velocities,
        accelerations
      })
    }

    return { duration, points }
  }

  /**
   * Plan path through multiple waypoints
   */
  planPath(waypoints: JointConfig[], options: PathPlanOptions = {}): Trajectory {
    if (waypoints.length === 0) {
      return { duration: 0, points: [] }
    }

    if (waypoints.length === 1) {
      return {
        duration: 0,
        points: [{ time: 0, positions: [...waypoints[0]], velocities: waypoints[0].map(() => 0) }]
      }
    }

    const segments: Trajectory[] = []
    let totalDuration = 0

    for (let i = 0; i < waypoints.length - 1; i++) {
      const segment = this.interpolateCubic(waypoints[i], waypoints[i + 1], options)
      
      // Offset time for this segment
      for (const point of segment.points) {
        point.time += totalDuration
      }
      
      totalDuration += segment.duration
      segments.push(segment)
    }

    // Merge segments (skip duplicate points at boundaries)
    const allPoints: TrajectoryPoint[] = []
    for (let i = 0; i < segments.length; i++) {
      const segment = segments[i]
      const startIdx = i === 0 ? 0 : 1 // Skip first point except for first segment
      
      for (let j = startIdx; j < segment.points.length; j++) {
        allPoints.push(segment.points[j])
      }
    }

    // Apply blending if specified
    if (options.blendRadius && options.blendRadius > 0) {
      this.applyBlending(allPoints, options.blendRadius)
    }

    return {
      duration: totalDuration,
      points: allPoints
    }
  }

  // ===========================================================================
  // Private Methods
  // ===========================================================================

  private computeDuration(start: JointConfig, end: JointConfig, options: InterpolationOptions): number {
    if (options.duration !== undefined) {
      return options.duration
    }

    // Compute based on max velocity
    const maxVel = options.maxVelocity ?? 1.0
    const maxDiff = Math.max(...start.map((s, i) => Math.abs(end[i] - s)))
    
    if (maxDiff < 0.0001) {
      return 0
    }

    // Apply per-joint velocity limits if specified
    if (options.jointVelocityLimits) {
      const times = start.map((s, i) => {
        const diff = Math.abs(end[i] - s)
        const limit = Math.min(options.jointVelocityLimits![i] ?? maxVel, maxVel)
        return diff / limit
      })
      return Math.max(...times)
    }

    // Ensure duration is at least enough for velocity limit
    const minDuration = maxDiff / maxVel
    return Math.max(minDuration, 0.001) // At least 1ms
  }

  private applyVelocityLimits(velocities: number[], options: InterpolationOptions): number[] {
    const maxVel = options.maxVelocity ?? Infinity

    return velocities.map((v, i) => {
      const limit = options.jointVelocityLimits?.[i] ?? maxVel
      return Math.max(-limit, Math.min(limit, v))
    })
  }

  private applyAccelerationLimits(accelerations: number[], options: InterpolationOptions): number[] {
    const maxAcc = options.maxAcceleration ?? Infinity

    return accelerations.map(a => Math.max(-maxAcc, Math.min(maxAcc, a)))
  }

  private trapezoidalProfile(
    t: number,
    duration: number,
    maxVel: number,
    maxAcc: number,
    hasConstantVelocity: boolean
  ): { position: number; velocity: number; acceleration: number } {
    if (hasConstantVelocity) {
      const tAccel = maxVel / maxAcc
      const tDecel = duration - tAccel

      if (t < tAccel) {
        // Acceleration phase
        return {
          position: 0.5 * maxAcc * t * t,
          velocity: maxAcc * t,
          acceleration: maxAcc
        }
      } else if (t < tDecel) {
        // Constant velocity phase
        const s0 = 0.5 * maxAcc * tAccel * tAccel
        return {
          position: s0 + maxVel * (t - tAccel),
          velocity: maxVel,
          acceleration: 0
        }
      } else {
        // Deceleration phase
        const tRemain = duration - t
        const sEnd = 1.0
        return {
          position: sEnd - 0.5 * maxAcc * tRemain * tRemain,
          velocity: maxAcc * tRemain,
          acceleration: -maxAcc
        }
      }
    } else {
      // Triangular profile
      const tPeak = duration / 2
      const peakVel = maxAcc * tPeak

      if (t < tPeak) {
        return {
          position: 0.5 * maxAcc * t * t,
          velocity: maxAcc * t,
          acceleration: maxAcc
        }
      } else {
        const tRemain = duration - t
        return {
          position: 1.0 - 0.5 * maxAcc * tRemain * tRemain,
          velocity: maxAcc * tRemain,
          acceleration: -maxAcc
        }
      }
    }
  }

  private applyBlending(points: TrajectoryPoint[], blendRadius: number): void {
    // Simple averaging for corner smoothing
    for (let i = 1; i < points.length - 1; i++) {
      const prev = points[i - 1]
      const curr = points[i]
      const next = points[i + 1]

      curr.positions = curr.positions.map((p, j) => {
        return 0.25 * prev.positions[j] + 0.5 * p + 0.25 * next.positions[j]
      })
    }
  }
}
