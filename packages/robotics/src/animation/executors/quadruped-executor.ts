/**
 * QuadrupedExecutor - Executor for 4-legged robots
 */

import {
  RobotType,
  Pose,
  JointConfig,
  Trajectory,
  TrajectoryPoint,
  ExecutorContext,
  MoveOptions,
  PathOptions,
  GraspOptions
} from '../types'
import { BaseExecutor } from './base-executor'

// Leg indices
const LEG_FL = 0 // Front Left
const LEG_FR = 1 // Front Right
const LEG_BL = 2 // Back Left
const LEG_BR = 3 // Back Right

// Joints per leg
const JOINTS_PER_LEG = 3

export class QuadrupedExecutor extends BaseExecutor {
  getType(): RobotType {
    return 'quadruped'
  }

  async planMoveTo(
    context: ExecutorContext,
    pose: Pose,
    options?: MoveOptions
  ): Promise<Trajectory> {
    const distance = Math.sqrt(
      pose.position[0] ** 2 + 
      pose.position[1] ** 2
    )
    const yawChange = pose.orientation ? 
      (pose.orientation.length === 3 ? pose.orientation[2] : 0) : 0

    // Choose gait based on speed
    const maxVel = options?.maxVelocity ?? 0.5
    
    if (maxVel < 0.4) {
      return this.planWalk(context, pose)
    } else {
      return this.planTrot(context, pose)
    }
  }

  async planMoveJoints(
    context: ExecutorContext,
    joints: JointConfig,
    options?: MoveOptions
  ): Promise<Trajectory> {
    return this.planner.interpolateCubic(context.currentJoints, joints, {
      maxVelocity: options?.maxVelocity ?? 1.0,
      maxAcceleration: options?.maxAcceleration
    })
  }

  async planFollowPath(
    context: ExecutorContext,
    waypoints: Pose[],
    options?: PathOptions
  ): Promise<Trajectory> {
    if (waypoints.length === 0) {
      return { duration: 0, points: [] }
    }

    const segments: Trajectory[] = []
    let totalDuration = 0

    for (const waypoint of waypoints) {
      const segment = await this.planMoveTo(context, waypoint, options)
      
      for (const point of segment.points) {
        point.time += totalDuration
      }
      
      totalDuration += segment.duration
      segments.push(segment)

      if (segment.points.length > 0) {
        context.currentJoints = segment.points[segment.points.length - 1].positions
      }
    }

    const allPoints: TrajectoryPoint[] = []
    for (const segment of segments) {
      allPoints.push(...segment.points)
    }

    return { duration: totalDuration, points: allPoints }
  }

  async planHome(context: ExecutorContext): Promise<Trajectory> {
    return this.planStand(context)
  }

  async executeGrasp(
    context: ExecutorContext,
    force?: number,
    options?: GraspOptions
  ): Promise<boolean> {
    // Quadrupeds typically don't have grippers
    return false
  }

  async executeRelease(context: ExecutorContext): Promise<void> {
    // No-op for quadrupeds
  }

  // ===========================================================================
  // Gait Generation
  // ===========================================================================

  async planWalk(context: ExecutorContext, targetPose: Pose): Promise<Trajectory> {
    const distance = Math.sqrt(
      targetPose.position[0] ** 2 + 
      targetPose.position[1] ** 2
    )
    const direction = Math.atan2(targetPose.position[1], targetPose.position[0])

    // Walk parameters
    const stepLength = 0.15 // meters
    const stepHeight = 0.05 // meters
    const cycleDuration = 0.8 // seconds per step cycle
    const numCycles = Math.ceil(distance / stepLength)
    const duration = numCycles * cycleDuration

    const points: TrajectoryPoint[] = []
    const numPoints = Math.max(20, numCycles * 20)

    // Walk gait: one leg at a time (3-foot contact)
    // Sequence: FL, BR, FR, BL
    const legSequence = [LEG_FL, LEG_BR, LEG_FR, LEG_BL]

    for (let i = 0; i <= numPoints; i++) {
      const t = (i / numPoints) * duration
      const cycleT = (t / cycleDuration) % 1.0
      const currentCycle = Math.floor(t / cycleDuration)
      const currentLeg = legSequence[currentCycle % 4]

      const positions = this.computeWalkPose(
        context.robot.homePosition,
        cycleT,
        currentLeg,
        stepLength,
        stepHeight,
        direction,
        currentCycle
      )

      points.push({
        time: t,
        positions,
        velocities: positions.map(() => 0)
      })
    }

    return { duration, points }
  }

  async planTrot(context: ExecutorContext, targetPose: Pose): Promise<Trajectory> {
    const distance = Math.sqrt(
      targetPose.position[0] ** 2 + 
      targetPose.position[1] ** 2
    )
    const direction = Math.atan2(targetPose.position[1], targetPose.position[0])

    // Trot parameters
    const stepLength = 0.2 // meters
    const stepHeight = 0.08 // meters
    const cycleDuration = 0.4 // seconds per cycle (faster than walk)
    const numCycles = Math.ceil(distance / stepLength)
    const duration = numCycles * cycleDuration

    const points: TrajectoryPoint[] = []
    const numPoints = Math.max(20, numCycles * 20)

    for (let i = 0; i <= numPoints; i++) {
      const t = (i / numPoints) * duration
      const cycleT = (t / cycleDuration) % 1.0
      const currentCycle = Math.floor(t / cycleDuration)

      const positions = this.computeTrotPose(
        context.robot.homePosition,
        cycleT,
        stepLength,
        stepHeight,
        direction,
        currentCycle
      )

      points.push({
        time: t,
        positions,
        velocities: positions.map(() => 0)
      })
    }

    return { duration, points }
  }

  // ===========================================================================
  // Pose Generation
  // ===========================================================================

  async planStand(context: ExecutorContext): Promise<Trajectory> {
    return this.planner.interpolateCubic(
      context.currentJoints,
      context.robot.homePosition,
      { maxVelocity: 0.5 }
    )
  }

  async planSit(context: ExecutorContext): Promise<Trajectory> {
    // Sit pose: legs tucked
    const sitPose = context.robot.homePosition.map((v, i) => {
      const legIndex = Math.floor(i / JOINTS_PER_LEG)
      const jointIndex = i % JOINTS_PER_LEG
      
      if (jointIndex === 1) return v + 0.3 // Hip pitch more bent
      if (jointIndex === 2) return v + 0.5 // Knee more bent
      return v
    })

    return this.planner.interpolateCubic(context.currentJoints, sitPose, { maxVelocity: 0.3 })
  }

  async planLieDown(context: ExecutorContext): Promise<Trajectory> {
    // Lie down pose: very tucked
    const liePose = context.robot.homePosition.map((v, i) => {
      const jointIndex = i % JOINTS_PER_LEG
      
      if (jointIndex === 1) return v + 0.5 // Hip pitch very bent
      if (jointIndex === 2) return v + 0.8 // Knee very bent
      return v
    })

    return this.planner.interpolateCubic(context.currentJoints, liePose, { maxVelocity: 0.2 })
  }

  // ===========================================================================
  // Special Movements
  // ===========================================================================

  async planWave(context: ExecutorContext, leg: 'fl' | 'fr' | 'bl' | 'br'): Promise<Trajectory> {
    const legIndex = { fl: LEG_FL, fr: LEG_FR, bl: LEG_BL, br: LEG_BR }[leg]
    const baseJointIndex = legIndex * JOINTS_PER_LEG

    // Lift and wave the specified leg
    const points: TrajectoryPoint[] = []
    const duration = 2.0
    const numPoints = 40

    for (let i = 0; i <= numPoints; i++) {
      const t = (i / numPoints) * duration
      const positions = [...context.robot.homePosition]

      // Wave motion
      const phase = (t / duration) * 2 * Math.PI
      positions[baseJointIndex + 1] = 0.8 // Lift leg
      positions[baseJointIndex + 2] = 0.5 + 0.3 * Math.sin(phase * 3) // Wave

      points.push({
        time: t,
        positions,
        velocities: positions.map(() => 0)
      })
    }

    return { duration, points }
  }

  async planShake(context: ExecutorContext): Promise<Trajectory> {
    const points: TrajectoryPoint[] = []
    const duration = 1.0
    const numPoints = 30

    for (let i = 0; i <= numPoints; i++) {
      const t = (i / numPoints) * duration
      const phase = (t / duration) * 2 * Math.PI
      const positions = context.robot.homePosition.map((v, idx) => {
        const jointIndex = idx % JOINTS_PER_LEG
        if (jointIndex === 0) {
          return v + 0.1 * Math.sin(phase * 5) // Hip yaw shake
        }
        return v
      })

      points.push({
        time: t,
        positions,
        velocities: positions.map(() => 0)
      })
    }

    return { duration, points }
  }

  async planStretch(context: ExecutorContext): Promise<Trajectory> {
    // Front legs stretch forward, back legs back
    const stretchPose = context.robot.homePosition.map((v, i) => {
      const legIndex = Math.floor(i / JOINTS_PER_LEG)
      const jointIndex = i % JOINTS_PER_LEG
      
      if (legIndex < 2) { // Front legs
        if (jointIndex === 1) return v - 0.3 // Hip forward
      } else { // Back legs
        if (jointIndex === 1) return v + 0.2 // Hip back
      }
      return v
    })

    return this.planner.interpolateCubic(context.currentJoints, stretchPose, { maxVelocity: 0.3 })
  }

  // ===========================================================================
  // Private Methods
  // ===========================================================================

  private computeWalkPose(
    homePosition: JointConfig,
    cycleT: number,
    swingLeg: number,
    stepLength: number,
    stepHeight: number,
    direction: number,
    cycle: number
  ): JointConfig {
    const positions = [...homePosition]

    for (let leg = 0; leg < 4; leg++) {
      const baseIdx = leg * JOINTS_PER_LEG

      if (leg === swingLeg) {
        // Swing phase - lift and move forward
        const swingPhase = cycleT < 0.5 ? cycleT * 2 : 2 - cycleT * 2
        
        // Lift leg
        positions[baseIdx + 1] += swingPhase * stepHeight * 3
        positions[baseIdx + 2] += swingPhase * stepHeight * 2
        
        // Move forward
        positions[baseIdx] += Math.sin(direction) * swingPhase * 0.1
      } else {
        // Stance phase - push back slightly
        const progress = cycle * 0.1 / 3 // Divided by 3 support legs
        positions[baseIdx] -= Math.sin(direction) * progress * 0.03
      }
    }

    return positions
  }

  private computeTrotPose(
    homePosition: JointConfig,
    cycleT: number,
    stepLength: number,
    stepHeight: number,
    direction: number,
    cycle: number
  ): JointConfig {
    const positions = [...homePosition]

    // Trot: diagonal pairs move together
    // First half: FL + BR swing, Second half: FR + BL swing
    const firstPairSwing = cycleT < 0.5
    const swingPhase = firstPairSwing ? cycleT * 2 : (cycleT - 0.5) * 2
    const swingHeight = Math.sin(swingPhase * Math.PI)

    const swingLegs = firstPairSwing ? [LEG_FL, LEG_BR] : [LEG_FR, LEG_BL]
    const stanceLegs = firstPairSwing ? [LEG_FR, LEG_BL] : [LEG_FL, LEG_BR]

    for (const leg of swingLegs) {
      const baseIdx = leg * JOINTS_PER_LEG
      positions[baseIdx + 1] += swingHeight * stepHeight * 3
      positions[baseIdx + 2] += swingHeight * stepHeight * 2
      positions[baseIdx] += Math.sin(direction) * swingPhase * 0.1
    }

    for (const leg of stanceLegs) {
      const baseIdx = leg * JOINTS_PER_LEG
      positions[baseIdx] -= Math.sin(direction) * swingPhase * 0.05
    }

    return positions
  }
}
