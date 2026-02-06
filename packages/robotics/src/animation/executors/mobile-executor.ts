/**
 * MobileExecutor - Executor for wheeled/tracked mobile robots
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

export class MobileExecutor extends BaseExecutor {
  getType(): RobotType {
    return 'mobile'
  }

  async planMoveTo(
    context: ExecutorContext,
    pose: Pose,
    options?: MoveOptions
  ): Promise<Trajectory> {
    // For mobile robots, pose.position is [x, y, z] where z is typically ignored
    // and orientation is yaw angle
    
    const targetX = pose.position[0]
    const targetY = pose.position[1]
    const targetYaw = pose.orientation ? 
      (pose.orientation.length === 3 ? pose.orientation[2] : 0) : 0

    // Simple differential drive model
    const distance = Math.sqrt(targetX * targetX + targetY * targetY)
    const turnAngle = Math.atan2(targetY, targetX)
    const finalTurn = targetYaw - turnAngle

    // Compute duration based on velocity limits
    const maxVel = options?.maxVelocity ?? 1.0 // m/s
    const maxAngVel = 1.5 // rad/s

    const driveDuration = distance / maxVel
    const turnDuration1 = Math.abs(turnAngle) / maxAngVel
    const turnDuration2 = Math.abs(finalTurn) / maxAngVel
    const totalDuration = turnDuration1 + driveDuration + turnDuration2

    // Generate trajectory
    const points: TrajectoryPoint[] = []
    const numPoints = Math.max(10, Math.ceil(totalDuration / 0.01))
    const wheelBase = 0.5 // meters between wheels

    for (let i = 0; i <= numPoints; i++) {
      const t = (i / numPoints) * totalDuration
      const positions = this.computeWheelPositions(
        t, turnDuration1, driveDuration, turnDuration2,
        turnAngle, distance, finalTurn, wheelBase
      )

      points.push({
        time: t,
        positions,
        velocities: positions.map(() => 0) // Simplified
      })
    }

    return { duration: totalDuration, points }
  }

  async planMoveJoints(
    context: ExecutorContext,
    joints: JointConfig,
    options?: MoveOptions
  ): Promise<Trajectory> {
    // For mobile robots, "joints" are wheel positions
    return this.planner.interpolateCubic(context.currentJoints, joints, {
      maxVelocity: options?.maxVelocity,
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

    // Chain together moveTo commands
    const segments: Trajectory[] = []
    let totalDuration = 0

    for (const waypoint of waypoints) {
      const segment = await this.planMoveTo(context, waypoint, options)
      
      for (const point of segment.points) {
        point.time += totalDuration
      }
      
      totalDuration += segment.duration
      segments.push(segment)

      // Update context for next segment
      if (segment.points.length > 0) {
        context.currentJoints = segment.points[segment.points.length - 1].positions
      }
    }

    // Merge segments
    const allPoints: TrajectoryPoint[] = []
    for (const segment of segments) {
      for (const point of segment.points) {
        allPoints.push(point)
      }
    }

    return { duration: totalDuration, points: allPoints }
  }

  async planHome(context: ExecutorContext): Promise<Trajectory> {
    // For mobile robots, "home" means return to origin
    return this.planMoveTo(context, { position: [0, 0, 0], orientation: [0, 0, 0] })
  }

  async executeGrasp(
    context: ExecutorContext,
    force?: number,
    options?: GraspOptions
  ): Promise<boolean> {
    if (!context.robot.hasGripper) {
      return false
    }

    if (context.simulation) {
      context.simulation.setGripperWidth(0.01)
      context.simulation.step(0.01)
      return context.simulation.getGripperForce() > 0
    }

    return true
  }

  async executeRelease(context: ExecutorContext): Promise<void> {
    if (!context.robot.hasGripper) {
      return
    }

    if (context.simulation) {
      const maxWidth = context.robot.gripperMaxWidth || 0.08
      context.simulation.setGripperWidth(maxWidth)
      context.simulation.step(0.01)
    }
  }

  // ===========================================================================
  // Mobile-specific methods
  // ===========================================================================

  async planMoveBase(context: ExecutorContext, pose: Pose): Promise<Trajectory> {
    return this.planMoveTo(context, pose)
  }

  async planMoveArm(context: ExecutorContext, armJoints: JointConfig): Promise<Trajectory> {
    // For mobile manipulators - move only arm joints
    const wheelJointCount = 2 // Assume first 2 are wheels
    const fullJoints = [
      ...context.currentJoints.slice(0, wheelJointCount),
      ...armJoints
    ]
    return this.planMoveJoints(context, fullJoints)
  }

  // ===========================================================================
  // Private Methods
  // ===========================================================================

  private computeWheelPositions(
    t: number,
    turnDuration1: number,
    driveDuration: number,
    turnDuration2: number,
    turnAngle: number,
    distance: number,
    finalTurn: number,
    wheelBase: number
  ): JointConfig {
    // Compute wheel encoder values for differential drive
    const wheelRadius = 0.1 // meters

    let leftWheel = 0
    let rightWheel = 0

    if (t < turnDuration1) {
      // First turn
      const turnProgress = turnDuration1 > 0 ? t / turnDuration1 : 0
      const angle = turnAngle * turnProgress
      const arcLength = (wheelBase / 2) * Math.abs(angle)
      
      if (turnAngle > 0) {
        leftWheel = arcLength / wheelRadius
        rightWheel = -arcLength / wheelRadius
      } else {
        leftWheel = -arcLength / wheelRadius
        rightWheel = arcLength / wheelRadius
      }
    } else if (t < turnDuration1 + driveDuration) {
      // Straight drive
      const driveT = t - turnDuration1
      const driveProgress = driveDuration > 0 ? driveT / driveDuration : 0
      const driven = distance * driveProgress
      const wheelRotation = driven / wheelRadius

      // Add turn 1 contribution
      const turn1Arc = (wheelBase / 2) * Math.abs(turnAngle)
      const turn1Sign = turnAngle > 0 ? 1 : -1

      leftWheel = turn1Sign * turn1Arc / wheelRadius + wheelRotation
      rightWheel = -turn1Sign * turn1Arc / wheelRadius + wheelRotation
    } else {
      // Final turn
      const turnT = t - turnDuration1 - driveDuration
      const turnProgress = turnDuration2 > 0 ? turnT / turnDuration2 : 0
      
      // Full contributions from previous phases
      const turn1Arc = (wheelBase / 2) * Math.abs(turnAngle)
      const turn1Sign = turnAngle > 0 ? 1 : -1
      const driveRotation = distance / wheelRadius

      // Add current turn
      const angle = finalTurn * turnProgress
      const arcLength = (wheelBase / 2) * Math.abs(angle)
      
      leftWheel = turn1Sign * turn1Arc / wheelRadius + driveRotation
      rightWheel = -turn1Sign * turn1Arc / wheelRadius + driveRotation

      if (finalTurn > 0) {
        leftWheel += arcLength / wheelRadius
        rightWheel -= arcLength / wheelRadius
      } else {
        leftWheel -= arcLength / wheelRadius
        rightWheel += arcLength / wheelRadius
      }
    }

    return [leftWheel, rightWheel]
  }
}
