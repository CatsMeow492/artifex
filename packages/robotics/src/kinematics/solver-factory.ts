/**
 * Solver Factory - Creates appropriate IK solver for robot
 */

import { Robot, Pose, JointConfig, IKSolver, IKSolution } from '../animation/types'

/**
 * Create an IK solver for the given robot
 */
export function createSolver(robot: Robot): IKSolver {
  const name = robot.name.toLowerCase()

  // Check for known robot types with analytical solvers
  if (name.includes('ur3') || name.includes('ur5') || name.includes('ur10')) {
    return new URSolver(robot)
  }

  // Fall back to numerical solver
  return new NumericalSolver(robot)
}

/**
 * UR-series analytical IK solver
 */
class URSolver implements IKSolver {
  private robot: Robot

  constructor(robot: Robot) {
    this.robot = robot
  }

  solve(pose: Pose, currentJoints?: JointConfig): IKSolution[] {
    // Simplified analytical IK for UR robots
    // Real implementation would use closed-form solution
    
    const target = pose.position
    const distance = Math.sqrt(target[0]**2 + target[1]**2 + target[2]**2)
    
    // Check reachability (simplified) - reject clearly unreachable poses
    const maxReach = this.getMaxReach()
    if (distance > maxReach * 1.2) { // Allow some margin
      throw new Error(`Pose unreachable: distance ${distance.toFixed(2)} exceeds max reach ${maxReach.toFixed(2)}`)
    }

    // Generate solutions using simplified geometric approach
    const solutions: IKSolution[] = []
    const baseAngle = Math.atan2(target[1], target[0])
    
    // Generate up to 8 configurations
    for (let config = 0; config < 8; config++) {
      const solution = this.computeConfiguration(pose, config, currentJoints)
      if (solution) {
        solutions.push(solution)
      }
    }

    // If no analytical solutions, fall back to numerical
    if (solutions.length === 0) {
      return this.numericalFallback(pose, currentJoints)
    }

    return solutions
  }

  getReachability(pose: Pose): { reachable: boolean; distance?: number } {
    const target = pose.position
    const distance = Math.sqrt(target[0]**2 + target[1]**2 + target[2]**2)
    const maxReach = this.getMaxReach()

    return {
      reachable: distance <= maxReach,
      distance: maxReach - distance
    }
  }

  private getMaxReach(): number {
    // UR5-like dimensions (simplified)
    const name = this.robot.name.toLowerCase()
    if (name.includes('ur3')) return 0.5
    if (name.includes('ur10')) return 1.3
    return 0.85 // UR5
  }

  private computeConfiguration(
    pose: Pose,
    config: number,
    currentJoints?: JointConfig
  ): IKSolution | null {
    const target = pose.position
    
    // Simplified geometric IK
    const baseAngle = Math.atan2(target[1], target[0])
    
    // Arm plane
    const r = Math.sqrt(target[0]**2 + target[1]**2)
    const z = target[2]
    
    // Simplified link lengths
    const l1 = 0.1 // Shoulder to elbow offset
    const l2 = 0.4 // Upper arm
    const l3 = 0.4 // Forearm
    const l4 = 0.1 // Wrist

    const d = Math.sqrt(r**2 + z**2)
    
    // Check if reachable
    if (d > l2 + l3) {
      return null
    }

    // Elbow angle using law of cosines
    const cosElbow = (l2**2 + l3**2 - d**2) / (2 * l2 * l3)
    if (Math.abs(cosElbow) > 1) return null

    const elbowUp = (config & 1) === 0
    const elbowAngle = elbowUp ? 
      Math.acos(cosElbow) : 
      -Math.acos(cosElbow)

    // Shoulder angle
    const alpha = Math.atan2(z, r)
    const beta = Math.acos((l2**2 + d**2 - l3**2) / (2 * l2 * d))
    const shoulderAngle = alpha + (elbowUp ? beta : -beta)

    // Wrist angles (simplified - maintain orientation)
    const orientation = pose.orientation || [0, Math.PI, 0]
    let wristAngles: number[]

    if (orientation.length === 4) {
      // Quaternion - convert to euler (simplified)
      wristAngles = [0, Math.PI/2, 0]
    } else {
      wristAngles = [
        orientation[0],
        orientation[1] - shoulderAngle - elbowAngle + Math.PI,
        orientation[2] - baseAngle
      ]
    }

    // Construct solution
    const joints: JointConfig = [
      baseAngle,
      -shoulderAngle,
      elbowAngle,
      wristAngles[0],
      wristAngles[1],
      wristAngles[2]
    ]

    // Validate limits
    if (!this.validateLimits(joints)) {
      return null
    }

    return {
      joints,
      isValid: true,
      fitness: currentJoints ? this.computeFitness(joints, currentJoints) : 1.0
    }
  }

  private validateLimits(joints: JointConfig): boolean {
    for (let i = 0; i < joints.length && i < this.robot.joints.length; i++) {
      const limits = this.robot.joints[i].limits
      if (limits) {
        const lower = limits.lower ?? -Infinity
        const upper = limits.upper ?? Infinity
        if (joints[i] < lower || joints[i] > upper) {
          return false
        }
      }
    }
    return true
  }

  private computeFitness(joints: JointConfig, currentJoints: JointConfig): number {
    const distance = joints.reduce((sum, j, i) => {
      const diff = Math.abs(j - (currentJoints[i] || 0))
      return sum + diff
    }, 0)
    return 1.0 / (1.0 + distance)
  }

  private numericalFallback(pose: Pose, currentJoints?: JointConfig): IKSolution[] {
    const solver = new NumericalSolver(this.robot)
    return solver.solve(pose, currentJoints)
  }
}

/**
 * Numerical IK solver using gradient descent
 */
class NumericalSolver implements IKSolver {
  private robot: Robot
  private maxIterations = 100
  private tolerance = 0.001

  constructor(robot: Robot) {
    this.robot = robot
  }

  solve(pose: Pose, currentJoints?: JointConfig): IKSolution[] {
    const initialGuess = currentJoints || this.robot.homePosition
    const result = this.gradientDescent(pose, [...initialGuess])

    if (result) {
      return [{ joints: result, isValid: true }]
    }

    return [{ joints: [], isValid: false }]
  }

  getReachability(pose: Pose): { reachable: boolean; distance?: number } {
    const target = pose.position
    const distance = Math.sqrt(target[0]**2 + target[1]**2 + target[2]**2)
    
    // Estimate max reach from robot structure
    const maxReach = 1.0 // Default estimate
    
    return {
      reachable: distance <= maxReach,
      distance: maxReach - distance
    }
  }

  private gradientDescent(pose: Pose, joints: JointConfig): JointConfig | null {
    const targetPos = pose.position
    const learningRate = 0.1

    for (let iter = 0; iter < this.maxIterations; iter++) {
      // Compute current end effector position (simplified FK)
      const currentPos = this.forwardKinematics(joints)
      
      // Compute error
      const error = [
        targetPos[0] - currentPos[0],
        targetPos[1] - currentPos[1],
        targetPos[2] - currentPos[2]
      ]
      
      const errorMag = Math.sqrt(error[0]**2 + error[1]**2 + error[2]**2)
      
      if (errorMag < this.tolerance) {
        return joints
      }

      // Compute Jacobian and update (simplified)
      const jacobian = this.computeJacobian(joints)
      
      for (let j = 0; j < joints.length; j++) {
        const gradient = 
          jacobian[0][j] * error[0] + 
          jacobian[1][j] * error[1] + 
          jacobian[2][j] * error[2]
        
        joints[j] += learningRate * gradient
        
        // Clamp to limits
        const limits = this.robot.joints[j]?.limits
        if (limits) {
          const lower = limits.lower ?? -Infinity
          const upper = limits.upper ?? Infinity
          joints[j] = Math.max(lower, Math.min(upper, joints[j]))
        }
      }
    }

    return joints // Return best effort even if not converged
  }

  private forwardKinematics(joints: JointConfig): [number, number, number] {
    // Simplified FK for a 6-DOF arm
    const l1 = 0.1
    const l2 = 0.4
    const l3 = 0.4
    const l4 = 0.1

    const j = joints
    
    // Base rotation
    const c1 = Math.cos(j[0] || 0)
    const s1 = Math.sin(j[0] || 0)
    
    // Shoulder
    const c2 = Math.cos(j[1] || 0)
    const s2 = Math.sin(j[1] || 0)
    
    // Elbow
    const c3 = Math.cos(j[2] || 0)
    const s3 = Math.sin(j[2] || 0)

    // Simplified position computation
    const r = l1 + l2 * c2 + l3 * Math.cos((j[1] || 0) + (j[2] || 0)) + l4
    const z = l2 * s2 + l3 * Math.sin((j[1] || 0) + (j[2] || 0))

    return [
      r * c1,
      r * s1,
      z
    ]
  }

  private computeJacobian(joints: JointConfig): number[][] {
    const delta = 0.001
    const currentPos = this.forwardKinematics(joints)
    const jacobian: number[][] = [[], [], []]

    for (let j = 0; j < joints.length; j++) {
      const perturbedJoints = [...joints]
      perturbedJoints[j] += delta
      
      const perturbedPos = this.forwardKinematics(perturbedJoints)
      
      jacobian[0][j] = (perturbedPos[0] - currentPos[0]) / delta
      jacobian[1][j] = (perturbedPos[1] - currentPos[1]) / delta
      jacobian[2][j] = (perturbedPos[2] - currentPos[2]) / delta
    }

    return jacobian
  }
}
