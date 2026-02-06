/**
 * Executor Factory - Creates appropriate executor for robot type
 */

import { RobotType } from '../types'
import { BaseExecutor } from './base-executor'
import { ArmExecutor } from './arm-executor'
import { MobileExecutor } from './mobile-executor'
import { QuadrupedExecutor } from './quadruped-executor'

export function createExecutor(robotType: RobotType): BaseExecutor {
  switch (robotType) {
    case 'arm':
      return new ArmExecutor()
    case 'mobile':
      return new MobileExecutor()
    case 'quadruped':
      return new QuadrupedExecutor()
    case 'humanoid':
      // Fall back to arm executor for humanoid (for now)
      return new ArmExecutor()
    default:
      return new ArmExecutor()
  }
}
