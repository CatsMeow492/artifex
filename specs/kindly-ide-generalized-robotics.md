# Kindly IDE — Generalized Robotics Initiative

## Overview
This spec defines a multi-phase initiative to support any robot type (arms, quadrupeds, mobile bases, humanoids) through a unified, high-level motion API.

---

## Phase 1: Analytical IK Solvers ✅ (PR #54)

**Goal**: Fast, closed-form IK for common robot configurations.

### Deliverables
- `lib/kinematics/analytical/` — Analytical IK implementations
  - `ur-solver.ts` — Universal Robots (UR3, UR5, UR10)
  - `spherical-wrist-solver.ts` — Generic 6-DOF with spherical wrist
  - `planar-solver.ts` — 2/3-DOF planar arms
- `lib/kinematics/solver-factory.ts` — Auto-detect robot type and select best solver
- `lib/kinematics/types.ts` — Shared IK types (Pose, Solution, SolverResult)

### API
```typescript
interface IKSolver {
  solve(pose: Pose, currentJoints?: number[]): IKSolution[]
  getReachability(pose: Pose): ReachabilityInfo
}

function createSolver(robot: RobotSpec): IKSolver
```

---

## Phase 2: SequenceAnimator API (Issue #50)

**Goal**: High-level motion primitives that work across all robot types.

### Motivation
Currently, motion generation is scattered across:
- `lib/agent/motion-generators.ts` — Pattern-based (wave, walk, pick_place)
- `apps/web/src/lib/motionPlayer.ts` — Keyframe playback
- Desktop-specific implementations

We need a unified API that:
1. Abstracts robot type (arm, mobile, quadruped)
2. Provides intuitive primitives (moveTo, grasp, release, home)
3. Supports fluent sequence building
4. Integrates with IK solvers and physics simulation

### Architecture

```
lib/animation/
├── index.ts                    # Exports
├── types.ts                    # Pose, Trajectory, SequenceStep types
├── sequence-animator.ts        # Main SequenceAnimator class
├── trajectory-planner.ts       # Path interpolation, velocity limits
├── executors/
│   ├── index.ts
│   ├── base-executor.ts        # Abstract executor interface
│   ├── arm-executor.ts         # Serial manipulator execution
│   ├── mobile-executor.ts      # Wheeled/tracked robot execution
│   └── quadruped-executor.ts   # 4-legged locomotion
└── primitives/
    ├── move-to.ts              # Cartesian/joint movement
    ├── grasp-release.ts        # Gripper operations
    ├── follow-path.ts          # Trajectory following
    └── home.ts                 # Return to home position
```

### Core API

```typescript
class SequenceAnimator {
  constructor(robot: Robot, simulation?: MujocoManager)
  
  // Individual primitives
  async moveTo(pose: Pose, options?: MoveOptions): Promise<void>
  async moveJoints(joints: number[], options?: MoveOptions): Promise<void>
  async followPath(waypoints: Pose[], options?: PathOptions): Promise<void>
  async grasp(force?: number): Promise<boolean>
  async release(): Promise<void>
  async home(): Promise<void>
  stop(): void
  
  // Fluent sequence builder
  createSequence(): SequenceBuilder
}

class SequenceBuilder {
  home(): this
  approach(target: Pose, options?: ApproachOptions): this
  moveTo(pose: Pose): this
  grasp(force?: number): this
  release(): this
  wait(ms: number): this
  execute(): Promise<SequenceResult>
}
```

### Robot-Type Executors

Each executor handles robot-specific motion:

**ArmExecutor** (serial manipulators):
- Uses IK to convert Cartesian → joint space
- Interpolates joint trajectories
- Respects joint limits and velocity constraints

**MobileExecutor** (wheeled/tracked):
- Handles base motion (differential drive, omnidirectional)
- Path planning with obstacle avoidance
- Supports combined arm+base systems

**QuadrupedExecutor** (legged robots):
- Gait generation (walk, trot, gallop)
- Foot placement planning
- Balance and stability management

### Trajectory Planning

The `TrajectoryPlanner` handles:
- Waypoint interpolation (linear, cubic, quintic)
- Velocity/acceleration limiting
- Jerk smoothing
- Collision-aware path modification

### Integration Points

1. **IK Solvers** (Phase 1):
   - Use `solver-factory.ts` to get appropriate solver
   - Analytical when available, numerical fallback

2. **Physics Simulation** (`lib/mujoco/`):
   - Execute trajectories in MuJoCo
   - Collision detection during motion
   - Force/torque feedback for grasp

3. **Existing Motion Code**:
   - Migrate patterns from `motion-generators.ts`
   - Maintain compatibility with `MotionPlayer`

### Error Handling

```typescript
interface SequenceResult {
  success: boolean
  completedSteps: number
  totalSteps: number
  error?: SequenceError
}

type SequenceError = 
  | { type: 'unreachable'; pose: Pose }
  | { type: 'collision'; step: number; details: string }
  | { type: 'timeout'; step: number }
  | { type: 'gripper_failure'; expected: 'grasp' | 'release' }
```

### Usage Examples

**Simple Pick and Place**:
```typescript
const animator = new SequenceAnimator(robot, simulation)

await animator.createSequence()
  .home()
  .approach({ position: [0.3, 0, 0.2], orientation: [0, Math.PI, 0] })
  .moveTo({ position: [0.3, 0, 0.05], orientation: [0, Math.PI, 0] })
  .grasp(10) // 10N force
  .moveTo({ position: [0.3, 0, 0.2], orientation: [0, Math.PI, 0] })
  .moveTo({ position: [-0.3, 0, 0.2], orientation: [0, Math.PI, 0] })
  .moveTo({ position: [-0.3, 0, 0.05], orientation: [0, Math.PI, 0] })
  .release()
  .home()
  .execute()
```

**Quadruped Walk**:
```typescript
const animator = new SequenceAnimator(quadruped)

await animator.createSequence()
  .home() // Stand pose
  .moveTo({ position: [2, 0, 0] }) // Walk 2m forward
  .execute()
```

### Test Requirements

- **Unit tests**: 160+ covering all primitives, executors, trajectory planning
- **Integration tests**: 35+ covering IK integration, MuJoCo integration  
- **E2E tests**: 25+ covering complete sequences across robot types

---

## Phase 3: Visual Sequence Editor (Future)

**Goal**: Drag-and-drop UI for building motion sequences.

*Details TBD*

---

## Phase 4: Multi-Robot Coordination (Future)

**Goal**: Synchronized motion for robot teams.

*Details TBD*
