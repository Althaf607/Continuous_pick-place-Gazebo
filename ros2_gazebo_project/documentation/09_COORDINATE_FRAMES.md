# Coordinate Frames & Z-Height Calculations

Understanding the coordinate math is CRITICAL for your viva.

## World Frame Layout

```
                    Z (up)
                    │
                    │    Camera (0, 0.5, 1.5)
                    │      ↓ looking down
                    │
              1.5m  │    []
                    │
                    │
              0.79m │    [■] ← Block on conveyor
              0.75m │    ═══════════════  ← Conveyor belt surface
                    │        Y=0.5
                    │
              0.5m  │    ┌─UR5e base_link─┐
                    │    │   (0, 0, 0.5)   │
                    │    │                 │
              0.37m │    │     ┌─Table─┐ at Y=-0.5
              0.35m │    │     │surface│
                    │    │     └───────┘
                    │    │                 │
                    │    └────┤pedestal├───┘
              0.0m  ┼════════════════════════════── Ground
                    │
                    └──────────────────────── Y
                         -0.5  0.0  0.5
                        table  robot conveyor
```

## Frame Conversions

### World → base_link
```
base_link_z = world_z - 0.5
base_link_x = world_x - 0.0  (robot at origin)
base_link_y = world_y - 0.0
```

### Key Z Heights

| Object | World Z | base_link Z | Notes |
|--------|---------|-------------|-------|
| Ground | 0.00 | -0.50 | |
| Table surface | 0.37 | -0.13 | Table top (0.35 + 0.02 thickness) |
| Robot base_link | 0.50 | 0.00 | Origin of arm kinematics |
| Conveyor surface | 0.75 | 0.25 | Belt top |
| Block bottom | 0.77 | 0.27 | Sitting on belt (0.75 + 0.02) |
| Block top | 0.81 | 0.31 | Block center at 0.79, half-height=0.02 |
| Camera | 1.50 | 1.00 | Fixed overhead |

### Gripper Z Math

The vacuum gripper adds 0.11m below tool0:
- `vacuum_gripper_joint` offset = 0.01m
- Gripper cylinder length = 0.10m (center at 0.05)
- Total: tool0_z - 0.11m = gripper tip Z

**To touch block top (base_link Z=0.31):**
```
tool0_z = 0.31 + 0.11 = 0.42m ← This is PICK_DOWN_Z
```

**Safe approach height:**
```
tool0_z = 0.50m → gripper tip at 0.39m (well above block at 0.31m)
```

## Y-axis Layout

```
Y = -0.5  → Table (placement side)
Y =  0.0  → Robot base (center)
Y = +0.5  → Conveyor (pickup side)
```

## X-axis Layout (Conveyor Direction)

```
X = 0.50  → block_1 spawn position
X = 0.30  → block_2 spawn position
X = 0.10  → block_3 spawn position
X = 0.00  → PICKUP POINT (directly in front of robot)
```
