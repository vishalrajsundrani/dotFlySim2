# Hello Tower

Fly to the first tower of the `powerline` world, circle it once, return to the
launch point and land.

## Tower coordinates

`worlds/powerline.sdf` places the five `hv_tower_220kv` models at:

| model | east (x) | north (y) | up (z) |
|---|---:|---:|---:|
| `tower_1` | **60** | **0** | **0** |
| `tower_2` | 260 | 0 | 0 |
| `tower_3` | 460 | 0 | 0 |
| `tower_4` | 660 | 0 | 0 |
| `tower_5` | 860 | 0 | 0 |

The mission defaults to `tower_1` = **(60, 0, 0) m ENU**. The drone spawns at
the origin.

## Flight

| step | what happens |
|---|---|
| `WAIT_FOR_DATA` | wait for `flight_status`, `position_fused`, `height_above_ground` |
| `GET_AUTHORITY` | `obtain_ctrl_authority`, wait 2 s |
| `TAKEOFF` | `takeoff`; no setpoints during the automatic climb |
| `CLIMB` | velocity setpoints up to 12 m |
| `TRANSIT_TO_TOWER` | fly to `(tower_east - radius, tower_north)` |
| `ORBIT_TOWER` | one full closed-loop circle, 15 m radius, counter-clockwise |
| `RETURN_HOME` | fly back to `(0, 0)` at 12 m |
| `LAND` | settle, `land`, `release_ctrl_authority`, exit |

All commands are ENU velocity setpoints on
`/wrapper/psdk_ros2/flight_control_setpoint_ENUvelocity_yawrate`:

```text
axes = [v_east, v_north, v_up, yaw_rate_deg]
```

Position feedback is `/wrapper/psdk_ros2/position_fused` converted from NED to
ENU. No `/fmu/*` or `/drone/*` topic is used, so the binary is portable.

## Parameters

```bash
ros2 run hello_tower hello_tower --ros-args \
  -p tower_east:=60.0 \
  -p tower_north:=0.0 \
  -p orbit_radius:=15.0 \
  -p orbit_altitude:=12.0 \
  -p cruise_speed:=4.0
```

Change `tower_east` to `260`, `460`, `660` or `860` to visit another tower.

## Run from walker

Press `p`, select `hello_tower`, then `Enter` (rebuild) or `Shift+Enter`
(reuse the existing build). Use the `powerline` world.
