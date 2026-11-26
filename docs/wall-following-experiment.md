# Wall Following with a 2D LiDAR

The goal is to navigate a maze by following the wall on the robot's right.
The first experiment tests whether the robot can align itself parallel
to a straight wall while moving forward.

## Experiment 1: Aligning with a Straight Wall

### Objective

Test whether the robot can correct a small heading error while moving
forward alongside a straight wall, and observe how it behaves when the
wall ends.

### Setup

The robot starts with the LiDAR 0.80 m from a straight wall on its right.
The controller uses the bearing of the closest LiDAR return to estimate
its heading relative to the wall. A bearing of -90° indicates that the
robot is parallel to the wall, provided the return comes from its face.

Within 1° of -90°, the robot drives straight at 0.10 m/s. For deviations
greater than 1° and up to 10°, it steers while moving forward at
0.08 m/s, with a turn rate of 0.07 rad/s in either direction. It stops
if the bearing deviates by more than 10°, if either the right sector
or the full scan has no valid return, or if the front sector detects
a surface less than 2.0 m away. The controller does not regulate
the distance to the wall in this experiment.

**Code version:** [wall_follower.py at `0db6a8b`](https://github.com/MonasteryStudent/mobile-robot-ws/blob/0db6a8b06a6b7cedde5bb8bd5599882db8d21b5b/src/mobile_robot_wall_following/mobile_robot_wall_following/wall_follower.py)

### Procedure

Set the robot's initial yaw using the `-Y` argument in the `create`
node of `src/mobile_robot_bringup/launch/wall_following.launch.xml`.
The argument takes radians. For each trial, change only `-Y` and keep
the spawn position and controller settings fixed.

| Initial yaw (°) | `-Y` value (rad) |
| ---: | ---: |
| 0 | `0.0` |
| -5 | `-0.0873` |
| +5 | `0.0873` |
| -15 | `-0.2618` |
| +15 | `0.2618` |

### Observations

| Initial yaw offset | Result |
| ---: | --- |
| 0° | Drove straight along the wall. |
| -5° (toward the wall) | Corrected its heading while moving forward and aligned parallel to the wall. |
| +5° (away from the wall) | Corrected its heading while moving forward and aligned parallel to the wall. |
| -15° (toward the wall) | Remained stationary. |
| +15° (away from the wall) | Remained stationary. |

At the end of the wall, the robot steered slightly to the right and
then stopped when the measured bearing left the allowed range.

### Interpretation

The controller corrected both tested 5° starting offsets. The 15°
offsets fell outside the allowed bearing range, so the robot did not
start moving. This test demonstrates heading correction; it does not
show whether the robot can maintain the target distance of 0.80 m.

The right turn at the wall end resembles the start of an outside-corner
maneuver. The robot stopped before it could round the corner and
continue following the wall.
