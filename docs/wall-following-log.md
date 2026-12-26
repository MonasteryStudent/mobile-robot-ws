# Wall Following Development Log

This log tracks the development of a ROS 2 controller for a mobile robot
that uses a 2D LiDAR to follow the wall on its right in Gazebo. The goal
is to navigate a maze by following walls and turning corners.

Each entry records what changed, what was tested, and where to pick up
in the next session.

## 2026-12-12

Restricted wall tracking to returns from the right LiDAR sector. The
robot behaved as before with a single wall. With a closer wall on the
left, it still followed the wall on the right.

Next: Test a 90° right turn in Gazebo and observe how the controller
responds at the corner.

## 2026-12-19

Completed the first 90° right-hand corner test. Widened the accepted LiDAR
bearing and distance ranges and increased the turn rate from 0.07 to 0.10 rad/s.
The robot rounded the corner and followed the second wall to its end.

Next: Build a closed rectangular wall loop in Gazebo 
and check whether the robot completes a full lap around the outside,
keeping the wall on its right through all four corners.

## 2026-12-26

Built a closed loop with four 3 m walls. Starting halfway along the first
wall (x = 0.0 m), the robot completed a full lap with the wall on its
right. The straight speed was 0.16 m/s, and the cornering commands were
0.14 m/s forward speed and 0.20 rad/s turn rate.

Next: Keep the outer loop as a test world and build a separate world
with a 90° inside corner. Run the current controller unchanged and
check whether it stops when the front LiDAR sector detects the
cross wall. The goal is to turn left and continue following the
wall on the right.