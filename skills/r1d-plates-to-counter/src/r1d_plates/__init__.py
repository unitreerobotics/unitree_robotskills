"""r1d_plates - Unitree R1-D: three plates from the dining table to the kitchen counter behind the robot.

Robot-side package (runs on the NX, user unitree). Modules:
  paths       every path / URL / config file (config/site*.json, config/robot*.json, poses, plans)
  client      JSON-line TCP client of the controller (controller/r1ctl_ff.py, 127.0.0.1:7777)
  kinematics  URDF FK + natural-posture IK of the A7D arms (TCP = Dex1 pad centre)
  guard       table-collision guard + contact watchdog in front of every motion
  grasp       two-hand side lip pinch: look, checkpoints (go), nudge, abort
  stages      dock, grasp, carry (turn 90 + 90, square up, leg), leg, side, turn, ret
  counter     carry plan, shift, waist, place on the counter
  startpark   engage from the hanging pose, back, init, head, park (+ operator-stop watch)
  edge_cam    counter edge from the head image; events: dashboard timeline; recover: after the stop button
  controller/ the 200 Hz daemon; perception/ the head-camera service; planning/ the offline grasp planner
  bin/        launchers under the 2026-11-14 file names (the dashboard stop button matches them)
The entry point for an operator / agent is scripts/r1.sh on the laptop.
"""
__version__ = "1.0.0+20261114"
