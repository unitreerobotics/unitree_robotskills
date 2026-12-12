# Lessons from the real robot

English | [中文](lessons.zh.md)

What the R1-D taught while these steps were developed, failures included. Each line is something the code now does, or a reason not to change it. Read this before changing a step or its tuned values.

## Holding the plate

- Pinched at its rim from above, the plate fell out after a few minutes. Take it with one finger under the rim and one over it, fingers pointing at its centre.
- Slide the lower finger in along the worktop until the plate's near side has come up onto it. Then close the gripper all the way, once, and keep it closed. A gripper closed only partway, to make the plate hang level, left the plate behind or dropped it at the next turn of the waist.
- Level the plate with the wrist, never by loosening the hand. Closing with the fingers 30° down tips the plate's far side up by 20 to 35°; tipping the hand 20° down before closing nearly avoids that.
- A rim held in the gripper reads about 4 mm between the pads; an empty gripper reads 0.3 to 1.7 mm.
- One hand is enough. With two hands, lining the base up for both took longer than the whole one-hand take, and the hand that closed first tipped the plate.
- With the plate lifted above about 1.38 m, the wrist pushes against the head.
- With the waist turned, `set_torso` swings the plate round with the body. The waist is straightened with the arm turning the other way, so the plate stays where it is (`straighten_waist`).

## The door

- A hand closed on the handle bar must follow the door's arc about the hinge. Straight pulls dragged the whole microwave across the worktop; one arc opened the door without moving it.
- After the arc, the door is pushed the rest of the way from its inner side, the hand moving toward the hinge.
- A door that came back after a push was taken along by the hand as it withdrew. Take the hand off its face sideways, then back out in straight lines.
- A door at its stop does not move: stop pushing. Pushing on turned the whole robot about 20°.
- Shutting it needs a press of about 2 cm past the shut face, made far from the hinge. Without the press, or made 7 to 11 cm from the hinge, the door was left ajar.

## Into and out of the microwave

- Open the door fully with the free hand before the loaded hand comes near. Taking the plate around a half-open door's edge cost a quarter of an hour.
- Let go inside only when the whole plate is past the opening's front edge. A plate let go with its middle at the edge fell as the hand came out.
- From too far back, the hand gets the plate in but cannot set it down: the base brings the hand in, so the arm still has reach at the end.
- On the slanted way in, the other arm can hit the open door's edge.
- A slide that drags on the worktop reports "reached" but ends 3 to 10 mm short, so it is sent on further before the gripper closes.
- A touch counts only when a second touch confirms it. A hand still trailing its command reads as stopped about 3 cm high.
- After a failed grasp inside the oven, do not try again blindly: each try may push the plate against the back.

## Seeing the microwave and the plate

- The fits use the head camera image only; depth is not used.
- From a lift of 0.33 m the head is only 12 to 14 cm above the worktop and cannot see the microwave's lower front edge. The steps raise the lift to about 0.65 m before they measure.
- From where a task begins, 1 to 1.3 m away, the microwave was measured up to 9 cm and 10° off. From the door stance every answer was within 1.5 cm and 2°. So every step measures again from where it stands.
- A wide-open door's bar reads like a shut door's, so an open door is also fitted by the door's own end. A door left ajar looks shut by its edges, so its bar is used instead.
- The door's ends in the model must sit where the real door's are, or every open-door fit is refused.
- A plate in the unlit cavity differs from the oven floor by only 3 to 5.5 grey levels. Inside, the likeliest place is used rather than a fit.
- The held plate and the hand hide 14 to 19% of the outline. They are passed to the fits as occluders.
- A search with no door evidence once landed 23 cm off, so it is refused.
- A door panel less than 23 px across cannot be read by its ends.

## The base and its odometry

- Positive `angular.z` turns the R1-D right, against Unitree's document. The code flips the sign.
- `rt/lowstate`'s own IMU reads all zeros: the heading comes from `rt/secondary_imu`. That IMU sits above the waist, so the waist's angle is subtracted from its yaw. Standing still, it drifts about 3° a minute.
- `rt/cmd_vel` and `rt/state_vel` are normalized and scale with the gear. Keep the base in its mid gear (1.0 m/s): a faster gear cannot be seen in the feedback and makes every move longer.
- `rt/state_vel` reads zero below its dead zones (0.005 linear, 0.02 angular). Turns slower than 0.1 rad/s and moves slower than 0.04 m/s stall.
- The first 4 cm of a move go at most 0.05 m/s, or the casters drag the heading round. The heading hold never turns tighter than a 0.4 m radius, or slow moves stall.
- When the casters stand across a turn on the spot, the wheels spin and the body stays put. Driving on about 5 cm while turning frees it, 7 times in 8.
- A big turn right after a backward leg got stuck about half the time and kept driving backward. Nudge 4 cm forward first.
- Odometry drifted 25 cm and 32° over 55 minutes, so nothing measured in an earlier step is trusted for the centimeters a step needs.
- Odometry cannot tell when the base is held: against furniture it counted 0.31 m for 2.5 cm of real travel, and slipping wheels count a third to a half more than the base moves. Check the image after moves near furniture.
- Nothing sees behind the base. A 0.25 m back-up in front of the microwave put the rear corner on the worktop across the aisle. So base moves keep off the worktop behind, placed by the microwave's measured pose and the aisle's width.
- A 0.5 m move toward the worktop drove the base into the cabinet under the microwave. Approach the worktop in short moves.
- `go_to` legs end 2 to 8 cm past the target, about 0.25 s of speed. A leg that overshoots is driven back along itself.

## The body and arms

- The waist's real range is ±0.61 rad, although the URDF says ±2.6.
- The head yaw has about 2.3° of backlash. Head moves always end from the same direction, and pitch moves end moving down.
- A gripper held closed at full torque switches itself off. Its command is kept close to its measured position.
- The lift's height is trusted only once it is homed and reads above zero; its tolerance is 5 mm.
- `CheckMode` can time out once, so it is asked twice.
- A plan that takes a hand a hand's width across the body's midline is refused from any starting posture; 0.10 m back on the hand's own side works.
- A hand that stopped short may still be pressing. Before this was tracked from move to move, 8 of 10 moves back ended in contact again.
- Small moves of the right hand beside the microwave turned the waist 20° and swung the resting left arm into the open door. Those moves keep the waist fixed.
- A status read during an IK solve once stopped a door pull at 28 of 90°. The kinematics model is locked while it solves.
- A plate held at 2.1 mm looked like an empty hand and was grasped again, which opened the gripper. Whether a hand holds the plate is judged by what the task did with it and the commanded opening, not by the opening alone.

## The tools

- Every move and turn returns a head image. Models asked for one after 158 of 171 motions, and each extra `observe` costs a model round trip of about 20 s.
- Results that spoke of "the main camera" made models ask for a camera named "main". `observe` accepts it.

## The dining table

- The table top is clear glass: neither the head camera nor any other sensor shows where it starts. Only its height is known. Step 9 finds it by touch, twice: first at a point 13 cm nearer the body, then again after sliding the plate out over the glass.
- The plate's flat bottom (radius 0.081 m) meets the glass first, wherever it lies over it. One touch alone therefore cannot prove the plate's centre is over the glass, which is why there is a second touch after the slide.
- The left hand hangs below the glass's height at rest, so it is tucked first. After letting go, the base backs away with the hand: drawn in or swung down over the table, the arm runs into the glass.

## Failures

- After a failure part-way, go on from where the robot stands. Undoing what went well (hand out, arm to rest, base backed away) cost 8 minutes once, and brought the robot back to the same place.
- The same failure twice means the method is wrong, not the number. Change where the base stands or how the hand comes in; do not shift the same motion by a few more centimeters.
