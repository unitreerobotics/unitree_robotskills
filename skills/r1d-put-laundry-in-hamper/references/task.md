# Put laundry in the hamper

Identify the target garment and a free fold. Check the grasp from the left wrist and use the head view to assess the hamper opening and travel clearance.

## Actions

Use the actions below as the scene warrants. Observe again after each motion.

- `pickup-station` Go to the calibrated pickup station if the robot is not already there.
- `approach` Choose a substantial fold in the garment on the floor. Keep the base stationary during close approach.
- `grasp` Close when the left wrist view shows garment inside both inner pads.
- `lift` Lift until the garment clears the floor and verify it moves with the gripper.
- `carry` Go to the calibrated hamper station after verifying the garment is secure and the route is clear.
- `position` Choose a point above the open hamper, away from the rim and lid.
- `release` Release above the opening and inspect whether the garment fell inside.
- `withdraw` Retract the empty gripper clear of the rim.

## Decision points

| Observation | Next action |
| --- | --- |
| The visible fabric may belong to another item. | Resolve the garment identity before approaching. |
| The garment is securely held and fully clear of the floor. | Check the route and select `carry` when the hamper station is available. |
| Fabric still hangs over the rim after release. | Inspect the placement and reassess access before requesting another motion. |

## Completion

The target garment is inside the hamper and the left gripper is empty and clear.
