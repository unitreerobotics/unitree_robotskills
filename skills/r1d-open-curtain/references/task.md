# Open the curtain

Identify the main curtain, a reachable fold, and the clear direction of travel. Use the head view for the opening and the left wrist view for the fabric between the fingers.

## Actions

Use the actions below as the scene warrants. Observe again after each motion.

- `approach` Use the head image to find a free fold clear of the window frame. Project the target and move the open left gripper near it.
- `grasp` Close only when the left wrist image shows fabric between both fingers.
- `pull` Check that the fold is held and the track is clear. Choose a short base displacement along the rail and look again. Repeat only while the fold stays in the jaws and the opening is insufficient.
- `release` Open the left gripper when the requested opening is visible and the fabric is slack enough to release.
- `withdraw` Move the empty left gripper clear of the window and check the final image.

## Decision points

| Observation | Next action |
| --- | --- |
| Fabric lies between the fingers and the track is clear. | Preview a short `pull` along the track after confirming the grasp. |
| The opening is still too small and the fabric remains held. | Observe again and select the next short segment. |
| The curtain snags or the fabric slips. | Stop pulling and inspect the curtain and gripper. |

## Completion

The curtain has the requested opening, the jaws are clear, and the robot has stopped moving.
