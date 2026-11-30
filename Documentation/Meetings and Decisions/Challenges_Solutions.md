# Meetings and Decisions

## Decisions

| Decision | Reason |
|---|---|
| Unity 6000.3.24f1 for everyone | Avoid project upgrades and conflicts |
| Control the arm with the controller (hand tracking later) | More reliable to test without a headset |
| VR version for the delivery, mixed reality as future work | Not tested on a headset; risk too high before the deadline |
| One branch per feature, merged with pull requests | Keep main stable |
| Only one person edits a scene at a time | Unity scenes cannot be merged easily |

## Challenges

| Challenge | Cause | Solution |
|---|---|---|
| No closed-form inverse kinematics for the Niryo One | The Niryo One's geometry (offset wrist) has no simple formula | Numerical IK (damped least squares) built from the URDF, checked against the scene |
| Robot joints did not hold their position | Imported drives had zero stiffness, and the URDF keyboard controller overrode the targets | Drive stiffness, damping and force set by script; URDF keyboard controller disabled |
| Production line built rotated | Several objects are named "base_link"; the script took a rotated mesh | Robot base found by its Articulation Body, not by name |
| Robot pushed away from the line | The table top touched the robot's colliders | Solid pedestal under the robot, robot base locked |
| Parts slipping out of the gripper | Physics friction alone is not stable enough with small parts | Grasp assist: part attached to the gripper when it closes |
| Parts counted while still held | The bin detected any part entering it, even in the gripper | A part is counted only after being released |
| No VR headset available | Headset not yet borrowed | XR Interaction Simulator to test with keyboard and mouse |
| Arm reacting slowly | Joint speed limit (90°/s), controller smoothing, second camera rendering every frame | Causes identified, tuning planned |
| Merge conflicts on the same scene | Two people edited the same scene on different branches | One version kept after checking nothing was lost; one person per scene |
| .meta files duplicated | Unity was opened on an old version before pulling | Always Pull before opening Unity; discard Unity-generated changes |
| Repository hard to navigate | Unity template files, empty folders and editor files committed | Cleanup on a dedicated branch |

 

 