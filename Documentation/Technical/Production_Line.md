# Production line (conveyor + sorting)

Scripts in `Project/Robotic Arm/Assets/Scripts/ProductionLine/`, namespace `VRRoboticArm.ProductionLine`.

## Scenario

Coloured parts (red, green, blue) arrive on a conveyor in front of the robot. The belt stops when a part reaches the robot. The user makes the robot pick the part and drop it in the bin of the same colour. A score board counts correctly sorted, wrongly sorted and missed parts.

## Scripts

| Script | Role |
|---|---|
| `ProductionLineBuilder.cs` | Builds everything on Play: conveyor, spawner, stop zone, 3 bins, score board. Optional: pedestal under the robot and simple factory hall (both off by default for mixed reality). |
| `ConveyorBelt.cs` | Moves the parts lying on the belt (kinematic Rigidbody trick: the belt is moved back, then forward with `MovePosition`, so friction drags the parts). |
| `PartSpawner.cs` | Drops a part of random colour every few seconds (never too close to the previous one). |
| `ProductionPart.cs` | Colour of a part (`PartColor`), removed if it falls far. |
| `ConveyorStopZone.cs` | Trigger in front of the robot: the belt stops while a part is inside. |
| `SortingBin.cs` | Trigger inside a bin: a part staying 0.5 s is counted (right or wrong colour). |
| `MissedPartZone.cs` | Trigger at the end of the belt: the part was missed. |
| `ProductionScore.cs` | Counters, shown on a 3D text (visible in VR). |

## Setup

1. Open a scene containing the robot (e.g. `RobotTestImport`).
2. **GameObject → Create Empty**, name it `Production Line`, keep it at position 0, rotation 0, scale 1.
3. **Add Component → ProductionLineBuilder**. Select it: yellow boxes in the Scene view preview the belt and the bins.
4. Press Play.

All positions are given in the robot frame (metres from the robot base: x in front, y to the robot's left, z up), so the line stays within reach if the robot is moved. The layout was checked with the IK model: the pick-up point on the belt and the three bins are reachable with the gripper pointing down.

## Notes

- The builder locks the robot base (`ArticulationBody.immovable`) so the robot cannot be pushed away from the line.
- Mixed reality: **Create Pedestal** and **Create Factory Hall** are off, so only the robot, the conveyor, the bins, the parts and the score board are virtual; the real room and table are seen through passthrough. Tick them again for a fully virtual (VR) version.
- Part size is 3 cm because the Niryo gripper opening is small; picking itself (attaching the part to the gripper) is a separate task.
- Not yet run inside Unity: the scripts compile against the Unity API signatures, but sizes, speed and friction may need tuning.

## Headset

- On start, the XR Origin is placed on the floor, 0.7 m in front of the robot, facing it (Place User In Front Of Conveyor, User Distance).
- The XR Interaction Simulator is disabled automatically in headset builds (it stays active in the editor).
- Objects built at runtime use the URP Lit material in Assets/Resources/ProductionLineBase.mat, because the default material of CreatePrimitive is not included in Android builds (objects appeared purple).

## Physics

- Physics runs at 90 steps per second (Fixed Timestep 0.0111) with 10 solver iterations, so the small parts do not go through the belt.
- Parts use a grippy, non-bouncy material and a low depenetration speed (0.5 m/s): a part squeezed against the belt is pushed out gently instead of being shot through it.
- The gripper force is limited to 40 N, and the arm target is kept above the belt, the bins and the floor (Surface Clearance in ControllerArmDriver).

## Ambient music

AmbientMusic.cs generates calm background music in code (no audio file), added by the builder (Ambient Music, Music Volume). X on the left controller or M turns it on and off.

## Sound effects

- RobotMotorSound.cs: soft motor hum generated in code, a little louder and higher when the joints turn faster, silent when the arm is still.
- ProductionSounds.cs: chime when a part is counted in the right bin, buzz in the wrong bin or when a part is missed.
- Both are added by the builder (Sound Effects, Motor Volume).
