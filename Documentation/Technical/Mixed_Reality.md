Mixed reality

Script: Assets/Scripts/MixedReality/MixedRealityPlacement.cs


Problem

In mixed reality the virtual production line is placed at a fixed position in the scene. In the real room this position can be inside a wall, a desk or any furniture, so the conveyor appears through real objects.


Solution

At start, the user places the whole setup (robot, conveyor, bins and score board) on a real table. The virtual objects never move: the script moves the XR Origin instead, so the real room is aligned with the virtual setup. Physics, the robot and the conveyor are not affected.


Placement

1. When the application starts, the setup follows the right controller.
2. Point the controller at a real table: the robot base goes where the controller points. If no table is detected, put the controller on the table where the robot base should go.
3. The robot automatically faces you, with the conveyor between the robot and you.
4. Thumbstick left/right: rotate. Thumbstick up/down: raise or lower.
5. Press and release the trigger to confirm. The arm can then be controlled as usual.
6. Press B (Y on the left controller) at any time to place the setup again.

Without a headset: Enter confirms, P starts placement again.


Setup

1. Add the MixedRealityPlacement component to any object of the scene (for example Production Line).
2. Tick Mixed Reality for the mixed reality version, untick it for the VR version. Nothing else changes in the scene.
3. With Mixed Reality ticked, the pedestal and the factory hall are not built, and the conveyor is shortened to Mixed Reality Conveyor Length (0.9 m by default) so the setup fits on a normal table.
4. The script adds the AR Session, the AR Camera Manager (passthrough), the AR Plane Manager and the AR Raycast Manager if they are missing, and sets the camera background to transparent.


Settings

Mixed Reality Conveyor Length: length of the conveyor in mixed reality.
Place On Start: start in placement mode.
Max Ray Distance: maximum distance to a detected table.
Touch Height Offset: height between the controller and the table when no table is detected.
Rotate Speed and Height Speed: speed of the thumbstick adjustments.


Requirements on the headset

Table detection uses the room set up in the Quest settings (Space Setup). The room must be set up and the table declared in it, and the application asks for the spatial data permission the first time. Without it, the controller can still be put on the table to place the setup.
Passthrough works in a build on the headset (Android). Over Quest Link, passthrough must be enabled in the Meta Quest Link app developer settings, and table detection is usually not available, so the controller is put on the table instead.
In the URP settings, post-processing must be off on the camera and HDR must be off, otherwise the background is not transparent.
