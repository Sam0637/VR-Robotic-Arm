# Setup and Installation

## 1. Required software
- Unity Hub + Unity 6.3 LTS, version 6000.3.24f1 (use exactly this version), installed through Unity Hub
  with the Android Build Support module (+ OpenJDK + Android SDK & NDK Tools).
- GitHub Desktop (or Git).
- Meta Quest 3 headset, developer mode enabled (Meta Horizon phone app > Devices > Developer mode), USB-C cable.

## 2. Get the project
1. GitHub Desktop > File > Clone repository > Sam0637/VR-Robotic-Arm.
2. Unity Hub > Projects > Add > Add project from disk > select "Project/Robotic Arm" (not the repository root).
3. Open the project. The first import takes several minutes.

## 3. Unity packages (installed automatically from Packages/manifest.json)
- Universal Render Pipeline 17.3.0, Input System 1.20.0
- URDF Importer v0.5.2 (embedded in Packages/, its native plugins are excluded from Android builds)
- XR Plug-in Management 4.7.0, OpenXR 1.16.1, Unity OpenXR: Meta 2.7.0
- XR Interaction Toolkit 3.3.2 (+ Starter Assets and XR Interaction Simulator samples), XR Hands 1.7.3

## 4. XR settings (already saved in the project, check only)
Edit > Project Settings > XR Plug-in Management:
- Windows and Android tabs: OpenXR and Meta Quest feature group checked.
- OpenXR > Android tab: Meta Quest Touch Plus Controller Profile enabled.

## 5. Build to the headset
1. File > Build Profiles > Android > Switch Platform.
2. Plug the headset, put it on and accept "Allow USB debugging".
3. Run Device > Refresh > select the headset > Build And Run.
4. If the app does not start: headset Library > Unknown Sources > Robotic Arm.
