using UnityEngine;
using UnityEngine.InputSystem;
using VRRoboticArm.Robot;
using TrackedPoseDriver = UnityEngine.InputSystem.XR.TrackedPoseDriver;

namespace VRRoboticArm.Controller
{
    [DefaultExecutionOrder(100)]
    [RequireComponent(typeof(ArmIKFollower))]
    [RequireComponent(typeof(GripperController))]
    [RequireComponent(typeof(GripperGraspAssist))]
    public class ControllerArmDriver : MonoBehaviour
    {
        public enum Hand { Right, Left }

        public Hand hand = Hand.Right;
        public Transform controller;

        [Tooltip("Space the controller motion is measured in. Empty = the controller's parent (Camera Offset of the XR Origin), " +
                 "so moving or turning the XR Origin does not move the arm.")]
        public Transform trackingSpace;
        [Tooltip("Turn off the XR Origin's move, turn, teleport and climb providers: the user stays in place.")]
        public bool disableLocomotion = true;

        [Range(0.1f, 2f)] public float motionScale = 1f;
        [Range(1f, 40f)] public float smoothing = 15f;
        [Range(0f, 0.01f)] public float deadZone = 0.002f;
        public bool followControllerRotation = false;
        public bool holdGripToMove = false;

        [Tooltip("Limits on the wrist position (m from the shoulder): the elbow always stays bent.")]
        public float maxReach = 0.36f;
        public float minReach = 0.15f;
        [Tooltip("The wrist stays at least this far (m) from the vertical axis of the base (singularity).")]
        public float minRadius = 0.10f;
        public float minHeight = 0.015f;

        [Header("Gripper orientation with the thumbstick")]
        [Tooltip("Thumbstick left/right turns the gripper around its axis, up/down tilts it. Click the thumbstick to reset.")]
        public bool thumbstickOrientation = true;
        public float rollSpeed = 120f;   // degrees per second
        public float tiltSpeed = 60f;    // degrees per second
        [Range(0f, 0.9f)] public float stickDeadZone = 0.25f;

        [Header("Collisions")]
        [Tooltip("The tool point stays this far (m) above the conveyor, the bins and the floor, " +
                 "so the gripper and the held part cannot be pushed through them.")]
        public float surfaceClearance = 0.012f;

        [Header("Feedback")]
        public bool haptics = true;

        [Range(0.1f, 1f)] public float closeThreshold = 0.6f;
        [Range(0f, 0.9f)] public float openThreshold = 0.4f;

        public bool GripperClosed { get; private set; }
        public bool IsDriving { get; private set; }

        static readonly Vector3 ShoulderLocal = new Vector3(0f, 0.183f, 0f);
        const float WristToTool = 0.108f; // joint 5 to the tool point, along the gripper (from the URDF)

        ArmIKFollower follower;
        RobotArmController arm;
        GripperController gripper;
        GripperGraspAssist grasp;
        Transform target;
        Component hapticPlayer;
        System.Reflection.MethodInfo hapticMethod;
        readonly RaycastHit[] surfaceHits = new RaycastHit[16];
        readonly System.Collections.Generic.List<Collider> heldColliders = new System.Collections.Generic.List<Collider>();

        InputAction triggerAction;
        InputAction gripAction;
        InputAction recenterAction;
        InputAction trackedAction;
        InputAction stickAction;
        InputAction resetOrientationAction;

        bool anchored;
        bool rotationModeApplied;
        Vector3 controllerAnchorPos;      // in tracking space
        Quaternion controllerAnchorRot;   // in tracking space
        Vector3 targetAnchorPos;
        Quaternion targetAnchorRot;
        Vector3 filteredControllerPos;
        Vector3 smoothedTargetPos;

        string HandUsage => hand == Hand.Right ? "{RightHand}" : "{LeftHand}";

        void Awake()
        {
            follower = GetComponent<ArmIKFollower>();
            arm = GetComponent<RobotArmController>();
            gripper = GetComponent<GripperController>();
            grasp = GetComponent<GripperGraspAssist>();

            target = new GameObject("Controller IK Target").transform;
            follower.target = target;
            follower.followTarget = false;

            CreateActions();
        }

        void Start()
        {
            if (arm == null || !arm.IsReady)
            {
                enabled = false;
                return;
            }

            target.position = CurrentToolPoint();
            target.rotation = Quaternion.LookRotation(Vector3.down, arm.BaseLink.forward);
            smoothedTargetPos = target.position;
            follower.followTarget = true;

            if (controller == null) controller = FindOrCreateController();
            if (trackingSpace == null && controller != null) trackingSpace = controller.parent;
            if (disableLocomotion) DisableLocomotion();
            FindHaptics();
            if (grasp != null)
            {
                grasp.Grasped += _ => Pulse(0.6f, 0.08f);
                grasp.Released += _ => Pulse(0.3f, 0.05f);
            }
        }

        /// <summary>
        /// Finds the XR Interaction Toolkit "HapticImpulsePlayer" of the controller by name,
        /// so this script does not depend on XR Interaction Toolkit types.
        /// </summary>
        void FindHaptics()
        {
            if (!haptics || controller == null) return;
            Transform root = controller.root;
            foreach (var c in root.GetComponentsInChildren<MonoBehaviour>(true))
            {
                if (c == null || c.GetType().Name != "HapticImpulsePlayer") continue;
                // The player of the driving hand: on the controller or one of its children.
                if (!c.transform.IsChildOf(controller) && !controller.IsChildOf(c.transform)) continue;
                var m = c.GetType().GetMethod("SendHapticImpulse", new[] { typeof(float), typeof(float) });
                if (m == null) continue;
                hapticPlayer = c;
                hapticMethod = m;
                return;
            }
        }

        void Pulse(float amplitude, float duration)
        {
            if (!haptics || hapticMethod == null || hapticPlayer == null) return;
            try { hapticMethod.Invoke(hapticPlayer, new object[] { amplitude, duration }); }
            catch (System.Exception) { hapticMethod = null; }
        }

        /// <summary>
        /// Disables the XR Origin's locomotion (move, turn, teleport, climb) so the user cannot drift away
        /// from the robot. Found by type name so this script does not depend on XR Interaction Toolkit types.
        /// </summary>
        void DisableLocomotion()
        {
            Transform rig = controller != null ? controller.root : null;
            if (rig == null) return;
            foreach (var behaviour in rig.GetComponentsInChildren<MonoBehaviour>(true))
            {
                if (behaviour == null) continue;
                string n = behaviour.GetType().Name;
                if (n.EndsWith("MoveProvider") || n.EndsWith("TurnProvider") ||
                    n == "TeleportationProvider" || n == "ClimbProvider")
                    behaviour.enabled = false;
            }
            // The thumbstick now turns the gripper: hide the teleport ray it would also show.
            foreach (var t in rig.GetComponentsInChildren<Transform>(true))
                if (t.name.Contains("Teleport Interactor")) t.gameObject.SetActive(false);
        }

        /// <summary>Controller position in the tracking space (or world if there is none).</summary>
        Vector3 ControllerLocalPosition() =>
            trackingSpace != null ? trackingSpace.InverseTransformPoint(controller.position) : controller.position;

        /// <summary>Controller rotation in the tracking space (or world if there is none).</summary>
        Quaternion ControllerLocalRotation() =>
            trackingSpace != null ? Quaternion.Inverse(trackingSpace.rotation) * controller.rotation : controller.rotation;

        /// <summary>Converts a direction measured in the tracking space to the world, without scaling.</summary>
        Vector3 SpaceToWorld(Vector3 v) => trackingSpace != null ? trackingSpace.rotation * v : v;

        void OnEnable()
        {
            triggerAction?.Enable();
            gripAction?.Enable();
            recenterAction?.Enable();
            trackedAction?.Enable();
            stickAction?.Enable();
            resetOrientationAction?.Enable();
        }

        void OnDisable()
        {
            triggerAction?.Disable();
            gripAction?.Disable();
            recenterAction?.Disable();
            trackedAction?.Disable();
            stickAction?.Disable();
            resetOrientationAction?.Disable();
            IsDriving = false;
            anchored = false;
        }

        void OnDestroy()
        {
            triggerAction?.Dispose();
            gripAction?.Dispose();
            recenterAction?.Dispose();
            trackedAction?.Dispose();
            stickAction?.Dispose();
            resetOrientationAction?.Dispose();
        }

        void Update()
        {
            ApplyRotationMode();
            UpdateOrientationFromStick();
            UpdateGripper();
            UpdateArmTarget();
        }

        void ApplyRotationMode()
        {
            if (followControllerRotation == rotationModeApplied) return;
            rotationModeApplied = followControllerRotation;
            if (followControllerRotation)
            {
                follower.orientationMode = ArmIKFollower.OrientationMode.MatchTargetForward;
            }
            else
            {
                follower.orientationMode = ArmIKFollower.OrientationMode.PointDown;
                target.rotation = Quaternion.LookRotation(Vector3.down, arm.BaseLink.forward);
            }
            anchored = false;
        }

        /// <summary>Thumbstick: left/right = wrist roll, up/down = tilt. Thumbstick click = back to vertical.</summary>
        void UpdateOrientationFromStick()
        {
            if (!thumbstickOrientation || followControllerRotation) return;

            if (resetOrientationAction.WasPressedThisFrame())
            {
                follower.tiltDegrees = 0f;
                follower.wristRollDegrees = 0f;
                return;
            }

            Vector2 stick = stickAction.ReadValue<Vector2>();
            float x = Mathf.Abs(stick.x) > stickDeadZone ? stick.x : 0f;
            float y = Mathf.Abs(stick.y) > stickDeadZone ? stick.y : 0f;
            if (x == 0f && y == 0f) return;

            follower.controlWristRoll = true;
            follower.wristRollDegrees = Mathf.Clamp(follower.wristRollDegrees + x * rollSpeed * Time.deltaTime, -147f, 147f);
            follower.tiltDegrees = Mathf.Clamp(follower.tiltDegrees + y * tiltSpeed * Time.deltaTime, -60f, 60f);
        }

        void UpdateGripper()
        {
            float trigger = triggerAction.ReadValue<float>();
            if (!GripperClosed && trigger >= closeThreshold)
            {
                GripperClosed = true;
                gripper.Close();
            }
            else if (GripperClosed && trigger <= openThreshold)
            {
                GripperClosed = false;
                gripper.Open();
            }
        }

        void UpdateArmTarget()
        {
            bool tracked = controller != null && trackedAction.ReadValue<float>() > 0.5f;
            bool allowed = !holdGripToMove || gripAction.ReadValue<float>() > 0.5f;

            if (!tracked || !allowed)
            {
                IsDriving = false;
                anchored = false;
                return;
            }

            if (!anchored || recenterAction.WasPressedThisFrame())
                Anchor();

            IsDriving = true;

            // Measured in the tracking space: moving or turning the XR Origin does not move the arm,
            // only the hand moving relative to the user's play area does.
            Vector3 raw = ControllerLocalPosition();
            float dist = (raw - filteredControllerPos).magnitude;
            if (dist > deadZone)
                filteredControllerPos = Vector3.MoveTowards(filteredControllerPos, raw, dist - deadZone);

            Vector3 desired = targetAnchorPos + SpaceToWorld(filteredControllerPos - controllerAnchorPos) * motionScale;
            desired = ClampToWorkspace(desired);
            desired = KeepAboveSurfaces(desired);

            float k = 1f - Mathf.Exp(-smoothing * Time.deltaTime);
            smoothedTargetPos = Vector3.Lerp(smoothedTargetPos, desired, k);
            target.position = smoothedTargetPos;

            if (followControllerRotation)
            {
                Quaternion localDelta = ControllerLocalRotation() * Quaternion.Inverse(controllerAnchorRot);
                Quaternion spaceRot = trackingSpace != null ? trackingSpace.rotation : Quaternion.identity;
                Quaternion delta = spaceRot * localDelta * Quaternion.Inverse(spaceRot);
                target.rotation = Quaternion.Slerp(target.rotation, delta * targetAnchorRot, k);
            }
        }

        void Anchor()
        {
            controllerAnchorPos = filteredControllerPos = ControllerLocalPosition();
            controllerAnchorRot = ControllerLocalRotation();
            targetAnchorPos = smoothedTargetPos = target.position;
            targetAnchorRot = target.rotation;
            anchored = true;
        }

        Vector3 ClampToWorkspace(Vector3 world)
        {
            Transform b = arm.BaseLink;
            Vector3 local = b.InverseTransformPoint(world);
            if (local.y < minHeight) local.y = minHeight;

            // Limits are applied to the wrist (the tool point minus the hand length along the gripper),
            // so the arm never has to straighten fully or reach over its own base.
            Vector3 approach = follower.ApproachLocal(local);
            Vector3 fromShoulder = local - approach * WristToTool - ShoulderLocal;

            Vector2 horizontal = new Vector2(fromShoulder.x, fromShoulder.z);
            if (horizontal.magnitude < minRadius)
            {
                horizontal = horizontal.sqrMagnitude > 1e-8f ? horizontal.normalized * minRadius : new Vector2(0f, minRadius);
                fromShoulder.x = horizontal.x;
                fromShoulder.z = horizontal.y;
            }

            float d = fromShoulder.magnitude;
            if (d > maxReach) fromShoulder *= maxReach / d;
            else if (d < minReach && d > 1e-5f) fromShoulder *= minReach / d;
            local = ShoulderLocal + fromShoulder + approach * WristToTool;

            if (local.y < minHeight) local.y = minHeight;
            return b.TransformPoint(local);
        }

        /// <summary>
        /// Lifts the target so the tool point (and the part it holds) stays above the conveyor, the bins
        /// and the floor. Only fixed or kinematic objects count: loose parts can still be grabbed.
        /// </summary>
        Vector3 KeepAboveSurfaces(Vector3 p)
        {
            float clearance = surfaceClearance;
            Rigidbody held = grasp != null ? grasp.Held : null;
            if (held != null)
            {
                // Distance from the tool point down to the bottom of the held part.
                float toolY = CurrentToolPoint().y;
                held.GetComponentsInChildren(heldColliders);
                foreach (var c in heldColliders)
                    if (c != null && !c.isTrigger)
                        clearance = Mathf.Max(clearance, toolY - c.bounds.min.y + 0.004f);
            }

            const float above = 0.3f;
            Vector3 origin = p + Vector3.up * above;
            int n = Physics.SphereCastNonAlloc(origin, 0.012f, Vector3.down, surfaceHits, above + 0.2f,
                ~0, QueryTriggerInteraction.Ignore);

            float surfaceY = float.NegativeInfinity;
            for (int i = 0; i < n; i++)
            {
                var hit = surfaceHits[i];
                if (hit.distance <= 0f || hit.collider == null) continue;
                if (hit.collider.GetComponentInParent<ArticulationBody>() != null) continue; // the robot itself
                var rb = hit.collider.attachedRigidbody;
                if (rb != null && (!rb.isKinematic || rb == held)) continue;              // loose or held parts
                surfaceY = Mathf.Max(surfaceY, hit.point.y);
            }

            if (p.y < surfaceY + clearance) p.y = surfaceY + clearance;
            return p;
        }

        Vector3 CurrentToolPoint()
        {
            var q = new double[NiryoOneKinematics.JointCount];
            var p = new double[3];
            var a = new double[3];
            arm.GetCommandedJointAnglesRadians(q);
            NiryoOneKinematics.ForwardKinematics(q, follower.toolOffset, p, a);
            return arm.BaseLink.TransformPoint(new Vector3((float)-p[1], (float)p[2], (float)p[0]));
        }

        void CreateActions()
        {
            string h = HandUsage;

            triggerAction = new InputAction("Gripper Trigger", InputActionType.Value, $"<XRController>{h}/trigger");
            triggerAction.AddBinding("<Keyboard>/space");

            gripAction = new InputAction("Hold To Move", InputActionType.Value, $"<XRController>{h}/grip");

            recenterAction = new InputAction("Recenter", InputActionType.Button, $"<XRController>{h}/primaryButton");
            recenterAction.AddBinding("<Keyboard>/r");

            trackedAction = new InputAction("Is Tracked", InputActionType.Value, $"<XRController>{h}/isTracked");

            stickAction = new InputAction("Gripper Orientation", InputActionType.Value, $"<XRController>{h}/{{Primary2DAxis}}",
                expectedControlType: "Vector2");
            stickAction.AddCompositeBinding("2DVector")
                .With("Up", "<Keyboard>/i").With("Down", "<Keyboard>/k")
                .With("Left", "<Keyboard>/j").With("Right", "<Keyboard>/l");

            resetOrientationAction = new InputAction("Reset Orientation", InputActionType.Button, $"<XRController>{h}/{{Primary2DAxisClick}}");
            resetOrientationAction.AddBinding("<Keyboard>/o");
        }

        Transform FindOrCreateController()
        {
            string side = hand == Hand.Right ? "Right" : "Left";
            foreach (string n in new[] { $"{side} Controller", $"{side}Hand Controller", $"{side} Hand Controller" })
            {
                var found = GameObject.Find(n);
                if (found != null) return found.transform;
            }

            Camera cam = Camera.main;
            Transform space = cam != null ? cam.transform.parent : null;

            var go = new GameObject($"{side} Controller");
            go.SetActive(false);
            go.transform.SetParent(space, false);
            var tpd = go.AddComponent<TrackedPoseDriver>();
            tpd.trackingType = TrackedPoseDriver.TrackingType.RotationAndPosition;
            tpd.positionInput = new InputActionProperty(
                new InputAction("Position", InputActionType.Value, $"<XRController>{HandUsage}/devicePosition", expectedControlType: "Vector3"));
            tpd.rotationInput = new InputActionProperty(
                new InputAction("Rotation", InputActionType.Value, $"<XRController>{HandUsage}/deviceRotation", expectedControlType: "Quaternion"));
            go.SetActive(true);
            return go.transform;
        }
    }
}
