using System.Collections.Generic;
using Unity.XR.CoreUtils;
using UnityEngine;
using UnityEngine.InputSystem;
using UnityEngine.XR.ARFoundation;
using UnityEngine.XR.ARSubsystems;
using VRRoboticArm.Controller;
using VRRoboticArm.ProductionLine;
using VRRoboticArm.Robot;

namespace VRRoboticArm.MixedReality
{
    [DefaultExecutionOrder(-100)]
    public class MixedRealityPlacement : MonoBehaviour
    {
        public enum Hand { Right, Left }

        public bool mixedReality = true;
        public Hand hand = Hand.Right;

        public XROrigin xrOrigin;
        public Transform controller;
        public ControllerArmDriver armDriver;
        public ProductionLineBuilder lineBuilder;

        public float mixedRealityConveyorLength = 0.9f;
        public bool placeOnStart = true;
        public float maxRayDistance = 3f;
        public float touchHeightOffset = 0.02f;
        public float rotateSpeed = 60f;
        public float heightSpeed = 0.1f;

        public bool IsPlacing { get; private set; }

        Transform robotBase;
        Camera cam;
        ARRaycastManager raycastManager;
        ARPlaneManager planeManager;

        InputAction triggerAction;
        InputAction stickAction;
        InputAction placeAction;

        readonly List<ARRaycastHit> hits = new List<ARRaycastHit>();
        float yaw;
        float heightOffset;
        bool waitingForRelease;
        Vector3 lastDirection = Vector3.forward;

        string HandUsage => hand == Hand.Right ? "{RightHand}" : "{LeftHand}";

        void Awake()
        {
            if (armDriver == null) armDriver = FindAnyObjectByType<ControllerArmDriver>();
            if (lineBuilder == null) lineBuilder = FindAnyObjectByType<ProductionLineBuilder>();
            if (xrOrigin == null) xrOrigin = FindAnyObjectByType<XROrigin>();

            if (mixedReality && lineBuilder != null)
            {
                lineBuilder.createPedestal = false;
                lineBuilder.createFactoryHall = false;
                lineBuilder.conveyorLength = mixedRealityConveyorLength;
            }

            CreateActions();
        }

        void Start()
        {
            if (!mixedReality || xrOrigin == null)
            {
                enabled = false;
                return;
            }

            cam = xrOrigin.Camera;
            SetupPassthrough();
            SetupPlaneDetection();

#if UNITY_ANDROID && !UNITY_EDITOR
            if (!UnityEngine.Android.Permission.HasUserAuthorizedPermission("com.oculus.permission.USE_SCENE"))
                UnityEngine.Android.Permission.RequestUserPermission("com.oculus.permission.USE_SCENE");
#endif

            if (placeOnStart) BeginPlacement();
        }

        void OnEnable()
        {
            triggerAction?.Enable();
            stickAction?.Enable();
            placeAction?.Enable();
        }

        void OnDisable()
        {
            triggerAction?.Disable();
            stickAction?.Disable();
            placeAction?.Disable();
        }

        void OnDestroy()
        {
            triggerAction?.Dispose();
            stickAction?.Dispose();
            placeAction?.Dispose();
        }

        public void BeginPlacement()
        {
            IsPlacing = true;
            waitingForRelease = false;
            if (armDriver != null) armDriver.enabled = false;
        }

        public void EndPlacement()
        {
            IsPlacing = false;
            if (armDriver != null) armDriver.enabled = true;
        }

        void Update()
        {
            if (!IsPlacing)
            {
                if (placeAction.WasPressedThisFrame()) BeginPlacement();
                return;
            }

            if (waitingForRelease)
            {
                if (triggerAction.ReadValue<float>() < 0.1f) EndPlacement();
                return;
            }

            if (!ResolveReferences()) return;

            Vector2 stick = stickAction.ReadValue<Vector2>();
            if (Mathf.Abs(stick.x) > 0.3f) yaw += stick.x * rotateSpeed * Time.deltaTime;
            if (Mathf.Abs(stick.y) > 0.3f) heightOffset += stick.y * heightSpeed * Time.deltaTime;

            if (TryGetSurfacePoint(out Vector3 point)) Align(point);

            if (triggerAction.ReadValue<float>() > 0.6f) waitingForRelease = true;
        }

        bool ResolveReferences()
        {
            if (controller == null)
            {
                if (armDriver != null && armDriver.controller != null) controller = armDriver.controller;
                else
                {
                    var found = GameObject.Find(hand == Hand.Right ? "Right Controller" : "Left Controller");
                    if (found != null) controller = found.transform;
                }
            }

            if (robotBase == null)
            {
                if (lineBuilder != null && lineBuilder.robotBase != null) robotBase = lineBuilder.robotBase;
                else if (armDriver != null)
                {
                    var arm = armDriver.GetComponent<RobotArmController>();
                    if (arm != null && arm.IsReady) robotBase = arm.BaseLink;
                }
            }

            return controller != null && robotBase != null && cam != null;
        }

        bool TryGetSurfacePoint(out Vector3 point)
        {
            bool hasPlanes = planeManager != null && planeManager.trackables.count > 0;
            if (hasPlanes)
            {
                var ray = new Ray(controller.position, controller.forward);
                if (raycastManager.Raycast(ray, hits, TrackableType.PlaneWithinPolygon))
                {
                    foreach (var hit in hits)
                    {
                        if (hit.distance > maxRayDistance) continue;
                        if (Vector3.Dot(hit.pose.up, xrOrigin.transform.up) < 0.9f) continue;
                        point = hit.pose.position;
                        return true;
                    }
                }
                point = default;
                return false;
            }

            point = controller.position - xrOrigin.transform.up * touchHeightOffset;
            return true;
        }

        void Align(Vector3 surfaceWorld)
        {
            Transform origin = xrOrigin.transform;
            float scale = origin.lossyScale.x;

            Vector3 surface = origin.InverseTransformPoint(surfaceWorld);
            Vector3 head = origin.InverseTransformPoint(cam.transform.position);

            Vector3 toUser = head - surface;
            toUser.y = 0f;
            if (toUser.sqrMagnitude > 0.01f) lastDirection = toUser.normalized;
            Vector3 direction = Quaternion.Euler(0f, yaw, 0f) * lastDirection;

            Vector3 forward = robotBase.forward;
            forward.y = 0f;
            if (forward.sqrMagnitude < 1e-4f) forward = Vector3.forward;

            Quaternion rotation = Quaternion.LookRotation(forward.normalized, Vector3.up)
                                * Quaternion.Inverse(Quaternion.LookRotation(direction, Vector3.up));

            Vector3 anchor = robotBase.position - Vector3.up * heightOffset;
            Vector3 position = anchor - rotation * (surface * scale);

            origin.SetPositionAndRotation(position, rotation);
        }

        void SetupPassthrough()
        {
            cam.clearFlags = CameraClearFlags.SolidColor;
            cam.backgroundColor = new Color(0f, 0f, 0f, 0f);

            if (cam.GetComponent<ARCameraManager>() == null)
                cam.gameObject.AddComponent<ARCameraManager>();

            if (FindAnyObjectByType<ARSession>() == null)
                new GameObject("AR Session").AddComponent<ARSession>();
        }

        void SetupPlaneDetection()
        {
            GameObject rig = xrOrigin.gameObject;

            planeManager = rig.GetComponent<ARPlaneManager>();
            if (planeManager == null) planeManager = rig.AddComponent<ARPlaneManager>();
            planeManager.requestedDetectionMode = PlaneDetectionMode.Horizontal;

            raycastManager = rig.GetComponent<ARRaycastManager>();
            if (raycastManager == null) raycastManager = rig.AddComponent<ARRaycastManager>();
        }

        void CreateActions()
        {
            string h = HandUsage;

            triggerAction = new InputAction("Confirm", InputActionType.Value, $"<XRController>{h}/trigger");
            triggerAction.AddBinding("<Keyboard>/enter");

            stickAction = new InputAction("Adjust", InputActionType.Value, $"<XRController>{h}/thumbstick");

            placeAction = new InputAction("Place", InputActionType.Button, $"<XRController>{h}/secondaryButton");
            placeAction.AddBinding("<Keyboard>/p");
        }
    }
}
