using UnityEngine;
using UnityEngine.UI;

namespace VRRoboticArm.Robot
{
    /// <summary>
    /// Picture-in-picture view from the gripper, shown in the top-left corner of the screen.
    ///
    /// A small camera follows the gripper (computed from the measured joint angles with the
    /// Niryo One kinematic model) and looks along it, between the fingers. The robot's own meshes
    /// are hidden from this camera, except the two fingers, so the gripper body does not block the view.
    ///
    /// Where the image is shown:
    /// - Display Anchor empty, no headset (editor, simulator): fixed in the top-left corner of the Game view.
    /// - Display Anchor empty, headset active: fixed in the top-left corner of the field of view.
    /// - Display Anchor set (e.g. Left Controller): small screen attached to that object.
    ///
    /// Put this on the robot root (niryo_one), next to RobotArmController.
    /// </summary>
    [RequireComponent(typeof(RobotArmController))]
    public class GripperCameraView : MonoBehaviour
    {
        [Header("Camera on the gripper")]
        [Tooltip("Distance (m) from gripper_base along the gripper to the point the view is centred on (between the fingers).")]
        public float toolOffset = 0.06f;
        [Tooltip("Distance (m) behind that point where the camera sits. Larger = wider view around the part.")]
        public float cameraBackOffset = 0.07f;
        [Tooltip("Sideways shift (m) of the camera.")]
        public float cameraSideOffset = 0f;
        [Range(30f, 110f)] public float fieldOfView = 70f;
        [Tooltip("Size of the image in pixels. 256 is enough on a standalone headset.")]
        public int resolution = 512;

        [Header("What the camera sees")]
        [Tooltip("Hide the robot's meshes from this camera so the gripper body does not block the view.")]
        public bool hideRobotBody = true;
        [Tooltip("Keep the two fingers visible, to see the part between them.")]
        public bool keepFingersVisible = true;
        [Tooltip("A layer not used by the project (0-31). The robot meshes are moved to it; the main camera still sees them.")]
        public int hiddenLayer = 30;

        [Header("Screen")]
        public bool showScreen = true;
        [Tooltip("Size of the image on a 1080p screen, in pixels (editor / simulator).")]
        public float screenSizePixels = 360f;
        [Tooltip("Gap to the top-left corner, in pixels (editor / simulator).")]
        public float screenMarginPixels = 16f;
        [Tooltip("In the headset: position of the image relative to the eyes (m). Default: top left, 45 cm ahead.")]
        public Vector3 headsetLocalPosition = new Vector3(-0.15f, 0.09f, 0.45f);
        [Tooltip("In the headset: width of the image (m).")]
        public float headsetSize = 0.12f;
        [Tooltip("Optional: attach the image to this object instead (e.g. Left Controller).")]
        public Transform displayAnchor;
        public Vector3 anchorLocalPosition = new Vector3(0f, 0.08f, 0.05f);

        const int UiLayer = 5;

        RobotArmController arm;
        Camera gripperCamera;
        RenderTexture texture;
        GameObject overlayScreen;   // screen-space, editor / simulator
        Transform worldScreen;      // world-space, headset or anchor

        readonly double[] q = new double[NiryoOneKinematics.JointCount];
        readonly double[] p = new double[3];
        readonly double[] a = new double[3];

        void Start()
        {
            arm = GetComponent<RobotArmController>();
            if (!arm.IsReady)
            {
                enabled = false;
                return;
            }

            texture = new RenderTexture(resolution, resolution, 24) { name = "Gripper View" };

            gripperCamera = new GameObject("Gripper Camera").AddComponent<Camera>();
            gripperCamera.targetTexture = texture;
            gripperCamera.stereoTargetEye = StereoTargetEyeMask.None;   // not a VR eye camera
            gripperCamera.nearClipPlane = 0.005f;
            gripperCamera.farClipPlane = 6f;
            gripperCamera.cullingMask &= ~(1 << UiLayer);               // do not film the screen itself

            if (hideRobotBody) HideRobotFromGripperCamera();

            overlayScreen = CreateOverlayScreen();
            worldScreen = CreateWorldScreen();
        }

        /// <summary>Moves the robot's visual meshes to a layer the gripper camera does not render.</summary>
        void HideRobotFromGripperCamera()
        {
            foreach (var r in GetComponentsInChildren<Renderer>(true))
            {
                if (keepFingersVisible && IsUnder(r.transform, "left_gripper", "right_gripper")) continue;
                r.gameObject.layer = hiddenLayer;   // visuals only: the colliders are separate objects
            }
            gripperCamera.cullingMask &= ~(1 << hiddenLayer);
        }

        bool IsUnder(Transform t, string nameA, string nameB)
        {
            for (; t != null && t != transform; t = t.parent)
                if (t.name == nameA || t.name == nameB) return true;
            return false;
        }

        GameObject CreateOverlayScreen()
        {
            var root = new GameObject("Gripper View (screen)", typeof(RectTransform), typeof(Canvas), typeof(CanvasScaler));
            root.layer = UiLayer;
            var canvas = root.GetComponent<Canvas>();
            canvas.renderMode = RenderMode.ScreenSpaceOverlay;
            canvas.sortingOrder = 100;
            var scaler = root.GetComponent<CanvasScaler>();
            scaler.uiScaleMode = CanvasScaler.ScaleMode.ScaleWithScreenSize;
            scaler.referenceResolution = new Vector2(1920f, 1080f);
            scaler.matchWidthOrHeight = 1f;

            var frame = AddImage(root.transform, "Frame");
            var rect = frame.GetComponent<RectTransform>();
            rect.anchorMin = rect.anchorMax = new Vector2(0f, 1f);    // top left
            rect.pivot = new Vector2(0f, 1f);
            rect.anchoredPosition = new Vector2(screenMarginPixels, -screenMarginPixels);
            rect.sizeDelta = new Vector2(screenSizePixels, screenSizePixels);
            AddRawImage(frame.transform, 4f);
            return root;
        }

        Transform CreateWorldScreen()
        {
            var root = new GameObject("Gripper View (headset)", typeof(RectTransform), typeof(Canvas));
            root.layer = UiLayer;
            root.GetComponent<Canvas>().renderMode = RenderMode.WorldSpace;
            root.GetComponent<RectTransform>().sizeDelta = new Vector2(100f, 100f);
            var frame = AddImage(root.transform, "Frame");
            Stretch(frame.GetComponent<RectTransform>(), 0f);
            AddRawImage(frame.transform, 2f);
            return root.transform;
        }

        GameObject AddImage(Transform parent, string name)
        {
            var go = new GameObject(name, typeof(RectTransform), typeof(Image));
            go.layer = UiLayer;
            go.transform.SetParent(parent, false);
            go.GetComponent<Image>().color = new Color(0.08f, 0.09f, 0.1f, 0.9f);
            return go;
        }

        void AddRawImage(Transform parent, float border)
        {
            var go = new GameObject("Image", typeof(RectTransform), typeof(RawImage));
            go.layer = UiLayer;
            go.transform.SetParent(parent, false);
            Stretch(go.GetComponent<RectTransform>(), border);
            go.GetComponent<RawImage>().texture = texture;
        }

        static void Stretch(RectTransform r, float border)
        {
            r.anchorMin = Vector2.zero;
            r.anchorMax = Vector2.one;
            r.offsetMin = new Vector2(border, border);
            r.offsetMax = new Vector2(-border, -border);
        }

        void LateUpdate()
        {
            if (gripperCamera == null) return;
            gripperCamera.fieldOfView = fieldOfView;

            // Gripper pose from the measured joint angles (URDF frame of base_link -> Unity world).
            arm.GetMeasuredJointAnglesRadians(q);
            NiryoOneKinematics.ForwardKinematics(q, toolOffset, p, a);
            Vector3 tool = arm.BaseLink.TransformPoint(RosToUnity(p));
            Vector3 along = arm.BaseLink.TransformDirection(RosToUnity(a)).normalized;

            // Top of the image = away from the viewer, so the picture matches what the user sees.
            Transform viewer = Camera.main != null ? Camera.main.transform : null;
            Vector3 away = viewer != null ? tool - viewer.position : -arm.BaseLink.forward;
            Vector3 up = Vector3.ProjectOnPlane(away, along);
            if (up.sqrMagnitude < 1e-6f) up = Vector3.ProjectOnPlane(arm.BaseLink.forward, along);
            up.Normalize();
            Vector3 side = Vector3.Cross(up, along).normalized;

            gripperCamera.transform.SetPositionAndRotation(
                tool - along * cameraBackOffset + side * cameraSideOffset,
                Quaternion.LookRotation(along, up));

            PlaceScreens(viewer);
        }

        void PlaceScreens(Transform viewer)
        {
            bool headset = UnityEngine.XR.XRSettings.isDeviceActive;
            Transform anchor = displayAnchor != null ? displayAnchor : (headset ? viewer : null);

            // No anchor and no headset: fixed overlay in the top-left corner of the Game view.
            overlayScreen.SetActive(showScreen && anchor == null);
            worldScreen.gameObject.SetActive(showScreen && anchor != null);
            if (anchor == null) return;

            if (worldScreen.parent != anchor) worldScreen.SetParent(anchor, false);
            bool onAnchor = displayAnchor != null;
            worldScreen.localPosition = onAnchor ? anchorLocalPosition : headsetLocalPosition;
            worldScreen.localRotation = Quaternion.identity;
            worldScreen.localScale = Vector3.one * (headsetSize / 100f);
        }

        // URDF (x forward, y left, z up) -> Unity local axes of base_link.
        static Vector3 RosToUnity(double[] v) => new Vector3((float)-v[1], (float)v[2], (float)v[0]);

        void OnDestroy()
        {
            if (texture != null) texture.Release();
        }
    }
}
