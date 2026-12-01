using UnityEngine;

namespace VRRoboticArm.Robot
{
    /// <summary>
    /// Makes the Niryo One gripper follow a target Transform using inverse kinematics.
    ///
    /// Put this on the robot root (next to RobotArmController). If no target is assigned,
    /// a small sphere is created at the gripper when Play starts: select it in the Scene view
    /// and move it with the Move tool to test the arm without a VR headset.
    /// Later, the hand-tracking script only has to move this same target.
    /// </summary>
    [RequireComponent(typeof(RobotArmController))]
    public class ArmIKFollower : MonoBehaviour
    {
        public enum OrientationMode
        {
            /// <summary>Only the position is followed; the wrist is free.</summary>
            PositionOnly,
            /// <summary>The gripper tries to point down (good for picking objects on a table).</summary>
            PointDown,
            /// <summary>The gripper tries to point along the target's blue (forward) axis.</summary>
            MatchTargetForward,
        }

        [Tooltip("What the gripper follows. Left empty = a test sphere is created on Play.")]
        public Transform target;
        public bool createTestTargetIfMissing = true;

        public bool followTarget = true;
        public OrientationMode orientationMode = OrientationMode.PointDown;

        [Range(0f, 1f)]
        [Tooltip("How much the orientation matters compared with the position.")]
        public float orientationWeight = 0.3f;

        [Tooltip("Distance (m) from gripper_base to the point that follows the target, along the gripper. " +
                 "Estimated value: adjust it so the yellow gizmo sits between the fingers.")]
        public float toolOffset = 0.06f;

        [Range(1, 50)]
        public int iterationsPerStep = 10;

        [Header("Gripper orientation (PointDown mode)")]
        [Range(-60f, 60f)]
        [Tooltip("Tilt of the gripper from vertical, in degrees. Positive = the fingers point away from the robot.")]
        public float tiltDegrees = 0f;

        [Tooltip("Set the wrist roll (joint 6) directly instead of letting the IK choose it.")]
        public bool controlWristRoll = true;

        [Range(-147f, 147f)]
        [Tooltip("Wrist roll (joint 6) in degrees: turns the gripper around its own axis.")]
        public float wristRollDegrees = 0f;

        [Header("Stability")]
        [Tooltip("Pulls the arm towards a comfortable posture (elbow bent, arm facing the target) " +
                 "so it never gets stuck stretched out, folded backwards or at a singularity. 0 = off.")]
        [Range(0f, 0.3f)] public float postureWeight = 0.02f;

        [Tooltip("Stronger posture pull used only while the arm is stuck (far from the target for a while).")]
        [Range(0f, 1f)] public float stuckPostureWeight = 0.4f;
        [Tooltip("Distance (m) to the target above which the arm counts as stuck, after Stuck Delay seconds.")]
        public float stuckDistance = 0.03f;
        public float stuckDelay = 0.6f;

        [Tooltip("The IK solution cannot move faster than the robot joints, so it never jumps to another configuration.")]
        public bool limitToJointSpeed = true;

        [Tooltip("Log a warning if the kinematic model does not match the simulated robot.")]
        public bool runSelfCheck = true;

        /// <summary>Distance (m) between the target and the tool point the IK could reach.</summary>
        public float LastPositionError { get; private set; }

        RobotArmController arm;
        readonly double[] q = new double[NiryoOneKinematics.JointCount];
        readonly double[] targetRos = new double[3];
        readonly double[] approachRos = new double[3];
        readonly double[] previousQ = new double[NiryoOneKinematics.JointCount];
        // Comfortable posture (radians): joint 1 is replaced by the direction of the target.
        static readonly double[] PreferredPosture = { 0, -0.5, -0.45, 0, -0.6, 0 };
        static readonly double[] PostureJointWeights = { 1, 0.3, 1, 1, 0.3, 0 };
        readonly double[] preferred = new double[NiryoOneKinematics.JointCount];
        float stuckTimer;
        bool recovering;
        float selfCheckTime = -1f;

        void Start()
        {
            arm = GetComponent<RobotArmController>();
            if (!arm.IsReady)
            {
                enabled = false;
                return;
            }
            arm.GetCommandedJointAnglesRadians(q);

            if (target == null && createTestTargetIfMissing)
                target = CreateTestTarget();

            selfCheckTime = Time.time + 2f;
        }

        Transform CreateTestTarget()
        {
            var sphere = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            sphere.name = "IK Target (test)";
            var col = sphere.GetComponent<Collider>();
            if (col != null) Destroy(col);
            sphere.transform.localScale = Vector3.one * 0.03f;
            sphere.transform.position = ToolPointWorld(q);
            return sphere.transform;
        }

        void FixedUpdate()
        {
            if (!followTarget || target == null || arm == null) return;

            Vector3 local = arm.BaseLink.InverseTransformPoint(target.position);
            SetRos(targetRos, local);

            double[] approach = null;
            if (orientationMode == OrientationMode.PointDown)
            {
                SetRos(approachRos, ApproachLocal(local));
                approach = approachRos;
            }
            else if (orientationMode == OrientationMode.MatchTargetForward)
            {
                SetRos(approachRos, arm.BaseLink.InverseTransformDirection(target.forward));
                approach = approachRos;
            }

            // Joint 6 turns the gripper around its own axis: it does not change the approach direction,
            // so it can be set freely. The IK then corrects the small position change it causes.
            if (controlWristRoll)
                q[5] = Mathf.Clamp(wristRollDegrees * Mathf.Deg2Rad,
                    (float)NiryoOneKinematics.LowerLimits[5], (float)NiryoOneKinematics.UpperLimits[5]);

            System.Array.Copy(q, previousQ, q.Length);
            System.Array.Copy(PreferredPosture, preferred, preferred.Length);
            preferred[0] = Mathf.Clamp(Mathf.Atan2((float)targetRos[1], (float)targetRos[0]),
                (float)NiryoOneKinematics.LowerLimits[0] + 0.05f, (float)NiryoOneKinematics.UpperLimits[0] - 0.05f);
            preferred[5] = q[5];

            // Normally a very light pull (the arm moves freely). If the arm stays far from the target,
            // it is stuck: pull it firmly back to the comfortable posture until it reaches the target again.
            if (LastPositionError > stuckDistance) stuckTimer += Time.fixedDeltaTime;
            else stuckTimer = 0f;
            if (stuckTimer > stuckDelay) recovering = true;
            if (recovering && LastPositionError < 0.01f) recovering = false;
            float weight = recovering ? stuckPostureWeight : postureWeight;

            LastPositionError = (float)NiryoOneKinematics.SolveIK(
                q, targetRos, approach, toolOffset, preferred, PostureJointWeights, weight,
                orientationWeight, iterationsPerStep, 0.05, 0.2);

            if (limitToJointSpeed)
            {
                double maxDelta = arm.maxJointSpeed * Mathf.Deg2Rad * Time.fixedDeltaTime;
                for (int i = 0; i < q.Length; i++)
                    q[i] = previousQ[i] + System.Math.Max(-maxDelta, System.Math.Min(maxDelta, q[i] - previousQ[i]));
            }

            if (controlWristRoll)
                q[5] = Mathf.Clamp(wristRollDegrees * Mathf.Deg2Rad,
                    (float)NiryoOneKinematics.LowerLimits[5], (float)NiryoOneKinematics.UpperLimits[5]);
            arm.SetJointTargetsRadians(q);
        }

        void Update()
        {
            if (runSelfCheck && selfCheckTime > 0f && Time.time >= selfCheckTime)
            {
                selfCheckTime = -1f;
                SelfCheck();
            }
        }

        /// <summary>
        /// Compares where the model says gripper_base is (from the measured joint angles)
        /// with where the physics engine actually put it.
        /// </summary>
        void SelfCheck()
        {
            if (arm.GripperBase == null) return;
            var measured = new double[NiryoOneKinematics.JointCount];
            arm.GetMeasuredJointAnglesRadians(measured);
            var p = new double[3];
            var a = new double[3];
            NiryoOneKinematics.ForwardKinematics(measured, 0.0, p, a);
            Vector3 predicted = arm.BaseLink.TransformPoint(RosToUnity(p));
            float gap = Vector3.Distance(predicted, arm.GripperBase.position);
            if (gap > 0.02f)
                Debug.LogWarning($"[ArmIKFollower] Kinematic model and simulated robot differ by {gap * 100f:F1} cm. " +
                                 "Check the robot scale or the joint directions.", this);
            else
                Debug.Log($"[ArmIKFollower] Self-check OK (gap {gap * 1000f:F1} mm).", this);
        }

        /// <summary>
        /// Direction the gripper should point to, in the robot base frame (Unity axes), for a target at
        /// <paramref name="local"/>: straight down, tilted along the base-to-target direction.
        /// </summary>
        public Vector3 ApproachLocal(Vector3 local)
        {
            if (orientationMode != OrientationMode.PointDown) return Vector3.down;
            Vector3 radial = new Vector3(local.x, 0f, local.z);
            radial = radial.sqrMagnitude > 1e-6f ? radial.normalized : Vector3.forward;
            float t = tiltDegrees * Mathf.Deg2Rad;
            return Vector3.down * Mathf.Cos(t) + radial * Mathf.Sin(t);
        }

        Vector3 ToolPointWorld(double[] angles)
        {
            var p = new double[3];
            var a = new double[3];
            NiryoOneKinematics.ForwardKinematics(angles, toolOffset, p, a);
            return arm.BaseLink.TransformPoint(RosToUnity(p));
        }

        // The URDF Importer maps ROS (x forward, y left, z up) to Unity as (-y, z, x).
        static void SetRos(double[] ros, Vector3 unity)
        {
            ros[0] = unity.z;
            ros[1] = -unity.x;
            ros[2] = unity.y;
        }

        static Vector3 RosToUnity(double[] ros) => new Vector3((float)-ros[1], (float)ros[2], (float)ros[0]);

        void OnDrawGizmos()
        {
            if (arm == null || !arm.IsReady) return;
            Vector3 tool = ToolPointWorld(q);
            Gizmos.color = Color.yellow;
            Gizmos.DrawWireSphere(tool, 0.012f);
            if (target != null)
            {
                Gizmos.color = LastPositionError > 0.01f ? Color.red : Color.green;
                Gizmos.DrawLine(tool, target.position);
            }
        }
    }
}
