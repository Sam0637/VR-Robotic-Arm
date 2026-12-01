using UnityEngine;

namespace VRRoboticArm.Robot
{
    /// <summary>
    /// Motor and gear noise of the arm, generated in code (no audio file).
    /// The faster the joints turn, the louder and higher the sound. Silent when the arm is still.
    /// Needs an AudioSource on the same object and a RobotArmController (found in the parents if empty).
    /// </summary>
    [RequireComponent(typeof(AudioSource))]
    public class RobotMotorSound : MonoBehaviour
    {
        public RobotArmController arm;
        [Range(0f, 1f)] public float volume = 0.35f;
        [Tooltip("Total joint speed (rad/s) that gives full volume.")]
        public float fullSpeed = 1.5f;
        [Tooltip("Below this total joint speed (rad/s) the arm is considered still.")]
        public float silentBelow = 0.03f;

        readonly double[] angles = new double[NiryoOneKinematics.JointCount];
        readonly double[] lastAngles = new double[NiryoOneKinematics.JointCount];
        bool hasLast;
        float smoothedSpeed;

        // Shared with the audio thread.
        volatile float level;   // 0..1
        volatile float pitch;   // 0..1

        double sampleRate;
        double phase, phase2, gearPhase, levelSmoothed, lowPass;
        uint noiseState = 22222;

        void Awake()
        {
            sampleRate = AudioSettings.outputSampleRate;
            if (arm == null) arm = GetComponentInParent<RobotArmController>();
        }

        void Start()
        {
            var source = GetComponent<AudioSource>();
            source.clip = null;
            source.loop = true;
            source.spatialBlend = 0f;
            source.playOnAwake = false;
            source.Play(); // with no clip, OnAudioFilterRead writes the sound
        }

        void Update()
        {
            if (arm == null || !arm.IsReady || Time.deltaTime <= 0f) { level = 0f; return; }

            arm.GetMeasuredJointAnglesRadians(angles);
            float speed = 0f;
            if (hasLast)
                for (int i = 0; i < angles.Length; i++)
                    speed += Mathf.Abs((float)(angles[i] - lastAngles[i])) / Time.deltaTime;
            System.Array.Copy(angles, lastAngles, angles.Length);
            hasLast = true;

            smoothedSpeed = Mathf.Lerp(smoothedSpeed, speed, 1f - Mathf.Exp(-12f * Time.deltaTime));
            float s = Mathf.Clamp01((smoothedSpeed - silentBelow) / Mathf.Max(0.01f, fullSpeed - silentBelow));
            level = Mathf.Sqrt(s) * volume;
            pitch = s;
        }

        // Runs on the audio thread: no Unity API calls here.
        void OnAudioFilterRead(float[] data, int channels)
        {
            if (sampleRate <= 0) return;
            double dt = 1.0 / sampleRate;
            const double twoPi = 2.0 * System.Math.PI;
            double target = level;
            double f = 110.0 + 140.0 * pitch;       // motor hum
            double gearRate = 25.0 + 60.0 * pitch;  // gear teeth ticking
            double levelStep = 1.0 - System.Math.Exp(-dt / 0.04);
            double lpk = 1.0 - System.Math.Exp(-twoPi * 2500.0 * dt);

            for (int i = 0; i < data.Length; i += channels)
            {
                levelSmoothed += (target - levelSmoothed) * levelStep;
                if (levelSmoothed < 1e-4) { for (int c = 0; c < channels; c++) data[i + c] = 0f; continue; }

                phase += twoPi * f * dt; if (phase > twoPi) phase -= twoPi;
                phase2 += twoPi * f * 2.01 * dt; if (phase2 > twoPi) phase2 -= twoPi;
                gearPhase += twoPi * gearRate * dt; if (gearPhase > twoPi) gearPhase -= twoPi;

                // White noise (xorshift), pulsed by the gear ticks: the "worn gears" grind.
                noiseState ^= noiseState << 13; noiseState ^= noiseState >> 17; noiseState ^= noiseState << 5;
                double noise = (noiseState / (double)uint.MaxValue) * 2.0 - 1.0;
                double tick = System.Math.Pow(0.5 + 0.5 * System.Math.Sin(gearPhase), 6.0);

                // Buzzy motor tone (a few odd harmonics) + grind.
                double motor = System.Math.Sin(phase) + 0.35 * System.Math.Sin(3 * phase) + 0.2 * System.Math.Sin(phase2);
                double s = 0.5 * motor + 0.9 * noise * (0.25 + tick);
                lowPass += (s - lowPass) * lpk;

                float outSample = (float)System.Math.Tanh(lowPass * levelSmoothed);
                for (int c = 0; c < channels; c++) data[i + c] = outSample;
            }
        }
    }
}
