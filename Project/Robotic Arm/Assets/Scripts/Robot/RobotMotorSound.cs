using UnityEngine;

namespace VRRoboticArm.Robot
{
    /// <summary>
    /// Soft motor hum of the arm, generated in code (no audio file).
    /// The faster the joints turn, the louder and higher the sound. Silent when the arm is still.
    /// Needs an AudioSource on the same object and a RobotArmController (found in the parents if empty).
    /// </summary>
    [RequireComponent(typeof(AudioSource))]
    public class RobotMotorSound : MonoBehaviour
    {
        public RobotArmController arm;
        [Range(0f, 1f)] public float volume = 0.2f;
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
        double phase, phase2, gearPhase, levelSmoothed, currentFreq = 140.0;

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
        // Soft servo hum: two pure tones a fifth apart, no noise, slow fade in and out.
        void OnAudioFilterRead(float[] data, int channels)
        {
            if (sampleRate <= 0) return;
            double dt = 1.0 / sampleRate;
            const double twoPi = 2.0 * System.Math.PI;
            double target = level;
            double targetFreq = 140.0 + 90.0 * pitch;
            double levelStep = 1.0 - System.Math.Exp(-dt / 0.15);  // gentle fade
            double freqStep = 1.0 - System.Math.Exp(-dt / 0.25);   // smooth pitch glide

            for (int i = 0; i < data.Length; i += channels)
            {
                levelSmoothed += (target - levelSmoothed) * levelStep;
                currentFreq += (targetFreq - currentFreq) * freqStep;
                if (levelSmoothed < 1e-4) { for (int c = 0; c < channels; c++) data[i + c] = 0f; continue; }

                phase += twoPi * currentFreq * dt; if (phase > twoPi) phase -= twoPi;
                phase2 += twoPi * currentFreq * 1.5 * dt; if (phase2 > twoPi) phase2 -= twoPi;
                gearPhase += twoPi * 3.0 * dt; if (gearPhase > twoPi) gearPhase -= twoPi;

                double shimmer = 0.9 + 0.1 * System.Math.Sin(gearPhase);
                double tone = System.Math.Sin(phase) + 0.25 * System.Math.Sin(phase2);
                float outSample = (float)(0.6 * tone * shimmer * levelSmoothed);
                for (int c = 0; c < channels; c++) data[i + c] = outSample;
            }
        }
    }
}
