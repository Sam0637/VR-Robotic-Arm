using UnityEngine;

namespace VRRoboticArm.ProductionLine
{
    /// <summary>
    /// Short sounds of the production line, generated in code (no audio file):
    /// a bright chime when a part lands in the right bin, a low buzz in the wrong bin or when a part is missed.
    /// </summary>
    public static class ProductionSounds
    {
        public static float Volume = 0.6f;

        static AudioClip correctClip, wrongClip;

        public static void PlayCorrect(Vector3 position)
        {
            if (correctClip == null) correctClip = MakeChime();
            AudioSource.PlayClipAtPoint(correctClip, position, Volume);
        }

        public static void PlayWrong(Vector3 position)
        {
            if (wrongClip == null) wrongClip = MakeBuzz();
            AudioSource.PlayClipAtPoint(wrongClip, position, Volume);
        }

        /// <summary>Two rising bell notes (E6 then A6).</summary>
        static AudioClip MakeChime()
        {
            int rate = AudioSettings.outputSampleRate > 0 ? AudioSettings.outputSampleRate : 48000;
            int n = (int)(rate * 0.9f);
            var data = new float[n];
            AddBell(data, rate, 1318.5, 0.0, 0.5f);
            AddBell(data, rate, 1760.0, 0.12, 0.5f);
            return Create("Correct", data, rate);
        }

        static void AddBell(float[] data, int rate, double freq, double start, float amp)
        {
            for (int i = (int)(start * rate); i < data.Length; i++)
            {
                double t = i / (double)rate - start;
                double env = System.Math.Min(1.0, t / 0.005) * System.Math.Exp(-t / 0.25);
                data[i] += amp * (float)(env * (System.Math.Sin(2 * System.Math.PI * freq * t)
                                              + 0.3 * System.Math.Sin(2 * System.Math.PI * freq * 2.76 * t)));
            }
        }

        /// <summary>Low, short buzz.</summary>
        static AudioClip MakeBuzz()
        {
            int rate = AudioSettings.outputSampleRate > 0 ? AudioSettings.outputSampleRate : 48000;
            int n = (int)(rate * 0.45f);
            var data = new float[n];
            for (int i = 0; i < n; i++)
            {
                double t = i / (double)rate;
                double env = System.Math.Min(1.0, t / 0.01) * System.Math.Min(1.0, (0.45 - t) / 0.08);
                double saw = 2.0 * ((t * 140.0) % 1.0) - 1.0;
                data[i] = (float)(0.35 * env * System.Math.Tanh(2.0 * saw));
            }
            return Create("Wrong", data, rate);
        }

        static AudioClip Create(string name, float[] data, int rate)
        {
            var clip = AudioClip.Create(name, data.Length, 1, rate, false);
            clip.SetData(data, 0);
            return clip;
        }
    }
}
