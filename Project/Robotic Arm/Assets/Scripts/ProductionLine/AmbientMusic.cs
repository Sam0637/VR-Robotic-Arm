using UnityEngine;
using UnityEngine.InputSystem;

namespace VRRoboticArm.ProductionLine
{
    /// <summary>
    /// Calm background music generated in code (no audio file): soft chords (Am - F - C - G)
    /// with a few gentle notes on top. Needs an AudioSource on the same object.
    /// X on the left controller (or M on the keyboard) turns it on and off.
    /// </summary>
    [RequireComponent(typeof(AudioSource))]
    public class AmbientMusic : MonoBehaviour
    {
        [Range(0f, 1f)] public float volume = 0.4f;
        [Tooltip("Seconds per chord.")]
        public float chordDuration = 8f;
        [Tooltip("Seconds between two melody notes.")]
        public float noteInterval = 0.75f;

        // MIDI notes of each chord: bass + 3 pad notes.
        static readonly int[][] Chords =
        {
            new[] { 45, 57, 60, 64 }, // A minor
            new[] { 41, 57, 60, 65 }, // F major
            new[] { 48, 55, 60, 64 }, // C major
            new[] { 43, 55, 59, 62 }, // G major
        };

        const int PadVoices = 4;
        const int PluckVoices = 4;

        readonly double[] padFreq = new double[PadVoices];
        readonly double[] padTarget = new double[PadVoices];
        readonly double[] padPhase = new double[PadVoices];
        readonly double[] padPhase2 = new double[PadVoices];

        readonly double[] pluckFreq = new double[PluckVoices];
        readonly double[] pluckPhase = new double[PluckVoices];
        readonly double[] pluckAge = new double[PluckVoices];
        int nextPluck;

        double sampleRate;
        double time;
        double nextNoteTime;
        int chordIndex = -1;
        double lowPass;
        double gain;               // smoothed output gain (fade in / mute)
        volatile bool muted;
        volatile float targetVolume;
        System.Random random;
        InputAction toggleAction;

        void Awake()
        {
            sampleRate = AudioSettings.outputSampleRate;
            random = new System.Random();
            for (int i = 0; i < PluckVoices; i++) pluckAge[i] = 100.0;
            SetChord(0);
            for (int i = 0; i < PadVoices; i++) padFreq[i] = padTarget[i];
            chordIndex = 0;

            toggleAction = new InputAction("Toggle Music", InputActionType.Button, "<XRController>{LeftHand}/primaryButton");
            toggleAction.AddBinding("<Keyboard>/m");
        }

        void OnEnable() => toggleAction?.Enable();
        void OnDisable() => toggleAction?.Disable();
        void OnDestroy() => toggleAction?.Dispose();

        void Start()
        {
            var source = GetComponent<AudioSource>();
            source.clip = null;
            source.loop = true;
            source.spatialBlend = 0f; // same volume everywhere
            source.playOnAwake = false;
            source.Play();            // with no clip, OnAudioFilterRead writes the sound
        }

        void Update()
        {
            targetVolume = volume;
            if (toggleAction != null && toggleAction.WasPressedThisFrame()) muted = !muted;
        }

        void SetChord(int index)
        {
            int[] notes = Chords[index % Chords.Length];
            for (int i = 0; i < PadVoices; i++) padTarget[i] = MidiToHz(notes[i]);
        }

        static double MidiToHz(int midi) => 440.0 * System.Math.Pow(2.0, (midi - 69) / 12.0);

        void StartPluck()
        {
            int[] notes = Chords[chordIndex % Chords.Length];
            int note = notes[1 + random.Next(3)] + 12;
            if (random.NextDouble() < 0.25) note += 12;
            int v = nextPluck;
            nextPluck = (nextPluck + 1) % PluckVoices;
            pluckFreq[v] = MidiToHz(note);
            pluckPhase[v] = 0.0;
            pluckAge[v] = 0.0;
        }

        // Runs on the audio thread: no Unity API calls here.
        void OnAudioFilterRead(float[] data, int channels)
        {
            if (sampleRate <= 0) return;
            double dt = 1.0 / sampleRate;
            const double twoPi = 2.0 * System.Math.PI;
            double glide = 1.0 - System.Math.Exp(-dt / 0.6);      // chord change in about 1 s
            double gainStep = 1.0 - System.Math.Exp(-dt / 1.5);   // fades in about 3 s
            double lpk = 1.0 - System.Math.Exp(-twoPi * 1800.0 * dt);
            double goal = muted ? 0.0 : targetVolume;

            for (int i = 0; i < data.Length; i += channels)
            {
                time += dt;

                int chord = (int)(time / chordDuration);
                if (chord != chordIndex)
                {
                    chordIndex = chord;
                    SetChord(chord);
                }
                if (time >= nextNoteTime)
                {
                    nextNoteTime = time + noteInterval;
                    if (random.NextDouble() < 0.6) StartPluck();
                }

                // Pads: two slightly detuned sines per note, slow "breathing".
                double pad = 0.0;
                for (int v = 0; v < PadVoices; v++)
                {
                    padFreq[v] += (padTarget[v] - padFreq[v]) * glide;
                    padPhase[v] += twoPi * padFreq[v] * dt;
                    padPhase2[v] += twoPi * padFreq[v] * 1.004 * dt;
                    if (padPhase[v] > twoPi) padPhase[v] -= twoPi;
                    if (padPhase2[v] > twoPi) padPhase2[v] -= twoPi;
                    double amp = v == 0 ? 0.16 : 0.09;
                    pad += amp * (System.Math.Sin(padPhase[v]) + 0.6 * System.Math.Sin(padPhase2[v]));
                }
                pad *= 0.85 + 0.15 * System.Math.Sin(twoPi * 0.08 * time);

                // Soft bell-like notes.
                double pluck = 0.0;
                for (int v = 0; v < PluckVoices; v++)
                {
                    if (pluckAge[v] > 4.0) continue;
                    pluckAge[v] += dt;
                    pluckPhase[v] += twoPi * pluckFreq[v] * dt;
                    if (pluckPhase[v] > twoPi) pluckPhase[v] -= twoPi;
                    double env = System.Math.Min(1.0, pluckAge[v] / 0.01) * System.Math.Exp(-pluckAge[v] / 0.9);
                    pluck += 0.07 * env * (System.Math.Sin(pluckPhase[v]) + 0.2 * System.Math.Sin(2.0 * pluckPhase[v]));
                }

                double s = pad + pluck;
                lowPass += (s - lowPass) * lpk;
                gain += (goal - gain) * gainStep;
                float outSample = (float)System.Math.Tanh(lowPass * gain);

                for (int c = 0; c < channels; c++) data[i + c] = outSample;
            }
        }
    }
}
