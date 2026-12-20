"""Builds the obstacle-alert sounds in ../../sounds (laptop only, run by hand).

    voice: echo "Move away! Move away!" | piper -m en_US-ryan-medium.onnx --length-scale 0.9 -f voice_raw.wav
           (Piper TTS + voice in ~/ros2_fleet/backup/tts_tools)
    python3 make_alert_sounds.py voice_raw.wav ../../sounds

Output: stereo 48 kHz 16-bit (the Limo USB sound card's native format, so both speakers play, no resampling):
  alert_voice.wav  harsh two-tone alarm + "Move away! Move away!"  (one loop unit; the node repeats it)
  buzzer.wav       the alarm alone
"""
import sys
import wave

import numpy as np

SR = 48000


def tone(freqs, dur):
    """Square-wave beeps (full scale = as loud as the speaker gets), 3 ms fades against clicks."""
    out = []
    for f in freqs:
        t = np.arange(int(SR * dur)) / SR
        out.append(np.sign(np.sin(2 * np.pi * f * t)) * np.minimum(1, np.minimum(t, dur - t) / 0.003))
    return np.concatenate(out)


def save(path, x):
    x = (np.clip(x, -1, 1) * 32000).astype(np.int16)
    with wave.open(path, 'wb') as o:
        o.setnchannels(2)
        o.setsampwidth(2)
        o.setframerate(SR)
        o.writeframes(np.repeat(x[:, None], 2, axis=1).tobytes())


def main(voice_path, out_dir):
    with wave.open(voice_path) as w:
        sr0 = w.getframerate()
        v = np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16).astype(np.float32) / 32768
    v = np.interp(np.arange(int(len(v) * SR / sr0)) / SR, np.arange(len(v)) / sr0, v)
    v = np.tanh(3.0 * v / np.max(np.abs(v))) / np.tanh(3.0)      # compressed: louder speech on small speakers
    alarm = tone([1400, 1000] * 3, 0.15)                          # 0.9 s
    gap = np.zeros(int(SR * 0.08))
    save(f'{out_dir}/alert_voice.wav', np.concatenate([alarm, gap, v * 0.99, gap]))
    save(f'{out_dir}/buzzer.wav', np.concatenate([alarm, gap]))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
