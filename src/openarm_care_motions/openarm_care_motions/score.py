"""Original instrumental miniatures. Pitches are semitones above the tonic, /n is beats."""

from pathlib import Path
import wave

import numpy as np
from scipy.signal import lfilter

from .dances import DANCES

RATE = 32000
# Tonic (MIDI), lead, accompaniment, per-bar bass offsets, ordered melody bars.
# fmt: off
SCORES = {
    '01': (62, 'dulcimer', 'pipa', [0, 5, 0, 7, 0, 5, 7, 2, 7, 0], [
        '0 4/.5 7/.5 9 7', '12/1.5 9/.5 7 4', '7/.5 9/.5 12 9 7',
        '4 2 7/2', '0 2/.5 4/.5 7 9', '9/.5 7/.5 5 2/2', '7 9/.5 12/.5 14 12',
        '9 7 4 2', '7/.5 9/.5 12/2 7', '4 2 0/2']),
    '02': (57, 'xiao', 'guqin', [0,5,0,2,5,7,2,0], [
        'r 0/2 2', '5/2 7/1.5 5/.5', '4 2 0/2', '2/1.5 4/.5 7/2',
        '9 7/2 5', '7/2 12 9', '5 4 2/2', '0/4']),
    '03': (67, 'flute', 'pipa', [0,7,5,0,2,7,5,9,7,0], [
        '0/.5 4/.5 7 4 2', '7/.5 9/.5 7/.5 4/.5 2/2', '5 9/.5 12/.5 9 5',
        '4/.5 7/.5 4/.5 2/.5 0/2', '2 5/.5 9/.5 12 9', '14/.5 12/.5 9 7/2',
        '12 9/.5 7/.5 5 9', '16/1.5 14/.5 12 9', '7 4/.5 2/.5 7 2', '4 2 0/2']),
    '04': (55, 'ruan', 'drum', [0,0,5,5,0,7,0,0,5,2,7,7,0,5,2,7,5,7,0,0], [
        '0/1.5 2/.5','4 7','5/.5 4/.5 2','0/2','4/.5 7/.5 9','7 2',
        '0/1.5 4/.5','7 4','5 9','7/.5 5/.5 2','2 7','9 7',
        '4/1.5 7/.5','9 5','2/.5 4/.5 5','7/2','9 5','7 2','4 2','0/2']),
    '05': (62, 'bow', 'wood', [0,7,0,5,5,7,0,7,2,5,7,0,5,2,7,0,5,7,0,5,7,0], [
        '7/.5 9/.5 12','9/1.5 7/.5','4 7','5 9','12/2','14 12','9/.5 7/.5 4',
        '2 7','9/2','5/.5 7/.5 9','14 9','12/2','9/1.5 5/.5','2 4',
        '7/.5 9/.5 14','12 7','9 12','14/2','16 12','9/.5 7/.5 5','7 2','0/2']),
    '06': (60, 'piano', 'strings', [0,5,7,0,9,2,7,0,5,7,0,0], [
        '0 4 7','9/2 5','2 7 11','12/2 7','9/.5 11/.5 12 9','5 2 9',
        '11 7 2','4 7 12','9/1.5 5/.5 4','2 5 11','0/.35 r/2.65','r/3']),
    '07': (60, 'guzheng', 'flute', [0, 5, 2, 7, 0, 5, 9, 7, 0], [
        '0/2 2 7', '4/.5 7/.5 9 12/2', '14 12 9/1.5 7/.5', '4 2 4/2',
        '7 9 12 14', '16/1.5 14/.5 12 9', '12 9/.5 7/.5 4 2', '7/2 4 2', '0/4']),
    '08': (60, 'wood', 'drum', [0,5,7,0]*6, [
        '0 7','5/.5 9/.5 7','2 r','7 4','0 r','7 2','4/.5 7/.5 9','5 r',
        '0 4','7 r','2 9','7/.5 4/.5 2','0 r','5 7','9/.5 7/.5 4','2 r',
        '0 7','5/.5 7/.5 9','7 12','9 7','0 r','r/2','r/2','r/2']),
    '09': (65, 'accordion', 'piano', [0,5,7,0,9,2,7,0,5,2,7,9,7,0], [
        '4/1.5 5/.5 7','9/2 5','2 7 11','12 7 4','9/2 12','14 9 5','7/2 11',
        '12 16 14','12/1.5 9/.5 5','9 5 2','11 7 2','4 9 7','5 2 11','0/3']),
    '10': (62, 'erhu', 'dulcimer', [0,2,5,0,7,9,5,7,5,0], [
        '0/2 2 4','5/1.5 4/.5 2/2','0 5 7/2','4 7 9/2','7 9/.5 12/.5 14/2',
        '16/2 14 12','9 12 16/2','14/3 7','9 7 5 2','4 2 0/2']),
}

# Harmonic amplitudes, attack (s), decay (s), vibrato depth in radians of phase.
VOICES = {
    'dulcimer': ((1,.43,.26,.11,.08,.07), .004, .63, 0),
    'pipa': ((1,.55,.26,.19,.12,.06), .009, .32, 0),
    'guzheng': ((1,.27,.13,.08,.045), .013, .92, .09),
    'flute': ((1,.13,.09,.025), .085, 4.0, .26),
    'xiao': ((1,.20,.055,.025), .12, 5, .34),
    'guqin': ((1,.42,.09,.16,.035), .018, .83, .06),
    'ruan': ((1,.61,.18,.07,.085), .008, .56, 0),
    'bow': ((1,.54,.36,.27,.16,.13,.08), .05, 3., .46),
    'erhu': ((.85,.68,.43,.18,.22,.13,.08), .09, 4.5, .60),
    'piano': ((1,.52,.22,.09,.08), .005, .90, 0),
    'strings': ((1,.49,.31,.22,.16,.11,.07), .14, 6., .19),
    'accordion': ((1,.55,.14,.32,.12,.09), .042, 5.5, .07),
}
# fmt: on


def compose(number, speed=1.0):
    dance = DANCES[number]
    tonic, lead, second, bass, bars = SCORES[number]
    step = dance.seconds(1) / speed
    samples = round(RATE * step * dance.beats)
    mix = np.zeros((samples, 2))
    rng = np.random.default_rng(int(number))

    def note(beat, pitch, length, voice, gain, pan):
        start = round(RATE * beat * step)
        size = min(samples - start, round(RATE * length * step))
        t = np.arange(size) / RATE
        freq = 440 * 2 ** ((tonic + pitch - 69) / 12)
        if voice in ("drum", "wood"):
            if voice == "wood":
                y = (
                    np.sin(2 * np.pi * freq * 2.6 * t) + 0.44 * np.sin(2 * np.pi * freq * 4.3 * t)
                ) * np.exp(-35 * t)
            else:
                y = np.sin(2 * np.pi * (82 * t + 2.8 * (1 - np.exp(-25 * t)))) * np.exp(-16 * t)
                y += 0.28 * lfilter([0.5, 0.5], [1], rng.normal(size=size)) * np.exp(-40 * t)
        else:
            partials, attack, decay, vibrato = VOICES[voice]
            phase = 2 * np.pi * freq * t + vibrato * np.sin(2 * np.pi * 5.3 * t) * np.minimum(
                t * 4, 1
            )
            y = np.zeros(size)
            for h, strength in enumerate(partials, 1):
                y += strength * np.sin(h * phase) * np.exp(-t * (h - 1) * 0.7 / decay)
            if voice in ("strings", "accordion"):
                y += 0.33 * np.sin(phase * 1.004) + 0.18 * np.sin(phase * 1.995)
            if voice in ("xiao", "flute"):
                y += 0.028 * lfilter([0.3, 0.4, 0.3], [1], rng.normal(size=size))
            if voice in ("guzheng", "dulcimer"):
                y += 0.35 * np.sin(phase * 1.0027) + 0.17 * np.sin(phase * 2.004)
            y *= (1 - np.exp(-t / attack)) * np.exp(-t / decay)
        y *= gain * np.minimum(1, np.arange(size)[::-1] / (RATE * 0.055))
        mix[start : start + size] += y[:, None] * np.sqrt([1 - pan, pan])

    for bar, (root, phrase) in enumerate(zip(bass, bars, strict=True)):
        down = bar * dance.meter
        pos = 0.0
        # The welcome exchanges instruments at the same point as the hands.
        # In the ripple, flute answers the zither from the following beat.
        voice = second if number == "01" and 5 <= bar <= 7 else lead
        for token in phrase.split():
            pitch, _, beats = token.partition("/")
            length = float(beats or 1)
            if pitch != "r":
                note(
                    down + pos,
                    int(pitch),
                    length * 0.97,
                    voice,
                    0.55,
                    0.39 if voice == lead else 0.64,
                )
            pos += length
        if pos != dance.meter:
            raise ValueError(f"{number} bar {bar + 1} contains {pos} beats")
        if number == "01":
            harmony = "dulcimer" if voice == "pipa" else "pipa"
            for offset, pitch in ((0, -12), (1.5, -5), (2, -8), (3.5, -5)):
                note(down + offset, root + pitch, 0.8, harmony, 0.29, 0.67)
        elif number == "02":
            note(down, root - 12, 2.7, second, 0.42, 0.63)
            note(down + 2.5, root - 5, 1.35, second, 0.30, 0.69)
        elif number == "03":
            for j, pitch in enumerate((-12, -5, 0, -5, -8, -5, 4, -5)):
                note(down + j / 2, root + pitch, 0.46, second, 0.25, 0.64)
        elif number == "04":
            note(down, root - 12, 1.85, lead, 0.35, 0.63)
            note(down, 0, 0.75, second, 0.39, 0.47)
            note(down + 1.5, 0, 0.38, second, 0.19, 0.61)
        elif number == "05":
            note(down, root - 12, 0.82, "pipa", 0.33, 0.66)
            note(down + 1, root - 5, 0.65, "pipa", 0.25, 0.60)
            note(down + 1, 4, 0.5, second, 0.24, 0.55)
            if bar % 4 == 3:
                note(down + 1.5, 9, 0.4, second, 0.20, 0.64)
        elif number == "06":
            # Sustained string cues answer the staccato conducting pattern.
            if bar < 10:
                for pitch in (-12, -5):
                    note(down, root + pitch, 2.6, second, 0.16, 0.63)
                note(down + 2, root + 4, 0.72, lead, 0.22, 0.69)
        elif number == "07":
            note(down + 1, root + 7, 2.85, "flute", 0.25, 0.69)
            for j, pitch in enumerate((-12, -5, 0, 4)):
                note(down + j * 0.5, root + pitch, 1.5, "guzheng", 0.23, 0.23)
        elif number == "08":
            if bar <= 20:
                note(
                    down, -12, 1, second, 0.70 if bar == 20 else 0.5, 0.32 if bar % 2 == 0 else 0.7
                )
            if 16 <= bar < 20:
                note(down + 1.5, 12, 0.4, "wood", 0.32, 0.65)
        elif number == "09":
            note(down, root - 12, 1.55, second, 0.40, 0.60)
            for j in (1, 2):
                for pitch in (-5, 4 if root in (0, 5, 7) else 3):
                    note(down + j, root + pitch, 0.73, second, 0.22, 0.66)
        elif number == "10":
            for j, pitch in enumerate((-12, -5, 0, 4)):
                note(down + j, root + pitch, 1.15, second, 0.28, 0.68)
            for pitch in (-12, -5):
                note(down, root + pitch, 3.9, "strings", 0.10 + 0.025 * min(bar, 6), 0.27)
    for beat, _ in dance.markers:
        note(beat, 12, 0.65, "wood", 0.28, 0.50)
    # Two short room reflections, then a clean rest at the final sample.
    for delay, gain in ((0.049, 0.105), (0.089, 0.065)):
        n = round(delay * RATE)
        mix[n:] += gain * mix[:-n, ::-1]
    mix[-(RATE // 6) :] *= np.linspace(1, 0, RATE // 6)[:, None]
    return np.rint(mix * (26000 / np.max(np.abs(mix)))).astype("<i2")


def write_score(number, directory, speed=1.0):
    pcm = compose(number, speed)
    path = Path(directory) / f"{number}-{DANCES[number].title}.wav"
    with wave.open(str(path), "wb") as out:
        out.setparams((2, 2, RATE, 0, "NONE", "not compressed"))
        out.writeframes(pcm.tobytes())
    return path
