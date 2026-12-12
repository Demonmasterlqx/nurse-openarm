"""Joint choreography. Beat zero is the first downbeat of the score."""

from dataclasses import dataclass
from functools import cache

import numpy as np

from .design import REST, solve
from .model import Model
from .trajectory import MIRROR


@dataclass(frozen=True)
class Dance:
    title: str
    meter: int
    bpm: int
    beats: int
    markers: tuple

    def seconds(self, beat):
        return beat * 60 / self.bpm


DANCES = {
    "01": Dance("开门迎客", 4, 80, 40, ((10, "右手招呼"), (24, "左手答礼"), (34, "双臂展迎"))),
    "02": Dance("太极云手", 4, 96, 32, ((8, "右掌云顶"), (16, "左掌云顶"), (24, "再次换层"))),
    "03": Dance("彩蝶双飞", 4, 80, 40, ((8, "低翅张开"), (20, "高翅张开"), (28, "双蝶展翼"))),
    "04": Dance("轻舟摇桨", 2, 80, 40, ((8, "双桨下压"), (18, "错桨回拉"), (32, "同桨下压"))),
    "05": Dance("秧歌摆袖", 2, 88, 44, ((8, "右袖上扬"), (16, "左袖上扬"), (36, "双袖高举"))),
    "06": Dance("小小指挥家", 3, 72, 36, ((9, "右手外拍"), (22, "左手外拍"), (30, "合奏收拍"))),
    "07": Dance("湖面起浪", 4, 72, 36, ((8, "左浪峰"), (9, "右浪峰"), (22, "右手领浪"))),
    "08": Dance("欢乐对鼓", 2, 96, 48, ((8, "右鼓落点"), (14, "左鼓落点"), (40, "双鼓重音"))),
    "09": Dance("月下圆舞", 3, 84, 42, ((9, "右手绕月"), (24, "左手绕月"), (36, "双手托月"))),
    "10": Dance("花开送福", 4, 80, 40, ((8, "双手结苞"), (19, "左瓣舒展"), (28, "花冠盛开"))),
}


@cache
def point(x, outward, z):
    # Work on the right chain in metres. Mirror its solved pose for the left arm.
    return solve(vehicle(), [x, -outward, z], seed=[0.30, 0.40, 0.20, 1.40, 0.20, 0.12, 0.10])


@cache
def vehicle():
    return Model()


def frames(number):
    dance = DANCES[number]
    keys = []

    def add(beat, right, left=None, stop=False):
        keys.append(
            dict(
                time=dance.seconds(beat),
                stop=stop,
                right=list(right),
                left=list(MIRROR * (right if left is None else left)),
            )
        )

    add(0, REST, stop=True)
    if number == "01":
        # Outside welcome, then the high palm and wrist of a traditional greeting.
        spread = np.array([-0.118, 0.538, 0.767, 1.778, -0.012, 0.076, -0.124])
        palm = np.array([0.565, 0.617, 0.825, 1.867, 0.921, 0.416, 0.224])
        swing = np.array([0.0, 0.0, -0.16, 0.16, 0.0, 0.112, 0.0])
        add(5, spread, stop=True)
        for beat, sign in [(8, -1), (10, 1), (12, -1), (14, 1), (16, -1)]:
            add(beat, palm + sign * swing, spread)
        add(18, (palm + spread) / 2, (palm + spread) / 2)
        for beat, sign in [(20, -1), (22, 1), (24, -1), (26, 1), (28, -1)]:
            add(beat, spread, palm + sign * swing)
        add(34, spread, stop=True)
    elif number == "02":
        # Opposing half circles across the chest. The lower palm scoops inward.
        for beat in range(4, 29):
            angle = (beat - 4) * np.pi / 8
            right = point(0.35, 0.38 + 0.13 * np.cos(angle), 0.88 + 0.17 * np.sin(angle))
            left = point(0.35, 0.38 - 0.13 * np.cos(angle), 0.88 - 0.17 * np.sin(angle))
            add(
                beat,
                REST + 0.45 * (right - REST),
                REST + 0.45 * (left - REST),
            )
    elif number == "03":
        closed = point(0.35, 0.23, 0.70)
        low = point(0.29, 0.54, 0.80)
        folded = point(0.32, 0.28, 0.96)
        high = point(0.23, 0.56, 1.12)
        for beat, pose in [
            (4, closed),
            (8, low),
            (11, closed),
            (14, low),
            (17, folded),
            (20, high),
            (24, folded),
            (28, high),
            (32, low),
            (35, closed),
        ]:
            add(beat, pose)
    elif number == "04":
        # Front, bottom, back, top of an ellipse in the sagittal plane.
        def oar(phase):
            a = np.pi * phase / 4
            return point(0.369 + 0.088 * np.cos(a), 0.37, 0.80 - 0.116 * np.sin(a))

        for beat in range(4, 37):
            right = beat - 6
            delay = np.interp(beat, [12, 16, 24, 28], [0, 2, 2, 0])
            add(beat, oar(right), oar(right - delay))
    elif number == "05":
        high, low = point(0.29, 0.54, 1.08), point(0.36, 0.19, 0.68)
        mid = point(0.35, 0.37, 0.83)
        add(4, mid)
        for beat, right, left in [
            (8, high, low),
            (10, high, low),
            (16, low, high),
            (18, low, high),
            (24, high, low),
            (26, high, low),
            (31, low, high),
            (36, high, high),
            (38, high, high),
        ]:
            add(beat, right, left, stop=True)
    elif number == "06":
        top, bottom, side = (
            point(0.36, 0.32, 1.03),
            point(0.39, 0.32, 0.84),
            point(0.36, 0.46, 0.92),
        )
        cue, ready = point(0.34, 0.29, 0.87), point(0.32, 0.37, 0.76)
        add(4, top, ready)
        for beat in range(5, 15):
            phase = (beat - 5) % 3
            add(beat, [bottom, side, top][phase], [ready, ready, cue][phase])
        add(17, ready, top)
        for beat in range(18, 28):
            phase = (beat - 18) % 3
            add(beat, [ready, ready, cue][phase], [bottom, side, top][phase])
        add(28.5, top)
        add(30, bottom, stop=True)
        add(32, bottom, stop=True)
    elif number == "07":
        trough = np.array([0.08, 0.34, 0.13, 1.10, 0.05, 0.08, 0.0])
        crest = np.array([0.42, 0.58, 0.42, 1.85, 0.45, 0.30, 0.25])

        def swell(beat, onset):
            phase = np.clip(beat - onset, 0, 12)
            return trough + (crest - trough) * np.sin(np.pi * phase / 6) ** 2

        add(4, trough, stop=True)
        for beat in range(5, 19):
            add(beat, swell(beat, 6), swell(beat, 5))
        for beat in range(19, 33):
            add(beat, swell(beat, 19), swell(beat, 20))
    elif number == "08":
        up, hit = point(0.35, 0.38, 0.86), point(0.39, 0.38, 0.775)
        add(5, up, stop=True)
        for beat in range(6, 33):
            phase = beat % 4
            add(beat, hit if phase == 0 else up, hit if phase == 2 else up)
        for beat in range(33, 41):
            add(beat, hit if beat % 2 == 0 else up)
        add(42, hit, stop=True)
    elif number == "09":
        cradle = point(0.39, 0.19, 0.76)

        def moon(beat):
            angle = 2 * np.pi * beat / 9
            return point(0.33, 0.38 + 0.106 * np.cos(angle), 1.01 + 0.111 * np.sin(angle))

        for beat in range(6, 18):
            add(beat, moon(beat - 6), cradle)
        for beat in range(21, 33):
            add(beat, cradle, moon(beat - 21))
        add(36, point(0.37, 0.19, 0.86), stop=True)
    elif number == "10":
        bud = point(0.36, 0.12, 0.78)
        inner = point(0.35, 0.17, 0.97)
        outer = point(0.32, 0.43, 1.07)
        crown = point(0.24, 0.54, 1.14)
        wide = point(0.32, 0.57, 0.90)
        add(4, point(0.33, 0.31, 0.65))
        add(8, bud, stop=True)
        add(10, bud, stop=True)
        add(13, inner, bud)
        add(16, outer, inner)
        add(19, crown, outer)
        add(23, outer, crown)
        add(28, crown, stop=True)
        add(31, crown, stop=True)
        add(35, wide)
    add(dance.beats, REST, stop=True)
    return keys
