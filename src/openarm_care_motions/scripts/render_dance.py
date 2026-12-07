#!/usr/bin/env python3
"""Render a recorded dance run using the URDF visual meshes and scheduled WAV files."""

import argparse
from ctypes import byref, c_int, c_void_p
import json
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

os.environ.setdefault("EGL_PLATFORM", "surfaceless")
os.environ.setdefault("PYOPENGL_PLATFORM", "egl")
from OpenGL import EGL as E, GL as G, GLU
import numpy as np
from scipy.io import wavfile

from openarm_care_motions.dances import DANCES
from openarm_care_motions.score import RATE
from openarm_mit_bringup.robot_model import Model, collision_geometry, origin

W, H, FPS = 1280, 720, 24


def context():
    display = E.eglGetDisplay(E.EGL_DEFAULT_DISPLAY)
    E.eglInitialize(display, None, None)
    E.eglBindAPI(E.EGL_OPENGL_API)
    attrs = [
        E.EGL_SURFACE_TYPE,
        E.EGL_PBUFFER_BIT,
        E.EGL_RENDERABLE_TYPE,
        E.EGL_OPENGL_BIT,
        E.EGL_RED_SIZE,
        8,
        E.EGL_GREEN_SIZE,
        8,
        E.EGL_BLUE_SIZE,
        8,
        E.EGL_DEPTH_SIZE,
        24,
        E.EGL_NONE,
    ]
    config, count = E.EGLConfig(), c_int()
    E.eglChooseConfig(display, attrs, byref(config), 1, byref(count))
    surf = E.eglCreatePbufferSurface(display, config, [E.EGL_WIDTH, W, E.EGL_HEIGHT, H, E.EGL_NONE])
    ctx = E.eglCreateContext(display, config, E.EGL_NO_CONTEXT, None)
    E.eglMakeCurrent(display, surf, surf, ctx)
    print(G.glGetString(G.GL_RENDERER).decode(), flush=True)


def stage(model):
    colors = {
        m.get("name"): np.fromstring(m.find("color").get("rgba"), sep=" ")[:3]
        for m in model.root.findall("material")
    }
    meshes = {}
    for link in model.root.findall("link"):
        batches = []
        for visual in link.findall("visual"):
            tri = collision_geometry(visual)
            transform = origin(visual.find("origin"))
            tri = tri @ transform[:3, :3].T + transform[:3, 3]
            normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
            normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-18)
            rgb = colors[visual.find("material").get("name")]
            batches.append(
                np.concatenate(
                    (
                        tri,
                        np.broadcast_to(normal[:, None], tri.shape),
                        np.broadcast_to(rgb, tri.shape),
                    ),
                    axis=2,
                ).astype("f4")
            )
        if batches:
            data = np.concatenate(batches)
            buf = G.glGenBuffers(1)
            G.glBindBuffer(G.GL_ARRAY_BUFFER, buf)
            G.glBufferData(G.GL_ARRAY_BUFFER, data.nbytes, data, G.GL_STATIC_DRAW)
            meshes[link.get("name")] = buf, len(data) * 3

    G.glViewport(0, 0, W, H)
    G.glMatrixMode(G.GL_PROJECTION)
    G.glLoadIdentity()
    G.glOrtho(-1.42, 1.42, -0.79875, 0.79875, 0.1, 12.0)
    G.glMatrixMode(G.GL_MODELVIEW)
    G.glLoadIdentity()
    # Offset the optical axis to leave the left margin for the Chinese program titles.
    GLU.gluLookAt(3.5, -0.76, 1.54, 0.05, -0.27, 0.66, 0, 0, 1)
    G.glEnable(G.GL_DEPTH_TEST)
    G.glClearColor(0.89, 0.917, 0.906, 1.0)
    G.glClear(G.GL_COLOR_BUFFER_BIT | G.GL_DEPTH_BUFFER_BIT)
    # Soft contact shadow on a matte stage under the parked wheels.
    G.glBegin(G.GL_TRIANGLE_FAN)
    G.glColor3f(0.51, 0.58, 0.58)
    G.glVertex3f(0, 0, -0.012)
    for theta in np.linspace(0, 2 * np.pi, 97):
        G.glColor3f(0.89, 0.917, 0.906)
        G.glVertex3f(0.70 * np.cos(theta), 0.68 * np.sin(theta), -0.012)
    G.glEnd()
    G.glEnable(G.GL_LIGHTING)
    G.glEnable(G.GL_COLOR_MATERIAL)
    G.glMaterialfv(G.GL_FRONT_AND_BACK, G.GL_SPECULAR, [0.25, 0.26, 0.27, 1.0])
    G.glMaterialf(G.GL_FRONT_AND_BACK, G.GL_SHININESS, 28.0)
    G.glLightModelfv(G.GL_LIGHT_MODEL_AMBIENT, [0.33, 0.34, 0.36, 1])
    for light, pos, color in [
        (G.GL_LIGHT0, [2, -2, 4, 0], [0.73, 0.71, 0.66, 1]),
        (G.GL_LIGHT1, [-1, 3, 2, 0], [0.44, 0.49, 0.55, 1]),
    ]:
        G.glEnable(light)
        G.glLightfv(light, G.GL_POSITION, pos)
        G.glLightfv(light, G.GL_DIFFUSE, color)
    for state in (G.GL_VERTEX_ARRAY, G.GL_NORMAL_ARRAY, G.GL_COLOR_ARRAY):
        G.glEnableClientState(state)

    def draw(name, matrix):
        buf, count = meshes[name]
        G.glPushMatrix()
        G.glMultMatrixd(matrix.T.copy())
        G.glBindBuffer(G.GL_ARRAY_BUFFER, buf)
        G.glVertexPointer(3, G.GL_FLOAT, 36, c_void_p(0))
        G.glNormalPointer(G.GL_FLOAT, 36, c_void_p(12))
        G.glColorPointer(3, G.GL_FLOAT, 36, c_void_p(24))
        G.glDrawArrays(G.GL_TRIANGLES, 0, count)
        G.glPopMatrix()

    dynamic = [name for name in meshes if name.startswith("openarm_")]
    for name, pose in model.fk(np.zeros(16), meshes.keys() - set(dynamic)).items():
        draw(name, pose[0])
    # Preserve the stage's depth as well as its pixels for correct arm/rack occlusion.
    fbo = G.glGenFramebuffers(1)
    G.glBindFramebuffer(G.GL_DRAW_FRAMEBUFFER, fbo)
    for attachment, fmt in (
        (G.GL_COLOR_ATTACHMENT0, G.GL_RGBA8),
        (G.GL_DEPTH_ATTACHMENT, G.GL_DEPTH_COMPONENT24),
    ):
        rb = G.glGenRenderbuffers(1)
        G.glBindRenderbuffer(G.GL_RENDERBUFFER, rb)
        G.glRenderbufferStorage(G.GL_RENDERBUFFER, fmt, W, H)
        G.glFramebufferRenderbuffer(G.GL_DRAW_FRAMEBUFFER, attachment, G.GL_RENDERBUFFER, rb)
    bits = G.GL_DEPTH_BUFFER_BIT | G.GL_COLOR_BUFFER_BIT
    G.glBlitFramebuffer(0, 0, W, H, 0, 0, W, H, bits, G.GL_NEAREST)
    G.glBindFramebuffer(G.GL_DRAW_FRAMEBUFFER, 0)

    def render(poses, i):
        G.glBindFramebuffer(G.GL_READ_FRAMEBUFFER, fbo)
        G.glBlitFramebuffer(0, 0, W, H, 0, 0, W, H, bits, G.GL_NEAREST)
        for name, matrices in poses.items():
            draw(name, matrices[i])
        G.glBindFramebuffer(G.GL_READ_FRAMEBUFFER, 0)
        return G.glReadPixels(0, 0, W, H, G.GL_RGB, G.GL_UNSIGNED_BYTE)

    return dynamic, render


ASS = """[Script Info]
ScriptType: v4.00+
PlayResX: 1280
PlayResY: 720
[V4+ Styles]
Format: Name,Fontname,Fontsize,PrimaryColour,SecondaryColour,OutlineColour,BackColour,Bold,Italic,Underline,StrikeOut,ScaleX,ScaleY,Spacing,Angle,BorderStyle,Outline,Shadow,Alignment,MarginL,MarginR,MarginV,Encoding
Style: Text,Noto Sans CJK SC,25,&H00413724,&H00FFFFFF,&H00FFFFFF,&H00000000,0,0,0,0,100,100,0,0,1,0,0,7,0,0,0,1
[Events]
Format: Layer,Start,End,Style,Name,MarginL,MarginR,MarginV,Effect,Text
"""


def ass_time(seconds):
    cs = round(seconds * 100)
    return f"{cs // 360000}:{cs // 6000 % 60:02}:{cs // 100 % 60:02}.{cs % 100:02}"


def movie(run, output, ids, full, temp, model, dynamic, render):
    events = [json.loads(line) for line in (run / "events.jsonl").read_text().splitlines()]
    tracks = [
        (e["id"], e["start_ns"]) for e in events if e["event"] == "scheduled" and e["id"] in ids
    ]
    if [n for n, _ in tracks] != ids:
        raise ValueError("recorded dance order does not match requested program")
    speeds = {e["id"]: e["speed_scale"] for e in events if e["event"] == "begin"}
    feedback = np.load(run / "feedback.npz")
    begin = (
        next(e["ros_ns"] for e in events if e["event"] == "begin" and e["id"] == ids[0])
        if full
        else tracks[0][1]
    )
    end = (
        next(e["ros_ns"] for e in events if e["event"] == "complete" and e["id"] == ids[-1])
        if full
        else tracks[-1][1]
        + round(DANCES[ids[-1]].seconds(DANCES[ids[-1]].beats) / speeds[ids[-1]] * 1e9)
    )
    stamp = (feedback["stamp_ns"] - begin) * 1e-9
    duration = (end - begin) * 1e-9
    timeline = np.arange(((end - begin) * FPS + 999_999_999) // 1_000_000_000) / FPS
    bracketing = stamp[
        max(0, np.searchsorted(stamp, 0) - 1) : np.searchsorted(stamp, timeline[-1]) + 1
    ]
    if stamp[0] > timeline[0] or stamp[-1] < timeline[-1] or np.diff(bracketing).max() > 0.20:
        raise ValueError("insufficient feedback coverage")
    q = np.column_stack([np.interp(timeline, stamp, col) for col in feedback["q"].T])
    poses = model.fk(q, dynamic)
    music = np.zeros((round(len(timeline) / FPS * RATE), 2), dtype="<i2")
    titles = [ASS]

    def text(start, stop, x, y, size, content, font="Noto Sans CJK SC"):
        titles.append(
            f"Dialogue: 0,{ass_time(start)},{ass_time(stop)},Text,,0,0,0,,{{\\pos({x},{y})\\fs{size}\\fn{font}}}{content}\n"
        )

    text(0, duration, 52, 43, 20, "OPENARM  /  养老院舞会")
    text(0, duration, 52, 632, 20, "假硬件关节反馈渲染")
    text(0, duration, 52, 663, 18, "模拟画面  ·  原创合成配乐")
    if full:
        text(0, (tracks[0][1] - begin) * 1e-9, 52, 145, 46, "入场", "Noto Serif CJK SC")
    for i, (number, start) in enumerate(tracks):
        dance = DANCES[number]
        offset = (start - begin) * 1e-9
        rate, pcm = wavfile.read(run / "scores" / f"{number}-{dance.title}.wav")
        assert rate == RATE
        at = round(offset * RATE)
        music[at : at + len(pcm)] = pcm
        stop = offset + len(pcm) / RATE
        text(offset, stop, 52, 112, 23, f"{number}   /   10")
        text(offset, stop, 49, 156, 52, dance.title, "Noto Serif CJK SC")
        text(
            offset, stop, 52, 241, 22, f"{dance.meter}/4    ·    {dance.bpm * speeds[number]:g} BPM"
        )
        for beat, label in dance.markers:
            t = offset + dance.seconds(beat) / speeds[number]
            text(t, t + min(1.4, dance.seconds(1)), 52, 299, 23, label)
        if full and i + 1 < len(tracks):
            text(stop, (tracks[i + 1][1] - begin) * 1e-9, 52, 156, 36, "换曲", "Noto Serif CJK SC")
    wavfile.write(temp / "audio.wav", RATE, music)
    (temp / "titles.ass").write_text("".join(titles))
    cmd = [
        "ffmpeg",
        "-nostdin",
        "-v",
        "error",
        "-y",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        f"{W}x{H}",
        "-r",
        str(FPS),
        "-i",
        "pipe:0",
        "-i",
        str(temp / "audio.wav"),
        "-vf",
        f"vflip,ass={temp}/titles.ass",
        "-c:v",
        "libx264",
        "-preset",
        "veryfast",
        "-crf",
        "19",
        "-pix_fmt",
        "yuv420p",
        "-threads",
        "2",
        "-c:a",
        "aac",
        "-b:a",
        "160k",
        "-movflags",
        "+faststart",
        str(output),
    ]
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as mux:
        for i in range(len(timeline)):
            mux.stdin.write(render(poses, i))
        mux.stdin.close()
        if mux.wait():
            raise RuntimeError("FFmpeg encode failed")
    print(f"{output}: {len(timeline)} measured-pose frames", flush=True)
    return tracks, begin, speeds


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("ids", nargs="+", choices=[*DANCES, "all"])
    args = p.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    context()
    model = Model()
    dynamic, render = stage(model)
    with TemporaryDirectory() as temp:
        if args.ids == ["all"]:
            full = args.output / "full-show.mp4"
            tracks, begin, speeds = movie(
                args.run, full, sorted(DANCES), True, Path(temp), model, dynamic, render
            )
            for n, start in tracks:
                dance = DANCES[n]
                subprocess.run(
                    [
                        "ffmpeg",
                        "-nostdin",
                        "-v",
                        "error",
                        "-y",
                        "-ss",
                        str((start - begin) * 1e-9),
                        "-i",
                        str(full),
                        "-t",
                        str(dance.seconds(dance.beats) / speeds[n]),
                        "-c:v",
                        "libx264",
                        "-preset",
                        "veryfast",
                        "-crf",
                        "18",
                        "-threads",
                        "2",
                        "-c:a",
                        "aac",
                        "-b:a",
                        "160k",
                        "-movflags",
                        "+faststart",
                        str(args.output / f"{n}-{dance.title}.mp4"),
                    ],
                    check=True,
                )
        else:
            for n in args.ids:
                movie(
                    args.run,
                    args.output / f"{n}-{DANCES[n].title}.mp4",
                    [n],
                    False,
                    Path(temp),
                    model,
                    dynamic,
                    render,
                )


if __name__ == "__main__":
    main()
