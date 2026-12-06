#!/usr/bin/python3
"""Render the vehicle collision geometry, arm motion and TCP traces in base_footprint."""

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np
from PIL import Image, ImageDraw
from scipy.spatial import ConvexHull

from openarm_care_motions.motions import NAMES, load
from openarm_care_motions.trajectory import SIDES, generate
from openarm_mit_bringup.robot_model import Model, collision_geometry, origin

COLORS = ("#007d79", "#ae471c")
VIEWS = [("Front (from +X)", 1, 2), ("Side (from -Y)", 0, 2), ("Top (from +Z)", 1, 0)]
AXES = ("X / front (m)", "Y / left (m)", "Z / up (m)")
LIMITS = ((-0.32, 0.70), (-0.83, 0.83), (-0.025, 1.35))


def skeleton(model, q):
    arms, jaws = [], []
    for side in SIDES:
        names = [
            f"openarm_{side}_{suffix}"
            for suffix in ["link0", "link1", "link2", "link4", "link6", "hand", "hand_tcp"]
        ]
        fingers = [f"openarm_{side}_{jaw}_finger" for jaw in SIDES]
        poses = model.fk(q, names + fingers)
        arms.append(np.stack([poses[name][:, :3, 3] for name in names], axis=1))
        tcp = poses[names[-1]]
        half_width = (poses[fingers[0]][:, :3, 3] - poses[fingers[1]][:, :3, 3]) / 2
        jaws.append(np.stack([tcp[:, :3, 3] - half_width, tcp[:, :3, 3] + half_width], axis=1))
    return arms, jaws


def vehicle_views(model):
    # Rasterize each orthographic projection once for all keyframes and GIF frames.
    meshes, wheels = [], []
    for link in model.root.findall("link"):
        name = link.get("name")
        if name.startswith("openarm_"):
            continue
        for c in link.findall("collision"):
            geometry = collision_geometry(c)
            pose = model.fk(np.zeros(16), [name])[name][0] @ origin(c.find("origin"))
            if isinstance(geometry, tuple):
                radius, length = geometry
                angle = np.linspace(0, 2 * np.pi, 64, endpoint=False)
                circle = radius * np.column_stack((np.cos(angle), np.sin(angle)))
                vertices = np.vstack([np.column_stack((circle, np.full(len(circle), z)))
                                      for z in (-length / 2, length / 2)])
                wheels.append(vertices @ pose[:3, :3].T + pose[:3, 3])
            else:
                meshes.append(geometry @ pose[:3, :3].T + pose[:3, 3])
    images = {}
    for name, x, y in VIEWS:
        low = np.array([LIMITS[x][0], LIMITS[y][0]])
        size = tuple(np.ceil((np.array([LIMITS[x][1], LIMITS[y][1]]) - low) * 650).astype(int))
        image = Image.new("RGBA", size)
        draw = ImageDraw.Draw(image)
        for mesh in meshes:
            pixels = np.rint((mesh[:, :, [x, y]] - low) * 650).astype(int)
            for triangle in pixels.reshape(-1, 6).tolist():
                draw.polygon(triangle, fill="#b8c0c7")
        for wheel in wheels:
            pixels = (wheel[:, [x, y]] - low) * 650
            polygon = pixels[ConvexHull(pixels).vertices].ravel().tolist()
            draw.polygon(polygon, fill="#88939d")
        images[name] = image
    return images


def background(ax, view, body, arms):
    name, x, y = view
    ax.imshow(body[name], extent=(*LIMITS[x], *LIMITS[y]), origin="lower")
    for arm, color in zip(arms, COLORS):
        ax.plot(arm[:, -1, x], arm[:, -1, y], color=color, linewidth=1, linestyle="--", alpha=0.72)
    ax.set(xlabel=AXES[x], ylabel=AXES[y], xlim=LIMITS[x], ylim=LIMITS[y], aspect="equal")
    if name.startswith("Top"):
        ax.invert_xaxis()
    ax.tick_params(labelsize=7, pad=1)
    ax.grid(alpha=0.16)
    ax.set_axisbelow(True)


def lines(ax, arms, jaws, k, view):
    _, x, y = view
    for arm, jaw, color in zip(arms, jaws, COLORS):
        ax.plot(arm[k, :, x], arm[k, :, y], "o-", color=color, markersize=2.5, linewidth=1.8)
        ax.plot(jaw[k, :, x], jaw[k, :, y], "|-", color=color, linewidth=1.3)
        ax.plot(arm[k, -1, x], arm[k, -1, y], "o", color=color, markersize=4.0)


def legend(fig):
    handles = [Line2D([], [], color=c, label=s.capitalize()) for c, s in zip(COLORS, SIDES)]
    handles.append(Line2D([], [], color="#454a50", linestyle="--", label="TCP path"))
    fig.legend(handles=handles, loc="lower center", ncol=3, frameon=False)


def render(model, name, directory, body):
    frames = load(name, model)
    path = generate(frames)
    animation_times = np.linspace(0, path.times[-1], round(path.times[-1] * 10) + 1)
    t = np.union1d(path.times, animation_times)
    arms, jaws = skeleton(model, path.spline(t))
    columns = {}
    for i, f in enumerate(frames):
        point = tuple(f["left"] + f["right"] + f["grippers"])
        columns.setdefault(point, []).append(i)
    fig, axes = plt.subplots(3, len(columns), figsize=(3 * len(columns), 8.8), squeeze=False)
    fig.suptitle(f"Nursing OpenArm  /  {name}     |     keyframes in base_footprint")
    for col, indices in enumerate(columns.values()):
        f = frames[indices[0]]
        labels = list(dict.fromkeys(frames[i]["label"].replace("_", " ") for i in indices))
        times = [f"{frames[i]['time']:g}" for i in indices]
        title = " / ".join(labels) + "\n" + ", ".join(times[:4])
        if len(times) > 4:
            title += ",\n" + ", ".join(times[4:])
        axes[0, col].set_title(title + " s", fontsize=9)
        for row, view in enumerate(VIEWS):
            ax = axes[row, col]
            background(ax, view, body, arms)
            lines(ax, arms, jaws, np.searchsorted(t, f["time"]), view)
            if col == 0:
                ax.annotate(view[0], (0.02, 0.97), xycoords="axes fraction", va="top", fontsize=8)
    legend(fig)
    fig.tight_layout(rect=(0, 0.04, 1, 0.955))
    fig.savefig(directory / f"{name}.png", dpi=125)
    plt.close(fig)

    fig, axes = plt.subplots(1, 3, figsize=(8.6, 3.5), dpi=85)
    for ax, view in zip(axes, VIEWS):
        background(ax, view, body, arms)
        ax.set_title(view[0], fontsize=10)
    legend(fig)
    fig.tight_layout(rect=(0, 0.09, 1, 0.90))
    fig.canvas.draw()
    base = fig.canvas.copy_from_bbox(fig.bbox)
    images = []
    for k in np.searchsorted(t, animation_times):
        fig.canvas.restore_region(base)
        title = fig.text(0.5, 0.96, f"Nursing OpenArm  /  {name}     {t[k]:.1f} s", ha="center")
        fig.draw_artist(title)
        title.remove()
        for ax, view in zip(axes, VIEWS):
            start = len(ax.lines)
            lines(ax, arms, jaws, k, view)
            for line in list(ax.lines)[start:]:
                ax.draw_artist(line)
                line.remove()
        images.append(
            Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[:, :, :3]).convert(
                "P", palette=Image.Palette.ADAPTIVE
            )
        )
    images[0].save(
        directory / f"{name}.gif",
        save_all=True,
        append_images=images[1:],
        duration=100,
        loop=0,
        disposal=2,
    )
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    out = parser.parse_args().directory
    out.mkdir(parents=True, exist_ok=True)
    model = Model()
    body = vehicle_views(model)
    for name in NAMES:
        render(model, name, out, body)
