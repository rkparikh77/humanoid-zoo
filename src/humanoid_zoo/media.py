"""Render a short GIF of a controller walking and taking a push (offscreen MuJoCo)."""
from __future__ import annotations

from pathlib import Path

import mujoco
import numpy as np

from .controller import Controller
from .sim import Push, Rig


def record(controller: Controller, path: Path, delta_v: float = 1.0, direction_deg: float = 90.0,
           push_time: float = 2.0, duration: float = 4.5, fps: float = 10.0, size=(240, 180), colours: int = 32) -> bool:
    """Walk forward at 0.5 m/s, push at push_time. Returns True if the robot stayed up.
    Small on purpose (few frames, one shared palette) so the clips stay light in a repository."""
    from PIL import Image

    rig = Rig(controller)
    renderer = mujoco.Renderer(rig.model, height=size[1], width=size[0])
    cam = mujoco.MjvCamera()
    mujoco.mjv_defaultFreeCamera(rig.model, cam)
    cam.azimuth, cam.elevation = 135.0, -15.0
    every = round(1 / fps / controller.spec.ctrl_dt)
    frames, count, start_height, shown = [], [0], [], []

    def on_step(model, data, force):
        count[0] += 1
        start_height.append(data.xpos[rig.base][2]) if not start_height else None
        if count[0] % every:
            return
        cam.lookat[:] = data.xpos[rig.base]
        cam.distance = 1.0 + 2.2 * start_height[0]  # frame robots of different sizes alike
        renderer.update_scene(data, cam)
        if np.any(force):
            shown[:] = [force.copy(), data.time]
        if shown and data.time - shown[1] < 0.5:  # the push lasts 0.1 s; keep its arrow up for 0.5 s so it is visible
            scene, end, f = renderer.scene, data.xipos[rig.torso], shown[0]
            geom = scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_ARROW, np.zeros(3), np.zeros(3), np.zeros(9),
                                np.array([1.0, 0.1, 0.1, 1.0], dtype=np.float32))
            mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_ARROW, 0.03, end - 0.6 * f / np.linalg.norm(f), end)
            scene.ngeom += 1
        frames.append(renderer.render())

    ep = rig.run(duration, (0.5, 0.0, 0.0), 0, [Push(push_time, delta_v, direction_deg)], on_step=on_step)
    renderer.close()
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    images = [Image.fromarray(f) for f in frames]
    palette = images[len(images) // 2].quantize(colors=colours, dither=Image.Dither.NONE)
    images = [im.quantize(palette=palette, dither=Image.Dither.NONE) for im in images]
    images[0].save(path, save_all=True, append_images=images[1:], duration=round(1000 / fps), loop=0, optimize=True)
    return not ep.fell
