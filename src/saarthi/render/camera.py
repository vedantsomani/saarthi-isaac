"""Simulated onboard cameras rendered from the actual 3D scene.

Fidelity (stated): pinhole projection rendered by OpenGL at the configured resolution,
global-shutter, instantaneous exposure; the frame timestamp is the exposure MIDPOINT, equal
to the simulation time of the render. Post stage (numpy/OpenCV, explicit, documented):
exposure gain, Brown-Conrady radial distortion (k1, k2), shot + read noise, 8-bit
quantisation, optional frame drops. Motion blur, rolling shutter, auto-exposure and lens
flare are NOT modelled. Research capture uses no temporal upscaling or frame generation;
MSAA is off for research cameras (raw rasterisation).
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
import random

import numpy as np
from panda3d.core import Camera, FrameBufferProperties, GraphicsOutput, NodePath, PerspectiveLens, Texture


@dataclass
class CameraSpec:
    name: str
    width: int
    height: int
    hfov_deg: float
    rate_hz: float
    mount_frd_m: tuple = (0.15, 0.0, 0.03)   # FRD offset from the COM
    pitch_deg: float = -15.0                  # optical axis pitch below body forward (-90 = straight down)
    near: float = 0.05
    far: float = 1500.0
    k1: float = 0.0
    k2: float = 0.0
    exposure_gain: float = 1.0
    read_noise: float = 1.5      # DN
    shot_noise: float = 0.35     # DN per sqrt(DN)
    drop_prob: float = 0.0
    latency_s: float = 0.0       # capture -> available (sensor readout + transfer), PROVISIONAL
    seed: int = 1

    @property
    def fx(self) -> float:
        return self.width / (2 * math.tan(math.radians(self.hfov_deg) / 2))

    @property
    def intrinsics(self) -> dict:
        return {"fx": self.fx, "fy": self.fx, "cx": self.width / 2, "cy": self.height / 2,
                "k1": self.k1, "k2": self.k2, "width": self.width, "height": self.height,
                "model": "pinhole+radial(k1,k2)", "timestamp": "exposure_midpoint"}


@dataclass
class Frame:
    camera: str
    seq: int
    t_capture: float          # exposure midpoint, simulation seconds
    t_available: float
    image: np.ndarray         # HxWx3 uint8 (or HxW for mono), row 0 = top
    intrinsics: dict = field(default_factory=dict)


class OnboardCamera:
    def __init__(self, base, aircraft_root: NodePath, scene_root: NodePath, spec: CameraSpec) -> None:
        self.spec = spec
        fbp = FrameBufferProperties()
        fbp.setRgbColor(True)
        fbp.setDepthBits(24)
        fbp.setMultisamples(0)
        self.tex = Texture(spec.name)
        self.buffer = base.win.makeTextureBuffer(spec.name, spec.width, spec.height, self.tex, to_ram=True, fbp=fbp)
        if self.buffer is None:
            raise RuntimeError(f"could not create offscreen buffer for camera {spec.name}")
        self.buffer.setSort(-10)
        lens = PerspectiveLens()
        # With distortion, render a wider undistorted view that covers every output pixel,
        # then remap; the published intrinsics stay those of the distorted camera.
        self.render_fx = spec.fx
        if spec.k1 or spec.k2:
            import cv2
            K = np.array([[spec.fx, 0, spec.width / 2], [0, spec.fx, spec.height / 2], [0, 0, 1]], np.float64)
            corners = np.array([[[0, 0]], [[spec.width, 0]], [[0, spec.height]], [[spec.width, spec.height]],
                                [[spec.width / 2, 0]], [[0, spec.height / 2]]], np.float32)
            norm = cv2.undistortPoints(corners, K, np.array([spec.k1, spec.k2, 0, 0, 0], np.float64)).reshape(-1, 2)
            reach = max(np.max(np.abs(norm[:, 0])) / (spec.width / 2), np.max(np.abs(norm[:, 1])) / (spec.height / 2))
            self.render_fx = 1.0 / reach * 1.0 / 1.02   # 2 % margin
        hfov = 2 * math.degrees(math.atan(spec.width / (2 * self.render_fx)))
        vfov = 2 * math.degrees(math.atan(spec.height / (2 * self.render_fx)))
        lens.setFov(hfov, vfov)
        lens.setNearFar(spec.near, spec.far)
        self.np = base.makeCamera(self.buffer, lens=lens, scene=scene_root)
        self.np.reparentTo(aircraft_root)
        x, y, z = spec.mount_frd_m
        self.np.setPos(y, x, -z)
        self.np.setHpr(0, spec.pitch_deg, 0)
        self.seq = 0
        self.rng = random.Random(spec.seed)
        self.nprng = np.random.default_rng(spec.seed)
        self._maps = None
        self.background = (0.5, 0.65, 0.85, 1)

    def set_active(self, active: bool) -> None:
        self.buffer.setActive(active)

    def set_background(self, rgba) -> None:
        self.buffer.setClearColor(rgba)

    def _distortion_maps(self):
        if self._maps is None and (self.spec.k1 or self.spec.k2):
            import cv2
            s = self.spec
            K = np.array([[s.fx, 0, s.width / 2], [0, s.fx, s.height / 2], [0, 0, 1]], np.float64)
            dist = np.array([s.k1, s.k2, 0, 0, 0], np.float64)
            # Map distorted output pixels back to the rendered (undistorted, wider) image.
            ys, xs = np.mgrid[0:s.height, 0:s.width].astype(np.float32)
            pts = np.stack([xs.ravel(), ys.ravel()], -1).reshape(-1, 1, 2)
            P = np.array([[self.render_fx, 0, s.width / 2], [0, self.render_fx, s.height / 2], [0, 0, 1]], np.float64)
            und = cv2.undistortPoints(pts, K, dist, P=P).reshape(s.height, s.width, 2)
            self._maps = (und[..., 0].astype(np.float32), und[..., 1].astype(np.float32))
        return self._maps

    def read(self, t_capture: float, *, mono: bool = False, effects: bool = True) -> Frame | None:
        """Grab the most recent render of this buffer and apply the documented post stage."""
        raw = self.tex.getRamImageAs("RGB")
        if not raw:
            return None
        img = np.frombuffer(bytes(raw), np.uint8).reshape(self.spec.height, self.spec.width, 3)[::-1]
        self.seq += 1
        if self.spec.drop_prob and self.rng.random() < self.spec.drop_prob:
            return None
        s = self.spec
        if effects:
            f = img.astype(np.float32) * s.exposure_gain
            maps = self._distortion_maps()
            if maps is not None:
                import cv2
                f = cv2.remap(f, maps[0], maps[1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
            noise = self.nprng.normal(0.0, 1.0, f.shape).astype(np.float32)
            f += noise * np.sqrt(s.read_noise ** 2 + (s.shot_noise ** 2) * np.maximum(f, 0))
            img = np.clip(f, 0, 255).astype(np.uint8)
        else:
            img = img.copy()
        if mono:
            img = (0.299 * img[..., 0] + 0.587 * img[..., 1] + 0.114 * img[..., 2]).astype(np.uint8)
        return Frame(s.name, self.seq, t_capture, t_capture + s.latency_s, img, s.intrinsics)


FPV_SPEC = CameraSpec("fpv", 1280, 720, 100.0, 30.0, mount_frd_m=(0.16, 0.0, 0.035), pitch_deg=-12.0, k1=-0.08, k2=0.01,
                      latency_s=0.010)
NAV_SPEC = CameraSpec("nav", 320, 240, 70.0, 30.0, mount_frd_m=(0.0, 0.05, 0.06), pitch_deg=-90.0, read_noise=2.0,
                      latency_s=0.005)
