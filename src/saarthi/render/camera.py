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
        # Per-frame RAM copy while the buffer is active. Measured (2026-11-16): on-demand
        # extractTextureData() was slower (GUI 18 FPS vs 55 FPS), so it is not used.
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
        self._noise_bank = None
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
            self._maps = cv2.convertMaps(und[..., 0].astype(np.float32), und[..., 1].astype(np.float32), cv2.CV_16SC2)
        return self._maps

    def grab(self, t_capture: float) -> Frame | None:
        """Copy the most recent render out of the GPU buffer (no post stage). Frame thread only."""
        raw = self.tex.getRamImageAs("RGB")
        if not raw:
            return None
        img = np.frombuffer(bytes(raw), np.uint8).reshape(self.spec.height, self.spec.width, 3)[::-1]
        self.seq += 1
        if self.spec.drop_prob and self.rng.random() < self.spec.drop_prob:
            return None
        return Frame(self.spec.name, self.seq, t_capture, t_capture + self.spec.latency_s, img, self.spec.intrinsics)

    def finish(self, frame: Frame, *, mono: bool = False, effects: bool = True) -> Frame:
        """Apply the documented post stage. Thread-safe per camera when called from one worker."""
        frame.image = self._post(frame.image, mono, effects)
        return frame

    def read(self, t_capture: float, *, mono: bool = False, effects: bool = True) -> Frame | None:
        """Grab the most recent render of this buffer and apply the documented post stage."""
        frame = self.grab(t_capture)
        return None if frame is None else self.finish(frame, mono=mono, effects=effects)

    def _post(self, img: np.ndarray, mono: bool, effects: bool) -> np.ndarray:
        s = self.spec
        import cv2
        if mono:
            img = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)
        else:
            img = np.ascontiguousarray(img)
        if effects:
            if s.exposure_gain != 1.0:
                img = cv2.convertScaleAbs(img, alpha=s.exposure_gain)
            maps = self._distortion_maps()
            if maps is not None:
                img = cv2.remap(img, maps[0], maps[1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
            # Signal-dependent noise sigma(I) = sqrt(read^2 + shot^2 * I) applied through a LUT to a
            # seeded bank of standard-normal fields (random bank index and shift per frame). The noise
            # field is shared by the RGB channels (luma-correlated; documented simplification).
            if self._noise_bank is None:
                self._noise_bank = np.clip(self.nprng.normal(0, 32, (8, s.height, s.width)), -127, 127).astype(np.int16)
                levels = np.arange(256, dtype=np.float64)
                self._sigma_lut = np.clip(np.sqrt(s.read_noise ** 2 + s.shot_noise ** 2 * levels) * 8, 0, 255).astype(np.uint8)
            k = int(self.nprng.integers(0, 8))
            n = np.roll(self._noise_bank[k], (int(self.nprng.integers(0, s.height)), int(self.nprng.integers(0, s.width))), (0, 1))
            luma = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)
            sigma8 = cv2.LUT(luma, self._sigma_lut).astype(np.int16)        # sigma * 8
            noise = cv2.multiply(n, sigma8, scale=1.0 / 256.0, dtype=cv2.CV_16S)   # N(0,1)*32 * sigma*8 / 256
            # Saturating uint8 arithmetic: add the positive part, subtract the negative part.
            pos = cv2.convertScaleAbs(cv2.max(noise, 0))
            neg = cv2.convertScaleAbs(cv2.min(noise, 0))
            if img.ndim == 3:
                pos, neg = cv2.cvtColor(pos, cv2.COLOR_GRAY2RGB), cv2.cvtColor(neg, cv2.COLOR_GRAY2RGB)
            img = cv2.subtract(cv2.add(img, pos), neg)
        else:
            img = img.copy()
        return img


FPV_SPEC = CameraSpec("fpv", 1280, 720, 100.0, 30.0, mount_frd_m=(0.16, 0.0, 0.035), pitch_deg=-12.0, k1=-0.08, k2=0.01,
                      latency_s=0.010)
NAV_SPEC = CameraSpec("nav", 320, 240, 70.0, 30.0, mount_frd_m=(0.0, 0.05, 0.06), pitch_deg=-90.0, read_noise=2.0,
                      latency_s=0.005)
