from dataclasses import asdict, dataclass
import math


SPATIAL_VISION_MODES = ('auto', 'tag', 'depth')


@dataclass(frozen=True)
class Config:
    length: float = 0.8
    amplitude_deg: float = 25.0
    noise_mm: float = 3.0
    pixel_noise_px: float = .2
    latency_ms: float = 100.0
    dropout: float = 0.05
    occlusion_start: float = 4.0
    occlusion_duration: float = 0.3
    duration: float = 12.0
    seed: int = 7
    method: str = "ekf"
    observation: str = "image"
    fps: float = 30.0
    dt: float = 0.005
    damping: float = 0.08
    max_age: float = 0.25
    horizon: float = 0.2
    position_tolerance: float = 0.035
    speed_tolerance: float = 0.30
    angle_tolerance_deg: float = 12.0
    seal_time: float = 0.10
    joint_speed: float = 2.5
    joint_accel: float | None = None
    camera_profile: str = "fixed"
    controller: str = "window"
    servo_lead: float = .22
    camera_lateral_offset: float = -.27
    camera_up_offset: float = .18

    workspace: str = "planar"
    vibration_hz: float = 3.0
    vibration_force: float = 0.0
    motion_profile: str = "free"
    initial_speed: float = 0.0
    disturbance_nm: float = 0.12
    disturbance_hz: float = 0.7
    disturbance_noise: float = 0.1
    compensation_lead: float = 0.04
    compensation_radius: float = 0.08
    spatial_vision: str = 'auto'

    def __post_init__(self):
        if self.joint_accel is None:
            object.__setattr__(self, 'joint_accel', 20.0 if self.workspace == 'spatial' else 10.0)
        ranges = {"length": (.35, 1.15), "amplitude_deg": (0, 65),
                  "noise_mm": (0, 20), "latency_ms": (0, 500), "dropout": (0, 1),
                  "duration": (1, 120), "fps": (5, 120), "dt": (.001, .01),
                  "damping": (0, 1), "max_age": (.05, 1), "horizon": (.05, .5),
                  "occlusion_start": (0, 120), "occlusion_duration": (0, 120),
                  "position_tolerance": (.001, .1), "speed_tolerance": (.01, 1),
                  "angle_tolerance_deg": (1, 30), "seal_time": (.02, 1),
                  "joint_speed": (.1, 5), "joint_accel": (.1, 30),
                  "servo_lead": (0, .3)}
        if self.workspace == 'spatial' and self.observation != 'image':
            raise ValueError('Spatial mode requires image observations for target orientation')
        if self.workspace not in {'planar', 'spatial'}:
            raise ValueError('workspace must be planar or spatial')
        if self.spatial_vision not in SPATIAL_VISION_MODES:
            raise ValueError('spatial_vision must be auto, tag or depth')
        if (self.workspace == 'spatial' and self.spatial_vision == 'depth'
                and self.camera_profile != 'd405_wrist'):
            raise ValueError('Spatial depth-only mode requires the d405_wrist camera profile')
        ranges.update(vibration_hz=(2, 8), vibration_force=(0, 10), pixel_noise_px=(0, 3))
        ranges.update(initial_speed=(-3, 3), disturbance_nm=(0, .5),
                      disturbance_hz=(.1, 4), disturbance_noise=(.01, 100),
                      compensation_lead=(0, .1), compensation_radius=(.01, .15))
        if self.motion_profile not in {'free', 'driven', 'mixed', 'impulse'}:
            raise ValueError('Invalid motion_profile')
        ranges.update(camera_lateral_offset=(-.32, -.05), camera_up_offset=(.05, .25))
        for key, (lo, hi) in ranges.items():
            value = getattr(self, key)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not lo <= value <= hi:
                raise ValueError(f"{key} must be finite and within [{lo}, {hi}]")
        if type(self.seed) is not int or not 0 <= self.seed < 2**32:
            raise ValueError("seed must be an integer in [0, 2**32)")
        if self.method not in {"reactive", "cv", "ekf", "adaptive"}:
            raise ValueError("method must be reactive, cv, ekf or adaptive")
        if self.observation not in {"position", "image"}:
            raise ValueError("observation must be position or image")
        if self.camera_profile not in {'fixed', 'd405_wrist'}:
            raise ValueError('camera_profile must be fixed or d405_wrist')
        if self.controller not in {'window', 'tracking', 'compensated'}:
            raise ValueError('controller must be window, tracking or compensated')

    def dict(self):
        return asdict(self)
