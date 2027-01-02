from dataclasses import dataclass, field
from typing import Optional
import numpy as np


@dataclass
class TelemetryState:
    """Latest hardware state reported by ESP32 (@T telemetry)."""
    pan_deg: float = 0.0
    tilt_deg: float = 0.0
    limit_flag: int = 0          # -1 = at -170 deg, 0 = normal, +1 = at +170 deg
    busy: bool = False
    sleeping: bool = False
    coils_on: bool = False
    connected: bool = False
    last_update_s: float = 0.0

    def clock_hour(self) -> int:
        """Convert physical pan angle (deg) to tactical clock direction (1..12)."""
        deg_360 = self.pan_deg % 360.0
        hour = int((deg_360 + 15.0) // 30.0) % 12
        return 12 if hour == 0 else hour


@dataclass
class JoystickInput:
    """Manual control input coming from Web UI or keyboard."""
    pan_norm: float = 0.0        # -1.0 (left) to +1.0 (right)
    tilt_norm: float = 0.0       # -1.0 (up)   to +1.0 (down)
    lock_toggle: bool = False    # Used in Mode B to lock/unlock guard angle
    zero_request: bool = False   # Re-zero 12 o'clock reference
    active: bool = False


@dataclass
class MotionCommand:
    """Unified motion command sent from any Mode to ESPBridge."""
    # Allowed kind values: "VEL", "POS", "HOME", "ZERO", "STOP", "SLEEP", "NONE"
    kind: str = "NONE"
    pan: float = 0.0             # deg/s for VEL, target deg for POS
    tilt: float = 0.0            # target tilt deg for VEL/POS
    speed: Optional[float] = None  # optional max speed (deg/s) for POS


@dataclass
class AlertEvent:
    """Tactical alert emitted by Mode A (DRONE) or Mode B (INTRUDER)."""
    kind: str                    # "DRONE" or "INTRUDER"
    clock_hour: int
    pan_deg: float
    tilt_deg: float
    confidence: float = 0.0
    message: str = ""
    snapshot_frame: Optional[np.ndarray] = None


@dataclass
class ModeContext:
    """Input bundle passed by main.py into active_mode.step(ctx) every cycle."""
    frame: Optional[np.ndarray]
    dt: float
    timestamp: float
    telemetry: TelemetryState
    joystick: JoystickInput = field(default_factory=JoystickInput)
    cap_ms: float = 0.0


@dataclass
class ModeOutput:
    """Decision card returned by every Mode's step() method."""
    motion: MotionCommand = field(default_factory=MotionCommand)
    alert: Optional[AlertEvent] = None
    display_frame: Optional[np.ndarray] = None
    stream_live: bool = False    # True in Mode C (MJPEG stream active)
    camera_active: bool = True   # False in Mode D (Standby power saving)
    lock_exposure: bool = False  # True in Mode A while actively tracking a drone
    status_text: str = ""


class BaseMode:
    """Abstract base interface for Modes A, B, C, and D."""
    name: str = "BASE"

    def on_enter(self, telemetry: TelemetryState) -> None:
        """Reset internal mode memory when switching into this mode."""
        pass

    def step(self, ctx: ModeContext) -> ModeOutput:
        """Process one cycle and return a ModeOutput decision card."""
        raise NotImplementedError("Subclasses must implement step(ctx)")

    def on_exit(self) -> None:
        """Clean up internal state before switching away from this mode."""
        pass