from dataclasses import dataclass
from enum import Enum

API_VERSION = 1

# mode : "MODE_A" | "MODE_B" | "MODE_C" | "STANDBY"
# phase: A -> "SCAN" | "TRACK" | "HOLD"
#        B -> "AIMING" | "GUARDING" | "GUARD_LOST"
#        C, D -> None
# alert kind: "DRONE" | "PERSON"


class PhoneEventType(str, Enum):
    MODE_REQUEST = "MODE_REQUEST"
    JOYSTICK = "JOYSTICK"
    GUARD_CONFIRM = "GUARD_CONFIRM"
    REAIM = "REAIM"


@dataclass(frozen=True)
class PhoneEvent:
    type: PhoneEventType
    data: dict
    timestamp: float


@dataclass(frozen=True)
class SquadPeer:
    id: int
    online: bool
    alert: str | None
    mode: str | None
    rssi: int | None


def start(host: str = "0.0.0.0", port: int = 5000) -> bool: ...
def stop() -> None: ...
def get_urls() -> list[str]: ...

def poll_events() -> list[PhoneEvent]: ...

def set_mode(mode: str) -> None: ...
def set_phase(phase: str | None) -> None: ...
def set_alert(kind: str, azimuth_deg: float | None = None) -> None: ...
def clear_alert() -> None: ...
def set_squad(peers: list[SquadPeer]) -> None: ...
def push_snapshot(frame, caption: str = "", azimuth_deg: float | None = None) -> None: ...
def push_frame(frame) -> None: ...
def set_status(**fields) -> None: ...