import time
from datetime import datetime
from pathlib import Path
import voice_system as vs
from voice_api import Priority, VoiceConfig, VoiceEvent, VoiceEventType
from voice_phrases import CommandID, PhraseID, Tone

BASE_DIR = Path(__file__).resolve().parent


def speak_for_command(cmd: CommandID):
    """Map each recognized mic command to a spoken phrase and tone."""
    if cmd == CommandID.SET_MODE_A:
        vs.announce(phrase=PhraseID.MODE_ALPHA, tone=Tone.CONFIRM, priority=Priority.NORMAL, interrupt=True)
    elif cmd == CommandID.SET_MODE_B:
        vs.announce(phrase=PhraseID.MODE_BRAVO, tone=Tone.CONFIRM, priority=Priority.NORMAL, interrupt=True)
    elif cmd == CommandID.SET_MODE_C:
        vs.announce(phrase=PhraseID.MODE_CHARLIE, tone=Tone.CONFIRM, priority=Priority.NORMAL, interrupt=True)
    elif cmd == CommandID.SET_MODE_D:
        vs.announce(phrase=PhraseID.STANDBY, tone=Tone.CONFIRM, priority=Priority.NORMAL, interrupt=True)
    elif cmd == CommandID.QUERY_TIME:
        now = datetime.now()
        vs.announce(
            phrase=PhraseID.TIME,
            args={"hour": now.hour, "minute": now.minute},
            tone=Tone.NOTICE,
            priority=Priority.NORMAL,
            interrupt=True,
        )
    elif cmd == CommandID.QUERY_STATUS:
        vs.announce(
            phrase=PhraseID.STATUS,
            args={"mode": "alpha", "peers": 1},
            tone=Tone.NOTICE,
            priority=Priority.NORMAL,
            interrupt=True,
        )


def test_drone_directions():
    """Verify spoken alerts for drone clock directions."""
    print("3) Testing drone direction alerts...")
    for clock in range(1,13):
        print(f"   -> Announcing DRONE at {clock} o'clock")
        vs.announce(
            phrase=PhraseID.DRONE,
            args={"clock": clock},
            tone=Tone.ALERT_HIGH,
            priority=Priority.CRITICAL,
            interrupt=True,
        )
        time.sleep(3.5)


def on_event(ev: VoiceEvent):
    print(f"[EVENT] {ev.type.value}", end="")
    if ev.type == VoiceEventType.COMMAND:
        print(f" | cmd={ev.command.value} | conf={ev.confidence:.2f}")
        speak_for_command(ev.command)
        return
    elif ev.type in (VoiceEventType.FAULT, VoiceEventType.FAULT_CLEARED, VoiceEventType.MESSAGE_DROPPED):
        print(f" | reason={ev.reason}", end="")
    elif ev.type == VoiceEventType.MESSAGE_DONE:
        print(f" | msg_id={ev.msg_id} | interrupted={ev.interrupted}", end="")
    print()


cfg = VoiceConfig(
    model_path=str(BASE_DIR / "model_en"),
    cache_dir=str(BASE_DIR / "voice_cache"),
    backend="auto",
    enable_listening=True,
)

print("1) Starting voice system...")
vs.start(on_event, cfg)

while not vs.get_state().ready:
    time.sleep(0.1)

print("2) State:", vs.get_state())

# Test drone location announcements (12, 3, 9 o'clock)
test_drone_directions()

print("4) Ready! Speak into the microphone for 45 seconds:")
print("   - mode alpha")
print("   - mode bravo")
print("   - mode charlie")
print("   - falcon standby  (requires wake word 'falcon')")
print("   - status")
print("   - time")

try:
    time.sleep(45)
except KeyboardInterrupt:
    pass

print("5) Stats:", vs.get_stats())
vs.stop()
print("Shutdown completed successfully.")