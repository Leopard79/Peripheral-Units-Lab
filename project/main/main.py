import queue
import voice_api as va
from voice_api import Priority
from voice_phrases import Tone, PhraseID

def main():
    events = queue.Queue()
    va.start(
    events.put,
    va.VoiceConfig(
        backend="auto",
        model_path="model_en",
        enable_listening=True
    )
)
    va.announce(
        tone=Tone.ALERT_HIGH,
        tone_ms=300,
        phrase=PhraseID.DRONE,
        args={"clock": 2},
        priority=Priority.CRITICAL,
        interrupt=True,
        ttl_ms=1500,
        key="drone",
        repeat=2,
    )
    try:
        while True:
            event = events.get()
            print(event)
    finally:
        va.stop()

if __name__ == "__main__":
    main()
