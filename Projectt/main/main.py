"""Small integration test for voice_system.py with the supplied voice contracts.

Run from this folder with: python main_test.py
Set VOICE_BACKEND=null for a device-free timing/queue test, or auto for real audio.
"""
import os
import queue
import time

import voice_system as va
from voice_api import Priority, VoiceConfig, VoiceEventType
from voice_phrases import Tone, PhraseID


events = queue.Queue()
config = VoiceConfig(
    backend=os.environ.get("VOICE_BACKEND", "auto"),
    enable_listening=True,
)

if not va.start(events.put, config):
    raise RuntimeError("Voice subsystem could not start")

print("Waiting for voice subsystem READY (model/cache initialization runs in background)...")
ready = False
startup_deadline = time.monotonic() + 120.0
while time.monotonic() < startup_deadline and not ready:
    try:
        event = events.get(timeout=0.2)
    except queue.Empty:
        continue
    print("EVENT:", event)
    if event.type == VoiceEventType.READY:
        ready = True

if not ready:
    print("WARNING: READY was not received before timeout; state:", va.get_state())

message_ids = []

# New drone alert (Mode A): tone + phrase, critical priority, repeated speech.
message_ids.append(va.announce(
    tone=Tone.ALERT_HIGH, tone_ms=300,
    phrase=PhraseID.DRONE, args={"clock": 2},
    priority=Priority.CRITICAL, interrupt=True, ttl_ms=8000,
    key="drone", repeat=2,
))

# Direction update: same key replaces a still-pending drone message, never the current one.
message_ids.append(va.announce(
    phrase=PhraseID.DRONE, args={"clock": 5},
    priority=Priority.HIGH, ttl_ms=8000, key="drone",
))

# Drone cleared: tone only.
message_ids.append(va.announce(
    tone=Tone.CLEAR, priority=Priority.NORMAL, ttl_ms=8000, key="drone-clear",
))

# Person in blind spot (Mode B).
message_ids.append(va.announce(
    tone=Tone.ALERT_LOW, volume=0.35,
    phrase=PhraseID.PERSON, args={"clock": 6},
    priority=Priority.HIGH, ttl_ms=8000, key="person",
))

# Squad warning.
message_ids.append(va.announce(
    tone=Tone.NOTICE, phrase=PhraseID.SQUAD_DRONE, args={"ids": [3]},
    priority=Priority.HIGH, ttl_ms=8000, key="squad",
))

# Mode confirmation. (Voice system does not speak on its own; main explicitly requests it.)
message_ids.append(va.announce(
    tone=Tone.CONFIRM, phrase=PhraseID.MODE_ALPHA,
    priority=Priority.NORMAL, ttl_ms=8000, key="mode",
))

expected = {msg_id for msg_id in message_ids if msg_id is not None}
completed = set()
deadline = time.monotonic() + 90.0
while expected - completed and time.monotonic() < deadline:
    try:
        event = events.get(timeout=0.2)
    except queue.Empty:
        continue
    print("EVENT:", event)
    if event.type in (VoiceEventType.MESSAGE_DONE, VoiceEventType.MESSAGE_DROPPED):
        completed.add(event.msg_id)

print("Final state:", va.get_state())
print("Final stats:", va.get_stats())

# Exercise the emergency mute API only after the demo messages have settled.
va.set_enabled(False)
print("Emergency mute applied:", va.get_state())
va.stop()
print("Voice subsystem stopped.")
