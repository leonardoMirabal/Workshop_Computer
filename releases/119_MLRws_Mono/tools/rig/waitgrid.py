#!/usr/bin/env python3
"""Wait for the card to (re)boot and hold it in grid mode. Run, then power-cycle."""
import sys, time, glob
sys.path.insert(0, __import__("os").path.dirname(__file__))
from rig import Card, card_ports
seen = set(card_ports())
print("waiting for the card to reboot...")
end = time.time() + 300
while time.time() < end:
    now = set(card_ports())
    new = sorted(now - seen)
    seen = now
    if new:
        c = Card(new[0]); c.idle(3.0)
        print("grid mode" if c.counters() else "no rig reply"); break
    time.sleep(0.05)
