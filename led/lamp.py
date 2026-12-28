#!/usr/bin/env python3
"""DshanPi-A1 WS2812 control. Input RGB, device bytes GRB."""
import argparse
import fcntl
import os
import signal
import time

DEVICE = "/dev/ws2812-leds"
COLORS = {"off": (0, 0, 0), "red": (255, 0, 0), "green": (0, 255, 0),
          "blue": (0, 0, 255), "white": (255, 255, 255), "warm": (255, 150, 65)}

def encode(rgb, brightness, count):
    r, g, b = (round(v * brightness / 100) for v in rgb)
    return bytes([g, r, b]) * count

def send(fd, frame):
    if os.write(fd, frame) != len(frame):
        raise OSError("Incomplete LED frame")

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("color", help="test, warm, white, red, green, blue, off or RRGGBB")
    p.add_argument("-n", "--count", type=int, default=35)
    p.add_argument("-b", "--brightness", type=int, default=5, help="percent (default 5)")
    p.add_argument("-t", "--seconds", type=float, help="switch off after this time")
    a = p.parse_args()
    if not 1 <= a.count <= 512 or not 0 <= a.brightness <= 100:
        p.error("count must be 1..512 and brightness must be 0..100")
    if a.seconds is not None and not 0 < a.seconds <= 86400:
        p.error("seconds must be >0 and <=86400")
    name = a.color.lower().lstrip("#")
    if name not in COLORS and name != "test":
        try:
            rgb = bytes.fromhex(name)
            if len(rgb) != 3:
                raise ValueError
        except ValueError:
            p.error("expected a preset or six hex digits")
        COLORS[name] = rgb
    def stop(*_):
        raise KeyboardInterrupt
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop)
    fd = os.open(DEVICE, os.O_WRONLY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        timed = name == "test" or a.seconds is not None
        try:
            for color in (["red", "green", "blue", "warm"] if name == "test" else [name]):
                send(fd, encode(COLORS[color], a.brightness, a.count))
                print(f"{color}  {a.count} LEDs  {a.brightness if color != 'off' else 0}%", flush=True)
                if timed:
                    time.sleep(a.seconds or 1.5)
        except KeyboardInterrupt:
            timed = True
        finally:
            if timed:
                send(fd, bytes(a.count * 3))
                print("off", flush=True)
    finally:
        os.close(fd)

if __name__ == "__main__":
    main()
