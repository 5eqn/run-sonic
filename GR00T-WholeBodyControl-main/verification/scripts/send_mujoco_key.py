#!/usr/bin/env python3
"""Send a key to the focused MuJoCo viewer through XTEST."""

from __future__ import annotations

import argparse
import ctypes
import time


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("key", help="X11 keysym name, for example 9 or BackSpace")
    args = parser.parse_args()

    x11 = ctypes.CDLL("libX11.so.6")
    xtst = ctypes.CDLL("libXtst.so.6")
    x11.XOpenDisplay.argtypes = [ctypes.c_char_p]
    x11.XOpenDisplay.restype = ctypes.c_void_p
    x11.XStringToKeysym.argtypes = [ctypes.c_char_p]
    x11.XStringToKeysym.restype = ctypes.c_ulong
    x11.XKeysymToKeycode.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
    x11.XKeysymToKeycode.restype = ctypes.c_uint
    x11.XFlush.argtypes = [ctypes.c_void_p]
    xtst.XTestFakeKeyEvent.argtypes = [
        ctypes.c_void_p,
        ctypes.c_uint,
        ctypes.c_int,
        ctypes.c_ulong,
    ]

    display = x11.XOpenDisplay(None)
    if not display:
        raise SystemExit("Cannot open X display")
    keycode = x11.XKeysymToKeycode(display, x11.XStringToKeysym(args.key.encode()))
    if not keycode:
        raise SystemExit(f"Cannot resolve keysym: {args.key}")
    xtst.XTestFakeKeyEvent(display, keycode, 1, 0)
    x11.XFlush(display)
    time.sleep(0.05)
    xtst.XTestFakeKeyEvent(display, keycode, 0, 0)
    x11.XFlush(display)
    print(f"sent {args.key} as keycode {keycode}")


if __name__ == "__main__":
    main()
