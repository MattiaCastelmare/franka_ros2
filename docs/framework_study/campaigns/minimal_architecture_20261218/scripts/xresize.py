#!/usr/bin/env python3
"""Resize an X window to a fixed size via libX11 (no xdotool/wmctrl on this host), then print the
resulting geometry. usage: xresize.py <window id (hex or dec)> <width> <height>"""
import ctypes, ctypes.util, sys, time

wid, w, h = int(sys.argv[1], 0), int(sys.argv[2]), int(sys.argv[3])
X = ctypes.cdll.LoadLibrary(ctypes.util.find_library('X11'))
X.XOpenDisplay.restype = ctypes.c_void_p
X.XOpenDisplay.argtypes = [ctypes.c_char_p]
X.XResizeWindow.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.c_uint, ctypes.c_uint]
X.XFlush.argtypes = [ctypes.c_void_p]
X.XSync.argtypes = [ctypes.c_void_p, ctypes.c_int]
X.XCloseDisplay.argtypes = [ctypes.c_void_p]
d = X.XOpenDisplay(None)
if not d:
    sys.exit('cannot open display')
X.XResizeWindow(d, wid, w, h)
X.XSync(d, 0)
X.XCloseDisplay(d)
time.sleep(0.5)
