#!/usr/bin/env python3
"""Two MP4 with the microphone in sync (the D455 colour; the D455 window with its drawings, if recorded) from a run recorded with REC_VIDEO=1. Only the standard library and ffmpeg (on the host).

    python3 scripts/make_video.py experiment_logs/franka_voice_<date> [out.mp4]
"""
import bisect
import json
import os
import subprocess
import sys

FPS = 30


def main():
    run = sys.argv[1].rstrip('/')
    camera(run, sys.argv[2] if len(sys.argv) > 2 else f'{run}/video_{os.path.basename(run)}.mp4')
    for cam, name in (('d455', 'metriche'), ('d405', 'metriche_d405')):
        v = f'{run}/views/{cam}'
        if not os.path.exists(v + '.csv'):
            continue
        rows = [x.strip().split(',') for x in open(v + '.csv')]
        rows = sorted((float(c[1]), f'{v}/{int(c[0]):06d}.jpg') for c in rows if len(c) == 2)
        rows = [r for r in rows if os.path.exists(r[1]) and os.path.getsize(r[1]) > 0]
        if len(rows) > 1:
            encode(run, f'{run}/video_{name}_{os.path.basename(run)}.mp4', [r[0] for r in rows], lambda i, rows=rows: open(rows[i][1], 'rb').read())


def sound(run):
    """(raw file, unix time of its first sample, rate), or None. With the clock index of voice_microphone (mic.pcm.csv) the lost samples
    become silence, in mic_sync.pcm; delay_s in the json: a run measured by hand."""
    p = f'{run}/mic.pcm'
    if not os.path.exists(p + '.json') or os.path.getsize(p) == 0:
        return None
    m = json.load(open(p + '.json'))
    t0, rate = m['t0_unix'] + m.get('delay_s', 0.0), m['rate']
    if not os.path.exists(p + '.csv'):
        return p, t0, rate
    rows = [x.strip().split(',') for x in open(p + '.csv')]
    rows = [(float(x[0]), int(x[1])) for x in rows if len(x) == 2]
    lag = [t - rows[0][0] - n / rate for t, n in rows]
    data, out, done, pad = open(p, 'rb').read(), open(f'{run}/mic_sync.pcm', 'wb'), 0, 0.0
    for i, (_, n) in enumerate(rows):
        miss = min(lag[i:i + 8]) - pad   # a late callback comes back in 2 s, lost samples do not
        if miss > 0.03 and i + 8 <= len(rows):   # (too few rows at the end to tell)
            out.write(data[2 * done:2 * n] + bytes(2 * int(miss * rate)))
            done, pad = n, pad + miss
    out.write(data[2 * done:])
    out.close()
    print(f'   sound: {pad:.2f} s of lost samples filled with silence')
    return f'{run}/mic_sync.pcm', t0, rate


def camera(run, out):
    size = os.path.getsize(f'{run}/d455.mjpeg')
    rows = []
    for x in open(f'{run}/d455.csv'):
        c = x.strip().split(',')
        if len(c) == 3 and int(c[1]) + int(c[2]) <= size:   # a run cut short: only the whole frames
            rows.append((float(c[0]), int(c[1]), int(c[2])))
    rows.sort()
    if len(rows) < 2:
        sys.exit('no D455 frames')
    with open(f'{run}/d455.mjpeg', 'rb') as f:
        def frame(i):
            f.seek(rows[i][1])
            return f.read(rows[i][2])
        encode(run, out, [r[0] for r in rows], frame)


def encode(run, out, ts, frame):
    cmd = ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'mjpeg', '-framerate', str(FPS), '-i', '-']
    mic = sound(run)
    if mic:
        d = mic[1] - ts[0]   # the microphone started d seconds after (before, if negative) the first frame
        cmd += (['-ss', f'{-d:.3f}'] if d < 0 else ['-itsoffset', f'{d:.3f}']) + ['-f', 's16le', '-ar', str(mic[2]), '-ac', '1', '-i', mic[0]]
        cmd += ['-map', '0:v', '-map', '1:a', '-af', 'highpass=f=80,aresample=async=1:first_pts=0,loudnorm=I=-18:TP=-2,aresample=48000', '-c:a', 'aac', '-b:a', '160k']
    dur = ts[-1] - ts[0]
    cmd += ['-c:v', 'libx264', '-preset', 'veryfast', '-crf', '18', '-pix_fmt', 'yuv420p', '-vf', 'crop=trunc(iw/2)*2:trunc(ih/2)*2', '-t', f'{dur:.3f}', '-movflags', '+faststart', out]
    p = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    for k in range(int(dur * FPS)):   # the last frame arrived at each instant: a lost frame does not shift the sound
        p.stdin.write(frame(bisect.bisect_right(ts, ts[0] + k / FPS + 1e-4) - 1))
    p.stdin.close()
    if p.wait():
        sys.exit('ffmpeg failed')
    gaps = max(b - a for a, b in zip(ts, ts[1:]))
    print(f'video: {out}\n   {dur:.0f} s, images {(len(ts) - 1) / dur:.0f} Hz, longest gap {gaps:.2f} s, audio {"yes" if mic else "NO"}, {os.path.getsize(out) / 1e6:.0f} MB')


if __name__ == '__main__':
    main()
