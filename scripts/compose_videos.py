#!/usr/bin/env python3
"""Add the map inset (trajectory so far), clock and current API call to the replay videos.

    python3 scripts/compose_videos.py logs/flow_20261221_151055 logs/replay_video [--out docs/videos]

Input: R<no>.mp4 / R<no>.json from isaac/replay_video.py.  Output: <no>_<role>.mp4 (H.264) and a poster PNG.
The overlay uses API names and units only, so the same file serves the English and the Japanese deck.
"""
import argparse
import json
import math
import os
import subprocess

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import sys
import plot_flow as pf
sys.path.insert(0, os.path.join(pf.ROOT, "isaac"))
import triorb_body as TB  # noqa: E402

W, H = 1280, 720
APIS = {"set_pos": "/srv/drive/set_pos", "align_pos": "/drive/align_pos", "run_lifter": "/drive/run_lifter", "set_path": "/action/drive/set_path", "wakeup": "/drive/wakeup", "run_vel": "/drive/run_vel"}
FONT = "/mnt/c/Windows/Fonts/arial.ttf"
FONTB = "/mnt/c/Windows/Fonts/arialbd.ttf"


def base_map(plan, carts, xs, ys, long_px):
    pad = 2.2
    x0, x1, y0, y1 = min(xs) - pad, max(xs) + pad, min(ys) - pad, max(ys) + pad
    s = min(long_px / (x1 - x0), long_px * 0.75 / (y1 - y0))
    w, h = int(round((x1 - x0) * s)), int(round((y1 - y0) * s))
    fig = plt.figure(figsize=(w / 100, h / 100), dpi=100)
    ax = fig.add_axes([0, 0, 1, 1])
    pf.draw_plan(ax, plan, carts, labels=False)
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    ax.axis("off")
    fig.canvas.draw()
    img = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()
    plt.close(fig)
    k = img.shape[1] / (x1 - x0)
    return img, lambda x, y: (int(round((x - x0) * k)), int(round((y1 - y) * k)))


def api_spans(evs):
    out, start = [], {}
    for e in evs:
        if not e["ev"].startswith("api:"):
            continue
        name = e["ev"].split(":")[1]
        if name not in APIS:
            continue
        if e["ev"].count(":") == 1 or e["ev"].endswith(":start"):
            start[name] = (e["t"], e["d"] if name == "run_lifter" else "")
        elif name in start:
            a, d = start.pop(name)
            out.append((a, max(e["t"], a + 1.0), f"{APIS[name]} {d}".strip()))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log_dir")
    ap.add_argument("replay_dir")
    ap.add_argument("--out", default=os.path.join(pf.ROOT, "docs", "videos"))
    ap.add_argument("--phases", default="1,2,3,4,5")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    plan = json.load(open(os.path.join(pf.ROOT, "usd", "plan_colliders.json")))
    spans = api_spans(pf.load_events(os.path.join(a.log_dir, "events.csv")))
    f1, f2 = ImageFont.truetype(FONTB, 24), ImageFont.truetype(FONT, 20)
    for no in [int(v) for v in a.phases.split(",")]:
        role = pf.PHASE_SHORT[no]
        meta = json.load(open(os.path.join(a.replay_dir, f"R{no}.json")))
        fr = meta["frames"]
        moved = {f["cart"] for f in fr if f["cart"]}
        carts = {k: v for k, v in meta["carts"].items() if k not in moved}
        hexc = pf.SERIES[no - 1]
        col = tuple(int(hexc[i:i + 2], 16) for i in (1, 3, 5))
        m, px = base_map(plan, carts, [f["x"] for f in fr] + [f["dx"] for f in fr], [f["y"] for f in fr] + [f["dy"] for f in fr], 400)
        mh, mw = m.shape[:2]
        # the cart that this transport handles: parked pose while it is not on the deck
        first = next(f for f in fr if f["cart"])["cart_pose"]
        last = [f for f in fr if f["cart"]][-1]["cart_pose"]
        t_first = next(f for f in fr if f["cart"])["t"]
        cap = cv2.VideoCapture(os.path.join(a.replay_dir, f"R{no}.mp4"))
        out = os.path.join(a.out, f"{no:02d}_{role}.mp4")
        ff = subprocess.Popen(["ffmpeg.exe", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(meta["fps"]), "-i", "-",
                               "-c:v", "libx264", "-preset", "slow", "-crf", "32", "-profile:v", "high", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                               os.path.relpath(out, os.getcwd())], stdin=subprocess.PIPE)
        trail, n_out = m.copy(), 0
        prev = None
        poster_i = int(0.55 * len(fr))
        for n, f in enumerate(fr):
            ok, bgr = cap.read()
            if not ok:
                raise SystemExit(f"{no}: video ended at frame {n} of {len(fr)}")
            img = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            p = px(f["x"], f["y"])
            if prev is not None:
                cv2.line(trail, prev, p, col, 3, cv2.LINE_AA)
            prev = p
            mm = trail.copy()
            cp = f["cart_pose"] or (first if f["t"] < t_first else last)
            poly = np.array([px(*q) for q in pf.rect(cp[0], cp[1], cp[3], *pf.CART)], np.int32)
            cv2.fillPoly(mm, [poly], tuple(int(255 - (255 - c) * 0.45) for c in col), cv2.LINE_AA)
            cv2.polylines(mm, [poly], True, (25, 25, 25), 1, cv2.LINE_AA)
            poly = np.array([px(*q) for q in pf.rect(f["dx"], f["dy"], f["dyaw"], *pf.DOLLY)], np.int32)
            cv2.polylines(mm, [poly], True, (25, 25, 25), 1, cv2.LINE_AA)
            poly = np.array([px(*q) for q in TB.outline_at(f["x"], f["y"], f["yaw"])], np.int32)
            cv2.fillPoly(mm, [poly], (25, 25, 25), cv2.LINE_AA)
            x0, y0 = W - mw - 18, 18
            img[y0 - 2:y0 + mh + 2, x0 - 2:x0 + mw + 2] = 120
            img[y0:y0 + mh, x0:x0 + mw] = mm
            api = next((s[2] for s in reversed(spans) if s[0] <= f["t"] <= s[1]), "")
            pil = Image.fromarray(img)
            d = ImageDraw.Draw(pil, "RGBA")
            d.rectangle((18, H - 62, 610, H - 18), fill=(20, 28, 34, 205))
            d.text((32, H - 40), f"{role}   {f['t'] - meta['t0']:5.0f} s   x{f['f']:.0f}", font=f1, fill=(255, 255, 255), anchor="lm")
            d.text((272, H - 40), api, font=f2, fill=(255, 255, 255), anchor="lm")
            ff.stdin.write(np.asarray(pil).tobytes())
            if n == poster_i:
                pil.save(os.path.join(a.out, f"{no:02d}_{role}.png"))
            n_out += 1
        ff.stdin.close()
        if ff.wait():
            raise SystemExit("ffmpeg failed")
        print(f"{out}: {n_out / meta['fps']:.1f} s, {os.path.getsize(out) / 1e6:.1f} MB", flush=True)


if __name__ == "__main__":
    main()
