#!/usr/bin/env python3
# sanitize_exr.py IN.exr OUT.exr [CLIP_PCT=99.9] [CHROMA_WIN=0]
#
# Pre-tonemap cleanup used by run.sh:
#   1) Inf/NaN pixels -> median of finite neighbors (5x5). A single Inf makes
#      -auto-gamma map the whole image to black (191-121).
#   2) negatives -> 0 (spectral renders have values to about -35000).
#   3) hue-preserving clip of the brightest pixels at the CLIP_PCT percentile of
#      max(R,G,B), so -auto-gamma's mean isn't driven by a handful of fireflies.
#      CLIP_PCT >= 100 disables the clip.
#   4) optional chroma-only median (CHROMA_WIN odd, e.g. 5; 0 = off).
# Needs mitsuba's python bindings for EXR I/O (run.sh sets PYTHONPATH).
import sys
import numpy as np
import mitsuba as mi

mi.set_variant('scalar_rgb')

inp, out = sys.argv[1], sys.argv[2]
pct = float(sys.argv[3]) if len(sys.argv) > 3 else 99.9
cw = int(sys.argv[4]) if len(sys.argv) > 4 else 0

a = np.array(mi.Bitmap(inp)).astype(np.float32)[..., :3]
h, w, _ = a.shape

bad = ~np.isfinite(a).all(-1)
nbad = int(bad.sum())
if nbad:
    f = np.where(np.isfinite(a), a, np.nan)
    for y, x in np.argwhere(bad):
        win = f[max(y - 2, 0):y + 3, max(x - 2, 0):x + 3].reshape(-1, 3)
        with np.errstate(all='ignore'):
            m = np.nanmedian(win, axis=0)
        a[y, x] = np.nan_to_num(m, nan=0.0, posinf=0.0, neginf=0.0)

nneg = int((a < 0).any(-1).sum())
a = np.maximum(a, 0)

clip = None
if pct < 100:
    mx = a.max(-1)
    clip = float(np.percentile(mx, pct))
    if clip > 0:
        scale = np.minimum(1.0, clip / np.maximum(mx, 1e-12))
        a *= scale[..., None]

if cw > 1:
    # chroma-only median in sqrt domain: kills single-pixel colored spectral
    # sparkle, leaves luminance grain/detail alone
    from scipy import ndimage as nd
    s = np.sqrt(a)
    Y = 0.299 * s[..., 0] + 0.587 * s[..., 1] + 0.114 * s[..., 2]
    R = Y + nd.median_filter(s[..., 0] - Y, cw)
    B = Y + nd.median_filter(s[..., 2] - Y, cw)
    G = (Y - 0.299 * R - 0.114 * B) / 0.587
    s = np.maximum(np.stack([R, G, B], -1), 0)
    a = s * s

print('sanitize_exr: nonfinite px %d, negative px %d, clip %s (p%g), chroma median %s, mean %.4g'
      % (nbad, nneg, 'off' if clip is None else '%.4g' % clip, pct,
         '%dx%d' % (cw, cw) if cw > 1 else 'off', a.mean()))
mi.Bitmap(np.ascontiguousarray(a)).write(out)
