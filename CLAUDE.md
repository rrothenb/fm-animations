# fm-animations: notes for Claude

Go programs (`seriesNNN.go`, build-tagged mains + `utils/`) generate meshes, textures and
Mitsuba scenes; `run.sh SERIES FRAME` renders one frame and post-processes it into a JPEG.
Renders are spectral EXRs, often 100 MP (for example 12160x8320).

## Working rules

- **Answer questions; don't act on them.** A question, even a leading one ("remember
  when…?"), gets an answer and at most an offer. Change code only when asked to.
- **Edit only the series being worked on.** Each `seriesNNN.go` is the record of how
  already-published images were made. Never change another series file, not even to fix
  a bug or for consistency. Report the finding and stop. Reading across series is fine.
- When asked to pick or judge images, give your own judgement, even a conventional one.
  Disagreeing with the user's picks is welcome as a contrasting view, not a mistake.
- The user doesn't use Blender or any other DCC tool. To view a mesh, suggest
  https://3dviewer.net; to edit geometry, suggest code.

## User's aesthetic (for curating and post-processing)

- Favoured: images that sit between abstract painting and photograph ("they hint at
  something real, but not"). That means an all-over mottled field with soft edges, no
  focal point, a narrow mid-tone range, and near-neutral colour drifting from cool to warm.
  Series 186 is the core of this (top picks 186-252, 186-7, 186-246). Clear lines,
  cracks, edges and structural sections don't work for them.
- Grain and fine noise-like FM texture count as assets, not defects. Check that a
  "noise" look isn't just aliasing at test resolution.
- When cleaning an image for print, burn in or denoise only "just a bit" if the user
  already likes the look.

## Post-processing pipeline (ImageMagick 7 `magick`)

Current chain, in `run.sh` and repeated at 16-bit in `printprep.sh`:

1. `sanitize_exr.py IN.exr OUT.exr 99.9 5` turns Inf/NaN into a local median, sets
   negatives to 0, applies a hue-preserving clip at p99.9 and a 5x5 chroma-only median
   in the sqrt domain. It needs numpy, scipy and Mitsuba's Python bindings for EXR I/O.
   On the desktop it runs with `PYTHONPATH=/Users/rrothenb/dev/mitsuba3/build/python`.
   On another machine, `pip install mitsuba` gives bindings that work too (the script
   uses only `scalar_rgb` + `Bitmap`).
2. `magick san.exr -auto-gamma -gamma 0.97 -brightness-contrast 1x50 -modulate 100,125,100 -depth 16 tone.tif`
   The gamma of 0.97 was matched at FULL resolution: a downsampled copy predicts
   `-auto-gamma` brightness wrongly.
3. `ffpass.sh tone.tif OUT 4 "" 9` is a display-space firefly pass that replaces pixels
   where |x−median| > 4×blur(dev)+1.5%. Keep the **9x9** window, because 5x5 can't
   remove the 4x4 clipped firefly blocks these renders have. This step is most of the
   post time: about 4 min in a normal run.sh frame, about 40 min at 100 MP.

`despeckle.sh` is obsolete. It median-blurred about 60% of shadow pixels because it ran
after auto-gamma.

### Optional burn-in for unevenly lit renders (tone2.sh-style)

Divide the linear image by `(64px-blurred low-frequency luminance / its mean)^K`. Pick K
from the linear corner-brightness ratio: K≈0.6 for 186-7 (corners 5.5× apart), K 0.3
for 186-246 (2.6×). Colour-cast evening uses KC≈0.5–0.8, or 0 to switch it off. Then
tone with sat 125 and run ffpass. The user preferred contrast 50 over 65, because 65 made
the speckle obvious.

### ImageMagick gotchas

- **Fake black band:** `magick` adds a narrow black band at the bottom of images whose
  size isn't a power of 2, including in `txt:` pixel dumps. Never draw conclusions about
  bottom rows from magick output. Read the EXR numerically (numpy + `mi.Bitmap`).
- A single Inf pixel makes `-auto-gamma` turn the whole image pure black (191-121), so
  always sanitize first.
- `-evaluate` values are in quantum units, so use `%`. `-evaluate pow 0` gives 0, so use
  0.001 to mean "off".
- For HDR composites use `-define compose:clamp=false`. `divide_src` = dst/src.
- oidnDenoise cuts raw noise about 3× but turns small fireflies into sparkle blobs, and
  it does nearly nothing after a median. It wasn't a clear win.

## Printing (`printprep.sh`, CPAC Canon class)

`./printprep.sh FILE.exr|DIR [PPI ...]` (defaults to 600 and 300) reruns the chain above
at 16-bit and caches the full-resolution result in `$TMPDIR/printprep-cache`. It then
Lanczos-resizes each image to fit 19x13" (shrinking only), embeds sRGB (the macOS
ColorSync profile), sets the ppi density, and writes zip-compressed `NAME_<ppi>ppi.tif`
next to the EXR. If `NAME.jpg` exists, the script prints its RMSE against the result at
1/8 size: about 0.001–0.003 means the same chain, and >0.01 means the JPEG was edited.

- Canon Print & Layout resamples to 600 ppi, so 450 ppi gains nothing. 600 is the high
  setting worth using.
- Class images go in `for-class/` (not in git, about 2 GB: copy the EXRs over by hand).
  The first one was 194-657.

### Hand editing (GUI touch-ups)

- Edit the **600 ppi TIFF** or the cached `full16.tif`, never the 300 ppi one. Make the
  300 ppi version from the edited 600 ppi file.
- `full16.tif` has no embedded profile, so assign sRGB when opening it. It lives in
  `$TMPDIR`, so copy any you want to keep before macOS clears it.
- The TIFFs have contrast +50 applied, so clipped highlights and shadows can't be
  recovered from them. Large tonal changes go back to the EXR **by changing script
  settings** (gamma, contrast, burn-in K), not in a GUI editor, so they stay reproducible.
- After any GUI export, check `exiftool -ICCProfileName -XResolution -BitsPerSample FILE`
  for `sRGB Profile`, `600` and `16 16 16`. Editors can drop the profile or reset the ppi.
- Compare before and after with `open -a tev before.tif after.tif` (number keys flip).
