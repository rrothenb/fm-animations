#!/usr/bin/env bash
# printprep.sh — make print-ready 16-bit sRGB TIFFs from raw renders.
#
# Re-runs run.sh's post-processing chain (sanitize_exr -> tone -> ffpass) on the
# raw EXR but keeps it 16-bit, then for each PPI resizes (Lanczos) to fit a
# 19x13" sheet (orientation follows the image), embeds the sRGB profile, tags the
# PPI so Print & Layout opens it at the right size, and writes a ZIP-compressed TIFF.
#
# Usage:
#   ./printprep.sh FILE.exr|DIR [PPI ...]      (default PPIs: 600 300)
#   ./printprep.sh for-class                   # every *.exr in the folder
#
# Output: NAME_<PPI>ppi.tif next to the EXR. Existing TIFFs are skipped.
# If NAME.jpg exists beside the EXR, prints its RMSE against the 16-bit result
# (a check that the JPEG came from the same chain, with no hand edits).
set -euo pipefail
cd "$(dirname "$0")"
ROOT=$PWD
LONG_IN=19 SHORT_IN=13
ICC="/System/Library/ColorSync/Profiles/sRGB Profile.icc"

[ $# -ge 1 ] || { sed -n '2,16p' "$0" | sed 's/^# \{0,1\}//'; exit 1; }
TARGET=$1; shift
PPIS=("$@"); [ ${#PPIS[@]} -eq 0 ] && PPIS=(600 300)

if [ -d "$TARGET" ]; then FILES=("$TARGET"/*.exr); else FILES=("$TARGET"); fi

for EXR in "${FILES[@]}"; do
  [ -f "$EXR" ] || continue
  BASE=${EXR%.exr}
  todo=()
  for p in "${PPIS[@]}"; do [ -f "${BASE}_${p}ppi.tif" ] || todo+=("$p"); done
  [ ${#todo[@]} -eq 0 ] && { echo "$EXR: all TIFFs exist, skipping"; continue; }

  # full-res 16-bit result is cached, so a later failure (or new PPI) doesn't
  # cost another ~40 min of the post chain on a 100 MP render
  CACHE="${TMPDIR:-/tmp}/printprep-cache"; mkdir -p "$CACHE"
  FULL="$CACHE/$(basename "$BASE").full16.tif"
  echo "== $EXR"
  if [ "$FULL" -nt "$EXR" ]; then
    echo "   using cached $FULL"
  else
  T=$(mktemp -d "${TMPDIR:-/tmp}/printprep.XXXXXX")
  trap 'rm -rf "$T"' EXIT
  # --- same chain as run.sh, 16-bit throughout ---
  PYTHONPATH=/Users/rrothenb/dev/mitsuba3/build/python \
    python3 "$ROOT/sanitize_exr.py" "$EXR" "$T/san.exr" 99.9 5 2>&1 | grep -v jitc || true
  magick "$T/san.exr" -auto-gamma -gamma 0.97 -brightness-contrast 1x50 \
    -modulate 100,125,100 -depth 16 "$T/tone.tif"
  rm -f "$T/san.exr"
  "$ROOT/ffpass.sh" "$T/tone.tif" "$T/full.tif" 4 "" 9
  rm -f "$T/tone.tif"
  mv "$T/full.tif" "$FULL"
  rm -rf "$T"; trap - EXIT
  fi

  if [ -f "$BASE.jpg" ]; then
    # compare at 1/8 size: averages away JPEG/grain noise, keeps any tonal/colour edit
    rmse=$(magick compare -metric RMSE \( "$FULL" -resize 12.5% \) \( "$BASE.jpg" -resize 12.5% \) null: 2>&1 || true)
    echo "   RMSE (1/8 size) vs $(basename "$BASE.jpg"): $rmse  (~0.001-0.003 = same chain; >0.01 = JPEG was edited)"
  fi

  read W H <<< "$(magick identify -format '%w %h' "$FULL")"
  for p in "${todo[@]}"; do
    if [ "$W" -ge "$H" ]; then BW=$((LONG_IN*p)); BH=$((SHORT_IN*p)); else BW=$((SHORT_IN*p)); BH=$((LONG_IN*p)); fi
    OUT="${BASE}_${p}ppi.tif"
    # '>' = only shrink; never upsample past the render's own pixels
    magick "$FULL" -colorspace sRGB -filter Lanczos -resize "${BW}x${BH}>" \
      -profile "$ICC" -units PixelsPerInch -density "$p" \
      -depth 16 -compress zip "$OUT"
    read w h <<< "$(magick identify -format '%w %h' "$OUT")"
    printf '   %s  %dx%d  = %.2f x %.2f in @ %d ppi\n' "$(basename "$OUT")" "$w" "$h" \
      "$(echo "$w/$p" | bc -l)" "$(echo "$h/$p" | bc -l)" "$p"
  done
done
