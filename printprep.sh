#!/usr/bin/env bash
# printprep.sh — make print-ready 16-bit sRGB TIFFs from raw renders.
#
# Re-runs run.sh's post-processing chain (sanitize_exr -> tone -> ffpass) on the
# raw EXR but keeps it 16-bit, then for each paper layout resizes (Lanczos) to fit
# the printable box inside a 19x13" sheet (orientation follows the image), embeds
# the sRGB profile, tags 300 ppi (CPAC: Canon wants 300 ppi at final size, for
# CP&L "Fit Image to Slot -> Exact Size") and writes a ZIP-compressed TIFF.
#
# Layouts (margins in inches; "ends" = the sheet's 19" feed direction):
#   luster  1/4" all round (CPAC's minimum border; Canon Photo Paper Pro Luster)
#   baryta  1.38" (35 mm) at the ends, 1/4" at the sides, for third-party
#           baryta/fine-art papers whose PRO-1000 media type is a fine-art type
#           with large end margins. Check the paper's media type at the lab.
#
# Usage:
#   ./printprep.sh FILE.exr|DIR [LAYOUT ...]   (default: luster baryta)
#   ./printprep.sh for-class                   # every *.exr in the folder
#   PPI=360 ./printprep.sh ...                 # Epson printers want 360
#   TONE=soft ./printprep.sh ...               # tone preset, see below
#
# Tone presets (applied after -auto-gamma -gamma 0.97):
#   std   run.sh's look: -brightness-contrast 1x50, saturation 125 (default).
#         Crushes dark gold cells to solid black (195-97: 10% of pixels).
#   soft  -sigmoidal-contrast 7x50%, saturation 115: S-curve keeps shadow
#         detail (195-97: 0.04% solid black). Flatter and darker than std;
#         meant as a base for interactive tweaking (raise mid-tones, not the
#         black point, or the holes come back).
#
# Output: NAME[_soft]_<layout>_<W>x<H>in_<PPI>ppi.tif next to the EXR. Existing TIFFs are skipped.
# If NAME.jpg exists beside the EXR (std tone only), prints its RMSE against the 16-bit result
# (a check that the JPEG came from the same chain, with no hand edits).
set -euo pipefail
cd "$(dirname "$0")"
ROOT=$PWD
LONG_IN=19 SHORT_IN=13
PPI=${PPI:-300}
TONE=${TONE:-std}
case $TONE in
  std)  TONEARGS=(-brightness-contrast 1x50 -modulate 100,125,100); TTAG="";;
  soft) TONEARGS=(-sigmoidal-contrast 7x50% -modulate 100,115,100); TTAG="_soft";;
  *) echo "unknown TONE $TONE" >&2; exit 1;;
esac
# layout -> "END_MARGIN SIDE_MARGIN" (inches)
margins() { case $1 in luster) echo 0.25 0.25;; baryta) echo 1.38 0.25;;
  *) echo "unknown layout $1" >&2; exit 1;; esac; }
ICC="/System/Library/ColorSync/Profiles/sRGB Profile.icc"

[ $# -ge 1 ] || { sed -n '2,32p' "$0" | sed 's/^# \{0,1\}//'; exit 1; }
TARGET=$1; shift
LAYOUTS=("$@"); [ ${#LAYOUTS[@]} -eq 0 ] && LAYOUTS=(luster baryta)
for l in "${LAYOUTS[@]}"; do margins "$l" >/dev/null; done

if [ -d "$TARGET" ]; then FILES=("$TARGET"/*.exr); else FILES=("$TARGET"); fi

for EXR in "${FILES[@]}"; do
  [ -f "$EXR" ] || continue
  BASE=${EXR%.exr}
  todo=()
  for l in "${LAYOUTS[@]}"; do compgen -G "${BASE}${TTAG}_${l}_*_${PPI}ppi.tif" >/dev/null || todo+=("$l"); done
  [ ${#todo[@]} -eq 0 ] && { echo "$EXR: all TIFFs exist, skipping"; continue; }

  # full-res 16-bit result is cached, so a later failure (or new PPI) doesn't
  # cost another ~40 min of the post chain on a 100 MP render
  CACHE="${TMPDIR:-/tmp}/printprep-cache"; mkdir -p "$CACHE"
  FULL="$CACHE/$(basename "$BASE")${TTAG}.full16.tif"
  echo "== $EXR"
  if [ "$FULL" -nt "$EXR" ]; then
    echo "   using cached $FULL"
  else
  T=$(mktemp -d "${TMPDIR:-/tmp}/printprep.XXXXXX")
  trap 'rm -rf "$T"' EXIT
  # --- same chain as run.sh, 16-bit throughout ---
  PYTHONPATH=/Users/rrothenb/dev/mitsuba3/build/python \
    python3 "$ROOT/sanitize_exr.py" "$EXR" "$T/san.exr" 99.9 5 2>&1 | grep -v jitc || true
  magick "$T/san.exr" -auto-gamma -gamma 0.97 "${TONEARGS[@]}" -depth 16 "$T/tone.tif"
  rm -f "$T/san.exr"
  "$ROOT/ffpass.sh" "$T/tone.tif" "$T/full.tif" 4 "" 9
  rm -f "$T/tone.tif"
  mv "$T/full.tif" "$FULL"
  rm -rf "$T"; trap - EXIT
  fi

  if [ -z "$TTAG" ] && [ -f "$BASE.jpg" ]; then
    # compare at 1/8 size: averages away JPEG/grain noise, keeps any tonal/colour edit
    rmse=$(magick compare -metric RMSE \( "$FULL" -resize 12.5% \) \( "$BASE.jpg" -resize 12.5% \) null: 2>&1 || true)
    echo "   RMSE (1/8 size) vs $(basename "$BASE.jpg"): $rmse  (~0.001-0.003 = same chain; >0.01 = JPEG was edited)"
  fi

  read W H <<< "$(magick identify -format '%w %h' "$FULL")"
  for l in "${todo[@]}"; do
    read ME MS <<< "$(margins "$l")"
    # printable box in pixels (floor), long side = sheet's 19" direction
    BL=$(echo "($LONG_IN-2*$ME)*$PPI/1" | bc); BS=$(echo "($SHORT_IN-2*$MS)*$PPI/1" | bc)
    if [ "$W" -ge "$H" ]; then BW=$BL; BH=$BS; else BW=$BS; BH=$BL; fi
    TMP="${BASE}_${l}_tmp.tif"
    # '>' = only shrink; never upsample past the render's own pixels
    magick "$FULL" -colorspace sRGB -filter Lanczos -resize "${BW}x${BH}>" \
      -profile "$ICC" -units PixelsPerInch -density "$PPI" \
      -depth 16 -compress zip "$TMP"
    read w h <<< "$(magick identify -format '%w %h' "$TMP")"
    SZ=$(printf '%.2fx%.2f' "$(echo "$w/$PPI" | bc -l)" "$(echo "$h/$PPI" | bc -l)")
    OUT="${BASE}${TTAG}_${l}_${SZ}in_${PPI}ppi.tif"
    mv "$TMP" "$OUT"
    echo "   $(basename "$OUT")  ${w}x${h} px, box ${BW}x${BH}"
  done
done
