#!/usr/bin/env bash
# ffpass.sh IN(tone-mapped float) OUT K [MASKOUT]
# replace isolated outliers in display space: |x-med5| > K * local mean deviation (blur 0x8) + 1.5%
set -euo pipefail
IN=$1; OUT=$2; K=$3; MO=${4:-}; W=${5:-5}
D=$(dirname "$OUT"); T=$D/ff_$$
magick -limit thread 4 "$IN" \( +clone -statistic Median ${W}x${W} \) -compose difference -composite \
  -separate -evaluate-sequence max \( +clone -blur 0x8 -evaluate multiply $K -evaluate add 1.5% \) \
  -define compose:clamp=true -compose minus_src -composite -threshold 0 -morphology Dilate Diamond:1 $T.m.png
[ -n "$MO" ] && cp $T.m.png "$MO"
magick -limit thread 4 "$IN" \( +clone -statistic Median ${W}x${W} \) $T.m.png -compose over -composite -quality 95 "$OUT"
rm -f $T.m.png
