time go run series$1.go -frame $2 -desiredtriangles $3
cat data/$2.header.ply data/$2.data.ply > mitsuba.ply
rm data/$2.data.ply
#mv data/$2.roughness.rgbe mitsuba.roughness.rgbe
#convert mitsuba.roughness.rgbe mitsuba.roughness.jpg
mv data/$2.blend.rgbe mitsuba.blend.rgbe
mv data/$2.texture.rgbe mitsuba.texture.rgbe
convert mitsuba.blend.rgbe mitsuba.blend.jpg
convert mitsuba.texture.rgbe mitsuba.texture.jpg
mv data/$2.metal.blend.rgbe mitsuba.metal.blend.rgbe
convert mitsuba.metal.blend.rgbe mitsuba.metal.blend.jpg
#cp mitsuba.blend.jpg $2.blend.jpg
mv data/$2.rgbe mitsuba.rgbe
#convert mitsuba.rgbe -rotate 180 mitsuba.rgbe
convert mitsuba.rgbe mitsuba.env.jpg
#mv data/$2.texture.rgbe mitsuba.texture.rgbe
#convert mitsuba.texture.rgbe mitsuba.texture.jpg
#exit
rm -f test.exr   # so a failed render can't silently reprocess the previous frame
time mitsuba -m scalar_spectral test.xml
[ -f test.exr ] || { echo "run.sh: test.exr missing, render failed for $1-$2" >&2; exit 1; }
# keep the raw render so post-processing can be redone later
cp test.exr $1-$2.exr
# Inf/NaN + negatives cleanup, clip top 0.1% so fireflies don't drive -auto-gamma,
# 5x5 chroma-only median for colored single-pixel sparkle
PYTHONPATH=/Users/rrothenb/dev/mitsuba3/build/python python3 sanitize_exr.py test.exr post_tmp.exr 99.9 5 2>&1 | grep -v jitc
# the clip makes -auto-gamma brighten more; -gamma 0.97 matched the old look on 191-132
magick post_tmp.exr -auto-gamma -gamma 0.97 -brightness-contrast 1x50 -modulate 100,125,100 -depth 16 post_tmp.tif
# noise-adaptive firefly pass (9x9 catches 4x4 blocks); writes the JPEG once at q95
./ffpass.sh post_tmp.tif $1-$2.jpg 4 "" 9
rm -f post_tmp.exr post_tmp.tif $1-$2.exr
