for frame in 0 17 24 59 96 97 153 254 263 264 288
do
  time ./run.sh "$1" "$frame" 5000000
done
