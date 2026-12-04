for frame in $(seq 0 255)
do
  time ./run.sh "$1" "$frame" 25000000
done
