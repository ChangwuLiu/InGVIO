#!/usr/bin/env bash
# Download the first 1.9 GB of the GVINS sports_field.bag (22 GB) and make it a valid bag.
# Usage: docker/fetch_sample.sh <out_dir> [bytes]
# The reindex step needs ROS (`rosbag reindex`); run_demo.bash does it automatically if needed.
set -euo pipefail
OUT=${1:-./data}; BYTES=${2:-1900000000}
URL=https://huggingface.co/datasets/Shawn202606/GVINS-Dataset/resolve/main/sports_field.bag
mkdir -p "$OUT"
curl -L --fail -r 0-$((BYTES-1)) -o "$OUT/sports_field_head.bag" "$URL"
echo "downloaded $(stat -c%s "$OUT/sports_field_head.bag") bytes to $OUT/sports_field_head.bag"
