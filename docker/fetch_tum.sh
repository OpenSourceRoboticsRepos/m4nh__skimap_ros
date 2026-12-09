#!/bin/bash
# Download and extract a TUM RGB-D sequence (default: freiburg3_long_office_household,
# 1.48 GB, one of the sequences used in the paper's Figs. 7-10) into $1 (default /data).
set -e
DEST=${1:-/data}
SEQ=${2:-freiburg3_long_office_household}
FR=${SEQ%%_*}
mkdir -p "$DEST"
if [ -f "$DEST/rgbd_dataset_$SEQ/groundtruth.txt" ]; then echo "[fetch] already present"; exit 0; fi
curl -L --retry 3 "https://cvg.cit.tum.de/rgbd/dataset/$FR/rgbd_dataset_$SEQ.tgz" | tar xz -C "$DEST"
echo "[fetch] $DEST/rgbd_dataset_$SEQ"
