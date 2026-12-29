#!/bin/sh
set -eu
cd "$(dirname "$0")"
export HOST_UID="$(id -u)" HOST_GID="$(id -g)"
docker compose config -q
docker compose build sim
docker compose run --rm sim python -m unittest -v
docker compose run --rm sim python run.py walk --require-success --record out/walk.mp4 --export out/r97.xml
docker compose run --rm sim ffprobe -v error -show_entries stream=codec_name,width,height,nb_frames out/walk.mp4
