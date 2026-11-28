#!/bin/bash
# Run a command (default: a shell) in the FollowMap container. If the container is
# already running, opens another session in it.
# FOLLOWMAP_GPU=1 passes the NVIDIA GPU through (needs nvidia-container-toolkit). It only
# takes effect when the container starts, so set it on the first command.
set -e
repo="$(cd "$(dirname "$0")/.." && pwd)"
tty=(); if [ -t 0 ]; then tty=(-it); fi

if [ -n "$(docker ps -q -f name='^followmap$')" ]; then
  exec docker exec "${tty[@]}" followmap bash -c 'source /env.sh && exec "$@"' -- "${@:-bash}"
fi

# Run as the host user: build files stay yours, and X11 works without xhost changes.
gpu=(); if [ -d /dev/dri ]; then
  gpu=(--device /dev/dri)
  for g in $(stat -c %g /dev/dri/card* /dev/dri/render* 2>/dev/null | sort -u); do gpu+=(--group-add "$g"); done
fi
if [ "${FOLLOWMAP_GPU:-0}" = 1 ]; then gpu+=(--gpus all -e NVIDIA_DRIVER_CAPABILITIES=all); fi
exec docker run --rm "${tty[@]}" --init --name followmap --net=host --ipc=host \
  -u "$(id -u):$(id -g)" -e HOME=/tmp -v /etc/passwd:/etc/passwd:ro \
  -e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix "${gpu[@]}" \
  -v "$repo/followmap_ws:/followmap_ws" followmap:humble "${@:-bash}"
