#!/bin/sh
# Usage: firmware/docker/pio.sh run              (compile -> firmware/ne356_web/dist/)
#        firmware/docker/pio.sh test -e native   (host tests)
#        firmware/docker/pio.sh sh -c '...'      (any command in the container, cwd = project)
# The repository root is mounted on /work; the project is /work/firmware/ne356_web.
# Packages and build folders live in the Docker volume "ne356-pio" (/pio), never on the host.
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
docker image inspect ne356-pio >/dev/null 2>&1 || docker build -t ne356-pio "$HERE"
if [ "$1" = "sh" ]; then shift; exec docker run --rm -v ne356-pio:/pio -v "$ROOT":/work -w /work/firmware/ne356_web ne356-pio sh "$@"; fi
exec docker run --rm -v ne356-pio:/pio -v "$ROOT":/work -w /work/firmware/ne356_web ne356-pio pio "$@"
