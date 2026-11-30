#!/usr/bin/env bash
# Build the driver image.
#
#   docker/build.sh                        # this machine's arch (x86 PC or Jetson), into local docker
#   docker/build.sh --platform linux/arm64 # cross-build the Jetson image on x86 (QEMU, slow), local
#   IMAGE=ghcr.io/<org>/livox-mid360-driver:humble docker/build.sh --multi --push
#                                          # amd64 + arm64 in one multi-arch tag, pushed to a registry
#
# Cross-building needs QEMU binfmt handlers on the host, once per boot:
#   docker run --privileged --rm tonistiigi/binfmt --install arm64
# --multi needs a registry: a multi-arch image can't be loaded into the local docker store.
set -euo pipefail

IMAGE=${IMAGE:-livox-mid360-driver:humble}
ROS_DISTRO=${ROS_DISTRO:-humble}
BUILDER=livox-multiarch
PLATFORM=""
MULTI=0
PUSH=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --platform) PLATFORM="$2"; shift 2 ;;
    --multi) MULTI=1; shift ;;
    --push) PUSH=1; shift ;;
    -h|--help) sed -n '2,13p' "$0"; exit 0 ;;
    *) echo "unknown option: $1" >&2; exit 2 ;;
  esac
done

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ARGS=(--file "$REPO_ROOT/docker/Dockerfile" --build-arg "ROS_DISTRO=$ROS_DISTRO" --tag "$IMAGE")

if [[ $MULTI -eq 1 ]]; then
  if [[ $PUSH -ne 1 ]]; then
    echo "--multi needs --push (and IMAGE set to a registry name)" >&2; exit 2
  fi
  # multi-platform builds need a docker-container builder
  docker buildx inspect "$BUILDER" >/dev/null 2>&1 || docker buildx create --name "$BUILDER" --driver docker-container
  docker buildx build --builder "$BUILDER" --platform linux/amd64,linux/arm64 --push "${ARGS[@]}" "$REPO_ROOT"
else
  [[ -n "$PLATFORM" ]] && ARGS+=(--platform "$PLATFORM")
  [[ $PUSH -eq 1 ]] && ARGS+=(--push) || ARGS+=(--load)
  docker buildx build "${ARGS[@]}" "$REPO_ROOT"
fi
echo "built $IMAGE"
