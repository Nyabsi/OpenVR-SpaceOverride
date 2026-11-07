#!/usr/bin/env bash
set -euo pipefail

usage() {
    cat <<USAGE
Usage: packaging/build.sh [--clean] [--update-sdk] [--shell] [target...]

Targets: linux-x86_64 linux-arm64 windows-x64 (default: all)
Environment: CONTAINER_ENGINE, STEAMRT_VERSION, BUILD_TYPE, BUILDER_IMAGE
USAGE
}

repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)

clean=0 update_sdk=0 shell=0
targets=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        --clean)      clean=1 ;;
        --update-sdk) update_sdk=1 ;;
        --shell)      shell=1 ;;
        -h|--help)    usage; exit 0 ;;
        -*)           echo "unknown option: $1" >&2; usage >&2; exit 2 ;;
        *)            targets+=("$1") ;;
    esac
    shift
done

for target in "${targets[@]}"; do
    case "$target" in
        linux-x86_64|linux-arm64|windows-x64) ;;
        *) echo "unknown target: $target" >&2; usage >&2; exit 2 ;;
    esac
done

engine=${CONTAINER_ENGINE:-}
if [[ -z $engine ]]; then
    if command -v podman > /dev/null; then
        engine=podman
    elif command -v docker > /dev/null; then
        engine=docker
    else
        echo "neither podman nor docker is installed" >&2
        exit 1
    fi
fi

if [[ ! -f $repo/3rdparty/SDL/CMakeLists.txt ]]; then
    echo "submodules are missing, run: git submodule update --init" >&2
    exit 1
fi

image=${BUILDER_IMAGE:-openvr-spaceoverride-builder}
steamrt_version=${STEAMRT_VERSION:-latest}
build_dir=$repo/out/build/container
dist_dir=$repo/dist

if [[ $clean -eq 1 ]]; then
    rm -rf "$build_dir" "$dist_dir"
fi
mkdir -p "$build_dir" "$dist_dir"

build_args=(--tag "$image" --build-arg "STEAMRT_VERSION=$steamrt_version"
            --file "$repo/packaging/container/Containerfile")
if [[ $update_sdk -eq 1 ]]; then
    build_args+=(--pull)
fi
echo "==> preparing builder image ($engine, Steam Runtime SDK: $steamrt_version)"
"$engine" build "${build_args[@]}" "$repo/packaging/container"

run_args=(
    --rm
    # SELinux: allow the bind mounts without relabelling the repository
    --security-opt label=disable
    --volume "$repo:/src:ro"
    --volume "$build_dir:/build"
    --volume "$dist_dir:/dist"
    --env "APP_VERSION=$(git -C "$repo" describe --tags --always --dirty 2> /dev/null || echo unknown)"
    --env "BUILD_TYPE=${BUILD_TYPE:-Release}"
)
if [[ $engine == docker ]]; then
    # otherwise the output is owned by root
    run_args+=(--user "$(id -u):$(id -g)" --env HOME=/tmp)
fi

if [[ $shell -eq 1 ]]; then
    exec "$engine" run -it "${run_args[@]}" "$image" bash
fi

"$engine" run "${run_args[@]}" "$image" \
    bash /src/packaging/container/build-dist.sh "${targets[@]}"

echo
echo "Distributables are in $dist_dir"
