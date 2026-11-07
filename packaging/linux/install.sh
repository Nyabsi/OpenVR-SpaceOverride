#!/usr/bin/env bash
set -euo pipefail

die() { echo "error: $*" >&2; exit 1; }

here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
overlay=$here/OpenVR-SpaceOverride
driver=$here/driver

[[ -x $overlay ]] || die "$overlay is missing, run this script from the unpacked release"
[[ -f $driver/driver.vrdrivermanifest ]] || die "$driver is missing, run this script from the unpacked release"

runtime=$("$overlay" -openvrpath 2> /dev/null || true)
if [[ ! -d $runtime ]]; then
    vrpath=${XDG_CONFIG_HOME:-$HOME/.config}/openvr/openvrpaths.vrpath
    [[ -f $vrpath ]] || die "SteamVR does not seem to be installed, start it once and try again"
    runtime=$(sed -n '/"runtime"/,/\]/ s/^[[:space:]]*"\(\/[^"]*\)",\{0,1\}[[:space:]]*$/\1/p' "$vrpath" | head -n 1)
fi
[[ -d $runtime ]] || die "could not find the SteamVR installation"
echo "VR runtime path: $runtime"

vrpathreg=$runtime/bin/vrpathreg.sh
[[ -x $vrpathreg ]] || die "$vrpathreg is missing, is SteamVR up to date?"

echo "==> registering the driver"
"$vrpathreg" adddriver "$driver"

echo "==> registering the overlay"
"$overlay" -installmanifest
"$overlay" -activatemultipledrivers
"$overlay" -enabledriverboundsimport

echo
echo "OpenVR-SpaceOverride is installed, restart SteamVR to load it."
