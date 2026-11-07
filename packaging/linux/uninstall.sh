#!/usr/bin/env bash
set -euo pipefail

die() { echo "error: $*" >&2; exit 1; }

here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
overlay=$here/OpenVR-SpaceOverride
driver=$here/driver

[[ -x $overlay ]] || die "$overlay is missing, run this script from the unpacked release"

runtime=$("$overlay" -openvrpath 2> /dev/null || true)
if [[ ! -d $runtime ]]; then
    vrpath=${XDG_CONFIG_HOME:-$HOME/.config}/openvr/openvrpaths.vrpath
    [[ -f $vrpath ]] || die "SteamVR does not seem to be installed"
    runtime=$(sed -n '/"runtime"/,/\]/ s/^[[:space:]]*"\(\/[^"]*\)",\{0,1\}[[:space:]]*$/\1/p' "$vrpath" | head -n 1)
fi
[[ -d $runtime ]] || die "could not find the SteamVR installation"

echo "==> removing the overlay"
"$overlay" -removemanifest

echo "==> removing the driver"
"$runtime/bin/vrpathreg.sh" removedriver "$driver"

echo
echo "OpenVR-SpaceOverride is no longer registered with SteamVR."
echo "Your calibration is kept in ${XDG_CONFIG_HOME:-$HOME/.config}/OpenVR-SpaceOverride."
