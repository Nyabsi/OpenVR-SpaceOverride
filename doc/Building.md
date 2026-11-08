# Building

The project builds with CMake into two pieces: the overlay (`OpenVR-SpaceOverride`) that runs the calibration and
shows up in the SteamVR dashboard, and the SteamVR driver (`driver_spaceoverride`) that applies it.

## Requirements

- A C++20 compiler: Visual Studio 2022, GCC 13 or newer, or MinGW-w64 with GCC 13 or newer.
- [CMake](https://cmake.org/) 3.26 or newer, and [Ninja](https://ninja-build.org/) if you want to use the presets.
- The [Vulkan SDK](https://vulkan.lunarg.com/) on Windows, the Vulkan headers and loader on Linux.
- On Linux, the [packages SDL needs](https://wiki.libsdl.org/SDL3/README-linux#build-dependencies) to open a window
  on X11 and Wayland.

Everything else comes with the repository as submodules, so clone it recursively:

```sh
git clone --recursive https://github.com/Nyabsi/OpenVR-SpaceOverride.git
```

## Building for the machine you are on

On Windows, open the folder in Visual Studio and pick one of the `x64` presets. Anywhere else:

```sh
cmake -B build && cmake --build build
```

The result is copied to the `bin/` folder at the root of the project, laid out the way SteamVR expects it:

```
bin/
├── OpenVR-SpaceOverride[.exe]
├── openvr_api.dll | libopenvr_api.so
├── manifest.vrmanifest, icon.png, LICENSE.txt, LICENSES
└── driver/
    ├── driver.vrdrivermanifest
    ├── resources/
    └── bin/<win64|linux64|linuxarm64>/driver_spaceoverride.<dll|so>
```

To try it, register `bin/driver` with SteamVR and start the overlay once while SteamVR is running:

```sh
# Windows: "<SteamVR>\bin\win64\vrpathreg.exe" adddriver "<project>\bin\driver"
~/.steam/steam/steamapps/common/SteamVR/bin/vrpathreg.sh adddriver "$PWD/bin/driver"
```

### Options

| Option                             | Default | Description                                                              |
|------------------------------------|---------|--------------------------------------------------------------------------|
| `SPACEOVERRIDE_COPY_TO_BIN`        | `ON`    | Copy the overlay, the driver and their resources to `bin/` after a build |
| `SPACEOVERRIDE_WARNINGS_AS_ERRORS` | `OFF`   | Treat compiler warnings as errors                                        |
| `SPACEOVERRIDE_STATIC_RUNTIME`     | auto    | Link libstdc++ and libgcc statically on Linux, when they are available   |
| `ENABLE_VULKAN_VALIDATION`         | `OFF`   | Enable the Vulkan validation layers in the overlay                       |

## Cross-compiling

Pass one of the toolchain files from `cmake/toolchains/` with `-DCMAKE_TOOLCHAIN_FILE`, or use the matching preset
(`linux-arm64`, `windows-x64-mingw`):

```sh
cmake -B build -DCMAKE_TOOLCHAIN_FILE=cmake/toolchains/<toolchain>.cmake && cmake --build build
```

## Packaging

`packaging/build.sh` builds every target inside a [Steam Runtime 4 SDK](https://gitlab.steamos.cloud/steamrt/steamrt4/sdk)
container, so the result does not depend on what happens to be installed on the machine it was built on. It needs
[Podman](https://podman.io/) or Docker, and nothing else.

```sh
packaging/build.sh                # everything
packaging/build.sh linux-x86_64   # or only some of: linux-x86_64 linux-arm64 windows-x64
```

The output goes to `dist/`:

| Path                                             | What it is                                              |
|--------------------------------------------------|---------------------------------------------------------|
| `dist/<target>/`                                 | The installed files, laid out like `bin/` above         |
| `dist/OpenVR-SpaceOverride-linux-<arch>.tar.gz`  | The Linux release, with `install.sh` and `uninstall.sh` |
| `dist/build-info/<target>.txt`                   | Which version and SDK the target was built from         |

### Installing a Linux release

Extract the archive to a place where it can stay (SteamVR is pointed at that folder), run `./install.sh` from it and
restart SteamVR. `./uninstall.sh` takes it out of SteamVR again. The calibration is kept in
`~/.config/OpenVR-SpaceOverride/profile.json`.

### Windows installer

The installer is made with [NSIS](https://nsis.sourceforge.io/) from `packaging/windows/installer.nsi`. It picks the
files up from `bin/` by default; to wrap the container build instead, point it at that:

```sh
makensis /DFILES_DIR=..\..\dist\windows-x64 packaging\windows\installer.nsi
```

## Command line

The installers drive the overlay through a handful of options. Each one does a single thing and exits; none of them
need SteamVR to be running.

| Option                      | Description                                                        |
|-----------------------------|--------------------------------------------------------------------|
| `-openvrpath`               | Print where the OpenVR runtime is installed                        |
| `-installmanifest`          | Register the overlay with SteamVR and have it started automatically |
| `-removemanifest`           | Remove the overlay from SteamVR                                    |
| `-activatemultipledrivers`  | Allow SteamVR to load the driver next to the headset's own         |
| `-enabledriverboundsimport` | Allow the headset's driver to provide its boundary to SteamVR      |
