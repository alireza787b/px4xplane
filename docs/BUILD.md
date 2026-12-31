# Build PX4-XPlane from source

**Installing the plugin?** Use the [Quick Start](../README.md#quick-start).
You only need these steps to build your own copy.

## Prerequisites

Build for the operating system running X-Plane. If X-Plane runs on Windows
and PX4 runs in WSL 2, use the Windows plugin. Building in WSL produces
a Linux plugin.

Install Git, CMake 3.15 or newer and a C++17 compiler.

| Build host | Tools |
| --- | --- |
| Windows | [Visual Studio 2022](https://visualstudio.microsoft.com/downloads/) with **Desktop development with C++**, the MSVC v143 toolset and a Windows SDK. Use Developer PowerShell. |
| Ubuntu | Run `sudo apt update` and `sudo apt install git cmake build-essential libgl1-mesa-dev`. |
| macOS | Install the Xcode command line tools with `xcode-select --install` and install CMake. |

## Quick Start

The release packages use CMake.
In a new terminal, run the following commands.

```sh
git clone --recursive https://github.com/alireza787b/px4xplane.git
cd px4xplane
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release --parallel 3
```

An existing checkout only needs the two CMake commands once the submodules
are present. To reproduce a particular release, use its tag when cloning,
for example `git clone --recursive --branch v4.6.0 https://github.com/alireza787b/px4xplane.git`.

<details>
<summary>Build a universal macOS plugin</summary>

Use these commands from the repository root in place of the two CMake commands.
Verify that both architectures are present.

```sh
cmake -S . -B build-mac -DCMAKE_BUILD_TYPE=Release '-DCMAKE_OSX_ARCHITECTURES=x86_64;arm64'
cmake --build build-mac --config Release --parallel 3
lipo build-mac/mac/Release/px4xplane/64/mac.xpl -verify_arch x86_64 arm64
```

</details>

## Installation

Find the output folder relative to the repository root.

| System | CMake Release folder | Plugin inside `64` |
| --- | --- | --- |
| Windows | `build/win/Release/px4xplane` | `win.xpl` |
| Linux | `build/lin/Release/px4xplane` | `lin.xpl` |
| macOS | `build/mac/Release/px4xplane` | `mac.xpl` |

For the universal build above, use `build-mac` in place of `build`.
Check that `config.ini` sits beside the plugin inside `64` and that
`px4_airframes` sits alongside `64`.

Follow step 3 of the [Quick Start](../README.md#quick-start) using the
complete output folder in place of the download. Open X-Plane and look for
**Plugins → PX4 X-Plane**.

## Troubleshooting

| Problem | Check |
| --- | --- |
| Headers missing | In the repository root run `git submodule update --init --recursive`. This fetches Eigen, MAVLink, SimpleINI and XYZgeomag. The X-Plane SDK is included in `lib/SDK`. |
| Compiler or OpenGL missing | Check the [tools for your platform](#prerequisites). After switching generators or compilers, use a fresh build directory in both CMake commands. |
| Plugin missing in X-Plane | Check the [folder layout](#installation) for the correct operating system. Search for `px4xplane` in `Log.txt` in the X-Plane folder. |
| Plugin loads but PX4 cannot connect | See [network and platform notes](index.md#network-and-platform-notes) and [connection troubleshooting](index.md#troubleshooting). |

## Development

For offline tests, airframe references and release checks, use the
[Developer Guide](DEVELOPER.md#local-checks). A successful build only checks
compilation and packaging. Use the [airframe test cards](index.md#flight-test-cards)
for simulator checks.

<details>
<summary>Debug builds and the Visual Studio solution</summary>

For a separate CMake debug build run the following from the repository root.

```sh
cmake -S . -B build-debug -DCMAKE_BUILD_TYPE=Debug
cmake --build build-debug --config Debug
```

To use the checked-in Windows solution, open `px4-xplane.sln`, choose
**Release** or **Debug** and **x64**, then **Build → Build Solution**.
The solution places `win.xpl` and `config.ini` in
`build/windows/release/plugins/px4xplane/64/` or the matching `debug` folder.
For debugging, use **Debug → Attach to Process** with X-Plane running.

</details>

<details>
<summary>Native Makefiles on Linux and macOS</summary>

In the repository root use `make -f Makefile.linux` or `make -f Makefile.macos`.
Append `BUILD_TYPE=Debug` for a debug build or `info` to display the build settings.
Outputs are under `build/linux/release` or `build/macos/release` respectively.
These Makefiles stage configuration and reference files differently. Use
[CMake](#quick-start) for the release package layout.

</details>

<details>
<summary>Adding source files</summary>

Keep headers in `include/` and implementations in `src/`. Register new source
files in `CMakeLists.txt`, the Visual Studio project and both native Makefiles.
Check the [CI build matrix](DEVELOPER.md#ci-and-packaging) before merging.

</details>
