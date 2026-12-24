# Easy Roundabouts

Build roundabouts in **Workers & Resources: Soviet Republic** with a live preview and adjustable radius.

**Current version:** 0.6.1 · **Supported game:** 1.2.0.9, Windows x64.

[Steam Workshop](https://steamcommunity.com/sharedfiles/filedetails/?id=3844163159) · [Report a bug](https://github.com/Globium/easy-roundabouts/issues/new/choose)

## Downloads

| Mod version | Game version | Release | ZIP |
| --- | --- | --- | --- |
| **Current stable release** | **1.2.0.9** | [Release notes](https://github.com/Globium/easy-roundabouts/releases/latest) | [Installation ZIP under Assets](https://github.com/Globium/easy-roundabouts/releases/latest) |
| 0.5.7 (legacy) | 1.1.1.13 | [Release notes](https://github.com/Globium/easy-roundabouts/releases/tag/v0.5.7) | [Download](https://github.com/Globium/easy-roundabouts/releases/download/v0.5.7/EasyRoundabouts-0.5.7-game-1.1.1.13.zip) |

Choose the ZIP matching your game version and keep your existing INI when replacing the DLL. Stable versions are published as tagged releases with installation files and a supported game version.

## Changes in 0.6.1

Fixed the ring preview sometimes being drawn into terrain or other offscreen textures, which could create gravel deposit stripes after failed placement on slopes. Preview lines and diameter labels are now drawn only to the screen backbuffer. Existing terrain changes are not automatically repaired.

## Features

- Ground-level road rings, including narrow one-way roads, trolleybus roads and tram tracks.
- Ground-level railway and pedestrian rings.
- Mouse-wheel radius adjustment, with separate sizes for roads, railways and footpaths.
- A preview with a camera-facing diameter label, measured in terrain grid cells.
- Configurable activation keys.

Bridges, tunnels and metro are not supported. External connections and railway signals are placed with the game's tools.

## Installation

1. Install [Tesmio Loader](https://steamcommunity.com/sharedfiles/filedetails/?id=3773169177) and subscribe to Easy Roundabouts.
2. Open the loader, enable plugin loading and Easy Roundabouts in **Plugins**, then launch the game.
3. If the mod is not listed, copy `EasyRoundabouts.dll` and `EasyRoundabouts.ini` from the Workshop item's `plugins` folder into your loader's `plugins` folder.

You can also use the files in this repository's [plugins](plugins) folder. Keep your existing INI when updating. Remove the old `RoundaboutArc.dll` if you have it, and enable only one copy of Easy Roundabouts.

The DLL supports the game build listed above and rejects an unsupported executable. Republic Mod Loader was tested with an earlier release; compatibility with the current release has not been separately verified.

## Controls

1. Select a supported road, railway or footpath tool.
2. **Hold Alt+R** and point at the centre of the ring.
3. Turn the mouse wheel to change its radius.
4. Click the left mouse button to place it.

Release the combination to return to normal construction. Esc or right-click cancels the current ring interaction.

The preview shows the centre-line diameter in grid cells. Each wheel step changes the radius by one fifth of a terrain cell, so the diameter changes by 0.4 cells. The centre is positioned by the cursor.

## Key configuration

Edit `EasyRoundabouts.ini` beside the loaded DLL, then restart the game:

```ini
[controls]
activation = CTRL+R
```

The default is `ALT+R`. Examples: `CTRL+SHIFT+F6`, `CTRL+ALT`, `F6`. Supported modifiers: ALT, CTRL/CONTROL, SHIFT. Supported keys: A–Z, 0–9, F1–F24 and SPACE. `NONE` disables the ring tool. An invalid setting falls back to Alt+R and is reported in the log.

Hold the configured combination while adjusting the radius and placing the ring. Choose a combination that is free in your game and other plugins; the mod does not suppress every possible conflicting command.

## Bug reports

Use [Issues](https://github.com/Globium/easy-roundabouts/issues/new/choose). Include:

- What happened, what you expected, and steps to reproduce it.
- `tesmioloader.log` from a session where the problem occurred. It is normally beside `tesmioloader.dll` and records game, loader and plugin versions.
- A screenshot or short video for visual problems.
- Your INI and its full location if the issue involves controls or configuration. Check the path for a personal Windows username before posting.

Drag files into the issue description or a comment. If an extension is rejected, put the file in a ZIP. For crashes, attach a dump or save only if requested; use an external link if the file exceeds GitHub's upload limit.

## Building and tests

Requires Zig 0.15.2 on Windows x64.

```bat
build.cmd "C:\tools\zig\zig.exe"
```

This builds `build/EasyRoundabouts.dll` and runs the geometry and interaction smoke tests. To also check native addresses, imports and hook initialisation against an installed game:

```bat
build.cmd "C:\tools\zig\zig.exe" "C:\Games\SovietRepublic"
```

The native check uses a private image of the executable. It does not launch the game or modify its files. In-game testing is still needed for changes to native integration.

`src/` contains the plugin source; `tests/` contains the checks. The `plugins/` folder holds the published DLL and default configuration; the build script does not replace those files automatically.

## License

See [LICENSE](LICENSE).
