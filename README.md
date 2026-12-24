# Better Spawn Sync

A (vibecoded) quality-of-life mod for Geometry Dash designed to make music sync more consistent across attempts.

In vanilla, the song starts playing at the next available FMOD chunk after you respawn. Since the chunk cycle operates independently from the respawn clock, this alone can make the song offset vary by nearly 12ms from attempt to attempt. This mod forces the song to start playing at a constant time (34ms) after you respawn, using that 34ms as a lookahead period so that the song can start playing mid-chunk if needed. It also skips the song ahead to match, so you don't need to offset anything manually.

the following is written by opus 5.6 vvv

## Install

Windows only. You need [Geode](https://geode-sdk.org). The mod shows up in the game as **Song Sync**.

1. Download the file for your version of the game:
   - [Geometry Dash 2.2091](downloads/gd-2.2091/psycho-visual.song-sync.geode)
   - [Geometry Dash 2.2081](downloads/gd-2.2081/psycho-visual.song-sync.geode)
2. Close the game and put the file in the `geode\mods` folder inside your Geometry Dash folder.
3. Open the game. There's nothing to set up.

## Good to know

- It only changes song timing (on respawn, song triggers, and unpause). Physics and inputs stay the same.
- **Song triggers:** both `Prep` + `Load Prep` and non-prepped song triggers are scheduled on FMOD's DSP clock. If a non-prepped trigger's audio file takes longer than ~18 ms to open from disk, the mod skips further into the track to stay on beat (if loading stalls past 2 s, the trigger falls back to vanilla start).
- **Pausing mid-attempt:** unpausing re-seeks and schedules active music channels on FMOD's DSP clock using the same ~34 ms lookahead as respawning.
- The sync takes about 25 seconds to settle after you open the game.
- It doesn't remove delay from Bluetooth headphones or speakers.
- If you play for a list or leaderboard, check its rules on mods first.
- Live timing measurements exist only for GD 2.2081 single-song respawns; GD 2.2091, song triggers, and pause/resume timing have not been measured in-game yet.

## Build

You need the [Geode SDK](https://docs.geode-sdk.org) with `GEODE_SDK` set, CMake, Ninja and Clang.

```
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build
```

That builds the GD 2.2081 version with Geode 5.11.2. For GD 2.2091, run the same commands in the `gd-2.2091` folder with Geode 6.1.0.

`-DSONGSYNC_COMPARE=ON` makes a test version that syncs every other attempt and logs the timing of each one.
