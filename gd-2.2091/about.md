# Song Sync

In Geometry Dash, the song doesn't start at quite the same moment each time you respawn. It can come in several milliseconds early or late, so a click that lines up with the music on one attempt can be slightly off on the next.

Song Sync starts the song at the same moment every attempt, so you can time your clicks to the music. There's nothing to set up.

It only changes when the song starts. Physics, inputs and the level stay the same.

## Good to know

- The sync takes about 25 seconds to settle after you open the game.
- If you pause in the middle of an attempt, the song can be slightly off until you respawn.
- Song triggers are scheduled on FMOD's DSP clock. If a non-prepped song trigger takes longer than ~18 ms to load from disk, the mod skips further into the track to stay on beat (falling back to vanilla if loading stalls past 2 s).
- It doesn't remove delay from Bluetooth headphones or speakers.
- If you play for a list or leaderboard, check its rules on mods first.

## Test results

In a recording of 383 attempts on one level in GD 2.2081, the song's usual shift between attempts went from 5.8 ms without the mod to 0.1 ms with it.

This version is for GD 2.2091. It has been play-tested there, with compare-build measurements showing 0 samples of target error on synced respawns and song triggers.
