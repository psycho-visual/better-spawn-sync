# Song Sync

In Geometry Dash, the song doesn't start at quite the same moment each time you respawn. It can come in several milliseconds early or late, so a click that lines up with the music on one attempt can be slightly off on the next.

Song Sync starts the song at the same moment every attempt, so you can time your clicks to the music. There's nothing to set up.

It only changes song timing (on respawn, song triggers, and unpause). Physics, inputs and the level stay the same.

## Good to know

- The sync takes about 25 seconds to settle after you open the game.
- Song triggers and mid-attempt pause/resume are scheduled on FMOD's DSP clock. If a non-prepped song trigger takes longer than ~18 ms to load from disk, the mod skips further into the track to stay on beat (falling back to vanilla if loading stalls past 2 s).
- It doesn't remove delay from Bluetooth headphones or speakers.
- If you play for a list or leaderboard, check its rules on mods first.

## Test results

In a recording of 383 attempts on one level in GD 2.2081, the song's usual shift between attempts went from 5.8 ms without the mod to 0.1 ms with it.

This version is for GD 2.2091. Respawn sync was play-tested there; song trigger, pause/resume, and GD 2.2091 timing have not been measured in-game yet.
