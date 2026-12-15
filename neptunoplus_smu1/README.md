# SNES MSU-1 for MiST

| Board | Quartus project |
| --- | --- |
| MiST original, Cyclone III EP3C25 | `SNES_MiST_smu1.qpf` |
| NeptunoPlus, Cyclone IV GX EP4CGX150 | `SNES_neptunoplus_smu1.qpf` |

Compile the project for your board with the matching Quartus device support
and the `mist/mist-modules` submodule initialized. The MiST original project
inherits the Quartus II 13.1 settings from `mist/SNES_MiST.qsf`. The two
projects produce board-specific RBF files.

Use the matching `cd_consoles-msu1` ARM firmware. Put the patched ROM, a
same-name `.msu` file and any numbered PCM tracks in the same directory.
For example, `Game.sfc`, `Game.msu` and `Game-1.pcm`. An empty `.msu`
is sufficient for music-only packs. Load the ROM through the normal SNES menu.

NeptunoPlus buffers 32 KiB of video and 32 KiB of PCM. MiST original uses
16 KiB for video and 8 KiB for PCM. The ARM prioritizes pending seeks in the
data file. During playback it refills audio before the next video burst.

With the recovery protocol enabled, aligned SD reads use the direct SS4
path and are checked by the FPGA before they become visible to the game.
The ARM retries failed reads at the same offset and can lower the SD clock
for MSU-1 reads. USB storage and partial sectors use SS2. If the game gets
a burst ahead of the buffer, the core asks the ARM to skip to the game's
current sector.

With a video pack active, the SNES menu shows `MSU late` (buffer underruns),
`C` (CRC failures) and `E` (other read errors). `slow` means subsequent
MSU-1 SD reads use a lower clock. These counters reset with a new pack;
the FPGA underrun count also resets with the core.
