# Jerk-limited motion and SD card jobs for the Flexi-HAL A7

grblHAL firmware for Expatria's Flexi-HAL A7 (STM32F446) with a uFlexiNET module, with a different motion planner:

- **Jerk-limited motion.** Every move, G-code or not, is planned by *motioncore*: acceleration ramps up and down
  instead of switching on and off.
- **Jobs run from the SD card.** The PC sends a job ahead as ready-planned moves ("the spool") and the board runs it
  from the card, so a slow or lost connection doesn't stop the cut straight away.
- **Pause, inspect and resume** within such a job: lift, jog, change the tool, go back and carry on.
- **Networking on the W5500's own TCP/IP** instead of lwIP, which frees about 30 KB of RAM.

A normal G-code sender works as before. Jobs from the SD card need a sender that writes them.

> **This firmware has not run on a real machine yet.** It has been tested on a bare board and in a simulator only, by
> builds with the board's control inputs left out, as nothing was wired to them. The builds here have them in. On the
> bare board they start, and with nothing wired the input marked E-stop puts them in `Alarm` and nothing moves.

The ready-made firmware files are on the [Releases](https://github.com/bisonactual/flexihal-motion/releases) page, marked
as pre-releases for that reason.

## What you need

- A Flexi-HAL A7 with a uFlexiNET module and an SD card in it (FAT32 or exFAT). The firmware makes one file on the
  card, `SPOOL.BIN`, 256 MB unless `$789` says otherwise.

## Putting it on the board

Send `$UF2`: the board restarts as a USB drive. Copy the `.uf2` file for your machine onto it, and it restarts with the new
firmware.

## Building

With [PlatformIO](https://platformio.org/). Some of grblHAL's plugins are submodules, so clone with them (GitHub's own
ZIP doesn't have them; the `full-source` ZIP on the Releases page does):

```
git clone --recurse-submodules https://github.com/bisonactual/flexihal-motion.git
cd flexihal-motion
pio run -e f446re_flexi_cnc_printnc_eth_sd_motion
```

| Build | Axes |
|---|---|
| `f446re_flexi_cnc_printnc_eth_sd_motion` | X, Y on two motors with auto-squaring (the second on M3), Z |
| `f446re_flexi_cnc_printnc_eth_sd_4x_motion` | X, Y on two motors with auto-squaring (**the second on M4**), Z, **A on M3** |
| `f446re_flexi_cnc_5axis_eth_sd_motion` | X, Y, Z, A on M3, B on M4 |

The firmware is the `FLEXI_HAL_..._MOTION_....uf2` that appears in this folder. Expatria's own builds are still in `platformio.ini`.

Write your settings down first (`$$`): changing firmware can put them back to their defaults.

### The input marked "E-stop"

It is not an emergency stop: a real one cuts the power in hardware. This input tells the firmware that it happened. The
board halts when its 24 V is gone, so an E-stop that cuts the 24 V needs no extra wire. That relies on `$14` (invert
control inputs) being at its default, 78.

## Commands and settings

The commands are described at the top of these files in [`spool_motioncore`](spool_motioncore):

| Command | What for | Described in |
|---|---|---|
| `$MCS` | jobs on the SD card: send, run, pause, resume | `mc_spool.c`; the format is in `spool_fmt.h` and `mc_axcurve.h` |
| `$MC` | the planner's state | `mc_adapter.c` |
| `$MCP` | a copy of the PC's machine profile | `mc_profile.c` |
| `$FLIGHT` | the job record | [Flight-Recorder](https://github.com/bisonactual/Flight-Recorder) |

| Setting | |
|---|---|
| `$778`, `$799` | lift, and seconds to wait, when the job's moves stop coming |
| `$779` | four or five axes: 1 if the tool always points along Z (no tilting head). Off by default: a pause then doesn't lift |
| `$780`-`$783` | the lift at a pause, and the way back |
| `$784`-`$787` | the spindle's warm-up before a resume |
| `$788` | tool changes are automatic |
| `$789` | size of the file on the SD card, MB |
| `$797`, `$798` | the probe's tool number; lift at M0 and M1 |

Spindle-synchronised moves (G33, G76, G95) are refused with an error.

For a developer: `-D MC_TRACE_ENABLE=1` records the motion, every millisecond, to the SD card (6 KB of RAM).
`mc_bench_a7.c` is a fault recorder for a bare board on a desk. Both are off.

## Where the code comes from, and what was changed

This is a fork of [Expatria Technologies' firmware](https://github.com/Expatria-Technologies/STM32F4xx), taken at commit
`a1c9bf4` (12 December 2026) of their branch `F446_Flexi_HAL`. [SOURCES.md](SOURCES.md) lists what was added and changed.

## Licence

This firmware is free software under the GNU GPL, version 3 or later ([COPYING](COPYING)). It is based on
[grblHAL](https://github.com/grblHAL), © Terje Io and contributors, and on
[Expatria Technologies' version of it](https://github.com/Expatria-Technologies/STM32F4xx) for this board. The motion
library and spool code written by us are © 2026 bisonactual. We also use that code in our own products under separate
terms.
