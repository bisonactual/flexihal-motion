# Where this source comes from

A fork of [Expatria-Technologies/STM32F4xx](https://github.com/Expatria-Technologies/STM32F4xx), grblHAL for the Flexi-HAL
A7 (STM32F446), at commit `a1c9bf48b63b0c77d5f037b4cc5d37c6f0f9458f` (12 December 2026) of their branch `F446_Flexi_HAL`.

Expatria keep grblHAL's core and the plugins as git submodules. The five changed here are plain folders instead, put in
unmodified first (one commit) and changed after it; the rest are still submodules, at the commits Expatria record.

| Folder | Repository | Commit |
|---|---|---|
| `grbl` | https://github.com/Expatria-Technologies/core/ | `f652cdb42ff113a4ed4ca9938fa1db55a1291ba6` |
| `keypad` | https://github.com/Expatria-Technologies/Plugin_I2C_keypad | `199ca7e28ffb92eabea6493beeafcb67e49936db` |
| `sdcard` | https://github.com/grblHAL/Plugin_SD_card | `b56a2dab9721e92f585fdc8da76dd85f53e63684` |
| `rgb` | https://github.com/Expatria-Technologies/grblhal-rgb-plugin | `672ebd8beeed746b5c668be18b4e4c48b6c14883` |
| `flexihal_atc` | https://github.com/Expatria-Technologies/flexihal_atc.git | `031d59cac5db9c4acc179a5919a17698c3219326` |

`rgb` is the one that differs from what Expatria record: `e370cb801619fa1955ef7031bb8fe332fc561d7b` was never published, so
the newest published commit is used.

## Added here (2026, bisonactual)

| Folder or file | What it is |
|---|---|
| `spool_motioncore` | the motion planner, the jobs on the SD card and the networking |
| `flight_recorder` | [Flight-Recorder](https://github.com/bisonactual/Flight-Recorder), the job record |
| `flexi_hardfloat.py` | the processor's floating point unit switched on, for the motion builds |
| `platformio.ini` | the three motion builds, at the end |

## Changed here (December 2026, bisonactual)

Bug fixes, which every build gets:

- `rgb`: a duplicate function that stopped the build
- `keypad`, `flexihal_atc/flexihal_atc.c`: a crash when the plugins looked for the spindle before start-up was finished
- `Src/usb_serial.c`: a message written while another line waited for the USB port could overwrite it
- `grbl/report.c`: `$$` could crash when memory was short
- `grbl/stepper.c`: a crash when a cycle started with nothing to run
- `grbl/pin_bits_masks.h`: an input could be given another input's function
- `flexihal_atc/tooltable.c`: a tool length measured by a macro could be lost

For the motion builds (off in Expatria's own builds, except where noted):

- `grbl/stepper.c`, `stepper.h`, `planner.c`, `motion_control.c`, `state_machine.c`, `plugins_init.h`: another planner can
  feed the stepper
- `grbl/gcode.c`: a hook that sees each G code before it runs
- `grbl/modbus.h`, `modbus_rtu.c`, and part of `stepper.c`: what the job record needs
- `Src/driver.c`: the W5500's own TCP/IP in place of lwIP
- `Src/diskio.c`, `Src/w5x00_ll_driver.c`: the SD card and the network take turns on the bus they share
- `Src/sysmem.c`: memory kept free for the stack
- `Src/stm32f4xx_it.c`: the USB interrupt's time is measured
- `sdcard`: file commands are refused while a job runs; a failed close is reported (every build)
- `FatFs/ffconf.h`: two more FatFs functions (every build)
