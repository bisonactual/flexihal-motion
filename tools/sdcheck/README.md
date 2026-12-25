# SD Card Check

Tells you whether the SD card in your board is good enough for jobs that run from it. For a Flexi-HAL A7 with the
[flexihal-motion](https://github.com/bisonactual/flexihal-motion) firmware. Windows and Linux.

1. Put the card in the board, connect the board by USB and close your sender.
2. Start `sdcheck`, pick the board and press **Test the card**.
3. After two minutes it says **Good**, **Borderline** or **Bad**.

Nothing on the machine moves. The last job sent to the board is wiped; your own files on the card aren't touched.

## What it tests

A card stops now and then to tidy itself up. The board rides out a short stop; a long one can slow a job down. So the
tool sends the board data as fast as a real job, the board writes it to the card, and times every stop itself. Testing in the board
and not in a PC's card reader matters: the two talk to the card in different ways.

| Longest stop | Result |
|---|---|
| up to 100 ms | Good |
| up to 250 ms, or slow all the time | Borderline: very detailed jobs may slow down |
| longer, or any error | Bad |

A longer test finds rarer stops: 5 or 15 minutes for a card you want to be sure of.

## Linux

It needs GTK 3, which most desktops have. If it has no permission to use the port, add yourself to the port's group and log
out and in: `sudo usermod -aG dialout $USER` (`uucp` on Arch).

## Building

```
cmake -S . -B build
cmake --build build --config Release
```

Linux also needs GTK's development files (`libgtk-3-dev`). `sdcheck-cli [port] [seconds]` is the same test without a window, and
`sdcheck-test` checks the tool against a pretend board.
