# Candidate `buffer.c` — driver configuration rewritten before every motor start

> **Status: candidate, NOT the firmware of this repository.** `src/buffer.c` is
> unchanged. The file in this folder was written on 2026-11-20 by adapting a fix
> that runs in another firmware. **It has been run in an off-board simulation and
> compiled, but never flashed on a board.** Read "What is tested and what is not"
> before using it.

## The problem it fixes

The motor driver (TMC2225) is powered from the 24 V input, while the MCU stays
alive on USB. If the 24 V goes away and comes back while USB stays connected, the
driver restarts with its power-on settings, and the MCU, which never restarted,
does not know it.

The firmware of this repository writes the driver configuration only once after
boot. So from then on the motor runs with the wrong microstepping and a higher
current: it turns slowly, has no torque, and the 24 V supply can go into current
limit. Connecting USB before the 24 V at power-up gives the same result.

**Workaround with the current firmware:** after any interruption of the 24 V, do a
`FIRMWARE_RESTART` before moving filament; at power-up, have the 24 V present
before USB, or together with it.

## Why this fix exists

This did not start as a theory. The supply throttling itself is something I had
noticed on my own printer for a long time: after a power interruption, the 24 V
supply of the buffers went into current limit and the motors crawled. I had worked
out that a firmware restart was enough to get out of it, and I lived with that.

Then one day I forgot that detail, and lost a lot of time looking for the cause
everywhere else. The fix was written after that: the firmware should not depend
on someone remembering to restart it.

## What changes

- Before every motor start, the complete driver configuration is written again
  (CHOPCONF, IHOLD_IRUN, PWMCONF, GCONF), and the driver is enabled only after
  that. This covers the three ways the motor can start in this firmware: the
  automatic feed, the buttons, and the mainboard signal inputs.
- Those writes are spread over the firmware task, one write per turn, at least
  2 ms apart. No turn holds the main loop (and therefore USB) for more than one
  UART frame, 8.3 ms. The current firmware can hold it for 25 to 29 ms on a
  reversal or a button start, which is at the 25 ms after which the Klipper host
  starts retransmitting.
- A stop stays immediate and cancels a start in progress.

The host side does not change: the command/response dictionary of this build is
identical to the one of the current firmware, and the `printer.cfg` of Step 7 is
used as is.

Two behaviour differences to know:

- the motor starts about 50 ms after the request (about 19 ms today), 60 ms on a
  reversal — figures calculated from the UART timing, not measured;
- a request that disappears before the start sequence is finished produces no
  movement at all. This can only concern a mainboard signal pulse shorter than
  about 50 ms; a button already needs a 0.5 s hold.

## What is tested and what is not

- **Where the code comes from.** The same idea, in its Canonical form, has been
  running since October 2026 on three LLL Plus boards, inside a different version
  of the firmware made for a splitter project tied to the LLL: it changes
  filament automatically, a bit like an AMS. That project is not published. The
  problem has not come back there.
- **This file is an adaptation of it, not that code.** This firmware is simpler
  and drives the motor from three places, so the fix was rewritten for it. **It
  has not run on any board, in any version.**
- **Off-board simulation** ([`sim/`](sim/)). `buffer.c` is compiled unchanged
  against stub Klipper headers, with a fake clock and fake pins; the bench
  decodes the UART frames sent to the driver, recomputes their CRC and logs every
  change of the enable pin. It was first run on the current `src/buffer.c`, where
  it finds the known sequences, then on the candidate: forward start, back start,
  reversal while running, stop, request withdrawn during the start sequence (no
  movement, driver never enabled), arm between two sensors during the start
  sequence, button hold, mainboard signal, pause after a manual retract, filament
  runout. All checks pass. This verifies the logic and the order of the writes,
  not the electronics.
- **Build.** Compiles without warnings with Klipper `v0.13.0-700` (commit
  `d6ea62542`) and the configuration of Step 5 (STM32F072, 8 KiB bootloader, 8 MHz
  crystal, USB on PA11/PA12).
- **Not done:** flashing it, and the test that matters — with USB connected, cut
  the 24 V, restore it, start a feed without any restart, and check that the speed
  is normal and the supply stays out of current limit.

## Files

| File | |
|---|---|
| [`buffer.c`](buffer.c) | candidate source (takes the place of `src/buffer.c`) |
| [`klipper_tmc_rewrite_candidate.bin`](klipper_tmc_rewrite_candidate.bin) | prebuilt, 45 732 bytes, Klipper `v0.13.0-700` (commit `d6ea62542`), 8 KiB bootloader offset |
| [`sim/`](sim/) | the off-board simulation bench (`sim.c` + stub headers; comments in French) |

SHA-256 of the binary:
`6caebe9e1456870e28e2c27961940ab75e91652abfeba760521bb8930ef8a343`

Running the simulation yourself (any Linux with `gcc`):

```bash
cd experimental/tmc-rewrite/sim
gcc -O1 -Istubs -o sim_new  sim.c ../buffer.c          && ./sim_new nouveau
gcc -O1 -Istubs -o sim_orig sim.c ../../../src/buffer.c && ./sim_orig original
```

## Trying it

Build it (Steps 4 and 5 of the main README, with this folder's `buffer.c`) or take
the prebuilt binary, then flash over USB as in Step 6. To go back, rebuild and
flash `src/buffer.c` the same way.

Flashing firmware is at your own risk: see "Status / disclaimer" in the main
README.
