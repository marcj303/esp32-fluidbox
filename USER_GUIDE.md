# FluidBox user guide

FluidBox turns the Waveshare ESP32-S3-Touch-AMOLED-2.06 into a small glass
box of liquid. Tilt the board and the liquid pours. Twist it and the liquid
swirls. Shake it and the liquid sprays.

## Buttons and gestures

Both buttons are on the right side of the case. Hold the board with the screen
facing you. BOOT is the upper button and PWR is the lower button. The USB-C
port between them powers the board and charges the battery.

```text
       .------------------------.
      |  .--------------------.  |
      |  |                    |  |
      |  |                    |  |==]  BOOT  press: next colors
      |  |                    |  |           hold 1.5 s: sand or liquid
      |  |                    |  |.
      |  |      o     .       |  ||    USB-C  power and charging
      |  |   .      o    .    |  ||
      |  |                    |  |'
      |  |   ~~~~~~~~~~~~~~   |  |
      |  |  oooooooooooooooo  |  |==]  PWR   press: restart the liquid
      |  |  oooooooooooooooo  |  |           hold 4 s: power off
      |  '--------------------'  |
       '------------------------'
```

| Action | Result |
| --- | --- |
| Press PWR (board off) | The board starts. |
| Press PWR | The liquid starts again as a calm pool. |
| Hold PWR for 4 seconds | The board switches off. This works even if the screen is frozen. |
| Press BOOT | The liquid splits into the next number of colors: 1, 2, 3, then 1 again. |
| Hold BOOT for 1.5 seconds | The liquid changes to sand, or the sand changes back to liquid. Sand starts as a pile. |
| Touch the screen | Your finger pushes the liquid away. Swipe to push it along. |
| Shake hard | The liquid gets new colors. The number of colors stays the same. |

## Screen off and power off

- After 1 minute with no movement, press, or touch, the screen turns off.
  This protects the screen, because a still image can burn into it.
- To turn the screen on again, pick up the board, press a button, or touch the
  screen. This first press only turns the screen on. The liquid continues
  from where it stopped.
- On battery, the board switches itself off after the screen has been off for
  5 minutes. Press PWR to start it again.
- On USB power, the board stays on and charges the battery.

## Change it yourself

The source code is at <https://github.com/marcj303/esp32-fluidbox>, on the
`206` branch.
