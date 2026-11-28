# Birdbox

A toilet bird that plays a sound when someone walks in. It uses a light sensor
(LDR), an ATtiny85 and a DFPlayer Mini with an SD card full of bird sounds. It
runs on batteries, so it sleeps almost all the time and wakes up once a second
to check the light.

It's one of those little birds that chirp when you walk into the loo. The
original already played bird sounds, but I wanted to pick the sounds myself and
have some fun with it, so I gave it new electronics and my own sound files.
Mostly it sings. Once in a while a bird gets shot down.

The firmware started as `morsetest.ino` and slowly turned into a bird.

## Photos and video

[![Waving at the breadboard prototype](media/prototype-demo-poster.jpg)](media/prototype-demo.mp4)

*First breadboard prototype on the table. It still played short test clips
here, so I could hear each wave it picked up. Click for the video (with sound).*

| Testing in its "natural habitat" | Inside the bird |
| --- | --- |
| ![Breadboard prototype on the toilet shelf next to the bird](media/prototype-on-the-shelf.jpg) | ![The open bird with the electronics inside](media/inside-the-bird.jpg) |

## How it works

The watchdog wakes the ATtiny85 from deep sleep every second. It reads the light
level (median of three ADC reads) and compares it to a baseline.

- The baseline slowly follows the ambient light, so sunrise, sunset and clouds
  don't trigger it.
- A reading that differs from the baseline by more than
  `MIN_DELTA + baseline / 32` counts as motion. This works for shadows and
  for reflections, in the dark and in daylight.
- On motion, a MOSFET switches on the DFPlayer, it plays a random track (never
  the same one twice in a row), and the power is cut again.
- After a trigger the box stays quiet for at least 60 s, counted from the start
  of the track (`MIN_QUIET_MS`). Walking in and switching on the light gives
  only one sound.
- At power-on it plays one track right away as a self-test for the battery,
  SD card and speaker.

The header of [vogelbox/vogelbox.ino](vogelbox/vogelbox.ino) has the full
design notes and explains each constant.

## Problems I ran into

For a while the bird stayed silent. The ATtiny85 runs at only 1 MHz, and at
that speed the serial signal to the DFPlayer was just slightly off, so the
player ignored everything. The fix was rewriting that part in assembly, so the
timing is exact.

Once it played, the speaker popped every time the power was cut. It took some
trial and error to find a shutdown order that keeps it quiet.

Sometimes the SD card was slow to start a track and the box gave up too early.
Waiting a bit longer fixed that.

And some movement it can't see. A hand wave in bright daylight barely changes
the light, so the bird doesn't notice it.

## Hardware

| ATtiny85 pin | Connected to                                |
| ------------ | ------------------------------------------- |
| 0            | unused (driven low)                         |
| 1 (PB1)      | DFPlayer RX (9600 baud, TX only)            |
| 2            | DFPlayer BUSY (LOW while playing)           |
| A3           | LDR voltage divider                         |
| 4            | MOSFET gate that switches DFPlayer power    |

The DFPlayer's TX line is not connected, so the firmware has its own TX-only
bit-banged UART instead of `SoftwareSerial`.

## SD card

Put the sounds in folder `01` on the SD card, named `001.mp3` to `010.mp3`. For
a different number of files, change `DF_NUM_TRACKS`.

## Building

Open `vogelbox/vogelbox.ino` in the Arduino IDE with an ATtiny85 core, set the
clock to 1 MHz internal and flash it with an ISP programmer. The UART timing is
derived from `F_CPU`, and the build fails if the clock doesn't fit 9600 baud.

## Repository layout

- `vogelbox/`: the firmware that runs in the bird.
- `prototype/`: the earlier prototype sketch (CUSUM detection,
  `SoftwareSerial`).
- `debugger/debugger/`: a sketch that streams light readings as CSV over serial
  at 20 Hz, with a button to mark real movement.
- `sensordata/`: five recordings made with the debugger: walking in with the
  light on, walking in and switching it on, walking in in the dark, moving
  around with the light on, and waving a hand in daylight.
- `debugger/analyze.py`: replays the recordings at the 1 s production rate and
  shows which detection approach catches the real movements and how many false
  triggers it gives. Run it from `debugger/`:

  ```bash
  cd debugger && python3 analyze.py
  ```
