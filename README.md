# CarEngineSynthesizer

A granular car engine for FMOD, driven by **RPM Ratio** (rpm / redline) and **Load**. It is built from six recordings of one engine: an on-load sweep, an off-load sweep and an idle, each for the engine and for the exhaust. This is the same kind of material racing and open-world games record in motion.

It has three parts:

- **`cespack`** analyses the recordings offline and writes one engine pack (`.ces`).
- **`fmod_carengine.dll`** is an FMOD DSP generator plugin. It plays an engine pack.
- **`cesrender`** and **`cesfmod`** are offline renderers for listening tests and A/B checks.

## How it works

The analysis does three things:

1. It cuts quiet lead-ins and tails, then tracks the firing frequency of each sweep, starting at the first clear frame near the low-rpm end and following the pitch frame by frame. It tracks each sweep with several search widths and keeps the pair of tracks that meet at the top and bottom of the rev range. The track is median filtered and made monotone; a sweep that turns back (a gear change) is used up to that point.
2. It cuts the sweep into grains of one full engine cycle, that is, as many firing periods as the engine has cylinders. The grain marks come from integrating that curve.
3. It works out each grain's native firing frequency from its own length.

Engine and exhaust recordings of the same take share one grain grid, which is tracked on their mix, so the two layers stay locked to each other as they were recorded. The idle recording becomes a seamless loop, and its firing frequency is measured.

At run time the synthesiser works like this:

- **Grain playback.** Each grain is the consecutive source slice between two marks, stretched to the current firing period. It plays with 4-point interpolation, and neighbouring grains overlap only in a short raised-cosine crossfade, 25 % by default. Wider overlaps sound like an echo.
- **Grain choice.**
  - While the RPM moves along the recording, the recording plays in order.
  - Small drift is corrected by skipping one grain, and a large jump goes straight to the target.
  - While the RPM holds, the grains are shuffled: each one is drawn at random from the grains within at least 0.2 s, and at least six grains, of the target, among the five whose start best matches the grain just played, and never one of the last four. Each drawn grain is slid by up to half a firing period to line up with the grain it follows, so the crossfade joins like with like. Engine cycles at one speed are alike, so this sounds steady without the period of a loop. Beyond the nearest three grains either side, only grains recorded within 4 % of the wanted speed are used, so the shuffle does not mix timbres where the recording sweeps fast.
- **Load.** Load drives the crossfade between the off-load and on-load sweeps, with equal power over a narrow band, 0.08–0.25 by default. Above that band only the on-load sweep plays, and partial load sounds like a quieter on-load. Two sweeps at full level together comb-filter.
- **Idle.** Near idle, the idle loop takes over, pitched to the RPM.
  - A moving RPM is followed along the recording grain by grain in whichever direction it moves. A rising RPM runs against the off-load recording, so its grains are then played in reverse order, each one phase-aligned, instead of shuffled.
- **Level.** Every grain is level-normalised, by at most 6 dB either way, and the level rises with RPM. The limit keeps the quiet ends of a recording, which are mostly noise, from being raised into a hiss. An off-load sweep recorded much quieter than the on-load one is raised by at most 12 dB more than it.

**RPM Ratio** is the engine speed as a fraction of the car's redline (rpm / redline). Recordings rarely cover a car's whole rev range, so the plugin spreads the ratio over the recording instead: **Idle Ratio** (idle rpm / redline, 0.1 by default) plays the recording's idle, and 1 plays the top of the recording. The ratio stops at 1.05: just past the redline the top of the recording rises a little in pitch, and no further. The game sends rpm / redline, or an automation curve divides the game's RPM by the redline.

## Build (Windows, MSVC)

You need Visual Studio with the C++ tools and the FMOD Engine API, from the "FMOD Studio API Windows" installer.

```
build.bat
```

`FMOD_API` points at the API's `api` folder. It defaults to `C:\Program Files (x86)\FMOD SoundSystem\FMOD Studio API Windows\api`. The build writes to `build\`.

## Make an engine pack

Put the recordings in one folder with these names:

| File | Content |
|---|---|
| `ENGINE_ACCEL.wav` | Engine, on-load sweep from idle to the top |
| `ENGINE_DECEL.wav` | Engine, off-load sweep from the top down to idle |
| `ENGINE_IDLE.wav` | Engine, steady idle, a few seconds |
| `EXHAUST_ACCEL.wav` | Exhaust, same take as the engine (optional) |
| `EXHAUST_DECEL.wav` | Exhaust, same take as the engine (optional) |
| `EXHAUST_IDLE.wav` | Exhaust, same take as the engine (optional) |

Each sweep must be one pull through the rev range in one gear, and the two sweeps should cover about the same range; `cespack` warns when they do not meet. The pack's rev range is everything either sweep covers, and `cespack` prints how long each sweep lasts. The idle recordings are optional: without them idle is the lowest speed both sweeps reach, or the speed given with `idle=<rpm>` when the sweeps start below idle (in gear). Any sample rate works. The WAVs can be 16, 24 or 32-bit PCM or 32-bit float, mono or stereo; stereo is mixed down. Then run:

```
build\cespack.exe <folder> <cylinders> <out.ces> [name] [idle=<rpm>] [sweep=<low>:<high>]
```

Made or rendered sweeps that are linear in rpm over their whole length (for example loops of fixed-rpm recordings joined into one ramp) can be given as `sweep=<low>:<high>`: ACCEL runs low to high, DECEL high to low, and the grain grid follows that line instead of a pitch track. Use it when the pitch track fails, as it does on a cross-plane V8 whose sound repeats only once per 720-degree cycle and whose low end is too slow for the tracker. The quiet ends are then not cut.

## Use in FMOD Studio

1. Copy `build\fmod_carengine.dll` and `plugin\wimblesoft_carengine.plugin.js` into a Studio plug-ins folder. That is either the project's `Plugins` folder, or a folder set in *Preferences > Plug-ins*. Restart Studio.
2. In an event, add a plug-in instrument, **Wimblesoft CarEngine**, and drop the `.ces` file on **Engine Data**.
3. Automate **RPM Ratio** and **Load** from event parameters, and set **Idle Ratio** to the car's idle rpm / redline.

**Building banks.** In our tests the command-line `fmodstudiocl -build` refused every plug-in instrument, FMOD's own plug-ins included. Build banks that use this plugin from the Studio GUI.

## Use at run time (game, Unreal)

The game loads `fmod_carengine.dll` like any FMOD plugin. In the FMOD for Unreal integration:

1. Put the DLL in `Plugins/FMODStudio/Binaries/Win64`.
2. Add `fmod_carengine` to *Project Settings > FMOD Studio > Plugin Files*.

The plugin uses the bank's copy of the engine pack. Instances that use the same pack share one decoded copy.

## Parameters

| Name | Range | Default | Meaning |
|---|---|---|---|
| RPM Ratio | 0–1.05 | 0.1 | Engine speed / redline; 1 = top of the recording |
| Idle Ratio | 0–0.5 | 0.1 | RPM Ratio at idle (idle rpm / redline); plays the recording's idle |
| Load | 0–1 | 0 | 0 is closed throttle (off-load sweep), 1 is full load (on-load sweep) |
| Volume | −80–10 dB | 0 | Output level |
| Balance | −1–1 | 0 | −1 is engine only, +1 is exhaust only |
| Width | 0–1 | 0.2 | Engine panned left and exhaust right |
| Blend Start / Blend End | 0–1 | 0.08 / 0.25 | Load band of the off-load to on-load crossfade |
| Partial Level | 0–1 | 0.6 | On-load level at Blend End, relative to full load |
| Full Load At | 0.05–1 | 0.6 | Load where the on-load sweep reaches full level |
| Off-Load Level | −40–6 dB | −6 | Off-load sweep level |
| Load Smoothing | 0–2000 ms | 150 | Load follower time constant |
| RPM Smoothing | 0–1000 ms | 30 | RPM follower time constant |
| Crossfade | 0.05–0.5 | 0.25 | Grain crossfade, as a fraction of a grain |
| Loop Window | 1–16 | 2 | How many grains playback may drift before it skips or loops back; a held RPM shuffles grains from a larger pool |
| RPM Level Range | 0–30 dB | 10 | Level rise from idle to the top of the sweeps |
| Idle Fade Start / Width | ratio | 0.02 / 0.07 | Where above Idle Ratio the idle loop fades out, and over what range |
| Idle Level | −40–12 dB | 0 | Idle loop level |
| Pitch | ±1200 cents | 0 | Pitch offset |
| Grain Normalize | on/off | on | Level-normalise every grain |
| Engine Data | `.ces` | | Engine pack |
| Layer Lock | on/off | off | Engine and exhaust of one take (one grain grid) play the same grains, picked on the engine layer, so the two layers do not cancel each other. An engine event and an exhaust event (Balance -1 / +1) then stay locked only if they start on the same sample |
| Flow | on/off | off | While the RPM moves (at least 0.3 recording cycles per cycle played), play the recording in its own order: the next cycle while the RPM keeps within 0.75 cycles of it, a cycle again when the RPM moves slower than the recording, cycles skipped when faster; joins phase-aligned around the offset playing now. A held RPM shuffles as before. Off: the walker as before the switch (shuffle when the RPM moves slower than the recording, catch-up skips and jumps when faster) |

## Offline checks

Render the drive scenario in the car's own timing: idle, up at full load following the on-load recording's speed curve and length, 2 s at the top, down off-load following the off-load recording's, idle. `fixed` instead of `scenario` is a 24 s drive with the same timing for every pack; `hold` is 3 s each at idle and five held RPM Ratios, on-load then off-load:

```
build\cesrender.exe pack.ces out.wav scenario
```

Render the A/B check: the original on-load sweep, then the synthesiser driven by its pitch curve.

```
build\cesrender.exe pack.ces ab.wav ab
```

Compare the two halves with `tools\abfft.py`:

```
python tools\abfft.py ab.wav <original length in samples>
```

Render through FMOD with the plugin:

```
build\cesfmod.exe build\fmod_carengine.dll pack.ces out.wav
```

Any parameter can be set on the `cesrender` command line, for example `crossfade=0.3 loopWindow=8 blendEnd=0.4`. Use `solo=engine` or `solo=exhaust` to hear one layer.

On a 6-cylinder test set the A/B mean third-octave band difference is 0.57 dB. Rendering is about 80× real time per instance on one core while the RPM holds, and faster while it moves.

## License

MIT, see `LICENSE`. Recordings are not part of this repository.
