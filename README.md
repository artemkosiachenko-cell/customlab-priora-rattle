# Priora Rattle (CustomLab)

An MPC **effect**: your music as heard from **outside a closed Lada Priora**. Booming body in the low end, mids and highs swallowed by shut windows and doors, trim that rattles to the bass. Open the window (Window knob) and the sound opens up. Handy as a quick "car test" of a mix, or for intro / outro / drop effects.

| # | Parameter | Range | Default | What it does |
|---|---|---|---|---|
| 0 | Volume | -24..+8 dB | -4.2 dB | Master output (harmless on purpose: the MPC nudges parameter 0 on every load) |
| 1 | Rattle | 0..100 % | 78.4 % | Loose trim / panel rattle that follows the bass (dead-zone chatter + noise crackle) |
| 2 | Window | 0..100 % | 49.6 % | **0 = window shut** (24 dB low-pass ~450 Hz + mid scoop), **100 = fully open** (~14 kHz). The rattle is dulled by the glass too |
| 3 | Cabin | 0..100 % | 86 % | Bass boom of the body (peak ~70 Hz, up to +9 dB) and small-room reflections |
| 4 | Alarm KT | 0..12 dB | 0 dB | Level of a two-tone car-alarm chirp that fires on bass hits (0 = off) |
| 5 | Mix | 0..100 % | 100 % | Dry / wet |
| 6 | Car Frame | - | 0 | **Not a control.** A meter the plugin writes itself: it selects the picture of the car (window state x jump height). Not automatable, on no knob |

8 built-in programs (program 0 "Stock Priora" equals the defaults). **MPC Sample (Knob FX):** knobs = Rattle, Window, Cabin; SHIFT + knobs = Alarm KT, Mix, Volume. Short name "Priora".

## UI (MPC screen)
Hand-written skin in `skins/` (copied verbatim by the build; `ui.json` is only the source of the Q-Link layout): garage photo, a smaller car and a narrower inspection pit (the wheels stand either side of it) on the left; Soviet-style panel with six film-strip knobs on the right (two Q-Link columns: Rattle/Window/Cabin and Alarm KT/Mix/Volume).

* **The car hops on every hit of the input** (like a side-chain pump), **less the lower Mix is** (Mix 0 = it stays put). It only ever moves **up** from its resting position, so it can never touch or press the mechanic.
* **The window opens and closes** with the Window knob: the glass of the front and rear door slides down into the door and the interior shows (4 states). The mirror, pillars and quarter window stay.
* The front headlights and side repeater brighten while Alarm KT is active, using the same bass-gated alarm signal. Their pixels remain aligned to the original lamp artwork.
* The car is ONE film strip (`car_window_bounce.png`, 56 frames = 2 lamp states x 4 window states x 7 jump heights, 450x173 each; the car is drawn at 70 % of the first version) bound to parameter 6, because the MPC film-strip component follows exactly one parameter. The plugin computes the frame from Window x input level x Mix x Alarm KT.
* The mechanic (64-frame strip, bound to Rattle) is unchanged.
* The only Russian text is the graffiti in the garage background image.

## Status / honesty
* Built with MPC Plugin SDK 1.1 for ARM32 and ARM64. `tools/validate.py` passed with 0 errors and 0 warnings.
* `host_sim`: 19/19 checks passed at 32-frame blocks; 20/20 passed at 512-frame blocks with transport running. No NaN/Inf, clipping in the main render, denormals, or state-round-trip errors. Desktop CPU averaged about 0.25–0.31% per block; MPC load will be higher.
* The plugin notifies the VST host when the animation frame changes; the simulator saw these callbacks. Only the physical MPC can confirm whether that firmware redraws the film strip in real time.
* Memory: the skin's film strips decode to roughly 58 MB of pixels (car 17 MB, mechanic 18 MB, knobs 10 MB, background 3 MB).
* Images: the car is cut out of a third-party 3D-tuning render and the garage is a third-party photo. **Replace both with your own/licensed art before publishing.**
* Licence of the code: MIT. No third-party DSP.
