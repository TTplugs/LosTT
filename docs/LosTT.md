# LosTT · R1 for S2400

Blend twelve tape profiles and control the stereo spread of speed fluctuations.

[Build and installation](../README.md) · [Measurements R1](LosTT-resultados.txt)

## Listening test

1. Feed the same mono signal to both inputs. Zero Noise, Fail, Dry, Wow and Flut. Sweep Model from 0 to 11, including intermediate positions. Raise Sat in steps and compare at matched levels. Digital keeps part of the signal unquantised.
2. Hold a note on profile 7. Set AuxMod to 0, Onset to 0.20 and Dry to 0. Hold AuxOn for over half a second and release. Pitch should fall to silence, then quickly return to live audio. Enabling Dry keeps the dry signal audible. Onset sets braking time from 12 to 1612 ms. The return fade takes 12 ms.
3. On profile 6, raise Wow, Flut and Fail. Compare Spread at zero and maximum in stereo and summed to mono. With Noise off and Spread at zero, identical mono inputs should give identical outputs. Test DropBy and SnagBy separately.
4. Compare Dry at 1 and 2 with both DryTyp settings. Dry and processed paths share about 7.1 ms of nominal delay (341 samples at 48 kHz or 314 at 44.1 kHz). Allow for this when mixing in parallel with another track. Modulation adds further variation.

## Panel

| Page | A | B | C | D |
|---|---|---|---|---|
| 1 | Model | Wow | Flut | Sat |
| 2 | Fail | Vol | Dry | Noise |
| 3 | AuxMod | AuxOn | Onset | Spread |
| 4 | DryTyp | DropBy | SnagBy | HumBy |
| 5 | Hiss | Mech | MechTy | Pop |
| 6 | InMode | — | — | — |

## Design and verification

R1 retains the original profiles. It interpolates positive frequencies and gains logarithmically, applies saturation after playback, links compression and uses independent DryTyp filters. Wow and Flut share the transport. Spread interacts with Fail. Random events run on a 48 kHz reference clock independent of noise. The stereo buffer uses 648,952 bytes at 48 kHz, allocated at instantiation.

Two Linux ARM64 builds were identical. QEMU checks at 44.1 and 48 kHz covered all 21 controls, finite output, mono input and 23 Model positions. In-place processing matched separate buffers at 48 kHz. A 1 kHz tone produced 40, 38, 21, 4 and 40 rising zero crossings in 40 ms windows before, during and after Stop. Peak level was zero at a full stop. An instrumented build logged 165 events per rate over two seconds with the same seed and no clamped reads. Both allocation failures and recovery were checked.

In the [measurement log](LosTT-resultados.txt), PROFILE lists sample rate, Model, RMS gain in dB at 100 Hz, 1 kHz and 8 kHz at amplitude 0.005, then the residual as a percentage of the fundamental at 1 kHz and amplitude 0.6. This includes digital reduction. EVENT and MEMTEST come from separate instrumented checks.

These profiles are creative approximations awaiting calibration against pedal recordings. Sound, panel layout and CPU use still need checking on the S2400.

Base revision [LosTT original](https://github.com/TTplugs/LosTT/tree/63067e37005fe8125482e927d78ffb4d30e0703d).
