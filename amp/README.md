# Lead Stack

Original high-gain guitar amp for macOS, with a standalone app, an AUv3 effect, and a cabinet IR loader.

This is an original circuit-style model inspired by 1990s American 120 W lead amps. It is not a Peavey product and is not affiliated with Peavey Electronics.

The piano engine in the rest of this repository is unchanged.

## What you get

- Cascaded asymmetric preamp stages, rhythm (3) and lead (6)
- Passive bass / mid / treble tone stack
- Power-amp presence, resonance, and sag
- Noise gate
- Cabinet IR convolution, with three factory cabinets and WAV IR loading
- IR low-cut and high-cut
- Built-in demo riff so the amp can be heard without an interface

## Build

Xcode 27.2 on macOS. From `amp/macos`:

```bash
xcodegen generate
xcodebuild -project LeadStack.xcodeproj -scheme LeadStack -configuration Release -destination 'platform=macOS' build
```

The app is `LeadStack.app`. The Audio Unit is embedded as `LeadStackAUv3.appex` (`aufx` / `LdSt` / `Lstk`). Launch the app once so macOS registers the AU, then:

```bash
auval -v aufx LdSt Lstk
```

Offline DSP checks:

```bash
make -C amp test
```

## Play

Open Lead Stack, press **Play Demo Riff**, and switch Rhythm / Lead. Load a mono or stereo WAV cabinet IR with **Load IR…**, or pick Tight 4x12, Vintage 4x12, or Open 1x12.

In a DAW, insert **Lead Stack: High-Gain Amp** on a guitar track. Factory presets: Lead Tight, Lead Scooped, Rhythm Crunch.
