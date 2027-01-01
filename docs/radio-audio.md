# Experimental IQS audio decoder

This is an experimental **host-side** AM/FM demodulator for the ESP32-S3 IQS
stream. It uses the firmware's continuous IQ capture mode, tunes with the
existing `FREQ` + `FOFS` commands, demodulates the complex samples, and plays
mono audio through the computer's default audio device.

It is a software experiment, not a calibrated scanner. The ESP32-S3's RF input,
matching network, filters and antenna were designed around 2.4 GHz Wi-Fi. The
firmware can attempt LO tuning over a much wider range, but sensitivity and
frequency accuracy away from 2.4 GHz are not guaranteed. A signal may be
completely inaudible even when the frequency is accepted.

## Install on Windows

Close any serial monitor or other program using the T-Pager's COM port, then
run:

```powershell
py -m venv .venv
.venv\Scripts\Activate.ps1
py -m pip install -r tools/radio_audio_requirements.txt
py tools/radio_audio.py --port COMx --freq 146.520 --mode nfm
```

Replace `COMx` with the T-Pager's port. Plug headphones into the **computer**
for this first version; it currently plays decoded audio on the host, not the
T-Pager's ES8311 headphone jack.

## Modes

- `--mode nfm`: narrowband FM voice, a reasonable first try for analog VHF/UHF
  amateur voice channels and compatible analog dispatch channels.
- `--mode am`: AM voice, for example compatible aviation-band transmissions.
- `--mode wfm`: wide-FM broadcast-style demodulation.

Frequency is entered in MHz with 1 kHz precision. For example,
`--freq 146.520` sends `FREQ 146` and `FOFS 520` to the receiver. The current
firmware's software tuning limits are 100.000–6000.000 MHz. These are tuning
attempt limits, **not a promise of usable receive coverage**.

Press Ctrl+C to stop. The script sends a stop byte to the continuous IQS capture
and closes the serial and audio streams.

## Current limitations

- Mono audio only; no FM stereo decoder, squelch, channel scanner, trunking or
  digital voice decoder.
- The first pass uses a 250 kcomplex-sample/s IQ stream, basic AM envelope
  detection, FM quadrature discrimination, voice low-pass filtering, FM
  de-emphasis and automatic gain.
- It does not decrypt encrypted or otherwise protected communications.
- The ESP32-S3's Wi-Fi RF path is experimental outside its intended 2.4 GHz
  band. The onboard LoRa antenna/radio is not connected to this IQ capture path.
- The T-Pager's ES8311 codec and headphone jack are not used by this host
  decoder yet. Audio currently comes out of the computer.

Only receive and use communications that you are legally permitted to
intercept. Do not attempt to defeat encryption or access controls, or disclose
private communications.
