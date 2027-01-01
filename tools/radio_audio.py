#!/usr/bin/env python3
"""Experimental AM/NFM/WFM audio decoder for ESP-SDR's ESP32-S3 IQS stream.

The ESP32-S3 captures and decimates RF to complex IQ samples. This host program
demodulates those samples and plays mono audio through the computer's default
audio device. It is intentionally experimental: the ESP32-S3 RF front end and
antenna are not a calibrated wideband receiver.
"""
from __future__ import annotations

import argparse
import math
import queue
import struct
import sys
import threading
import time
import zlib
from decimal import Decimal, InvalidOperation

import numpy as np
import serial
import sounddevice as sd
from scipy.signal import butter, lfilter, sosfilt, sosfilt_zi

IQS_MAGIC = 0x31535149
IQS_MAGIC_BYTES = b"IQS1"
IQS_HEADER = struct.Struct("<IIQHBBHBB")
IQ_RATE_CODE = 6          # 16 Msamples/s before the on-device decimator
IQ_DECIMATION = 64        # 250 kcomplex samples/s after decimation
IQ_SAMPLE_RATE = 16_000_000 / IQ_DECIMATION
AUDIO_RATE = 48_000


def parse_frequency(text: str) -> tuple[int, int, str]:
    try:
        khz = int((Decimal(text) * 1000).to_integral_value())
    except (InvalidOperation, ValueError):
        raise argparse.ArgumentTypeError("frequency must be MHz, e.g. 146.520")
    if khz < 100_000 or khz > 6_000_000:
        raise argparse.ArgumentTypeError("experimental tuning range is 100.000 to 6000.000 MHz")
    whole, offset = divmod(khz, 1000)
    return whole, offset, f"{whole}.{offset:03d}"


class IQSReader:
    """Resynchronizing reader for the firmware's 24-byte IQS1 frames."""

    def __init__(self, port: serial.Serial):
        self.port = port
        self.buffer = bytearray()

    def _fill(self, count: int) -> bool:
        while len(self.buffer) < count:
            chunk = self.port.read(max(256, count - len(self.buffer)))
            if not chunk:
                if not self.port.is_open:
                    return False
                continue
            self.buffer.extend(chunk)
        return True

    def read_frame(self):
        while True:
            if not self._fill(IQS_HEADER.size):
                return None
            pos = self.buffer.find(IQS_MAGIC_BYTES)
            if pos < 0:
                del self.buffer[:-3]
                continue
            if pos:
                del self.buffer[:pos]
            if not self._fill(IQS_HEADER.size):
                return None
            magic, frame, sample_index, samples, bits, flags, dec, gain, shift = IQS_HEADER.unpack_from(self.buffer)
            if magic != IQS_MAGIC or bits not in (4, 8, 16) or samples == 0 or samples > 4096:
                del self.buffer[0]
                continue
            bytes_per_sample = 4 if bits == 16 else 2 if bits == 8 else 1
            payload_size = samples * bytes_per_sample
            total = IQS_HEADER.size + payload_size + 4
            if not self._fill(total):
                return None
            packet = bytes(self.buffer[:total])
            expected_crc, = struct.unpack_from("<I", packet, total - 4)
            actual_crc = zlib.crc32(packet[:-4]) & 0xFFFFFFFF
            if actual_crc != expected_crc:
                del self.buffer[0]
                continue
            del self.buffer[:total]
            payload = packet[IQS_HEADER.size:-4]
            if bits == 16:
                iq = np.frombuffer(payload, dtype="<i2").astype(np.float32).reshape(-1, 2)
            elif bits == 8:
                iq = np.frombuffer(payload, dtype=np.int8).astype(np.float32).reshape(-1, 2)
            else:
                packed = np.frombuffer(payload, dtype=np.uint8)
                i = ((packed & 0x0F).astype(np.int8) << 4) >> 4
                q = ((packed >> 4).astype(np.int8) << 4) >> 4
                iq = np.column_stack((i, q)).astype(np.float32)
            return frame, sample_index, flags, dec, iq


class LinearResampler:
    """Small stateful linear resampler; adequate for the first rough audio pass."""

    def __init__(self, input_rate: float, output_rate: float):
        self.step = input_rate / output_rate
        self.pending = np.empty(0, dtype=np.float32)
        self.position = 0.0

    def process(self, samples: np.ndarray) -> np.ndarray:
        if self.pending.size:
            data = np.concatenate((self.pending, samples.astype(np.float32, copy=False)))
        else:
            data = samples.astype(np.float32, copy=False)
        if data.size < 2:
            self.pending = data.copy()
            return np.empty(0, dtype=np.float32)
        count = max(0, int(math.floor((data.size - 1 - self.position) / self.step)) + 1)
        if count:
            positions = self.position + np.arange(count, dtype=np.float64) * self.step
            left = positions.astype(np.int64)
            frac = (positions - left).astype(np.float32)
            out = data[left] * (1.0 - frac) + data[left + 1] * frac
            self.position += count * self.step
        else:
            out = np.empty(0, dtype=np.float32)
        drop = min(int(self.position), data.size - 1)
        self.position -= drop
        self.pending = data[drop:].copy()
        return out.astype(np.float32, copy=False)


class Demodulator:
    def __init__(self, mode: str):
        self.mode = mode
        self.previous = None
        if mode == "am":
            cutoff = 4_500
            self.deviation = None
        elif mode == "nfm":
            cutoff = 3_200
            self.deviation = 5_000.0
        else:
            cutoff = 15_000
            self.deviation = 75_000.0
        self.sos = butter(5, cutoff, fs=IQ_SAMPLE_RATE, output="sos")
        self.sos_state = sosfilt_zi(self.sos).astype(np.float64) * 0.0
        self.dc_x = 0.0
        self.dc_y = 0.0
        self.deemphasis_y = 0.0
        self.deemphasis_alpha = 1.0 - math.exp(-1.0 / (IQ_SAMPLE_RATE * 75e-6))
        self.agc = 1.0
        self.resampler = LinearResampler(IQ_SAMPLE_RATE, AUDIO_RATE)

    def reset(self):
        self.previous = None
        self.sos_state[:] = 0
        self.dc_x = self.dc_y = self.deemphasis_y = 0.0
        self.resampler = LinearResampler(IQ_SAMPLE_RATE, AUDIO_RATE)

    def process(self, iq: np.ndarray) -> np.ndarray:
        if iq.size == 0:
            return np.empty(0, dtype=np.float32)
        z = iq[:, 0] + 1j * iq[:, 1]
        if self.mode == "am":
            raw = np.abs(z).astype(np.float64)
        else:
            if self.previous is None:
                prev = np.concatenate((z[:1], z[:-1]))
            else:
                prev = np.concatenate((np.asarray([self.previous]), z[:-1]))
            product = z * np.conjugate(prev)
            raw = np.angle(product).astype(np.float64)
            self.previous = z[-1]
            raw *= IQ_SAMPLE_RATE / (2.0 * math.pi * self.deviation)

        # Remove carrier/DC offset without removing speech.
        hp = np.empty_like(raw)
        r = math.exp(-2.0 * math.pi * 35.0 / IQ_SAMPLE_RATE)
        x1, y1 = self.dc_x, self.dc_y
        for n, x in enumerate(raw):
            y = x - x1 + r * y1
            hp[n] = y
            x1, y1 = x, y
        self.dc_x, self.dc_y = x1, y1

        filtered, self.sos_state = sosfilt(self.sos, hp, zi=self.sos_state)
        if self.mode != "am":
            # North American 75 us FM de-emphasis.
            out = np.empty_like(filtered)
            y = self.deemphasis_y
            a = self.deemphasis_alpha
            for n, x in enumerate(filtered):
                y += a * (x - y)
                out[n] = y
            self.deemphasis_y = y
        else:
            out = filtered

        peak = float(np.percentile(np.abs(out), 90)) if out.size else 0.0
        if peak > 1e-7:
            target = 0.22 / peak
            self.agc += (target - self.agc) * 0.08
        audio = np.tanh(out * self.agc * 1.5).astype(np.float32)
        return self.resampler.process(audio)


class AudioPlayer:
    def __init__(self):
        self.blocks: queue.Queue[np.ndarray] = queue.Queue(maxsize=64)
        self.pending = np.empty(0, dtype=np.float32)
        self.offset = 0
        self.stream = sd.OutputStream(
            samplerate=AUDIO_RATE, channels=2, dtype="float32",
            blocksize=1024, callback=self._callback, latency="low",
        )

    def _callback(self, outdata, frames, time_info, status):
        outdata.fill(0)
        written = 0
        while written < frames:
            if self.offset >= self.pending.size:
                try:
                    self.pending = self.blocks.get_nowait()
                    self.offset = 0
                except queue.Empty:
                    break
            count = min(frames - written, self.pending.size - self.offset)
            if count:
                mono = self.pending[self.offset:self.offset + count]
                outdata[written:written + count, 0] = mono
                outdata[written:written + count, 1] = mono
                written += count
                self.offset += count

    def start(self):
        self.stream.start()

    def push(self, audio: np.ndarray):
        if audio.size:
            try:
                self.blocks.put_nowait(audio.copy())
            except queue.Full:
                # Drop the oldest queued block rather than building seconds of latency.
                try:
                    self.blocks.get_nowait()
                except queue.Empty:
                    pass
                try:
                    self.blocks.put_nowait(audio.copy())
                except queue.Full:
                    pass

    def close(self):
        self.stream.stop()
        self.stream.close()


def send_command(port: serial.Serial, command: str, timeout: float = 3.0):
    port.write((command + "\n").encode("ascii"))
    port.flush()
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        line = port.readline().decode("ascii", errors="replace").strip()
        if not line:
            continue
        if line == "OK":
            return
        if line.startswith("ERR"):
            raise RuntimeError(f"pager rejected {command!r}: {line}")
        # Ignore asynchronous status lines while waiting for the acknowledgement.
    raise TimeoutError(f"no acknowledgement for {command!r}")


def main():
    parser = argparse.ArgumentParser(description="Experimental ESP32-S3 IQS AM/FM audio decoder")
    parser.add_argument("--port", required=True, help="serial port, e.g. COM4")
    parser.add_argument("--freq", required=True, type=parse_frequency, help="frequency in MHz, e.g. 146.520")
    parser.add_argument("--mode", choices=("am", "nfm", "wfm"), default="nfm",
                        help="AM, narrow FM (HAM/public-safety analog FM), or wide FM")
    parser.add_argument("--baud", type=int, default=2_000_000, help="USB serial baud setting")
    args = parser.parse_args()
    whole_mhz, offset_khz, shown_freq = args.freq

    print(f"Opening {args.port}; tuning experimental RF front end to {shown_freq} MHz.")
    print(f"Mode: {args.mode.upper()}; audio plays through this computer's default output.")
    print("The ESP32-S3 RF path is experimental and may be very insensitive outside 2.4 GHz.")
    port = serial.Serial(args.port, args.baud, timeout=0.2, write_timeout=2)
    player = None
    try:
        time.sleep(0.25)
        port.reset_input_buffer()
        send_command(port, f"FREQ {whole_mhz}")
        send_command(port, f"FOFS {offset_khz}")
        port.reset_input_buffer()
        port.write(b"IQS 0 64 16 6 0 0\n")
        port.flush()
        start = port.readline().decode("ascii", errors="replace").strip()
        if not start.startswith("IQS "):
            raise RuntimeError(f"expected IQS stream start, received: {start!r}")
        print(start)
        player = AudioPlayer()
        player.start()
        demod = Demodulator(args.mode)
        reader = IQSReader(port)
        last_report = time.monotonic()
        frames = 0
        while True:
            packet = reader.read_frame()
            if packet is None:
                break
            frame, sample_index, flags, dec, iq = packet
            if dec != IQ_DECIMATION:
                raise RuntimeError(f"unexpected IQ decimation {dec}")
            if flags & 0x03:
                demod.reset()
            player.push(demod.process(iq))
            frames += 1
            if time.monotonic() - last_report >= 2.0:
                print(f"\r{shown_freq} MHz  {args.mode.upper()}  {frames} IQ frames", end="", flush=True)
                last_report = time.monotonic()
    except KeyboardInterrupt:
        print("\nStopping receiver...")
    finally:
        if port.is_open:
            try:
                port.write(b"\x03")  # Any byte stops the firmware's continuous IQS capture.
                port.flush()
                time.sleep(0.1)
            except Exception:
                pass
        if player is not None:
            player.close()
        port.close()
    print("Stopped.")


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"radio_audio: {exc}", file=sys.stderr)
        sys.exit(1)
