#!/usr/bin/env python3
# Cuts the SGB test excerpts of tests/data/sarsat out of the two SigMF recordings of issue #397 (F4MLV, 2.4576 Msps ci16_le, centre 406.050 MHz).
# Each output file is 1.6 s (0.7 s - 2.3 s of the recording), averaged 8 samples to one (307.2 kHz = 2 x 153.6 kHz), interleaved I/Q int8, value = 4 x the
# sample in 8-bit RTL-SDR counts (the recording is (u8 - 127.5) * 256, so v / 4 * 256 / 32768 gives the ci16 scale as a float).
# Usage: python3 -I make_sgb_excerpt.py <recording.sigmf-data> <out.s8>
import array, sys

def main(src, dst):
    a = array.array('h')
    with open(src, 'rb') as f:
        a.frombytes(f.read())
    rate, dec = 2457600, 8
    first, count = int(0.7 * rate), int(1.6 * rate)
    out = bytearray()
    for n in range(count // dec):
        k = (first + n * dec) * 2
        si = sum(a[k:k + 2 * dec:2])
        sq = sum(a[k + 1:k + 2 * dec:2])
        for s in (si, sq):
            v = round(4.0 * s / dec / 256.0)
            out.append(max(-127, min(127, v)) & 0xFF)
    with open(dst, 'wb') as f:
        f.write(out)

if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
