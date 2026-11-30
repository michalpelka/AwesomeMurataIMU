#!/usr/bin/env python3
"""
SCH16T CSV logger.

Writes every valid packet to a CSV file in physical units. Stop with Ctrl-C,
or give --duration.

  python3 log_csv.py --port /dev/ttyACM1
  python3 log_csv.py --port /dev/ttyACM1 --out run1.csv --duration 60
"""

import argparse
import csv
import datetime
import struct
import sys
import time

import serial

from test_viz import (PKT_FMT, PKT_SIZE, SYNC_BYTE, SENSITIVITY_RATE,
                      SENSITIVITY_ACC, crc8, gps_status_text)

HEADER = ['timestamp_us', 'rate_x_dps', 'rate_y_dps', 'rate_z_dps',
          'acc_x_ms2', 'acc_y_ms2', 'acc_z_ms2', 'temp_c', 'gps_status']


def csv_row(fields):
    """One CSV row, in physical units, from an unpacked packet."""
    _, ts, rx, ry, rz, ax, ay, az, temp, gps_status, _ = fields
    return [ts,
            f'{rx / SENSITIVITY_RATE:.6f}', f'{ry / SENSITIVITY_RATE:.6f}', f'{rz / SENSITIVITY_RATE:.6f}',
            f'{ax / SENSITIVITY_ACC:.6f}', f'{ay / SENSITIVITY_ACC:.6f}', f'{az / SENSITIVITY_ACC:.6f}',
            f'{temp / 100:.2f}', gps_status]


def default_filename():
    return datetime.datetime.now(datetime.UTC).strftime('imu_%Y%m%d_%H%M%S.csv')


def packets(ser, stats):
    """Yield unpacked packets that pass the CRC check."""
    buf = b''
    while True:
        buf += ser.read(ser.in_waiting or 1)
        while True:
            i = buf.find(bytes([SYNC_BYTE]))
            if i < 0:
                buf = b''
                break
            if len(buf) - i < PKT_SIZE:
                buf = buf[i:]
                break
            raw = buf[i:i + PKT_SIZE]
            if crc8(raw[:-1]) != raw[-1]:
                stats['crc_errors'] += 1
                buf = buf[i + 1:]
                continue
            buf = buf[i + PKT_SIZE:]
            yield struct.unpack(PKT_FMT, raw)


def main():
    parser = argparse.ArgumentParser(description='SCH16T CSV logger')
    parser.add_argument('--port', required=True, help='Serial port, e.g. /dev/ttyACM1')
    parser.add_argument('--out', help='Output file (default: imu_<UTC time>.csv)')
    parser.add_argument('--duration', type=float, help='Seconds to log (default: until Ctrl-C)')
    args = parser.parse_args()

    out = args.out or default_filename()
    ser = serial.Serial(args.port, timeout=1)
    # Drop stale data: packets left in the USB/OS buffers from an earlier
    # session can be seconds old, and reset_input_buffer() does not catch them all.
    drain_end = time.monotonic() + 0.2
    while time.monotonic() < drain_end:
        ser.read(ser.in_waiting or 1)

    stats = {'crc_errors': 0}
    count = 0
    start = time.monotonic()
    next_report = start + 1.0
    last_status = 0

    print(f'Logging {args.port} to {out}  (Ctrl-C to stop)', file=sys.stderr)
    with open(out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(HEADER)
        try:
            for fields in packets(ser, stats):
                w.writerow(csv_row(fields))
                count += 1
                last_status = fields[9]

                now = time.monotonic()
                if now >= next_report:
                    f.flush()
                    next_report = now + 1.0
                    print(f'\r{now - start:7.1f} s  {count} samples  '
                          f'{count / (now - start):6.0f} Hz  CRC errors {stats["crc_errors"]}  '
                          f'{gps_status_text(last_status)}   ', end='', file=sys.stderr)
                if args.duration and now - start >= args.duration:
                    break
        except KeyboardInterrupt:
            pass

    print(f'\nWrote {count} samples to {out}  (CRC errors: {stats["crc_errors"]})', file=sys.stderr)


if __name__ == '__main__':
    main()
