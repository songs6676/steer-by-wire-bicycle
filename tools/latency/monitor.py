"""Read-only T1 firmware telemetry. Never writes to serial or controls the motor."""
from __future__ import annotations
import argparse
import csv
import datetime
import math
from pathlib import Path
import time

FIELDS = 'mcu_ms seq state fault config alpha_deg k theta_deg beta_deg ref_deg actual_deg motor_rad velocity_rad_s torque_nm requested_nm feedback_age_ms acquisition_ms max_step_ms tx_failures uart_skipped zero_raw direction k3 k4 valid_bits failed_rid'.split()
STATES = 'WAIT_CAN CENTER LEFT RETURN READY PRIME ENABLING ACTIVE STOPPING FAULT'.split()
FLOATS = set(FIELDS[5:15])


def parse(line: bytes) -> dict:
    parts = line.decode('ascii').strip().split(',')
    if len(parts) != len(FIELDS) + 1 or parts[0] != 'T1':
        raise ValueError('not a complete T1 record')
    row = {k: float(v) if k in FLOATS else int(v) for k, v in zip(FIELDS, parts[1:])}
    if not all(math.isfinite(v) for v in row.values()):
        raise ValueError('non-finite record')
    if not 0 <= row['state'] < len(STATES) or not 0 <= row['valid_bits'] <= 15:
        raise ValueError('invalid state/flags')
    if not 0 <= row['mcu_ms'] <= 0xffffffff or not 0 <= row['seq'] <= 0xffffffff:
        raise ValueError('invalid timestamp/sequence')
    return row


def main() -> None:
    import serial
    from serial.tools import list_ports
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--port', help='e.g. COM9; otherwise find unique SEGGER VCOM')
    ap.add_argument('--seconds', type=float, default=0, help='0 = until Ctrl+C')
    args = ap.parse_args()
    if not args.port:
        candidates = [p.device for p in list_ports.comports() if p.vid == 0x1366]
        if len(candidates) != 1:
            ap.error('Specify --port. Available: ' + ', '.join(str(p) for p in list_ports.comports()))
        args.port = candidates[0]
    root = Path(__file__).resolve().parents[2]
    folder = root / 'output/latency'
    folder.mkdir(parents=True, exist_ok=True)
    dest = folder / (datetime.datetime.now().strftime('%Y%m%d-%H%M%S') + '.csv')
    columns = ['pc_monotonic_s', 'mcu_delta_ms', 'seq_delta'] + FIELDS
    count = bad = 0
    prev = None
    started = displayed = flushed = time.monotonic()
    print(f'Read-only {args.port} 115200. CSV: {dest}', flush=True)
    print('Closing this logger does NOT stop motor control. Release K3 to stop.', flush=True)
    # Do not toggle target reset through modem-control lines.
    port = serial.Serial(port=None, baudrate=115200, timeout=0.2)
    port.dtr = False
    port.rts = False
    port.port = args.port
    port.open()
    try:
        with port, dest.open('w', newline='', encoding='utf-8-sig') as fp:
            writer = csv.DictWriter(fp, fieldnames=columns)
            writer.writeheader()
            pending = bytearray()
            while not args.seconds or time.monotonic() - started < args.seconds:
                pending.extend(port.read(min(max(port.in_waiting, 1), 2048)))
                while b'\n' in pending:
                    raw, _, pending = pending.partition(b'\n')
                    try:
                        row = parse(raw)
                    except (ValueError, UnicodeError):
                        bad += 1
                        continue
                    now = time.monotonic()
                    delta = (row['mcu_ms'] - prev['mcu_ms']) & 0xffffffff if prev else ''
                    seq_delta = (row['seq'] - prev['seq']) & 0xffffffff if prev else ''
                    writer.writerow(dict(pc_monotonic_s=f'{now:.6f}', mcu_delta_ms=delta, seq_delta=seq_delta, **row))
                    prev = row
                    count += 1
                    if now - displayed >= 0.2:
                        print(f"{STATES[row['state']]} fault={row['fault']} cfg={row['config']} "
                              f"a={row['alpha_deg']:+.2f} beta={row['beta_deg']:+.2f} "
                              f"ref={row['ref_deg']:+.2f} actual={row['actual_deg']:+.2f} "
                              f"torque={row['torque_nm']:+.3f} age={row['feedback_age_ms']}ms "
                              f"valid={row['valid_bits']} dt={delta}ms skip={row['uart_skipped']}", flush=True)
                        displayed = now
                    if now - flushed >= 1:
                        fp.flush()
                        flushed = now
                if len(pending) > 512:
                    pending.clear()
                    bad += 1
    except KeyboardInterrupt:
        pass
    print(f'Records={count}, rejected={bad}. Saved: {dest}', flush=True)
    if not count:
        print('No T1 telemetry: check STM32 PA9 TX -> adapter UART RX, shared GND, and running firmware.')


if __name__ == '__main__':
    main()
