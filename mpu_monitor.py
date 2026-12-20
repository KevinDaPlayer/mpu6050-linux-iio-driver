#!/usr/bin/env python3
"""MPU6050 IIO terminal display. Run with python3 mpu_monitor.py."""
import argparse
import csv
import math
import os
from pathlib import Path
import sys
import time
from datetime import datetime

CHANNELS = [f'in_{sensor}_{axis}_raw' for sensor in ('accel', 'anglvel') for axis in 'xyz']
KEYS = ['ax','ay','az','gx','gy','gz']
HEADER = ['time','elapsed_s','state'] + [k+'_raw' for k in KEYS] + [
    k+('_m_s2' if i < 3 else '_deg_s') for i,k in enumerate(KEYS)] + ['norm_g','clipped']

def discover(root):
    for dev in sorted(root.glob('iio:device*')):
        if (dev/'name').read_text().strip() == 'my_mpu6050':
            return dev
    raise SystemExit('找不到 my_mpu6050。請確認 V3 已載入，並已建立 I2C 裝置。')

def scales(dev):
    a = float((dev/'in_accel_scale').read_text())
    g = float((dev/'in_anglvel_scale').read_text())
    if not all(math.isfinite(x) and x > 0 for x in (a,g)):
        raise ValueError('無效的 IIO scale')
    return [a]*3 + [math.degrees(g)]*3

def sample(dev, factors):
    # V3 direct mode: six sequential reads, not a synchronized frame.
    raw = [int((dev/ch).read_text()) for ch in CHANNELS]
    values = [r*f for r,f in zip(raw,factors)]
    return raw, values

def bar(x, limit):
    n = min(12,round(12*abs(x)/limit))
    return ('█'*n if x < 0 else '').rjust(12)+'│'+('█'*n if x > 0 else '').ljust(12)

def display(dev, raw, v, state, norm, clipped, count, elapsed, color):
    def ink(s, c):
        return f'\033[{c}m{s}\033[0m' if color else s
    lines = [ink('MPU-6050   /   LINUX IIO     '+dev.name, '1;96'),
             f'{elapsed:7.1f} s    #{count:<6}  '+ink(state, '93' if state=='MOVING' else '92')
             + ('    '+ink('CLIPPED','1;91') if clipped else ''),
             '─'*62, '       RAW      VALUE   UNIT      −           0           +']
    for i,(r,x) in enumerate(zip(raw,v)):
        if i==3:
            lines.append('')
        unit = 'm/s²' if i<3 else '°/s'
        graph = bar(x, 19.6133 if i<3 else 500)
        lines.append(f'{KEYS[i].upper()}  {r:7d}  {x:+9.3f}   {unit:<5}    '+ink(graph, (91,92,96)[i%3]))
    lines += ['─'*62, f'|a| = {norm:.3f} g     FULL SCALE ±2 g / ±500 °/s',
              'CSV  REC    •    Ctrl+C  stop & save']
    return '\n'.join(lines)

def run(root, samples):
    dev = discover(root)
    factors = scales(dev)
    folder = Path(__file__).resolve().parent/'results'
    folder.mkdir(exist_ok=True)
    path = folder/datetime.now().strftime('v3_%Y%m%d_%H%M%S_%f.csv')
    tty = sys.stdout.isatty() and os.getenv('TERM') != 'dumb'
    start = time.monotonic()
    moving_until = start
    prev = None
    count = 0
    with path.open('x', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow(HEADER)
        try:
            if tty:
                print('\033[2J\033[?25l',end='')
            while not samples or count < samples:
                t = time.monotonic()
                stamp = datetime.now().astimezone().isoformat(timespec='milliseconds')
                raw,v = sample(dev,factors)
                norm = math.hypot(*v[:3])/9.80665
                # Heuristic motion indicator with a short hold to reduce flicker.
                if math.hypot(*v[3:]) > 8 or (prev and math.dist(prev,v[:3]) > 1.2):
                    moving_until = t+0.5
                prev = v[:3]
                state = 'MOVING' if t < moving_until else 'STILL'
                clipped = any(r in (-32768,32767) for r in raw)
                writer.writerow([stamp,round(t-start,4),state,*raw,
                                 *(round(x,6) for x in v),round(norm,5),int(clipped)])
                f.flush()
                count += 1
                frame = display(dev,raw,v,state,norm,clipped,count,t-start,
                                tty and 'NO_COLOR' not in os.environ)
                print('\033[H'+frame.replace('\n','\033[K\n')+'\033[J' if tty else frame,
                      end='' if tty else '\n',flush=True)
                time.sleep(max(0,t+0.1-time.monotonic()))
        except KeyboardInterrupt:
            pass
        finally:
            print(('\033[0m\033[?25h' if tty else '')+f'\nCSV ({count} 筆)  {path}')

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--samples', type=int, default=0, help='sample count, 0 runs until Ctrl+C')
    args = parser.parse_args()
    if args.samples < 0:
        parser.error('samples must be non-negative')
    try:
        run(Path('/sys/bus/iio/devices'), args.samples)
    except (OSError,ValueError) as err:
        sys.exit(f'讀取 IIO 或寫入 CSV 失敗：{err}')
