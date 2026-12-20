#!/usr/bin/env python3
"""MPU6050 IIO terminal display. Run with python3 demo.py."""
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

import subprocess
import statistics as st
import json
from html import escape

BASE = Path(__file__).resolve().parent
OUT = BASE/'results'
CAL = BASE/'calibration.json'
ROOT = Path('/sys/bus/iio/devices')
G = 9.80665

def startup():
    if not Path('/dev/i2c-1').exists():
        raise SystemExit('找不到 /dev/i2c-1，請確認 I²C 已開啟。')
    if not Path('/sys/module/mpu6050').exists():
        ko = BASE/'mpu6050.ko'
        if not ko.exists():
            raise SystemExit('缺少 mpu6050.ko，請在專題目錄執行 make。')
        subprocess.run(['sudo','modprobe','industrialio'],check=True)
        subprocess.run(['sudo','insmod',str(ko)],check=True)
    if Path('/sys/module/mpu6050/version').read_text().strip() != '3.0':
        raise SystemExit('請先確認已載入 v3.0 驅動。')
    client = Path('/sys/bus/i2c/devices/1-0068')
    if not client.exists():
        subprocess.run(['sudo','tee','/sys/bus/i2c/devices/i2c-1/new_device'],
                       input='my_mpu6050 0x68\n',text=True,check=True,stdout=subprocess.DEVNULL)
    if (client/'name').read_text().strip() != 'my_mpu6050':
        raise SystemExit('0x68 已由其他裝置使用，未變更綁定。')
    for _ in range(20):
        for d in ROOT.glob('iio:device*'):
            if client.resolve() in d.resolve().parents and (d/'name').read_text().strip()=='my_mpu6050':
                return d
        time.sleep(.1)
    raise SystemExit('未找到對應 IIO 裝置。請檢查接線及 sudo dmesg | tail -20。')

def correct(v,c):
    return [(x-b)*k for x,b,k in zip(v,c['bias'],c['gain'])]

def capture(dev,factors):
    time.sleep(.7)
    rows=[]
    for _ in range(60):
        raw,v=sample(dev,factors)
        if any(x in (-32768,32767) for x in raw):
            raise ValueError('讀值飽和')
        rows.append(v)
        time.sleep(.025)
    cols=list(zip(*rows))
    if any(st.pstdev(col)>limit for col,limit in zip(cols,[.22]*3+[2]*3)):
        raise ValueError('晃動過大')
    v=list(map(st.mean,cols))
    if math.hypot(*v[3:])>8:
        raise ValueError('請停止旋轉')
    return v

def fit(poses):
    bias=[(poses[2*i][i]+poses[2*i+1][i])/2 for i in range(3)]
    gain=[2*G/(poses[2*i][i]-poses[2*i+1][i]) for i in range(3)]
    bias.extend(st.mean(r[i] for r in poses) for i in range(3,6))
    c=dict(bias=bias,gain=gain+[1]*3)
    for j,row in enumerate(poses):
        a=correct(row,c)
        if any(abs(a[i]-(G*(-1)**j if i==j//2 else 0))>1.8 for i in range(3)):
            raise ValueError('姿勢偏斜過大，請以直角支架重新校正。舊設定未變更。')
    return c

def calibrate(dev,factors):
    print('將小板固定在非導電方盒上。讓板面朝上、朝下，再讓四邊依序朝上。順序不限。')
    poses={}
    while len(poses)<6:
        input(f'已完成 {len(poses)}/6。保持新方向不動，按 Enter 後等約 2 秒。')
        try:
            v=capture(dev,factors)
            i=max(range(3),key=lambda k:abs(v[k]))
            j=2*i+int(v[i]<0)
            label=('+' if j%2==0 else '-')+'XYZ'[i]
            if not 6<abs(v[i])<14 or any(abs(v[k])>3.8 for k in range(3) if k!=i):
                raise ValueError('主軸不明確，請擺正')
            if j in poses:
                raise ValueError(label+' 已測過，請換面')
            poses[j]=v
            print(label,'完成')
        except ValueError as e:
            print(e)
    rows=[poses[j] for j in range(6)]
    c=fit(rows)
    c.update(poses=rows,created=datetime.now().isoformat())
    tmp=CAL.with_suffix('.tmp')
    tmp.write_text(json.dumps(c,indent=2))
    tmp.replace(CAL)
    print('已保存',CAL)
    input('獨立驗證：任意斜放並固定，按 Enter。')
    v=capture(dev,factors)
    for name,x in [('校正前',v),('校正後',correct(v,c))]:
        print(f'{name}  |a|={math.hypot(*x[:3])/G:.4f} g   |ω|={math.hypot(*x[3:]):.3f} °/s')

def plot(path):
    with path.open(encoding='utf-8-sig',newline='') as f:
        rows=list(csv.DictReader(f))
    if len(rows)<2:
        raise ValueError('至少需要兩筆資料')
    t=[float(r['elapsed_s']) for r in rows]
    if t[-1]<=t[0] or not all(math.isfinite(x) for x in t):
        raise ValueError('時間欄位異常')
    def px(x): return 95+1050*(x-t[0])/(t[-1]-t[0])
    s=['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1200 780" width="1200" height="780">',
       '<rect width="1200" height="780" fill="#f5f8fc"/>',
       '<g font-family="Arial,sans-serif" fill="#16334a">']
    def label(x,y,text,size=16,anchor='start',color='#16334a'):
        s.append(f'<text x="{x}" y="{y}" font-size="{size}" text-anchor="{anchor}" fill="{color}">{escape(str(text))}</text>')
    label(48,45,'MPU-6050   /   Linux IIO',28)
    label(48,77,f'{path.name}   |   {len(rows)} samples   |   {t[-1]-t[0]:.1f} s')
    colors=['#c63e45','#058364','#2563c9']
    for i,col in enumerate(colors): label(935+i*85,48,'XYZ'[i]+' axis',18,color=col)
    for p,title in enumerate(['Acceleration  (m/s²)','Angular velocity  (°/s)']):
        y=240+320*p
        label(48,y-120,title,20)
        series=[[float(r[k]) for r in rows] for k in HEADER[9+3*p:12+3*p]]
        limit=max(1,math.ceil(max(abs(x) for col in series for x in col)*1.04))
        s.append(f'<rect x="95" y="{y-105}" width="1050" height="210" fill="white"/>')
        for j in range(-2,3):
            yy=y-52.5*j
            label(83,yy+5,f'{limit*j/2:g}',14,'end')
            s.append(f'<path d="M95 {yy}h1050" stroke="#bfcdd9"/>')
        for j in range(7):
            x=95+175*j
            label(x,y+128,f'{t[0]+(t[-1]-t[0])*j/6:.1f}',14,'middle')
            s.append(f'<path d="M{x} {y-105}v210" stroke="#e0e7ed"/>')
        for col,color in zip(series,colors):
            points=' '.join(f'{px(a):.2f},{y-105*b/limit:.2f}' for a,b in zip(t,col))
            s.append(f'<polyline fill="none" stroke="{color}" stroke-width="1.4" points="{points}"/>')
    label(620,733,'Elapsed time (s)',17,'middle')
    s.append('</g></svg>')
    dest=path.with_suffix('.svg')
    dest.write_text('\n'.join(s),encoding='utf-8')
    print('SVG',dest)

def monitor(dev, samples, uncal):
    c = json.loads(CAL.read_text()) if CAL.exists() and not uncal else None
    if c and (len(c['bias'])!=6 or len(c['gain'])!=6):
        raise ValueError('校正格式錯誤')
    factors = scales(dev)
    folder = Path(__file__).resolve().parent/'results'
    folder.mkdir(exist_ok=True)
    path = folder/(('v3_cal_' if c else 'v3_raw_') + datetime.now().strftime('%Y%m%d_%H%M%S_%f.csv'))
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
                if c: v = correct(v,c)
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
                frame += '    CAL ON' if c else '    CAL OFF'
                print('\033[H'+frame.replace('\n','\033[K\n')+'\033[J' if tty else frame,
                      end='' if tty else '\n',flush=True)
                time.sleep(max(0,t+0.1-time.monotonic()))
        except KeyboardInterrupt:
            pass
        finally:
            print(('\033[0m\033[?25h' if tty else '')+f'\nCSV ({count} 筆)  {path}')

    if count >= 2: plot(path)

if __name__ == '__main__':
    parser=argparse.ArgumentParser(description='MPU6050 IIO demo')
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument('--plot',type=Path)
    mode.add_argument('--calibrate',action='store_true')
    mode.add_argument('--uncal',action='store_true')
    parser.add_argument('--samples',type=int,default=0)
    args=parser.parse_args()
    try:
        if args.plot:
            plot(args.plot)
        elif args.calibrate:
            d=startup()
            calibrate(d,scales(d))
        else:
            monitor(startup(),args.samples,args.uncal)
    except (ValueError,KeyError,OSError,subprocess.CalledProcessError) as e:
        sys.exit(f'操作失敗：{e}')
    except KeyboardInterrupt:
        print('結束')
