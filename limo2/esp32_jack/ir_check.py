#!/usr/bin/env python3
# ir_check.py - open the jack ESP32, show its banner, PING / STATUS / IR, then sample IR for N s (no motion).
import sys, time, serial
port = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyUSB1'
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 3.0
s = serial.Serial(port, 115200, timeout=0.2)
t0 = time.time(); banner = ''
while time.time() - t0 < 4:
    l = s.readline().decode(errors='replace').strip()
    if l.startswith('READY'):
        banner = l; break
print('banner:', banner or '(none seen)')
def ask(c):
    s.write((c + '\n').encode()); t = time.time()
    while time.time() - t < 1.5:
        l = s.readline().decode(errors='replace').strip()
        if l: return l
    return '(no reply)'
for c in ('PING', 'STATUS', 'IR'):
    print(f'{c:7s}->', ask(c))
vals = []; t = time.time()
while time.time() - t < secs:
    r = ask('IR'); vals.append(r.split()[-1] if r.startswith('IR ') else '?'); time.sleep(0.05)
print('IR samples over %.0f s: %s' % (secs, {v: vals.count(v) for v in set(vals)}))
