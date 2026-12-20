#!/usr/bin/env python3
"""cycle_test.py [n] - limo2: n full UP/DOWN cycles through jack_state.run_sequence (firmware v5,
limit switches). Syncs the saved state from the switches first. Stops at the first failure.
Written 2026-11-16."""
import sys
import time
import jack_state as js
from jack_serial import Esp32Jack

n = int(sys.argv[1]) if len(sys.argv) > 1 else 4
with js.JackLock('cycle_test'):
    jack = Esp32Jack()
    try:
        st = jack.status_fields()
        print('ESP32:', jack.status(), flush=True)
        top, bot = str(st.get('top')), str(st.get('bot'))
        if bot == '1' and top == '0':
            js.write_state(js.DOWN)
        elif top == '1' and bot == '0':
            js.write_state(js.UP)
        else:
            raise SystemExit(f'switches top={top} bot={bot}: jack is between the ends or a switch wire is open - not moving')
        print('saved state synced from switches:', js.read_state(), flush=True)
        times = {'UP': [], 'DOWN': []}
        order = ['UP', 'DOWN'] if js.read_state() == js.DOWN else ['DOWN', 'UP']
        for c in range(1, n + 1):
            for action in order:
                t0 = time.monotonic()
                new = js.run_sequence(jack, action, src='cycle_test')
                dt = time.monotonic() - t0
                st = jack.status_fields()
                times[action].append(dt)
                print('cycle %d %-4s -> state %s in %.2f s | switches top=%s bot=%s'
                      % (c, action, new, dt, st.get('top'), st.get('bot')), flush=True)
                time.sleep(0.8)
        for a, v in times.items():
            print('%-4s n=%d min %.2f max %.2f mean %.2f s' % (a, len(v), min(v), max(v), sum(v) / len(v)))
        print('ALL OK, final state', js.read_state())
    finally:
        jack.close()
