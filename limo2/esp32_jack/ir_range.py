#!/usr/bin/env python3
"""ir_range.py - record the ANALOG IR (GPIO34, firmware v3.1) over full jack strokes.

Runs the normal state-checked sequences (jack_state.run_sequence: UP = CW 3.5 s @ 60 %,
DOWN = CCW 3.3 s @ 60 %) with IRWATCH 2, so the ESP32 streams 'IRA_T t=<ms> v=<0..4095>' every
50 ms during each move. Also samples the value at rest before, between and after the moves.
Order follows the saved state (DOWN -> UP then DOWN; UP -> DOWN then UP).
Writes ~/esp32_jack/logs/ir_range_<time>.csv. Takes the jack lock. Written 2026-10-31.
"""
import os
import statistics as st
import sys
import time
import jack_state as js
from jack_serial import Esp32Jack

rows = []          # (phase, t_ms, ira, ir)


def rest(jack, phase, n=20):
    vals, irs = [], []
    for _ in range(n):
        f = jack.status_fields()
        vals.append(int(f.get('ira', -1))); irs.append(f.get('ir'))
        rows.append((phase, '', vals[-1], irs[-1]))
        time.sleep(0.1)
    print('%-12s ira median %4d  min %4d  max %4d  | digital ir %s'
          % (phase, st.median(vals), min(vals), max(vals), sorted(set(irs))), flush=True)
    return st.median(vals)


def main():
    with js.JackLock('ir_range'):
        state = js.recover('ir_range')
        if state not in (js.UP, js.DOWN):
            raise SystemExit(f'saved jack state is {state!r} - check the jack and set it first')
        order = ['UP', 'DOWN'] if state == js.DOWN else ['DOWN', 'UP']
        jack = Esp32Jack()
        cur = ['IDLE']
        orig = jack.readline
        def readline(deadline=None):
            text = orig(deadline)
            if text and text.startswith('IRA_T'):
                kv = dict(w.split('=', 1) for w in text.split()[1:] if '=' in w)
                rows.append((cur[0], int(kv.get('t', -1)), int(kv.get('v', -1)), ''))
            elif text and text.startswith('IRCHG'):
                kv = dict(w.split('=', 1) for w in text.split()[1:] if '=' in w)
                rows.append((cur[0] + '_IRCHG', int(kv.get('t', -1)), '', text.split()[1]))
            return text
        jack.readline = readline
        try:
            print('start:', jack.status(), flush=True)
            jack.send('IRWATCH 2'); jack._expect(['OK IRWATCH'], 1.5)
            rest(jack, 'rest_' + ('down' if state == js.DOWN else 'up'))
            for action in order:
                cur[0] = action
                t0 = time.monotonic()
                new = js.run_sequence(jack, action, src='ir_range')
                cur[0] = 'IDLE'
                took = time.monotonic() - t0
                stream = [r for r in rows if r[0] == action]
                vs = [r[2] for r in stream]
                chg = [r for r in rows if r[0] == action + '_IRCHG']
                print('%-4s done in %.2f s -> state %s | %d samples, ira first %s last %s min %s max %s | digital changes: %s'
                      % (action, took, new, len(vs), vs[0] if vs else '-', vs[-1] if vs else '-',
                         min(vs) if vs else '-', max(vs) if vs else '-',
                         ', '.join('ir=%s at %d ms' % (r[3], r[1]) for r in chg) or 'none'), flush=True)
                if vs:
                    step = max(1, len(stream) // 14)
                    print('      curve (t ms: ira): ' + '  '.join('%d:%d' % (r[1], r[2]) for r in stream[::step]), flush=True)
                time.sleep(0.8)
                rest(jack, 'rest_' + ('up' if action == 'UP' else 'down'))
            jack.send('IRWATCH 0'); jack._expect(['OK IRWATCH'], 1.5)
        finally:
            jack.close()
            os.makedirs(os.path.expanduser('~/esp32_jack/logs'), exist_ok=True)
            path = os.path.expanduser('~/esp32_jack/logs/ir_range_%s.csv' % time.strftime('%Y%m%d_%H%M%S'))
            with open(path, 'w') as f:
                f.write('phase,t_ms,ira,ir\n')
                for r in rows:
                    f.write(','.join(str(x) for x in r) + '\n')
            print('csv:', path, flush=True)


if __name__ == '__main__':
    main()
