#!/usr/bin/env python3
"""ir_limits.py - find what the D21 IR sensor reads at the jack's limits (firmware v3).

Runs the NORMAL state-checked sequences (jack_state.run_sequence: DOWN = CCW 3.3 s @ 60 %,
UP = CW 3.5 s @ 60 %) with IRWATCH on and records every IR change with its time into the move.
Order follows the saved state: if the jack is UP it does DOWN then UP, if DOWN it does UP then DOWN.
Takes the jack lock (refuses while jack_server runs). Written 2026-10-14.
"""
import sys
import time
import jack_state as js
from jack_serial import Esp32Jack

events = []


def main():
    with js.JackLock('ir_limits'):
        state = js.recover('ir_limits')
        if state not in (js.UP, js.DOWN):
            raise SystemExit(f'saved jack state is {state!r} - check the jack and run jack_ctl.py set-state 0|1 first')
        order = ['DOWN', 'UP'] if state == js.UP else ['UP', 'DOWN']
        if len(sys.argv) > 1:                   # e.g. 'ir_limits.py DOWN' = only that sequence
            order = [a.upper() for a in sys.argv[1:]]
        jack = Esp32Jack()
        orig = jack.readline
        def readline(deadline=None):            # record IRCHG lines, pass everything through
            text = orig(deadline)
            if text and text.startswith('IRCHG'):
                events.append((time.monotonic(), current[0], text))
            return text
        jack.readline = readline
        current = ['IDLE']
        try:
            jack.send('IRWATCH 1'); jack._expect(['OK IRWATCH'], 1.5)
            print('start: saved state %s, %s' % (state, jack.status()), flush=True)
            samples = []
            for _ in range(10):
                samples.append(jack.status_fields().get('ir')); time.sleep(0.1)
            print('ir at rest before moving (10 samples over 1 s):', samples, flush=True)
            for action in order:
                current[0] = action
                t0 = time.monotonic()
                new = js.run_sequence(jack, action, src='ir_limits')
                current[0] = 'IDLE'
                time.sleep(1.0)
                st = jack.status_fields()
                mine = [e for e in events if e[1] == action]
                print('%-4s done in %.2f s -> state %s | ir at end of move: %s | changes during move: %s'
                      % (action, time.monotonic() - t0 - 1.0, new, st.get('ir'),
                         ', '.join(e[2].replace('IRCHG ', 'ir=') for e in mine) or 'none'), flush=True)
                time.sleep(1.0)
            jack.send('IRWATCH 0'); jack._expect(['OK IRWATCH'], 1.5)
        finally:
            jack.close()


if __name__ == '__main__':
    main()
