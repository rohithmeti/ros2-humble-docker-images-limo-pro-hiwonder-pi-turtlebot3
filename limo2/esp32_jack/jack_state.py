"""jack_state.py - persistent position of limo2's screw jack + history log + single-owner lock.

2026-10-07. The jack is timed (no limit switches): the ONLY thing that knows where it is,
is the record of the last COMPLETE move. A second UP (or a DOWN from the bottom) drives the
screw into its end stop and breaks it, so every program that moves the jack goes through
this file:

  jack_state      one line:  0 = DOWN, 1 = UP, MOVING_UP / MOVING_DOWN, UNKNOWN
  jack_history.log  append-only, one line per event (start / done / refused / failed / set)
  jack.lock       flock: only one program drives the ESP32 at a time

Rules
  * UP is legal only from 0, DOWN only from 1.
  * MOVING_* is written BEFORE the motor starts, 0/1 only after the ESP32 reports DONE.
    A crash / power loss mid-move leaves MOVING_*, which recover() turns into UNKNOWN.
  * Any incomplete or manual (custom-time) move ends in UNKNOWN.
  * UNKNOWN blocks automatic moves until a human checks the jack and runs
    `jack_ctl.py set-state 0|1`.
  * Writes are atomic (temp file + fsync + rename): never a half-written state.

Files live next to this module unless JACK_DIR is set.
"""

import fcntl
import os
import socket
import time

JACK_DIR = os.environ.get('JACK_DIR', os.path.dirname(os.path.abspath(__file__)))
STATE_FILE = os.path.join(JACK_DIR, 'jack_state')
HISTORY_FILE = os.path.join(JACK_DIR, 'jack_history.log')
LOCK_FILE = os.path.join(JACK_DIR, 'jack.lock')
LAST_MOVE_FILE = os.path.join(JACK_DIR, 'jack_last_move')   # 'UP'/'DOWN' of the last started move (homing)

DOWN, UP = '0', '1'
MOVING_UP, MOVING_DOWN, UNKNOWN = 'MOVING_UP', 'MOVING_DOWN', 'UNKNOWN'
VALID = {DOWN, UP, MOVING_UP, MOVING_DOWN, UNKNOWN}

# The ONE full sequence (measured 2026-10-06 on limo2): up = CW 3.5 s, down = CCW 3.3 s, 60 %.
# 2026-10-31: changed by the user to up = CW 3.6 s, down = CCW 3.0 s (3.3 s down was too long).
# 2026-11-16: limit switches (firmware v5): top NC on D32, bottom NC on D33. A move now ends on the
# switch of its direction; 'secs' is only the safety cap. Measured switch-to-switch at 60 %:
# UP 4.28-4.69 s (mean 4.39), DOWN 3.77-3.92 s (mean 3.86) -> caps 5.5 s / 4.7 s.
SEQUENCE = {
    'UP':   {'dir': 'CW',  'secs': 5.5, 'duty': 60, 'from': DOWN, 'to': UP,   'moving': MOVING_UP},
    'DOWN': {'dir': 'CCW', 'secs': 4.7, 'duty': 60, 'from': UP,   'to': DOWN, 'moving': MOVING_DOWN},
}

MAX_HISTORY_BYTES = 2 * 1024 * 1024     # keep the log small: rotate once to .1


class JackBusy(RuntimeError):
    pass


def read_state():
    """Current state; a missing or corrupt file counts as UNKNOWN (never as a guess)."""
    try:
        with open(STATE_FILE) as f:
            s = f.read().strip()
    except FileNotFoundError:
        return UNKNOWN
    return s if s in VALID else UNKNOWN


def write_state(state):
    if state not in VALID:
        raise ValueError(f'invalid jack state {state!r}')
    tmp = f'{STATE_FILE}.tmp.{os.getpid()}'
    with open(tmp, 'w') as f:
        f.write(state + '\n')
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, STATE_FILE)
    dfd = os.open(JACK_DIR, os.O_RDONLY)          # make the rename itself durable
    try:
        os.fsync(dfd)
    finally:
        os.close(dfd)


def log(event, **fields):
    """Append one history line: '<time>  <event>  key=value ...'."""
    try:
        if os.path.getsize(HISTORY_FILE) > MAX_HISTORY_BYTES:
            os.replace(HISTORY_FILE, HISTORY_FILE + '.1')
    except FileNotFoundError:
        pass
    stamp = time.strftime('%Y-%m-%d %H:%M:%S')
    extra = '  '.join(f'{k}={v}' for k, v in fields.items() if v is not None and v != '')
    with open(HISTORY_FILE, 'a') as f:
        f.write(f'{stamp}  {event:<22} {extra}\n')
        f.flush()
        os.fsync(f.fileno())


def recover(src):
    """Call once at startup: a MOVING_* left behind means a move never finished."""
    s = read_state()
    if s in (MOVING_UP, MOVING_DOWN):
        write_state(UNKNOWN)
        log('RECOVER', was=s, now=UNKNOWN, src=src,
            note='move was interrupted (crash/power loss) - check the jack, then set-state')
        return UNKNOWN
    if not os.path.exists(STATE_FILE):
        log('NO_STATE_FILE', now=UNKNOWN, src=src, note='run jack_ctl.py set-state 0|1')
    return s


def _write_last_move(action):
    try:
        with open(LAST_MOVE_FILE, 'w') as f:
            f.write(action + '\n')
    except OSError:
        pass


def _read_last_move():
    try:
        with open(LAST_MOVE_FILE) as f:
            v = f.read().strip()
        return v if v in ('UP', 'DOWN') else None
    except OSError:
        return None


def switches(jack):
    """(top, bot) pressed flags from the firmware v5 STATUS, or None (firmware without switches)."""
    f = jack.status_fields()
    if 'top' not in f or 'bot' not in f:
        return None
    return int(f['top']), int(f['bot'])


def switch_state(sw):
    """UP / DOWN when exactly one switch is pressed, None in between, 'FAULT' if both are pressed."""
    top, bot = sw
    if top and bot:
        return 'FAULT'
    if bot:
        return DOWN
    if top:
        return UP
    return None


def home(jack, src, task=None, before_move=None, prefer=None):
    """Find the real jack position with the limit switches and make the saved state match it.

    2026-11-16. A pressed switch -> no motion. Neither pressed (jack somewhere in the middle, e.g. a
    move was cut off) -> drive to a switch: in the direction of the interrupted move (MOVING_UP /
    last move UP -> up to the top switch, MOVING_DOWN / DOWN -> bottom switch), or `prefer`,
    default DOWN (the safe direction). Returns the new state (UP/DOWN); raises RuntimeError.
    """
    sw = switches(jack)
    old = read_state()
    if sw is None:
        raise RuntimeError('ESP32 firmware has no limit switches (needs v5) - cannot home')
    where = switch_state(sw)
    if where == 'FAULT':
        write_state(UNKNOWN)
        log('HOME FAILED', state=UNKNOWN, src=src, task=task, switches='top=1 bot=1',
            reason='both limit switches read pressed - wiring fault (open wire?)')
        raise RuntimeError('HOME: both limit switches read pressed - check the switch wiring')
    if where in (UP, DOWN):
        write_state(where)
        log('HOME', state=f'{old}->{where}', src=src, task=task,
            by=f'{"top" if where == UP else "bottom"} switch pressed', moved='no')
        return where
    # in the middle: pick the direction
    if prefer in ('UP', 'DOWN'):
        action = prefer
    elif old == MOVING_UP:
        action = 'UP'
    elif old == MOVING_DOWN:
        action = 'DOWN'
    elif old == UNKNOWN and _read_last_move() in ('UP', 'DOWN'):
        action = _read_last_move()
    else:
        action = 'DOWN'
    if before_move is not None:
        veto = before_move()
        if veto:
            log('HOME REFUSED', state=old, src=src, task=task, reason=veto)
            raise RuntimeError(f'HOME refused: {veto}')
    seq = SEQUENCE[action]
    write_state(seq['moving'])
    _write_last_move(action)
    log('HOME start', state=f'{old}->{seq["moving"]}', src=src, task=task,
        cmd=f'{seq["dir"]} until {"top" if action == "UP" else "bottom"} switch, cap {seq["secs"]}s {seq["duty"]}%')
    t0 = time.monotonic()
    try:
        reply = jack.move(seq['dir'], seq['secs'], seq['duty'])
    except BaseException as e:
        write_state(UNKNOWN)
        log('HOME FAILED', state=UNKNOWN, src=src, task=task, error=str(e) or type(e).__name__)
        raise RuntimeError(f'HOME failed: {e or type(e).__name__} - jack state now UNKNOWN') from e
    if not (reply.startswith(f'DONE {seq["dir"]}') and 'LIMIT' in reply.split()):
        write_state(UNKNOWN)
        log('HOME FAILED', state=UNKNOWN, src=src, task=task, reply=reply,
            reason='limit switch not reached within the cap')
        raise RuntimeError(f'HOME: switch not reached ({reply!r}) - jack state now UNKNOWN')
    write_state(seq['to'])
    log('HOME done', state=seq['to'], src=src, task=task, took=f'{time.monotonic() - t0:.2f}s')
    return seq['to']


def check_legal(action, state=None):
    """None if `action` ('UP'/'DOWN') is allowed from the current state, else the reason."""
    state = read_state() if state is None else state
    seq = SEQUENCE[action]
    if state == seq['from']:
        return None
    if state == seq['to']:
        return f'jack already {"UP" if state == UP else "DOWN"} (state={state}) - refusing {action}'
    return f'jack state is {state} - refusing {action} (check the jack, then jack_ctl.py set-state 0|1)'


class JackLock:
    """Exclusive ownership of the ESP32 (jack_server holds it for its whole life)."""

    def __init__(self, owner):
        self.owner = owner
        self.fd = None

    def acquire(self):
        self.fd = os.open(LOCK_FILE, os.O_RDWR | os.O_CREAT, 0o644)
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            holder = os.read(self.fd, 200).decode(errors='replace').strip() or 'another program'
            os.close(self.fd)
            self.fd = None
            raise JackBusy(f'the jack is in use by {holder} - stop it first '
                           f'(jack_server: use the ROS services instead)')
        os.ftruncate(self.fd, 0)
        os.write(self.fd, f'{self.owner} pid={os.getpid()} host={socket.gethostname()}\n'.encode())
        return self

    def release(self):
        if self.fd is not None:
            try:
                os.ftruncate(self.fd, 0)
                fcntl.flock(self.fd, fcntl.LOCK_UN)
            finally:
                os.close(self.fd)
                self.fd = None

    def __enter__(self):
        return self.acquire()

    def __exit__(self, *exc):
        self.release()


def run_sequence(jack, action, src, force=False, task=None, before_move=None):
    """Do the full UP/DOWN sequence with the state rules. `jack` is an open Esp32Jack.

    Returns the new state; raises RuntimeError with the reason when refused or failed
    (the state is then left as it was for a refusal, UNKNOWN for a failure).
    """
    seq = SEQUENCE[action]
    state = read_state()
    # 2026-11-16: with limit switches the switches are the truth. If the saved state is not a clean
    # 0/1 or disagrees with the switches (UNKNOWN, MOVING_*, jack moved by hand...), home first.
    if not force:
        sw = switches(jack)
        if sw is not None and (state not in (UP, DOWN) or switch_state(sw) != state):
            log(f'{action} needs HOME', state=state, src=src, task=task, switches=f'top={sw[0]} bot={sw[1]}')
            state = home(jack, src, task=task, before_move=before_move)
            if state == seq['to']:
                log(f'{action} done', state=state, src=src, task=task, note='jack was already there (found by homing)')
                return state
    reason = check_legal(action, state)
    if reason and not force:
        log(f'{action} REFUSED', state=state, src=src, task=task, reason=reason)
        raise RuntimeError(reason)
    if reason and force:
        log(f'{action} FORCED', state=state, src=src, task=task, reason=reason)
    if before_move is not None:
        veto = before_move()
        if veto:
            log(f'{action} REFUSED', state=state, src=src, task=task, reason=veto)
            raise RuntimeError(veto)

    write_state(seq['moving'])
    _write_last_move(action)
    log(f'{action} start', state=f'{state}->{seq["moving"]}', src=src, task=task,
        cmd=f'{seq["dir"]} {seq["secs"]}s {seq["duty"]}%')
    t0 = time.monotonic()
    try:
        reply = jack.move(seq['dir'], seq['secs'], seq['duty'])
    except BaseException as e:
        write_state(UNKNOWN)
        log(f'{action} FAILED', state=UNKNOWN, src=src, task=task,
            error=str(e) or type(e).__name__, after=f'{time.monotonic() - t0:.2f}s')
        raise RuntimeError(f'{action} failed: {e or type(e).__name__} - jack state now UNKNOWN') from e
    if not reply.startswith(f'DONE {seq["dir"]}'):
        write_state(UNKNOWN)
        log(f'{action} FAILED', state=UNKNOWN, src=src, task=task, reply=reply)
        raise RuntimeError(f'{action}: unexpected ESP32 reply {reply!r} - jack state now UNKNOWN')
    if 'TIMEOUT' in reply.split():
        write_state(UNKNOWN)
        log(f'{action} FAILED', state=UNKNOWN, src=src, task=task, reply=reply,
            reason='limit switch not reached within the cap')
        raise RuntimeError(f'{action}: limit switch not reached within {seq["secs"]} s - '
                           f'check the jack and the switch; jack state now UNKNOWN')
    write_state(seq['to'])
    log(f'{action} done', state=seq['to'], src=src, task=task,
        took=f'{time.monotonic() - t0:.2f}s')
    return seq['to']
