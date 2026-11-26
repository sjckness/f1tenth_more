#!/usr/bin/env python3
"""drive.py - guida manuale da tastiera, da linus, attraverso il gateway dell'auto.

    scripts/car/drive.py                       tunnel ssh verso il gateway dell'Orin, poi guida
    scripts/car/drive.py --url ws://127.0.0.1:8770/ws   un gateway gia' raggiungibile (es. --mock)

Usa la stessa Guida della PWA (src/f1tenth_gateway, f1tenth_gateway/teleop.py): lane /teleop di
ackermann_mux (priorita' 100), un solo pilota, velocita' 0 oppure 0.4..limite (max 1.0 m/s),
retromarcia fino a 0.4 m/s, sterzo max 0.30 rad. Le regole di sicurezza restano tutte sul gateway:
 - il client manda lo stato 20 volte al secondo; se per 250 ms non arriva niente (Wi-Fi, ssh,
   portatile bloccato) il gateway pubblica zero e la guida resta ferma finche' non premi SPAZIO;
 - la Guida e' rifiutata o revocata con E-STOP, missione in corso, stack spento, un altro nodo su
   /teleop (joystick);
 - /safety_stop (hard stop LiDAR, lane di sicurezza del BT) vince sempre sulla tastiera.
Velocita' e sterzo restano impostati (un terminale non sa se un tasto e' ancora premuto): non
servono due tasti insieme. Questo NON e' l'arresto di emergenza primario: tieni a portata il
radiocomando o l'interruttore fisico.

Tasti:  Invio   prendi la guida            r       rilascia la guida
        su / w  piu' veloce (0 -> 0.4 -> +0.1) giu' / s  piu' lento, poi retromarcia
        sx / a  sterzo a sinistra            dx / d  sterzo a destra       c  sterzo al centro
        SPAZIO  STOP (velocita' 0, riarma dopo il watchdog)               q        esci

Rete: un tunnel `ssh -L` verso 127.0.0.1:8770 dell'Orin (host e utente da tools/core/config.env,
F1T_ORIN_HOST / F1T_ORIN_USER, o --host / --user). Il token del gateway e' letto via ssh da
~/.config/f1tenth_gateway/env dell'Orin (o da F1T_GATEWAY_TOKEN) e non viene mai stampato.
Serve il pacchetto Python `websockets`: se manca, lo script si rilancia con il venv del gateway
(~/.local/share/f1tenth_gateway/venv), altrimenti dice come installarlo.
"""

import argparse
import curses
import json
import os
import socket
import subprocess
import sys
import threading
import time

_HERE = os.path.dirname(os.path.abspath(__file__))
_REPO = os.path.abspath(os.path.join(_HERE, '..', '..'))
_GATEWAY_VENV_PY = os.path.expanduser('~/.local/share/f1tenth_gateway/venv/bin/python')

try:
    from websockets.exceptions import ConnectionClosed
    from websockets.sync.client import connect
except ImportError:
    # Not by interpreter path: the venv's python is a symlink to the system one.
    if os.path.exists(_GATEWAY_VENV_PY) and not os.environ.get('F1T_DRIVE_REEXEC'):
        os.environ['F1T_DRIVE_REEXEC'] = '1'
        os.execv(_GATEWAY_VENV_PY, [_GATEWAY_VENV_PY, os.path.abspath(__file__), *sys.argv[1:]])
    sys.exit("drive.py: manca il pacchetto Python 'websockets' (>= 12). "
             'Installa: python3 -m pip install --user websockets, oppure crea il venv del '
             'gateway (src/f1tenth_gateway/README.md, passo 2).')

SEND_HZ = 20.0          # teleop messages; the gateway's watchdog is 250 ms, its cap 50/s
PING_S = 0.5            # the gateway drops a client silent for lost_after_s (1.5 s)
SPEED_STEP = 0.1
STEER_STEP = 0.1        # of the -1..1 stick, times max_steer_rad (0.30): 0.03 rad


# ---- the command model (pure) -------------------------------------------------------------------

def speed_up(v, cfg):
    """Next target speed up: reverse towards 0, 0 -> min_speed, then +step up to max."""
    if v < 0.0:
        return min(0.0, round(v + SPEED_STEP, 2))
    if v == 0.0:
        return cfg['min_speed_mps']
    return min(cfg['max_speed_mps'], round(v + SPEED_STEP, 2))


def speed_down(v, cfg):
    """Next target speed down: forward towards 0 (below min_speed is 0), then reverse."""
    if v > 0.0:
        nxt = round(v - SPEED_STEP, 2)
        return nxt if nxt >= cfg['min_speed_mps'] else 0.0
    if cfg['max_reverse_speed_mps'] <= 0.0:
        return 0.0
    return max(-cfg['max_reverse_speed_mps'], round(v - SPEED_STEP, 2))


def stick(v, cfg):
    """(thr, limit) that make the gateway's speed_for() give speed v.

    Forward: thr 1 with limit v (min_speed + 1 * (limit - min_speed) = limit).
    Reverse: |v| = frac * min(max_reverse, limit), frac = (-thr - deadzone) / (1 - deadzone).
    """
    dz, vmax = cfg['deadzone'], cfg['max_speed_mps']
    if v > 0.0:
        return 1.0, min(max(v, cfg['min_speed_mps']), vmax)
    if v < 0.0:
        cap = min(cfg['max_reverse_speed_mps'], vmax)
        frac = min(1.0, -v / cap) if cap > 0 else 0.0
        return -(dz + frac * (1.0 - dz)), vmax
    return 0.0, max(cfg['min_speed_mps'], min(cfg['default_limit_mps'], vmax))


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


# ---- network ------------------------------------------------------------------------------------

def _config_env():
    """F1T_ORIN_HOST / F1T_ORIN_USER from tools/core/config.env (KEY=VALUE lines)."""
    out = {}
    try:
        with open(os.path.join(_REPO, 'tools', 'core', 'config.env')) as fh:
            for line in fh:
                key, sep, value = line.split('#', 1)[0].strip().partition('=')
                if sep and key in ('F1T_ORIN_HOST', 'F1T_ORIN_USER'):
                    out[key] = value.strip().strip('"\'')
    except OSError:
        pass
    return out


def _ssh_base(target):
    return ['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5',
            '-o', 'ServerAliveInterval=2', '-o', 'ServerAliveCountMax=3', target]


def fetch_token(target):
    if os.environ.get('F1T_GATEWAY_TOKEN'):
        return os.environ['F1T_GATEWAY_TOKEN']
    cmd = _ssh_base(target) + ["sed -n 's/^F1T_GATEWAY_TOKEN=//p' ~/.config/f1tenth_gateway/env"]
    res = subprocess.run(cmd, capture_output=True, text=True, timeout=20)
    token = res.stdout.strip().strip('"\'')
    if res.returncode != 0 or not token:
        sys.exit(f'drive.py: token del gateway non letto da {target} '
                 f'(~/.config/f1tenth_gateway/env): {res.stderr.strip() or "vuoto"}')
    return token


def _free_port():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def open_tunnel(target, remote_port):
    port = _free_port()
    proc = subprocess.Popen(
        _ssh_base(target)[:-1] + ['-N', '-o', 'ExitOnForwardFailure=yes',
                                  '-L', f'127.0.0.1:{port}:127.0.0.1:{remote_port}', target],
        stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    deadline = time.monotonic() + 15.0
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            sys.exit(f'drive.py: tunnel ssh verso {target} fallito: '
                     f'{proc.stderr.read().decode(errors="replace").strip()}')
        try:
            with socket.create_connection(('127.0.0.1', port), timeout=0.5):
                return proc, f'ws://127.0.0.1:{port}/ws'
        except OSError:
            time.sleep(0.2)
    proc.terminate()
    sys.exit(f'drive.py: tunnel ssh verso {target} non pronto in 15 s')


class Link:
    """The WebSocket to the gateway: a receiver thread and a locked send()."""

    def __init__(self, url, token):
        self.ws = connect(url, open_timeout=5, close_timeout=2)
        self.ws.send(json.dumps({'type': 'auth', 'token': token}))
        hello = json.loads(self.ws.recv(timeout=5))
        if hello.get('type') != 'hello':
            raise RuntimeError(f'risposta inattesa del gateway: {hello.get("type")}')
        t = hello.get('teleop') or {}
        self.cfg = {'min_speed_mps': float(t.get('min_speed_mps', 0.4)),
                    'max_speed_mps': float(t.get('max_speed_mps', 1.0)),
                    'default_limit_mps': float(t.get('default_limit_mps', 0.6)),
                    'deadzone': float(t.get('deadzone', 0.15)),
                    'max_steer_rad': float(t.get('max_steer_rad', 0.30)),
                    'watchdog_s': float(t.get('watchdog_s', 0.25)),
                    'max_reverse_speed_mps': float(t.get('max_reverse_speed_mps', 0.4))}
        self.mock = bool(hello.get('mock'))
        self.lock = threading.Lock()
        self.alive = True
        self.closed_why = None
        self.drive_state = 'none'       # none | granted | refused | busy | tripped | revoked
        self.drive_reason = None
        self.tel = {}
        self.status = {}
        self.rtt_ms = None
        self.events = []
        threading.Thread(target=self._rx, daemon=True).start()

    def send(self, msg):
        try:
            self.ws.send(json.dumps(msg))
        except ConnectionClosed as exc:
            self._lost(f'chiusa ({exc.rcvd.code if exc.rcvd else "?"})')

    def _lost(self, why):
        with self.lock:
            if self.alive:
                self.alive, self.closed_why = False, why

    def _rx(self):
        while self.alive:
            try:
                msg = json.loads(self.ws.recv())
            except ConnectionClosed as exc:
                self._lost(f'chiusa dal gateway ({exc.rcvd.code if exc.rcvd else "?"})')
                return
            except Exception as exc:  # noqa: BLE001
                self._lost(f'errore: {exc}')
                return
            kind = msg.get('type')
            with self.lock:
                if kind == 'drive':
                    self.drive_state, self.drive_reason = msg.get('state'), msg.get('reason')
                elif kind == 'telemetry':
                    self.tel = msg
                elif kind == 'status':
                    self.status = msg
                elif kind == 'pong' and isinstance(msg.get('t'), (int, float)):
                    self.rtt_ms = (time.time() - msg['t']) * 1000.0
                elif kind == 'event':
                    self.events = (self.events + [f'[{msg.get("level")}] {msg.get("text")}'])[-4:]

    def close(self):
        self.alive = False
        try:
            self.ws.close()
        except Exception:  # noqa: BLE001
            pass


# ---- the terminal -------------------------------------------------------------------------------

def _fmt(x, f='{:+.2f}'):
    return '-' if not isinstance(x, (int, float)) else f.format(x)


_ARROWS = {ord('A'): curses.KEY_UP, ord('B'): curses.KEY_DOWN,
           ord('C'): curses.KEY_RIGHT, ord('D'): curses.KEY_LEFT}


def _read_key(stdscr):
    """Return the next key, with arrows decoded even when curses does not.

    curses decodes an arrow only in the form terminfo names (ESC O D for xterm in
    keypad mode); a terminal or a link that sends ESC [ D gives three keys. A
    lone ESC is ignored: it is not a quit key, so a half-read arrow can never
    end the session.
    """
    key = stdscr.getch()
    if key != 27:
        return key
    nxt = stdscr.getch()
    if nxt in (ord('['), ord('O')):
        return _ARROWS.get(stdscr.getch(), -2)
    return -2


def run(stdscr, link, where):
    curses.curs_set(0)
    stdscr.nodelay(True)
    stdscr.keypad(True)
    cfg = link.cfg
    v, steer = 0.0, 0.0             # targets: m/s, stick -1..1
    seq, last_send, last_ping = 0, 0.0, 0.0
    disarm_once = False             # send deadman:false once (STOP / re-arm after the watchdog)
    note = 'Invio: prendi la guida'
    while link.alive:
        key = _read_key(stdscr)
        while key != -1:
            with link.lock:
                state = link.drive_state
            if key in (ord('q'), ord('Q')):
                return 'uscita'
            if key in (10, 13, curses.KEY_ENTER):
                v, steer = 0.0, 0.0
                link.send({'type': 'drive_acquire'})
                note = 'guida richiesta'
            elif key in (ord('r'), ord('R')):
                v, steer = 0.0, 0.0
                link.send({'type': 'drive_release'})
                note = 'guida rilasciata'
            elif key == ord(' '):
                v = 0.0
                disarm_once = True
                note = 'STOP'
            elif key in (curses.KEY_UP, ord('w'), ord('W')):
                v = speed_up(v, cfg)
            elif key in (curses.KEY_DOWN, ord('s'), ord('S')):
                v = speed_down(v, cfg)
            elif key in (curses.KEY_LEFT, ord('a'), ord('A')):
                steer = clamp(round(steer + STEER_STEP, 2), -1.0, 1.0)
            elif key in (curses.KEY_RIGHT, ord('d'), ord('D')):
                steer = clamp(round(steer - STEER_STEP, 2), -1.0, 1.0)
            elif key in (ord('c'), ord('C')):
                steer = 0.0
            if state == 'tripped' and key != ord(' '):
                v = 0.0
            key = _read_key(stdscr)

        now = time.monotonic()
        with link.lock:
            state, reason = link.drive_state, link.drive_reason
        if state in ('tripped', 'revoked', 'refused', 'busy', 'released'):
            v = 0.0
        if state == 'tripped' and disarm_once:
            state = 'granted'
            with link.lock:
                link.drive_state, link.drive_reason = 'granted', None
        if now - last_send >= 1.0 / SEND_HZ and state == 'granted':
            last_send = now
            if disarm_once:
                link.send({'type': 'teleop', 'deadman': False})
                disarm_once = False
            else:
                seq += 1
                thr, limit = stick(v, cfg)
                link.send({'type': 'teleop', 'seq': seq, 'thr': round(thr, 4),
                           'steer': steer, 'deadman': True, 'limit': round(limit, 3)})
        if now - last_ping >= PING_S:
            last_ping = now
            link.send({'type': 'ping', 'id': seq, 't': time.time()})
        _draw(stdscr, link, where, cfg, v, steer, state, reason, note)
        time.sleep(0.01)
    return f'connessione persa: {link.closed_why}'


def _draw(stdscr, link, where, cfg, v, steer, state, reason, note):
    with link.lock:
        tel, rtt, events = dict(link.tel), link.rtt_ms, list(link.events)
    drive = tel.get('drive') or {}
    banner = {
        'granted': 'GUIDA ATTIVA',
        'tripped': "WATCHDOG: la rete si e' fermata. SPAZIO per riarmare (velocita' 0)",
        'revoked': f'GUIDA REVOCATA: {reason}  (Invio per riprenderla)',
        'refused': f'GUIDA RIFIUTATA: {reason}',
        'busy': f'GUIDA OCCUPATA: {reason}',
    }.get(state, 'guida non attiva: Invio per prenderla')
    lines = [
        f' F1TENTH tastiera -> {where}{"  [MOCK]" if link.mock else ""}   '
        f'RTT {_fmt(rtt, "{:.0f}")} ms',
        '',
        f' {banner}',
        '',
        f' obiettivo   velocita\' {v:+.2f} m/s    sterzo {steer * cfg["max_steer_rad"]:+.3f} rad '
        f'({steer * 100:+.0f}%)',
        f' comando     velocita\' {_fmt(drive.get("speed_cmd"))} m/s    sterzo '
        f'{_fmt(drive.get("steer_cmd"), "{:+.3f}")} rad    (gateway)',
        f' auto        misurata {_fmt(tel.get("v_meas"))} m/s    mux: '
        f'{tel.get("cmd_source") or "-"}    E-STOP: '
        f'{"SI" if tel.get("estop_latched") else "no"}',
        '',
        " su/w giu/s velocita'   sx/a dx/d sterzo   c centro   SPAZIO stop",
        ' Invio prendi la guida   r rilascia   q esci',
        '',
        f' {note}',
        *[f' {e}' for e in events],
    ]
    stdscr.erase()
    h, w = stdscr.getmaxyx()
    for i, line in enumerate(lines[:h - 1]):
        attr = curses.A_BOLD if i == 2 else 0
        if i == 2 and state in ('tripped', 'revoked', 'refused') and curses.has_colors():
            attr |= curses.color_pair(1)
        stdscr.addnstr(i, 0, line, w - 1, attr)
    stdscr.refresh()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog=__doc__.split('\n', 2)[2])
    env = _config_env()
    ap.add_argument('--host', default=os.environ.get('F1T_ORIN_HOST',
                                                     env.get('F1T_ORIN_HOST', 'jetson-orin')))
    ap.add_argument('--user', default=os.environ.get('F1T_ORIN_USER',
                                                     env.get('F1T_ORIN_USER', 'fabiocar')))
    ap.add_argument('--gateway-port', type=int, default=8770,
                    help="porta del gateway sull'Orin (listen.port, 8770)")
    ap.add_argument('--url', default=None,
                    help="WebSocket del gateway gia' raggiungibile, senza tunnel "
                         '(es. ws://127.0.0.1:8770/ws per f1tenth_gateway --mock); '
                         'il token da F1T_GATEWAY_TOKEN')
    args = ap.parse_args()

    tunnel = None
    if args.url:
        url, where = args.url, args.url
        token = os.environ.get('F1T_GATEWAY_TOKEN') or sys.exit(
            'drive.py: con --url serve F1T_GATEWAY_TOKEN')
    else:
        target = f'{args.user}@{args.host}'
        where = f'{target} (tunnel ssh)'
        token = fetch_token(target)
        tunnel, url = open_tunnel(target, args.gateway_port)
    link = None
    try:
        try:
            link = Link(url, token)
        except Exception as exc:  # noqa: BLE001
            sys.exit(f'drive.py: gateway non raggiungibile su {url}: {exc}')

        def _ui(stdscr):
            if hasattr(curses, 'set_escdelay'):
                curses.set_escdelay(25)
            if curses.has_colors():
                curses.start_color()
                curses.init_pair(1, curses.COLOR_RED, curses.COLOR_BLACK)
            return run(stdscr, link, where)

        why = curses.wrapper(_ui)
        print(f'drive.py: {why}')
    finally:
        if link is not None:
            # Whatever ended the loop: a zero and the lease back, then close.
            link.send({'type': 'teleop', 'deadman': False})
            link.send({'type': 'drive_release'})
            time.sleep(0.2)
            link.close()
        if tunnel is not None:
            tunnel.terminate()
            try:
                tunnel.wait(timeout=3)
            except subprocess.TimeoutExpired:
                tunnel.kill()


if __name__ == '__main__':
    main()
