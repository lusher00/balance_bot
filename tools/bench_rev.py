#!/usr/bin/env python3
"""RoboClaw braking-quadrant bench test.

Talks packet-serial straight to the controller: drives one motor (or both)
at +duty for `ms`, flips to -duty for `ms`, then coasts, sampling speed,
current, bus voltage and the error/warning word every 10 ms. Writes a CSV
and prints the numbers that answer "does the controller brake when the
duty opposes rotation?".

WHEELS OFF THE GROUND. The balance_bot service owns the UART, so:

    sudo systemctl stop balance_bot
    sudo python3 tools/bench_rev.py --motor 2 --duty 0.5 --ms 2000
    sudo python3 tools/bench_rev.py --motor 2 --duty 0.5 --ms 2000 --amps 15
    sudo systemctl start balance_bot

--amps changes the controller's max-current limit for the run only and
restores the previous value on exit (also on Ctrl-C). Motor 1 = right,
motor 2 = left, as wired on this bot. Nothing is written to NVM.
"""
import argparse, os, select, signal, struct, sys, termios, time

ADDR = 0x80
DEBUG = False

def crc16(data):
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc

class Claw:
    def __init__(self, port, baud):
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        a = termios.tcgetattr(self.fd)
        a[0] = 0; a[1] = 0; a[3] = 0
        a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        b = getattr(termios, 'B%d' % baud)
        a[4] = b; a[5] = b
        termios.tcsetattr(self.fd, termios.TCSANOW, a)
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        self.fails = 0

    def _rx(self, n, timeout=0.10):
        buf = b''
        end = time.monotonic() + timeout
        while len(buf) < n:
            left = end - time.monotonic()
            if left <= 0:
                break
            r, _, _ = select.select([self.fd], [], [], left)
            if r:
                try:
                    buf += os.read(self.fd, n - len(buf))
                except BlockingIOError:
                    pass
        return buf

    def write(self, cmd, payload=b''):
        pkt = bytes([ADDR, cmd]) + payload
        pkt += struct.pack('>H', crc16(pkt))
        termios.tcflush(self.fd, termios.TCIFLUSH)
        os.write(self.fd, pkt)
        ack = self._rx(1)
        ok = ack == b'\xff'
        if DEBUG and not ok:
            print('  [cmd %d] no ack, got %s' % (cmd, ack.hex() or 'nothing'))
        self.fails = 0 if ok else self.fails + 1
        return ok

    def read(self, cmd, n):
        hdr = bytes([ADDR, cmd])
        termios.tcflush(self.fd, termios.TCIFLUSH)
        os.write(self.fd, hdr)
        rx = self._rx(n + 2)
        if len(rx) != n + 2 or crc16(hdr + rx[:n]) != struct.unpack('>H', rx[n:])[0]:
            if DEBUG:
                print('  [cmd %d] expected %d bytes, got %d: %s' % (cmd, n + 2, len(rx), rx.hex() or 'nothing'))
            self.fails += 1
            self._drain()
            return None
        self.fails = 0
        return rx[:n]

    def _drain(self):
        # A reply that arrived late (or was the wrong length) would otherwise
        # be read as the start of the next reply. Wait it out and discard.
        time.sleep(0.03)
        termios.tcflush(self.fd, termios.TCIFLUSH)

    def read_var(self, cmd, sizes):
        # Reply length differs between firmware versions: try each candidate
        # length against the CRC. Does not count toward self.fails.
        hdr = bytes([ADDR, cmd])
        termios.tcflush(self.fd, termios.TCIFLUSH)
        os.write(self.fd, hdr)
        rx = self._rx(max(sizes) + 2)
        for n in sizes:
            if len(rx) >= n + 2 and crc16(hdr + rx[:n]) == struct.unpack('>H', rx[n:n + 2])[0]:
                return rx[:n]
        if DEBUG:
            print('  [cmd %d] no length in %s matched the CRC; raw (%d): %s' % (cmd, sizes, len(rx), rx.hex() or 'nothing'))
        self._drain()
        return None

    # --- commands used here ---
    def duty(self, motor, d):           # d in -1..1
        raw = int(max(-1.0, min(1.0, d)) * 32767)
        p = struct.pack('>h', raw)
        if motor == 1:   return self.write(32, p)
        if motor == 2:   return self.write(33, p)
        return self.write(34, p + p)      # both

    def speed_cmd(self, motor, qpps):   # closed-loop velocity, signed
        p = struct.pack('>i', int(qpps))
        if motor == 1:   return self.write(35, p)
        if motor == 2:   return self.write(36, p)
        return self.write(37, p + p)

    def set_vel_pid(self, motor, kp, ki, kd, qpps):
        p = struct.pack('>IIII', int(kd * 65536), int(kp * 65536), int(ki * 65536), int(qpps))
        return self.write(28 if motor == 1 else 29, p)

    def duty_accel(self, motor, d, accel):   # signed duty with explicit accel (cmd 52/53/54)
        raw = int(max(-1.0, min(1.0, d)) * 32767)
        p = struct.pack('>hI', raw, int(accel))
        if motor == 1:   return self.write(52, p)
        if motor == 2:   return self.write(53, p)
        return self.write(54, struct.pack('>hIhI', raw, int(accel), raw, int(accel)))

    def get_default_duty_accels(self):  # cmd 81: M1 accel(4) M2 accel(4)
        r = self.read_var(81, (8, 4, 2))
        return None if r is None else r.hex()

    def set_default_duty_accel(self, motor, accel):   # cmd 68/69
        return self.write(68 if motor == 1 else 69, struct.pack('>I', int(accel)))

    def speed(self, motor):             # qpps, signed
        r = self.read(18 if motor == 1 else 19, 5)
        return None if r is None else struct.unpack('>i', r[:4])[0]

    def currents(self):                 # amps (m1, m2); negative = regen
        r = self.read(49, 4)
        if r is None: return (None, None)
        a, b = struct.unpack('>hh', r)
        return (a / 100.0, b / 100.0)

    def vbatt(self):
        r = self.read(24, 2)
        return None if r is None else struct.unpack('>H', r)[0] / 10.0

    def error(self):
        r = self.read_var(90, (4, 2, 1))
        return None if r is None else int.from_bytes(r, 'big')

    def version(self):
        hdr = bytes([ADDR, 21])
        termios.tcflush(self.fd, termios.TCIFLUSH)
        os.write(self.fd, hdr)
        rx = self._rx(48, 0.2)
        return rx.split(b'\n')[0].decode('ascii', 'replace').strip() if rx else '?'

    extra59 = b''

    def get_main_voltages(self):        # (min, max) volts
        # v4.2.8 answers with 5 data bytes: min(2) max(2) + one more byte.
        r = self.read_var(59, (5, 4, 6, 8))
        if r is None or len(r) < 4: return (None, None)
        self.extra59 = r[4:]
        a, b = struct.unpack('>HH', r[:4])
        if DEBUG and r[4:]:
            print('  [cmd 59] extra byte(s): %s' % r[4:].hex())
        return (a / 10.0, b / 10.0)

    def set_main_voltages(self, vmin, vmax):
        p = struct.pack('>HH', int(vmin * 10), int(vmax * 10))
        for payload in (p, p + (self.extra59 or b'\x00'), p + b'\x00\x00'):
            if self.write(57, payload):
                if DEBUG:
                    print('  [cmd 57] acked with %d-byte payload %s' % (len(payload), payload.hex()))
                return True
        return False

    # PWM mode, cmd 148 set / 149 get: 0 = locked antiphase, 1 = sign
    # magnitude. Not stored to NVM by this script. In sign-magnitude the
    # bridge freewheels during the off part of each cycle, so reverse duty on
    # a spinning motor brakes weakly; locked antiphase drives both directions
    # every cycle (full four-quadrant, regenerative braking).
    PWM_MODES = {0: 'locked antiphase', 1: 'sign magnitude'}
    def get_pwm_mode(self):
        r = self.read(149, 1)
        return None if r is None else r[0]

    def set_pwm_mode(self, mode):
        return self.write(148, bytes([int(mode)]))

    def get_max_current(self, motor):   # amps
        r = self.read(135 if motor == 1 else 136, 8)
        return None if r is None else struct.unpack('>I', r[:4])[0] / 100.0

    def set_max_current(self, motor, amps):
        p = struct.pack('>II', int(amps * 100), 0)
        return self.write(133 if motor == 1 else 134, p)

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default='/dev/ttyS1')
    ap.add_argument('--baud', type=int, default=460800)
    ap.add_argument('--motor', default='2', choices=['1', '2', 'both'], help='1=right 2=left')
    ap.add_argument('--duty', type=float, default=0.5)
    ap.add_argument('--ms', type=int, default=2000, help='length of each phase')
    ap.add_argument('--rev', type=float, default=None, help='reverse-phase duty magnitude (default: same as --duty)')
    ap.add_argument('--amps', type=float, default=0.0, help='temporary max-current limit for this run (0 = leave as is)')
    ap.add_argument('--vmain', default=None, help='MIN:MAX main-battery voltage limits for this run, e.g. 7:16 (0 = leave as is)')
    ap.add_argument('--mode', default='duty', choices=['duty', 'speed'],
                    help="duty: signed duty (cmd 32/33/34). speed: the controller's velocity loop "
                         "(cmd 35/36/37), +/-qpps target instead of +/-duty")
    ap.add_argument('--qpps', type=int, default=800, help='speed-mode target')
    ap.add_argument('--accel', type=int, default=None,
                    help='duty mode: use the duty-with-acceleration command (cmd 52/53/54) with this accel value instead of plain duty')
    ap.add_argument('--out', default=None)
    ap.add_argument('--pwm', type=int, choices=(0, 1), default=None,
                    help='PWM mode for this run: 0 locked antiphase, 1 sign magnitude (restored on exit)')
    ap.add_argument('--debug', action='store_true')
    args = ap.parse_args()
    global DEBUG
    DEBUG = args.debug

    duty = max(0.05, min(0.8, abs(args.duty)))
    ms = max(200, min(5000, args.ms))
    motor = 0 if args.motor == 'both' else int(args.motor)
    probe = 2 if motor == 0 else motor           # which speed register to sample
    # /tmp on the bot: nothing is kept on the bot. The "pull bench runs" task
    # copies these to recordings/ on the Mac.
    out = args.out or os.path.join('/tmp', 'bench_rev_%s_%s_m%s_d%.2f_r%s_a%g.csv' % (time.strftime('%Y%m%d_%H%M%S'), args.mode, args.motor, duty,
                                                                  'same' if args.rev is None else '%.2f' % abs(args.rev), args.amps))

    c = Claw(args.port, args.baud)
    print('firmware:', c.version())
    saved = {m: c.get_max_current(m) for m in (1, 2)}
    v = c.vbatt()
    print('max current before: M1 %s A  M2 %s A   vbatt %s V' % (saved[1], saved[2], v))
    if saved[1] is None or v is None:
        print('no reply from the controller -- is balance_bot stopped? right port/baud?')
        sys.exit(1)
    print('default duty accels (cmd 81 raw): %s' % c.get_default_duty_accels())
    pm = c.get_pwm_mode()
    print('pwm mode: %s' % ('?' if pm is None else '%d (%s)' % (pm, Claw.PWM_MODES.get(pm, 'unknown'))))
    if args.pwm is not None:
        ok = c.set_pwm_mode(args.pwm)
        pm2 = c.get_pwm_mode()
        print('pwm mode for this run: %d  ack=%s  readback %s' % (args.pwm, ok, pm2))
    vmn, vmx = c.get_main_voltages()
    print('main voltage limits before: min %s V  max %s V' % (vmn, vmx))
    if args.vmain:
        lo, hi = (float(x) for x in args.vmain.split(':'))
        ok = c.set_main_voltages(lo, hi)
        print('main voltage limits for this run: %s:%s  ack=%s  readback %s' % (lo, hi, ok, c.get_main_voltages()))
    e = c.error()
    print('error word: %s' % ('?' if e is None else '0x%08X' % e))
    if e is not None and (e & 0x1):
        print('E-STOP is asserted: the controller will ignore drive commands. '
              'Clear it first (roboclaw_reset.py + estop_clear.sh), then rerun.')
        sys.exit(1)
    if e is not None and (e & 0xC0):
        print('driver fault bit set (0x%08X); not driving.' % e)
        sys.exit(1)

    def restore(*_):
        for _ in range(3):
            c.duty(0, 0.0)
        if args.amps > 0:
            for m in (1, 2):
                if saved[m]:
                    c.set_max_current(m, saved[m])
            print('max current restored: M1 %s A  M2 %s A' % (c.get_max_current(1), c.get_max_current(2)))
        if args.pwm is not None and pm is not None:
            c.set_pwm_mode(pm)
            print('pwm mode restored: %s' % c.get_pwm_mode())
        if args.vmain and vmn is not None:
            c.set_main_voltages(vmn, vmx)
            print('main voltage limits restored: %s' % (c.get_main_voltages(),))
    signal.signal(signal.SIGINT, lambda *a: (restore(), sys.exit(1)))

    if args.amps > 0:
        for m in (1, 2):
            c.set_max_current(m, args.amps)
        print('max current for this run: M1 %s A  M2 %s A' % (c.get_max_current(1), c.get_max_current(2)))

    if args.mode == 'speed':
        # Same velocity PID the bot uses (claw_kp 15 ki 2 kd 0.5), RAM only.
        for m in ((1, 2) if motor == 0 else (motor,)):
            print('vel pid M%d: ack=%s' % (m, c.set_vel_pid(m, 15.0, 2.0, 0.5, max(args.qpps, 1000))))
        drive = lambda mot, d: c.speed_cmd(mot, 0 if d == 0 else (args.qpps if d > 0 else -args.qpps))
    elif args.accel is not None:
        drive = lambda mot, d: c.duty_accel(mot, d, args.accel)
    else:
        drive = c.duty

    rows = []
    t0 = time.monotonic()
    rduty = duty if args.rev is None else max(0.02, min(0.8, abs(args.rev)))
    phases = [('fwd', duty, ms / 1000.0), ('rev', -rduty, ms / 1000.0), ('coast', 0.0, 0.6)]
    vb = v
    err = None
    n = 0
    for name, d, dur in phases:
        ok = c.duty(motor, 0.0) if (name == 'coast') else drive(motor, d)
        e = c.error()
        print('%-5s duty %+.2f  ack=%s  error word %s' % (name, d, ok, '?' if e is None else '0x%08X' % e))
        p0 = time.monotonic()
        while time.monotonic() - p0 < dur:
            tick = time.monotonic()
            sp = c.speed(probe)
            a1, a2 = c.currents()
            if name == 'rev' or n % 10 == 0:
                vb = c.vbatt()
            if n % 10 == 0:
                err = c.error()
            rows.append((tick - t0, name, d, sp, a1, a2, vb, err))
            n += 1
            if c.fails >= 5:
                print('serial failing, aborting'); break
            rem = 0.010 - (time.monotonic() - tick)
            if rem > 0: time.sleep(rem)
    restore()

    with open(out, 'w') as f:
        f.write('t,phase,duty,speed_qpps,amps_m1,amps_m2,vbatt,error_word\n')
        for r in rows:
            f.write('%.3f,%s,%.3f,%s,%s,%s,%s,%s\n' % (r[0], r[1], r[2],
                    '' if r[3] is None else r[3], '' if r[4] is None else '%.2f' % r[4],
                    '' if r[5] is None else '%.2f' % r[5], '' if r[6] is None else '%.1f' % r[6],
                    '' if r[7] is None else '0x%08X' % r[7]))
    print('wrote', out, '(%d samples)' % len(rows))

    # --- summary ---
    ai = 3 + probe                     # amps column for the probed motor (4=m1, 5=m2)
    fwd = [r for r in rows if r[1] == 'fwd' and r[3] is not None]
    rev = [r for r in rows if r[1] == 'rev' and r[3] is not None]
    coast = [r for r in rows if r[1] == 'coast' and r[3] is not None]
    if not fwd or not rev:
        print('not enough samples'); return
    v_end = fwd[-1][3]
    print('end of fwd phase: %d qpps, %.2f A' % (v_end, fwd[-1][ai] or 0))
    t_rev = rev[0][0]
    cross = next((r for r in rev if (r[3] == 0) or (r[3] * v_end < 0)), None)
    first = [r for r in rev if r[0] - t_rev < 0.2 and r[ai] is not None]
    mean_a = sum(r[ai] for r in first) / len(first) if first else float('nan')
    peak_a = max((abs(r[ai]) for r in first), default=float('nan'))
    print('reversal: speed crossed zero after %s   amps in first 200 ms: mean %.2f, peak %.2f'
          % ('%.0f ms' % ((cross[0] - t_rev) * 1000) if cross else 'NEVER within %d ms' % ms, mean_a, peak_a))
    if v_end == 0:
        print('motor did not turn in the fwd phase: nothing to test. '
              'E-stop, driver fault, or the wrong channel.')
        return
    if cross and cross[0] > t_rev:
        decel_rev = abs(v_end) / (cross[0] - t_rev)
        print('  decel under reverse duty: %.0f qpps/s' % decel_rev)
    if len(coast) > 5:
        dv = abs(coast[0][3]) - abs(coast[-1][3])
        dt = coast[-1][0] - coast[0][0]
        if dt > 0 and coast[0][3] != 0:
            print('  decel coasting (duty 0):  %.0f qpps/s  (from %d qpps)' % (dv / dt, coast[0][3]))
    vbs = [r[6] for r in rev if r[6] is not None]
    vbf = [r[6] for r in fwd if r[6] is not None]
    if vbs and vbf:
        print('  bus during fwd: %.1f-%.1f V   during reversal: %.1f-%.1f V' % (min(vbf), max(vbf), min(vbs), max(vbs)))
    words = sorted({r[7] for r in rev if r[7]})
    if words:
        print('  error/warning words seen during reversal: %s' % ', '.join('0x%08X' % w for w in words))
    # The comparison that decides it. Reverse duty on a spinning wheel puts
    # the applied voltage PLUS the back-EMF across the winding, so the torque
    # slowing it should be at least the torque that spun it up from rest at
    # the same duty. Both measured over half the speed range: spin-up 0 -> 50 %
    # of the fwd speed, reversal 100 % -> 50 %. Current is not used: the
    # controller's sensor may not report current flowing back to the supply.
    half = abs(v_end) / 2.0
    t_fwd = fwd[0][0]
    up = next((r for r in fwd if abs(r[3]) >= half), None)
    dn = next((r for r in rev if abs(r[3]) <= half or r[3] * v_end < 0), None)
    acc_up = half / (up[0] - t_fwd) if up and up[0] > t_fwd else None
    acc_dn = half / (dn[0] - t_rev) if dn and dn[0] > t_rev else None
    if acc_up:
        print('  spin-up from rest, 0 -> %d qpps:   %.0f qpps/s  (%.0f ms)' % (half, acc_up, half / acc_up * 1000))
    if acc_dn:
        print('  reversal, %d -> %d qpps:         %.0f qpps/s  (%.0f ms)' % (abs(v_end), half, acc_dn, half / acc_dn * 1000))
    if acc_up and acc_dn:
        ratio = acc_dn / acc_up
        print('  reversal / spin-up: %.2f   (>= 1 expected if braking works)' % ratio)
        print('verdict: ' + ('braking works' if ratio >= 0.9
                             else 'braking weaker than driving' if ratio >= 0.5
                             else 'little or no braking'))
    else:
        print('verdict: inconclusive (speed never reached the half-way mark)')

if __name__ == '__main__':
    main()
