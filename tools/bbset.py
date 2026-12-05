#!/usr/bin/env python3
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
"""
bbset.py -- change tuning values on the running bot from a terminal, live.

Talks to the same WebSocket the HUD uses (server.js, port 8675). Every change
takes effect immediately and the bot saves it to its config, exactly as if the
HUD had sent it. Standard library only.

    tools/bbset.py pos yield_damp_gain=1.0             position / push-yield keys
    tools/bbset.py pos vel_scale_stop=4.5 pos_ki=0.001 several at once
    tools/bbset.py trim 1.43                           balance trim (theta_offset)
    tools/bbset.py pid pitch 0.14 0.035 0.01           kp ki kd -- all three required
    tools/bbset.py pid yaw 0.004 0.002 0.001
    tools/bbset.py gyro_scale 2.1                      yaw gyro scale
    tools/bbset.py --dry pos yield_damp_gain=1.0       print the JSON, send nothing

Host defaults to boneblue-0.local; override with --host or BBOT_HOST.

Deliberately NOT here: arm, mode, kick, nudge, or anything else that moves the
robot. This tool changes numbers only.

pid needs all three gains because set_pid treats a missing gain as 0.
"""
import argparse, base64, json, os, socket, sys

POS_INT = {"zone_a", "zone_b", "zone_c", "vel_src", "stopped_vel", "pos_deadband",
           "hold_after_oob_ms", "yield_ms", "yield_err_ticks", "back_to_spot",
           "drive_mode", "runaway_limit", "lead_max"}
POS_FLOAT = {"scale_a", "scale_b", "scale_c", "scale_d", "vel_scale_stop", "vel_damp_fc",
             "vel_damp_max", "pos_ki", "pos_i_max", "vel_scale_move", "vel_scale_turning",
             "yield_damp_gain", "max_correction", "max_angle_rate", "drive_rate",
             "return_rate", "return_accel"}


def build(args):
    kind, rest = args[0], args[1:]
    if kind == "pos":
        if not rest:
            sys.exit("pos needs key=value pairs")
        msg = {"type": "set_pos_config"}
        for kv in rest:
            k, sep, v = kv.partition("=")
            if not sep:
                sys.exit("bad pair %r (want key=value)" % kv)
            if k in POS_INT:
                msg[k] = int(v)
            elif k in POS_FLOAT:
                msg[k] = float(v)
            else:
                sys.exit("unknown position key %r. Known: %s" %
                         (k, ", ".join(sorted(POS_INT | POS_FLOAT))))
        return msg
    if kind == "trim" and len(rest) == 1:
        return {"type": "set_theta_offset", "value": float(rest[0])}
    if kind == "gyro_scale" and len(rest) == 1:
        return {"type": "set_yaw_gyro_scale", "value": float(rest[0])}
    if kind == "pid" and len(rest) == 4 and rest[0] in ("pitch", "yaw"):
        kp, ki, kd = (float(x) for x in rest[1:])
        return {"type": "set_pid", "controller": rest[0], "kp": kp, "ki": ki, "kd": kd}
    sys.exit(__doc__)


def ws_send(host, port, text):
    s = socket.create_connection((host, port), timeout=5)
    key = base64.b64encode(os.urandom(16)).decode()
    s.sendall((f"GET / HTTP/1.1\r\nHost: {host}:{port}\r\nUpgrade: websocket\r\n"
               f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\n"
               "Sec-WebSocket-Version: 13\r\n\r\n").encode())
    buf = b""
    while b"\r\n\r\n" not in buf:
        d = s.recv(4096)
        if not d:
            raise ConnectionError("server closed during handshake")
        buf += d
    if b"101" not in buf.split(b"\r\n")[0]:
        raise ConnectionError("upgrade refused: %s" % buf.split(b"\r\n")[0].decode())
    payload = text.encode()
    mask = os.urandom(4)
    n = len(payload)
    hdr = bytes([0x81]) + (bytes([0x80 | n]) if n < 126 else bytes([0x80 | 126]) + n.to_bytes(2, "big"))
    s.sendall(hdr + mask + bytes(b ^ mask[i % 4] for i, b in enumerate(payload)))
    s.sendall(bytes([0x88, 0x80]) + os.urandom(4))   # close
    s.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default=os.environ.get("BBOT_HOST", "boneblue-0.local"))
    ap.add_argument("--port", type=int, default=8675)
    ap.add_argument("--dry", action="store_true")
    ap.add_argument("cmd", nargs=argparse.REMAINDER)
    a = ap.parse_args()
    if not a.cmd:
        sys.exit(__doc__)
    msg = json.dumps(build(a.cmd), separators=(",", ":"))
    print(msg)
    if a.dry:
        return
    ws_send(a.host, a.port, msg)
    print("sent to %s:%d" % (a.host, a.port))


if __name__ == "__main__":
    main()
