# Remote access (Tailscale)

[← back to README](../README.md)

Both HUDs can be opened from the phone anywhere, not only on home Wi-Fi, through
[Tailscale](https://tailscale.com). Nothing is port-forwarded on the router, on
purpose: the dashboard can arm and drive the bot, so it is never exposed to the
internet. Only devices signed in to the tailnet can reach it.

Set up 2026-12-04.

## What is where

| Device | Tailscale name | Tailscale IP | LAN IP | Role |
| --- | --- | --- | --- | --- |
| Raspberry Pi 5 | `rp5-ubuntu` | the Pi's 100.x IP | `192.168.1.126` | tracker HUD; **subnet router** for `192.168.1.0/24` |
| BeagleBone Blue | `boneblue-0` | see `tailscale ip -4` on the Bone | `192.168.1.142` | bot dashboard |
| iPhone | — | — | — | Tailscale app, same account |

The tailnet name is in the admin console. Full MagicDNS names are `rp5-ubuntu.<tailnet>.ts.net`
and `boneblue-0.<tailnet>.ts.net`.

The Pi advertises the home LAN (`192.168.1.0/24`) as a subnet route, so with the
Tailscale app on, the phone can reach any LAN address, including the Bone's,
through the Pi. The Bone also runs Tailscale itself, so it stays reachable
directly even if the Pi is down.

## Ports

| Port | Device | What |
| --- | --- | --- |
| 8888 | Bone | dashboard page (`serve_web.py`) |
| 8675 | Bone | dashboard WebSocket (`server/server.js`) |
| 3141 | Bone | bridge status HTTP (`server/server.js`) |
| 8080 | Pi | tracker HUD, video (`/video`, `/video/N`), Pi panel |
| 8081 | Pi | lidar daemon |
| 8082 | Pi | SLAM bridge (slam_toolbox map + pose, `lds006-lidar-utils/slam`) |

Tailscale carries every port, so nothing per-port has to be opened.

## Home Screen shortcuts (iPhone)

With the Tailscale app on and connected:

| Shortcut | URL |
| --- | --- |
| Tracker HUD | `http://<pi-tailscale-ip>:8080/` |
| Bot HUD | `http://192.168.1.142:8888/` (via the Pi's subnet route), or the Bone's own Tailscale IP on port 8888 |

To add one: open the URL in Safari, Share, **Add to Home Screen**.

### The bot dashboard needs the Pi's address

The bot dashboard pulls video, the Pi panel and lidar from the Pi, using
**Settings → Video Feed → Pi 5 host**. Its default, `rp5-ubuntu.local`, is mDNS
and only resolves on the home LAN. On the phone, set it to the Pi's 100.x IP,
leave *Video Base URL* empty and press **Apply Video URL**.

- The setting is stored per device and per browser (localStorage). Setting it on
  the phone does not change the Mac. A Home Screen web app can keep its own copy
  apart from Safari, so set it inside the shortcut if video is blank there.
- On a device that is **not** on Tailscale (the Mac today), keep
  `rp5-ubuntu.local`. The Pi's 100.x IP is unreachable from there and video goes
  blank.
- Do not enter `192.168.1.126`: the dashboard discards it as an old default.

The tracker HUD needs nothing: it finds the lidar on the same host it was opened
from.

## Admin

Admin console: <https://login.tailscale.com/admin/machines>

- The subnet route `192.168.1.0/24` on `rp5-ubuntu` must stay approved
  (⋯ → *Edit route settings*).
- Disable key expiry on both `rp5-ubuntu` and `boneblue-0` (⋯ → *Disable key
  expiry*), or they drop off the tailnet after 180 days.

On the devices:

```bash
tailscale status          # peers, and whether this node is connected
tailscale ip -4           # this node's 100.x address
sudo tailscale up --advertise-routes=192.168.1.0/24 --hostname=rp5-ubuntu   # Pi, re-apply
sudo tailscale up --hostname=boneblue-0                                    # Bone, re-apply
```

The Pi has IP forwarding on in `/etc/sysctl.d/99-tailscale.conf`; the subnet
route needs it. Both installs come from Tailscale's apt repo
(`/etc/apt/sources.list.d/tailscale.list`) and update with normal `apt upgrade`.

## Troubleshooting

- **Nothing loads away from home:** the Tailscale app on the phone is off or
  signed in to a different account.
- **Tracker loads but the bot doesn't, via 192.168.1.142:** the subnet route is
  not approved, or the Pi is down. Use the Bone's own Tailscale IP instead.
- **Bot HUD loads but no video, Pi panel or lidar:** Pi 5 host is still
  `rp5-ubuntu.local` on that device; see above.
- **A network you're visiting also uses 192.168.1.x:** the subnet route can
  shadow that network's own devices while Tailscale is on. Use the Tailscale
  IPs, which never collide.
