#!/usr/bin/env python3
"""dashshots -- screenshot every tab of one or more web dashboards into a
folder of PNGs plus a single captioned PDF ("photo book").

Works with any project: point it at local .html files or http(s) URLs. Tabs
are found automatically from elements matching --tabs (default: [data-tab]),
clicked one at a time, and captured. A page without tabs is captured once.

Setup (once per machine):
    pip3 install playwright pillow
    python3 -m playwright install chromium

Examples:
    # every tab of two dashboards, live data from the bot on the LAN
    python3 dashshots.py web/bbot_dashboard_v6.html

    # TuneHUD against a local gateway: set the host field, press Connect
    python3 dashshots.py tunehud_dashboard.html \\
        --set cfg-host=127.0.0.1 --eval "doConnect()"

    # a served page, bigger window, longer settle time
    python3 dashshots.py http://boneblue-0.local:8080/ --width 1920 --height 1080 --wait 8

Live content (WebSocket telemetry, MJPEG camera feeds such as hailo-tracker's
/video/N on the Pi) is captured exactly as a normal browser would show it, as
long as the machine running this can reach those hosts. Run it on the same
network as the robot. MJPEG streams never finish "loading", so pages are
captured after DOMContentLoaded plus --wait seconds, not on the load event.

Output: <out>/<page>_<NN>_<tab>.png and <out>/<book>.pdf
"""
import argparse
import os
import re
import sys
import time
from pathlib import Path


EXTRA_JS = """() => {
  // How much taller the window must be for the tallest scrolling box (the
  // page itself or an inner panel) to show everything without scrolling.
  let extra = 0;
  for (const el of [document.scrollingElement, ...document.querySelectorAll('*')]) {
    if (!el || !el.getClientRects().length) continue;
    const oy = getComputedStyle(el).overflowY;
    if (el === document.scrollingElement || /(auto|scroll)/.test(oy))
      extra = Math.max(extra, el.scrollHeight - el.clientHeight);
  }
  return extra;
}"""


def slug(s, n=40):
    s = re.sub(r'[^A-Za-z0-9]+', '-', s.strip()).strip('-').lower()
    return (s or 'page')[:n]


def to_url(target):
    if re.match(r'^[a-z]+://', target):
        return target
    p = Path(target).expanduser().resolve()
    if not p.exists():
        sys.exit('not found: %s' % target)
    return p.as_uri()


def capture(args):
    from playwright.sync_api import sync_playwright

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    shots = []  # (png path, caption)
    tab_waits = {k.strip().lower(): float(v) for k, v in
                 (kv.split('=', 1) for kv in args.tab_wait_for)}

    with sync_playwright() as p:
        launch = {'headless': True}
        exe = os.environ.get('CHROMIUM_PATH')
        if exe:
            launch['executable_path'] = exe
        browser = p.chromium.launch(**launch)
        ctx = browser.new_context(viewport={'width': args.width, 'height': args.height},
                                  device_scale_factor=args.scale,
                                  color_scheme=args.theme)
        for target in args.targets:
            url = to_url(target)
            name = slug(Path(target).stem if '://' not in target else target.split('://', 1)[1])
            page = ctx.new_page()
            print('open', url)
            try:
                page.goto(url, wait_until='domcontentloaded', timeout=args.timeout * 1000)
            except Exception as e:  # keep going: a half-loaded page is still worth a picture
                print('  warning: %s' % e)

            for kv in args.set:
                el_id, _, val = kv.partition('=')
                page.evaluate("([i, v]) => { const e = document.getElementById(i);"
                              " if (e) { e.value = v; e.dispatchEvent(new Event('change')); } }",
                              [el_id, val])
            for js in args.eval:
                try:
                    page.evaluate(js)
                except Exception as e:
                    print('  --eval failed: %s' % e)
            time.sleep(args.wait)

            title = page.title() or name
            tabs = page.query_selector_all(args.tabs) if args.tabs else []
            # visible ones only, de-duplicated by label
            seen, uniq = set(), []
            for t in tabs:
                try:
                    if not t.is_visible():
                        continue
                    label = (t.get_attribute('data-tab') or t.inner_text() or '').strip()
                except Exception:
                    continue
                if label and label not in seen:
                    seen.add(label)
                    uniq.append((t, label))
            if not uniq:
                uniq = [(None, '')]

            for i, (t, label) in enumerate(uniq, 1):
                if t is not None:
                    try:
                        t.click()
                    except Exception as e:
                        print('  could not click tab %s: %s' % (label, e))
                        continue
                    time.sleep(tab_waits.get(label.lower(), args.tab_wait))
                text = (t.inner_text().strip() if t is not None else '') or label
                png = out / ('%s_%02d_%s.png' % (name, i, slug(label or 'main')))
                if args.full_page:
                    # Dashboards often scroll an inner panel sized to the
                    # window (100vh), so a plain full-page shot stops at the
                    # window. Grow the window until nothing scrolls instead.
                    for _ in range(4):
                        extra = page.evaluate(EXTRA_JS)
                        if extra <= 2:
                            break
                        vp = page.viewport_size
                        page.set_viewport_size({'width': vp['width'],
                                                'height': min(vp['height'] + extra, 16000)})
                        time.sleep(0.4)
                page.screenshot(path=str(png), full_page=args.full_page)
                if args.full_page:
                    page.set_viewport_size({'width': args.width, 'height': args.height})
                caption = '%s  -  %s' % (title, text) if text else title
                shots.append((png, caption))
                print('  saved', png.name)
            page.close()
        browser.close()
    return shots


def make_pdf(shots, pdf_path, title):
    from PIL import Image, ImageDraw, ImageFont

    def font(size):
        for f in ('/System/Library/Fonts/Helvetica.ttc', '/Library/Fonts/Arial.ttf',
                  '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'):
            if os.path.exists(f):
                try:
                    return ImageFont.truetype(f, size)
                except Exception:
                    pass
        return ImageFont.load_default()

    pages = []
    for png, caption in shots:
        img = Image.open(png).convert('RGB')
        band = max(48, img.width // 30)
        page = Image.new('RGB', (img.width, img.height + band), 'white')
        page.paste(img, (0, band))
        d = ImageDraw.Draw(page)
        d.text((band // 3, band // 4), caption, fill='black', font=font(int(band * 0.5)))
        pages.append(page)
    if not pages:
        return None
    cover = Image.new('RGB', pages[0].size, 'white')
    d = ImageDraw.Draw(cover)
    w, h = cover.size
    d.text((w // 12, h // 3), title, fill='black', font=font(w // 22))
    d.text((w // 12, h // 3 + w // 14), time.strftime('%Y-%m-%d %H:%M') +
           '  -  %d screens' % len(shots), fill='gray', font=font(w // 50))
    cover.save(pdf_path, save_all=True, append_images=pages, resolution=144)
    return pdf_path


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('targets', nargs='+', help='.html files or URLs')
    ap.add_argument('--out', default='dashshots_' + time.strftime('%Y%m%d_%H%M%S'))
    ap.add_argument('--book', default=None, help='PDF title (default: folder name)')
    ap.add_argument('--no-pdf', action='store_true')
    ap.add_argument('--tabs', default='[data-tab]', help="CSS selector for tab buttons ('' = none)")
    ap.add_argument('--set', action='append', default=[], metavar='ID=VALUE',
                    help='set an input by id before capture (repeatable)')
    ap.add_argument('--eval', action='append', default=[], metavar='JS',
                    help='run JavaScript after --set, e.g. "doConnect()" (repeatable)')
    ap.add_argument('--wait', type=float, default=5.0, help='seconds to let live data arrive')
    ap.add_argument('--tab-wait', type=float, default=1.5, help='seconds after each tab click')
    ap.add_argument('--tab-wait-for', action='append', default=[], metavar='TAB=SECONDS',
                    help='longer wait for one tab, e.g. graph=20 so live plots fill (repeatable)')
    ap.add_argument('--width', type=int, default=1440)
    ap.add_argument('--height', type=int, default=900)
    ap.add_argument('--scale', type=float, default=2.0, help='device pixel ratio (2 = retina)')
    ap.add_argument('--theme', choices=['dark', 'light', 'no-preference'], default='dark')
    ap.add_argument('--full-page', action='store_true', help='capture the whole scroll height')
    ap.add_argument('--timeout', type=int, default=20)
    args = ap.parse_args()

    shots = capture(args)
    print('%d screenshots in %s/' % (len(shots), args.out))
    if not args.no_pdf and shots:
        title = args.book or Path(args.out).name
        pdf = make_pdf(shots, str(Path(args.out) / (slug(title, 60) + '.pdf')), title)
        print('book:', pdf)


if __name__ == '__main__':
    main()
