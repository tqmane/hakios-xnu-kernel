#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Native Windows RAM-boot helper for OnePlus 9 Pro (lemonadep / LE2120).

Zero-Flash hard rules enforced in code:
  - Never calls fastboot flash / erase / format / oem write / reboot-edl.
  - Packs OpenDuet.bin + XNUP payload (loader.efi + kernel + optional ramdisk/identity)
    with PAYLOAD_BASE=0x100000000 (avoiding reserved 0xef000000..0xffbfffff on LE2120).
  - Always includes loader_return_after=<seconds> (default 120) so a hang/panic
    returns automatically.
  - Captures USB CDC ACM serial logs via pyserial when a COM port appears.
"""
import argparse
import os
import pathlib
import re
import shutil
import subprocess
import sys
import time

REPO = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / 'boot' / 'opencore'))
from Library import OcBootImageLib, OcDuetLib  # noqa: E402

PAYLOAD_BASE_LEMONADEP = 0x100000000
FB_LEMONADEP = (0xE4D00000, 1080, 2400, 1080)
FORBIDDEN_FB_VERBS = {'flash', 'flashall', 'erase', 'format', 'set_active', 'update'}


def find_tool(name: str) -> str:
    found = shutil.which(name) or shutil.which(name + '.exe')
    if not found:
        raise SystemExit(f'win_bench: {name} not found in PATH')
    return found


def run_fb(serial: str | None, args: list[str], timeout: int = 60, check: bool = True) -> subprocess.CompletedProcess:
    if not args or args[0].lower() in FORBIDDEN_FB_VERBS:
        raise SystemExit(f'win_bench: BLOCKED forbidden fastboot verb (Zero-Flash): {args}')
    fb = find_tool('fastboot')
    cmd = [fb] + (['-s', serial] if serial else []) + args
    return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, check=check)


def run_adb(serial: str | None, args: list[str], timeout: int = 30) -> subprocess.CompletedProcess:
    adb = find_tool('adb')
    cmd = [adb] + (['-s', serial] if serial else []) + args
    return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, check=True)


def verify_product(serial: str | None, expected: str = 'lahaina') -> str:
    r = run_fb(serial, ['getvar', 'product'], timeout=15, check=False)
    out = (r.stdout or '') + (r.stderr or '')
    m = re.search(r'(?m)^\s*(?:\(bootloader\)\s*)?product:\s*(\S+)\s*$', out)
    if not m or m.group(1) != expected:
        raise SystemExit(f'win_bench: product mismatch (expected {expected}, got output:\n{out.strip()})')
    return m.group(1)


def pack_boot_img(args: argparse.Namespace) -> pathlib.Path:
    duet = args.duet.read_bytes()
    entries = [('loader.efi', args.loader.read_bytes()), ('kernel', args.kernel.read_bytes())]
    if args.ramdisk:
        entries.append(('ramdisk', args.ramdisk.read_bytes()))
    if args.identity:
        entries.append(('identity', args.identity.read_bytes()))
    bootargs = list(args.boot_arg)
    if not any(a.startswith('loader_return_after=') for a in bootargs):
        bootargs.append(f'loader_return_after={args.return_after}')
    if not any(a.startswith('cpus=') for a in bootargs):
        bootargs.append(f'cpus={args.cpus}')
    if args.ramdisk and not any(a.startswith('rd=') for a in bootargs):
        bootargs.append('rd=md0')
    cmdline = ' '.join(bootargs)
    payload = OcBootImageLib.payload(entries, cmdline=cmdline, usb=args.usb)
    dtb = args.dtb.read_bytes() if args.dtb else b''
    fb = None if args.no_fb else (args.fb_base, args.fb_width, args.fb_height, args.fb_stride)
    # header_version=3 matches OnePlus 9 Pro boot_a.img (ABL picks DTB from vendor_boot_a).
    image = OcDuetLib.boot_image(
        duet, payload, dtb, fb,
        header_version=args.header_version,
        payload_base=args.payload_base,
        os_version=args.os_version,
        cmdline=args.image_cmdline,
        page=4096 if args.header_version >= 3 else 2048,
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_bytes(image)
    print(f'win_bench: packed {args.out} ({len(image)} bytes), payload={len(payload)} bytes, '
          f'payload_base={args.payload_base:#x}, header_v{args.header_version}, cmdline="{cmdline}"')
    return args.out


def capture_serial(log_path: pathlib.Path, seconds: int, match: str | None) -> int:
    try:
        import serial  # type: ignore
        import serial.tools.list_ports  # type: ignore
    except ImportError:
        print('win_bench: pyserial not installed (pip install --user pyserial)', file=sys.stderr)
        return 1
    deadline = time.monotonic() + seconds
    port_name = None
    log_path.parent.mkdir(parents=True, exist_ok=True)
    with log_path.open('ab') as fp:
        while time.monotonic() < deadline:
            if port_name is None:
                for p in serial.tools.list_ports.comports():
                    desc = f'{p.device} {p.description} {p.hwid}'
                    if match and match.lower() not in desc.lower():
                        continue
                    if not match and not any(k in desc.lower() for k in ('cdc', 'acm', 'serial', 'xnu', 'hakios', '1d6b', '05c6')):
                        continue
                    port_name = p.device
                    print(f'win_bench: opening serial port {port_name} ({p.description})', flush=True)
                    break
                if port_name is None:
                    time.sleep(0.25)
                    continue
            try:
                with serial.Serial(port_name, baudrate=115200, timeout=0.5) as ser:
                    while time.monotonic() < deadline:
                        chunk = ser.read(4096)
                        if chunk:
                            fp.write(chunk)
                            fp.flush()
                            sys.stdout.buffer.write(chunk)
                            sys.stdout.buffer.flush()
            except Exception as exc:
                print(f'\nwin_bench: serial disconnected ({exc}); watching again', flush=True)
                port_name = None
                time.sleep(0.25)
    return 0


def cmd_boot(args: argparse.Namespace) -> int:
    serial = args.serial or os.environ.get('ANDROID_SERIAL')
    if not serial:
        raise SystemExit('win_bench: specify --serial or ANDROID_SERIAL so no other phone is touched')
    image = pack_boot_img(args)
    if args.dry_run:
        print('win_bench: dry-run complete; nothing sent to device')
        return 0
    if args.reboot_bootloader:
        print(f'win_bench: rebooting {serial} to bootloader', flush=True)
        run_adb(serial, ['reboot', 'bootloader'], timeout=20)
        for _ in range(30):
            try:
                r = run_fb(serial, ['getvar', 'product'], timeout=5, check=False)
                if r.returncode == 0 and 'product:' in ((r.stdout or '') + (r.stderr or '')):
                    break
            except subprocess.TimeoutExpired:
                pass
            time.sleep(1)
    product = verify_product(serial, args.expected_product)
    print(f'win_bench: verified fastboot device {serial} (product={product})', flush=True)
    r = run_fb(serial, ['boot', str(image)], timeout=120, check=False)
    print(r.stdout + r.stderr, flush=True)
    if r.returncode != 0:
        raise SystemExit(f'win_bench: fastboot boot failed (exit {r.returncode})')
    if args.serial_log:
        capture_serial(args.serial_log, args.return_after + 30, args.serial_match)
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest='cmd', required=True)

    def add_pack_args(p: argparse.ArgumentParser) -> None:
        p.add_argument('--duet', type=pathlib.Path, required=True)
        p.add_argument('--loader', type=pathlib.Path, required=True)
        p.add_argument('--kernel', type=pathlib.Path, required=True)
        p.add_argument('--ramdisk', type=pathlib.Path, default=None)
        p.add_argument('--identity', type=pathlib.Path, default=None)
        p.add_argument('--dtb', type=pathlib.Path, default=None)
        p.add_argument('--out', type=pathlib.Path, required=True)
        p.add_argument('--payload-base', type=lambda s: int(s, 0), default=PAYLOAD_BASE_LEMONADEP)
        p.add_argument('--header-version', type=int, default=3)
        p.add_argument('--os-version', type=lambda s: int(s, 0), default=0x18000194)
        p.add_argument('--image-cmdline', default='opencore')
        p.add_argument('--fb-base', type=lambda s: int(s, 0), default=FB_LEMONADEP[0])
        p.add_argument('--fb-width', type=int, default=FB_LEMONADEP[1])
        p.add_argument('--fb-height', type=int, default=FB_LEMONADEP[2])
        p.add_argument('--fb-stride', type=int, default=FB_LEMONADEP[3])
        p.add_argument('--no-fb', action='store_true')
        p.add_argument('--cpus', type=int, default=1)
        p.add_argument('--return-after', type=int, default=120)
        p.add_argument('--usb', action='store_true')
        p.add_argument('--boot-arg', action='append', default=[])

    p_pack = sub.add_parser('pack')
    add_pack_args(p_pack)

    p_boot = sub.add_parser('boot')
    add_pack_args(p_boot)
    p_boot.add_argument('--serial', default=None)
    p_boot.add_argument('--expected-product', default='lahaina')
    p_boot.add_argument('--reboot-bootloader', action='store_true')
    p_boot.add_argument('--dry-run', action='store_true')
    p_boot.add_argument('--serial-log', type=pathlib.Path, default=None)
    p_boot.add_argument('--serial-match', default=None)

    p_ser = sub.add_parser('serial')
    p_ser.add_argument('--log', type=pathlib.Path, required=True)
    p_ser.add_argument('--seconds', type=int, default=150)
    p_ser.add_argument('--match', default=None)

    args = ap.parse_args()
    if args.cmd == 'pack':
        pack_boot_img(args)
        return 0
    if args.cmd == 'boot':
        return cmd_boot(args)
    if args.cmd == 'serial':
        return capture_serial(args.log, args.seconds, args.match)
    return 1


if __name__ == '__main__':
    raise SystemExit(main())
