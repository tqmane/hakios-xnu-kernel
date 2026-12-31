#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Native Windows builder for root26-darwin.apfs and launchd jobs (no WSL).

Uses prebuilt arm64e Darwin binaries downloaded from the build-macos GitHub
Actions artifact (--obj DIR) plus the locally unpacked IPSW (--ios DIR) and
invokes tools/apfs/mkapfs.py directly under Windows Python 3.12+.
"""
import argparse
import datetime
import os
import pathlib
import plistlib
import shutil
import stat
import struct
import subprocess
import sys

REPO = pathlib.Path(__file__).resolve().parents[1]
US = REPO / 'userland' / 'userland'
MKAPFS = REPO / 'tools' / 'apfs' / 'mkapfs.py'

DEFAULT_JOBS = [
    'com.apple.notifyd', 'com.apple.cfprefsd.xpc.daemon', 'com.apple.cfprefsd.xpc.daemon.system',
    'com.apple.logd', 'com.apple.syslogd', 'com.apple.distnoted.xpc.daemon',
    'com.apple.diagnosticd', 'com.apple.fseventsd', 'com.apple.containermanagerd',
    'com.apple.containermanagerd.system', 'com.apple.runningboardd', 'com.apple.backboardd',
    'com.apple.mobile.usermanagerd', 'com.apple.mobilegestalt.xpc', 'com.apple.lsd',
    'com.apple.powerd', 'com.apple.analyticsd', 'com.apple.logd_helper',
    'com.apple.iconservices.iconservicesagent', 'com.apple.pluginkit.pkd',
    'com.apple.SpringBoard', 'com.apple.wifid', 'com.apple.mobile.lockdown',
]

STATIC_BINS = ['child', 'var_store', 'to_bench']
DYN_BINS = ['net_test', 'devname_test', 'oslog', 'blue_test', 'rwtouch', 'cpu_test',
            'apfsrw_test', 'torch_test', 'xtra_fetch', 'pm_test', 'record_test', 'camera_test']


def write_hosts(path: pathlib.Path) -> None:
    path.write_text(
        '127.0.0.1\tlocalhost\n'
        '255.255.255.255\tbroadcasthost\n'
        '::1\t\tlocalhost\n'
        '146.75.119.6\tamp-api.apps.apple.com\n'
        '146.75.119.6\tamp-api-edge.apps.apple.com\n'
        '146.75.119.6\tamp-api-search-edge.apps.apple.com\n'
        '17.253.39.131\tis1-ssl.mzstatic.com\n'
        '17.253.39.131\tis2-ssl.mzstatic.com\n'
        '17.253.39.133\tis3-ssl.mzstatic.com\n'
        '17.253.39.134\tis4-ssl.mzstatic.com\n'
        '17.253.39.131\tis5-ssl.mzstatic.com\n',
        encoding='utf-8',
        newline='\n',
    )


def copy_if_exists(src: pathlib.Path, dst: pathlib.Path) -> bool:
    if not src.is_file():
        return False
    dst.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(src, dst)
    return True


def set_cs_adhoc(path: pathlib.Path) -> bool:
    """Ensure CS_ADHOC (0x2) is set in a Mach-O's LC_CODE_SIGNATURE CodeDirectory."""
    data = bytearray(path.read_bytes())
    if len(data) < 32 or struct.unpack_from('<I', data, 0)[0] != 0xfeedfacf:
        return False
    ncmds = struct.unpack_from('<I', data, 16)[0]
    off = 32
    sig_off = sig_size = 0
    for _ in range(ncmds):
        if off + 8 > len(data):
            break
        cmd, cmdsize = struct.unpack_from('<II', data, off)
        if cmd == 0x1d and cmdsize >= 16:  # LC_CODE_SIGNATURE
            sig_off, sig_size = struct.unpack_from('<II', data, off + 8)
            break
        off += cmdsize
    if not sig_off or sig_off + 12 > len(data):
        return False
    sb_magic, _sb_len, sb_count = struct.unpack_from('>III', data, sig_off)
    if sb_magic != 0xfade0cc0:  # CSMAGIC_EMBEDDED_SIGNATURE
        return False
    changed = False
    found = False
    for i in range(sb_count):
        idx_off = sig_off + 12 + i * 8
        if idx_off + 8 > len(data):
            break
        _slot, blob_off = struct.unpack_from('>II', data, idx_off)
        cd_off = sig_off + blob_off
        if cd_off + 16 <= len(data) and struct.unpack_from('>I', data, cd_off)[0] == 0xfade0c02:
            found = True
            flags = struct.unpack_from('>I', data, cd_off + 12)[0]
            if not (flags & 0x2):
                struct.pack_into('>I', data, cd_off + 12, flags | 0x2)
                changed = True
    if changed:
        path.write_bytes(data)
    return found


def write_root_manifest(tree: pathlib.Path, manifest_path: pathlib.Path) -> None:
    lines = []
    for p in sorted(tree.rglob('*')):
        rel = p.relative_to(tree).as_posix()
        if p.is_symlink():
            lines.append(f'120755\t0\t0\t{rel}\t{os.readlink(p)}')
        elif p.is_dir():
            lines.append(f'040755\t0\t0\t{rel}')
        elif p.is_file():
            is_exec = (
                rel.startswith(('sbin/', 'bin/'))
                or rel.endswith('.dylib')
                or rel in ('lib/HakiosAudio.driver/HakiosAudio', 'lib/ArcturusEngine.bundle/ArcturusEngine')
            )
            mode = '100755' if is_exec else '100644'
            lines.append(f'{mode}\t0\t0\t{rel}')
    if (tree / 'lib' / 'ArcturusEngine.bundle').is_dir() and not (tree / 'lib' / 'HakiosMetal.bundle').exists():
        lines.append('120755\t0\t0\tlib/HakiosMetal.bundle\tArcturusEngine.bundle')
    lines.sort(key=lambda s: s.split('\t', 4)[3])
    manifest_path.write_text('\n'.join(lines) + '\n', encoding='utf-8', newline='\n')


def force_rmtree(path: pathlib.Path) -> None:
    def _onexc(fn, p, _exc):
        os.chmod(p, stat.S_IWRITE | stat.S_IREAD)
        fn(p)
    shutil.rmtree(path, onexc=_onexc)


def build_jobs(ios: pathlib.Path, jobs_dir: pathlib.Path, jobs: list[str], allow: list[str]) -> None:
    """Invoke userland/userland/mkjobs.py natively with Windows Python."""
    jobsrc = ios / 'jobsrc'
    # Windows directory junctions avoid requiring Developer Mode for symlinks.
    if jobsrc.exists():
        force_rmtree(jobsrc)
    jobsrc.mkdir(parents=True)
    for name, target in [('rootfs', ios / 'rootfs'), ('cryptex', ios / 'cryptex' / 'os'),
                         ('cryptex-app', ios / 'cryptex' / 'app')]:
        if not target.exists():
            continue
        dst = jobsrc / name
        subprocess.run(['cmd', '/c', 'mklink', '/J', str(dst), str(target)], check=True,
                       capture_output=True)
    if jobs_dir.exists():
        force_rmtree(jobs_dir)
    jobs_dir.mkdir(parents=True)
    shutil.copy2(US / 'launchd' / 'demo.plist', jobs_dir / 'demo.plist')
    env = os.environ.copy()
    env['ALLOW'] = ' '.join(['audio', 'bluetooth', 'locationd', *allow]).strip()
    env['DARWIN_FW'] = str(ios).replace('\\', '/')
    env['IOS'] = str(ios).replace('\\', '/')
    env['PYTHONUTF8'] = '1'
    subprocess.run([sys.executable, str(US / 'mkjobs.py'), '--rest', str(jobsrc / 'rootfs'),
                    str(jobs_dir), *jobs], cwd=str(US), env=env, check=True)
    for drop in ('com.apple.ScreenTimeAgent', 'com.apple.PerfPowerServices'):
        p = jobs_dir / f'{drop}.plist'
        if p.exists():
            p.unlink()
            print(f'win_root26: removed job {drop}')


def expand_inject_conf(conf_path: pathlib.Path, rootfs: pathlib.Path) -> None:
    names = set()
    for base in ('Applications', 'private/var/staged_system_apps'):
        app_root = rootfs / base
        if not app_root.is_dir():
            continue
        for info_plist in app_root.glob('*.app/Info.plist'):
            try:
                info = plistlib.loads(info_plist.read_bytes())
            except Exception:
                continue
            if 'hidden' in info.get('SBAppTags', []):
                continue
            exe = info.get('CFBundleExecutable')
            if exe and ' ' not in exe:
                names.add(exe)
    if not names:
        raise SystemExit(f'win_root26: no apps found in {rootfs / "Applications"}')
    lines = []
    for line in conf_path.read_text(encoding='utf-8').splitlines():
        words = line.split()
        if '@apps' in words:
            words = [w for w in words if w != '@apps'] + sorted(names)
        lines.append(' '.join(words))
    text = '\n'.join(lines) + '\n'
    if len(text.encode('utf-8')) >= 4096:
        raise SystemExit(f'win_root26: inject.conf ({len(text.encode())}B) exceeds 4096B limit')
    conf_path.write_text(text, encoding='utf-8', newline='\n')


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--ios', type=pathlib.Path, required=True, help='unpacked IPSW dir (rootfs, var.skel, BuildManifest.plist)')
    ap.add_argument('--obj', type=pathlib.Path, required=True, help='prebuilt Darwin arm64e binaries from build-macos artifact')
    ap.add_argument('--out', type=pathlib.Path, default=None, help='output root26-darwin.apfs path')
    ap.add_argument('--board', default='lemonadep')
    ap.add_argument('--setup', action='store_true', help='keep SetupAssistant unconfigured')
    ap.add_argument('--timezone', default='UTC')
    ap.add_argument('--firmware-dir', type=pathlib.Path, default=None, help='optional local firmware/BOARD/fw directory')
    ap.add_argument('--shader-cache', type=pathlib.Path, default=None, help='optional ArcturusEngine shader cache seed directory')
    ap.add_argument('--jobs', nargs='*', default=None)
    ap.add_argument('--allow', nargs='*', default=[])
    ap.add_argument('--rc-jobs', type=pathlib.Path, default=None)
    ap.add_argument('--skip-mkjobs', action='store_true')
    ap.add_argument('--skip-apfs', action='store_true')
    args = ap.parse_args()

    ios = args.ios.resolve()
    obj = args.obj.resolve()
    out = (args.out or (ios / 'root26-darwin.apfs')).resolve()
    tree = ios / 'root26-darwin-tree'

    manifest = plistlib.loads((ios / 'BuildManifest.plist').read_bytes())
    sysver_path = ios / 'rootfs' / 'System' / 'Library' / 'CoreServices' / 'SystemVersion.plist'
    sysver = plistlib.loads(sysver_path.read_bytes())
    build = sysver['ProductBuildVersion']
    major = int(sysver['ProductVersion'].split('.')[0])

    for req in ('init', 'stage0', 'libhakios.dylib'):
        if not (obj / req).is_file():
            raise SystemExit(f'win_root26: missing {obj / req} (download build-macos artifact first)')
    var_skel = ios / 'var.skel'
    if not var_skel.is_file():
        raise SystemExit(f'win_root26: missing {var_skel}')

    if tree.exists():
        force_rmtree(tree)
    for sub in ('sbin', 'bin', 'etc', 'lib', 'share', 'LaunchDaemons'):
        (tree / sub).mkdir(parents=True, exist_ok=True)

    shutil.copy2(obj / 'init', tree / 'sbin' / 'init')
    for name in STATIC_BINS + DYN_BINS + ['arcturus-engine-probe']:
        copy_if_exists(obj / name, tree / 'bin' / name)
    for dylib in sorted(obj.glob('*.dylib')):
        shutil.copy2(dylib, tree / 'lib' / dylib.name)
    copy_if_exists(REPO / 'components' / 'tweaks' / 'tweak_test.plist', tree / 'lib' / 'hakios-tweaktest.plist')

    if (obj / 'HakiosAudio').is_file():
        ad = tree / 'lib' / 'HakiosAudio.driver'
        ad.mkdir(parents=True, exist_ok=True)
        shutil.copy2(obj / 'HakiosAudio', ad / 'HakiosAudio')
        shutil.copy2(REPO / 'components' / 'audio' / 'audio_plugin.plist', ad / 'Info.plist')
    if (obj / 'ArcturusEngine').is_file():
        bd = tree / 'lib' / 'ArcturusEngine.bundle'
        bd.mkdir(parents=True, exist_ok=True)
        shutil.copy2(obj / 'ArcturusEngine', bd / 'ArcturusEngine')
        shutil.copy2(REPO / 'graphics' / 'arcturus' / 'runtime' / 'ArcturusEngine.plist', bd / 'Info.plist')

    shutil.copy2(US / 'rc.launchd', tree / 'etc' / 'rc')
    write_hosts(tree / 'etc' / 'hosts')
    (tree / 'etc' / 'motd').write_text(
        f'Darwin with iOS {manifest["ProductVersion"]} {manifest["ProductBuildVersion"]} user space, HakiOS\n',
        encoding='utf-8',
        newline='\n',
    )
    (tree / 'share' / 'pattern.bin').write_bytes(bytes((i * 31 + (i >> 8)) & 0xff for i in range(300000)))

    if args.shader_cache and args.shader_cache.is_dir():
        cached = sorted(p for p in args.shader_cache.iterdir()
                        if p.is_file() and p.suffix in ('.stage', '.kernel'))
        if cached:
            cdst = tree / 'share' / 'arcturus-engine-cache'
            cdst.mkdir(parents=True, exist_ok=True)
            total_bytes = 0
            for p in cached:
                shutil.copy2(p, cdst / p.name)
                total_bytes += p.stat().st_size
            print(f'win_root26: seeded {len(cached)} shader cache entries ({total_bytes} bytes)')

    # var.skel normalization (UTC timezone default on Windows)
    skel_lines = []
    for line in var_skel.read_text(encoding='utf-8').splitlines():
        if line == 'l\t/usr/share/zoneinfo\t/private/var/db/timezone/zoneinfo':
            line = 'l\t/usr/share/zoneinfo.default\t/private/var/db/timezone/zoneinfo'
        elif line.startswith('l\t/var/db/timezone/zoneinfo/') and line.endswith('\t/private/var/db/timezone/localtime'):
            line = f'l\t/usr/share/zoneinfo/{args.timezone}\t/private/var/db/timezone/localtime'
        skel_lines.append(line)

    var_dst = tree / 'var'
    shutil.copytree(US / 'var', var_dst)
    purple = var_dst / 'mobile' / 'Library' / 'Preferences' / 'com.apple.purplebuddy.plist'
    if args.setup:
        if purple.exists():
            purple.unlink()
    elif purple.is_file():
        d = plistlib.loads(purple.read_bytes())
        d.update(SetupDone=True, SetupFinishedAllSteps=True, SetupVersion=99, ForceNoBuddy=True,
                 SetupState='SetupUsingAssistant', SetupLastExit=datetime.datetime(2026, 10, 1))
        purple.write_bytes(plistlib.dumps(d, fmt=plistlib.FMT_BINARY))

    mig = var_dst / 'mobile' / 'Library' / 'Preferences' / 'com.apple.migration.plist'
    mig.parent.mkdir(parents=True, exist_ok=True)
    mig.write_bytes(plistlib.dumps(
        {'LastSystemVersion': build, 'DMLastMigrationResults': {'success': True, 'buildVersion': build}},
        fmt=plistlib.FMT_BINARY,
    ))
    byhost = mig.parent / 'ByHost'
    byhost.mkdir(parents=True, exist_ok=True)
    for rel in ('com.apple.imdsmsrecordstore.plist', 'ByHost/com.apple.imdsmsrecordstore..plist'):
        (mig.parent / rel).write_bytes(plistlib.dumps({'kIMDPersistenceLastBuild': build}, fmt=plistlib.FMT_BINARY))

    keybags = var_dst / 'keybags'
    keybags.mkdir(parents=True, exist_ok=True)
    (keybags / 'persona.kb').write_bytes(plistlib.dumps(
        {'UsePersonaManifestVersion': 1, 'UsePersonaGenerationID': 1, 'UserPersonaDictionary': {}},
        fmt=plistlib.FMT_BINARY,
    ))

    ff = var_dst / 'preferences' / 'FeatureFlags' / 'Domain'
    ff.mkdir(parents=True, exist_ok=True)
    (ff / 'MobileTimerFlags.plist').write_bytes(plistlib.dumps({'core_data': {'Enabled': major >= 27}}))

    skel_lines += [
        'd\t755\t0\t0\t/private/var/root/Library/Preferences/ByHost',
        'd\t755\t501\t501\t/private/var/mobile/Library/Preferences/ByHost',
    ]
    for p in sorted(var_dst.rglob('*')):
        if not p.is_file():
            continue
        rel = p.relative_to(var_dst).as_posix()
        owner = 501 if rel.startswith('mobile/') else 0
        mode = '600' if rel.endswith(('persona.kb', 'com.apple.imdsmsrecordstore.plist',
                                      'com.apple.imdsmsrecordstore..plist')) else '644'
        skel_lines.append(f'f\t{mode}\t{owner}\t{owner}\t/private/var/{rel}\t/var/{rel}')
    skel_lines += [
        'd\t700\t501\t501\t/private/var/mobile/tmp',
        'd\t1777\t0\t0\t/private/var/db/arcturus-engine-cache',
        'd\t1777\t0\t0\t/private/var/db/hakios-metal-cache',
        'd\t755\t501\t501\t/private/var/mobile/Library/CoreDuet',
        'd\t755\t501\t501\t/private/var/mobile/Library/CoreDuet/Knowledge',
        'd\t700\t0\t0\t/private/var/keybags',
        'd\t755\t0\t0\t/private/var/preferences/FeatureFlags',
        'd\t755\t0\t0\t/private/var/preferences/FeatureFlags/Domain',
    ]
    (tree / 'etc' / 'var.skel').write_text('\n'.join(skel_lines) + '\n', encoding='utf-8', newline='\n')

    inject_lines = [
        '/hakios/lib/libhakios.dylib backboardd containermanagerd containermanagerd_system',
        '/hakios/lib/libhakios-sb.dylib SpringBoard',
        '/hakios/lib/libhakios-statusbar.dylib @apps',
        '/hakios/lib/libhakios-tweaks.dylib Preferences',
        '/hakios/lib/libhakios-app.dylib Sileo',
        '/hakios/lib/libhakios-mad.dylib mobileactivationd',
        '/hakios/lib/libhakios-setup.dylib Setup',
        '/hakios/lib/libhakios-poster.dylib PosterBoard',
        '/hakios/lib/libhakios-wallpaper.dylib CollectionsPoster',
        '/hakios/lib/libhakios-backlight.dylib SpringBoard',
        '/hakios/lib/libhakios-brightness.dylib SpringBoard backboardd Preferences',
    ]
    for dylib, line in [
        ('libhakios-island.dylib', '/hakios/lib/libhakios-island.dylib SpringBoard'),
        ('libhakios-capture.dylib', '/hakios/lib/libhakios-capture.dylib cameracaptured'),
        ('libhakios-camapp.dylib', '/hakios/lib/libhakios-camapp.dylib Camera'),
        ('libhakios-weather.dylib',
         '/hakios/lib/libhakios-weather.dylib Weather WeatherWidget WeatherIntents WeatherAppIntents '
         'WeatherDiagnosticExtension WeatherPoster Fitness'),
    ]:
        if (tree / 'lib' / dylib).is_file():
            inject_lines.append(line)
    conf = tree / 'etc' / 'inject.conf'
    conf.write_text('\n'.join(inject_lines) + '\n', encoding='utf-8', newline='\n')
    expand_inject_conf(conf, ios / 'rootfs')

    if args.rc_jobs:
        shutil.copy2(args.rc_jobs, tree / 'etc' / 'rc.jobs')
    else:
        (tree / 'etc' / 'rc.jobs').write_text(
            '/hakios/bin/var_store\n'
            '/bin/ps -A\n'
            '/hakios/bin/net_test wifi\n'
            '/hakios/bin/net_test waitaddr en0 60\n'
            '/bin/ps -A\n',
            encoding='utf-8',
            newline='\n',
        )

    plain = []
    fw_dir = args.firmware_dir or (REPO / 'firmware' / args.board / 'fw')
    if fw_dir.is_dir():
        shutil.copytree(fw_dir, tree / 'fw')
        plain = ['--plain', 'fw']

    if not args.skip_mkjobs:
        build_jobs(ios, ios / 'jobs26', args.jobs or DEFAULT_JOBS, args.allow)

    if not args.skip_apfs:
        for rel in ('sbin/init',):
            set_cs_adhoc(tree / rel)
        for p in sorted((tree / 'bin').glob('*')):
            if p.is_file():
                set_cs_adhoc(p)
        for p in sorted((tree / 'lib').glob('*.dylib')):
            if p.is_file():
                set_cs_adhoc(p)
        for rel in ('lib/HakiosAudio.driver/HakiosAudio', 'lib/ArcturusEngine.bundle/ArcturusEngine'):
            p = tree / rel
            if p.is_file():
                set_cs_adhoc(p)
        manifest_path = ios / 'root26.manifest'
        write_root_manifest(tree, manifest_path)
        cmd = [sys.executable, str(MKAPFS), '-o', str(out), '-z', *plain, f'hakios={tree},manifest={manifest_path}']
        subprocess.run(cmd, check=True)
        print(f'win_root26: wrote {out} ({out.stat().st_size} bytes)')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
