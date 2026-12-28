#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Native Windows IPSW unpacker for Darwin 26/27 (no WSL, no 7z xattrs loss).

Uses darwin/tools/aea.py (HTTP range decryption with liblzfse.dll),
tools/apfs/apfs.py (APFS reader with libzbitmap.dll/liblzfse.dll decmpfs),
and arch/arm64/boot/mkidentity.py (--blob) to produce:
  OUT/BuildManifest.plist
  OUT/DeviceTree.<board>.im4p
  OUT/identity.bin
  OUT/rootfs/ + OUT/rootfs.manifest
  OUT/cryptex/os/ + OUT/cryptex_os.manifest
  OUT/cryptex/app/ + OUT/cryptex_app.manifest
  OUT/var.skel
  OUT/dyld (symlink or junction to cryptex/os/System/Library/Caches/com.apple.dyld)
"""
import argparse
import os
import pathlib
import plistlib
import shutil
import stat
import subprocess
import sys

REPO = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / 'darwin' / 'tools'))
sys.path.insert(0, str(REPO / 'tools' / 'apfs'))
import aea  # noqa: E402
import apfs  # noqa: E402

FORBIDDEN_WIN_CHARS = set(':*?"<>|')

VAR_SKIP = ('private/var/staged_system_apps', 'private/var/MobileAsset/')
VAR_EXTRA = [
    ('/private/var/db/uuidtext', 0o755, 272, 272),
    ('/private/var/db/diagnostics/timesync', 0o755, 272, 272),
    ('/private/var/containers', 0o755, 0, 0),
    ('/private/var/containers/Data', 0o755, 0, 0),
    ('/private/var/containers/Shared', 0o755, 0, 0),
    ('/private/var/containers/Bundle', 0o755, 0, 0),
    ('/private/var/mobile/Containers', 0o755, 501, 501),
    ('/private/var/mobile/Containers/Data', 0o755, 501, 501),
    ('/private/var/mobile/Containers/Shared', 0o755, 501, 501),
    ('/private/var/mobile/Library/Caches', 0o755, 501, 501),
    ('/private/var/mobile/Library/Preferences', 0o755, 501, 501),
    ('/private/var/mobile/Library/Logs', 0o755, 501, 501),
    ('/private/var/root/Library/Caches', 0o700, 0, 0),
    ('/private/var/root/Library/Preferences', 0o700, 0, 0),
    ('/private/var/root/Library/Logs', 0o700, 0, 0),
]


def has_forbidden_win_char(rel: str) -> bool:
    return any(ch in FORBIDDEN_WIN_CHARS for ch in rel)


def write_var_skel(out_path: pathlib.Path, dirs: dict[str, tuple[int, int, int]], links: list[tuple[str, str]]) -> None:
    for path, mode, uid, gid in VAR_EXTRA:
        dirs.setdefault(path, (mode, uid, gid))
    dirs.pop('/private/var', None)
    lines = []
    for path in sorted(dirs):
        mode, uid, gid = dirs[path]
        lines.append(f'd\t{mode:o}\t{uid}\t{gid}\t{path}')
    for target, path in links:
        lines.append(f'l\t{target}\t{path}')
    lines.append('l\t/usr/share/zoneinfo\t/private/var/db/timezone/zoneinfo')
    if len(lines) < 20:
        raise RuntimeError(f'var.skel has only {len(lines)} lines; rootfs extraction looks incomplete')
    tmp = out_path.with_suffix('.skel.tmp')
    tmp.write_text('\n'.join(lines) + '\n', encoding='utf-8', newline='\n')
    os.replace(tmp, out_path)
    print(f'win_unpack: var.skel: {len(lines)} entries', flush=True)


def extract_apfs(dmg_path: pathlib.Path, dst_dir: pathlib.Path, manifest_path: pathlib.Path,
                 var_skel_path: pathlib.Path | None = None) -> None:
    if dst_dir.exists():
        shutil.rmtree(dst_dir)
    dst_dir.mkdir(parents=True, exist_ok=True)
    container = apfs.Container(str(dmg_path))
    try:
        vol = apfs.pick_volume(container, None)
        print(f'win_unpack: extracting volume {vol.volname!r} from {dmg_path.name} -> {dst_dir}', flush=True)
        count = 0
        skipped = 0
        var_dirs: dict[str, tuple[int, int, int]] = {}
        var_links: list[tuple[str, str]] = []
        manifest_tmp = manifest_path.with_suffix('.manifest.tmp')
        with manifest_tmp.open('w', encoding='utf-8', newline='\n') as mf:
            for path, _name, fid, _dt in apfs.walk(vol, apfs.ROOT_DIR_INO_NUM):
                rel = path.lstrip('/')
                if not rel:
                    continue
                ino = vol.inode(fid)
                if ino is None:
                    continue
                if var_skel_path is not None and rel.startswith('private/var') and not rel.startswith(VAR_SKIP):
                    if ino.is_dir:
                        var_dirs['/' + rel] = (ino.mode & 0o7777, ino.owner, ino.group)
                    elif ino.is_link:
                        tbytes = ino.symlink_target_bytes() or b''
                        var_links.append((tbytes.decode('utf-8', 'surrogateescape'), '/' + rel))
                if has_forbidden_win_char(rel):
                    skipped += 1
                    print(f'win_unpack: skip NTFS-invalid name: {rel}', file=sys.stderr, flush=True)
                    continue
                target_path = dst_dir.joinpath(*rel.split('/'))
                if ino.is_dir:
                    target_path.mkdir(parents=True, exist_ok=True)
                    mf.write(f'{ino.mode:o}\t{ino.owner}\t{ino.group}\t{rel}\n')
                elif ino.is_reg:
                    target_path.parent.mkdir(parents=True, exist_ok=True)
                    data = ino.contents()
                    target_path.write_bytes(data)
                    del data
                    mf.write(f'{ino.mode:o}\t{ino.owner}\t{ino.group}\t{rel}\n')
                elif ino.is_link:
                    target_path.parent.mkdir(parents=True, exist_ok=True)
                    tbytes = ino.symlink_target_bytes() or b''
                    tstr = tbytes.decode('utf-8', 'surrogateescape')
                    if os.path.lexists(target_path):
                        target_path.unlink()
                    os.symlink(tstr, target_path)
                    mf.write(f'{ino.mode:o}\t{ino.owner}\t{ino.group}\t{rel}\t{tstr}\n')
                else:
                    continue
                count += 1
                if count % 10000 == 0:
                    print(f'win_unpack: {dst_dir.name}: {count} entries extracted...', flush=True)
        if count == 0:
            raise RuntimeError(f'extracted 0 entries from {dmg_path.name}; refusing to mark done')
        os.replace(manifest_tmp, manifest_path)
        if var_skel_path is not None:
            write_var_skel(var_skel_path, var_dirs, var_links)
        print(f'win_unpack: {dst_dir.name}: done ({count} entries, {skipped} skipped)', flush=True)
    finally:
        container.close()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--ipsw', required=True, help='local IPSW path or HTTPS URL')
    ap.add_argument('--out', type=pathlib.Path, required=True, help='output directory (e.g. ios27)')
    ap.add_argument('--lzfse', type=pathlib.Path, required=True, help='path to liblzfse.dll')
    ap.add_argument('--lzbitmap', type=pathlib.Path, required=True, help='path to libzbitmap.dll')
    ap.add_argument('--device-class', default='n104ap', help='BuildIdentities DeviceClass to prefer')
    ap.add_argument('--keep-dmg', action='store_true', help='keep temporary decrypted .dmg files')
    args = ap.parse_args()

    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    tmp = out / 'unpack.tmp'
    tmp.mkdir(parents=True, exist_ok=True)

    os.environ['LZFSE_LIB'] = str(args.lzfse.resolve())
    os.environ['LZBITMAP_LIB'] = str(args.lzbitmap.resolve())

    source = aea.Source(args.ipsw)
    manifest_plist = out / 'BuildManifest.plist'
    if not manifest_plist.is_file():
        print('win_unpack: fetching BuildManifest.plist', flush=True)
        aea.get(source, 'BuildManifest.plist', str(manifest_plist))

    manifest = plistlib.loads(manifest_plist.read_bytes())
    ident_entry = manifest['BuildIdentities'][0]
    for cand in manifest['BuildIdentities']:
        if cand.get('Info', {}).get('DeviceClass') == args.device_class:
            ident_entry = cand
            break
    ident = ident_entry['Manifest']
    print(f"win_unpack: iOS {manifest['ProductVersion']} ({manifest['ProductBuildVersion']}) "
          f"class={ident_entry.get('Info', {}).get('DeviceClass')}", flush=True)

    dt_member = ident['DeviceTree']['Info']['Path']
    dt_out = out / pathlib.Path(dt_member).name
    if not dt_out.is_file():
        print(f'win_unpack: fetching {dt_member}', flush=True)
        aea.get(source, dt_member, str(dt_out))
    ident_bin = out / 'identity.bin'
    if not ident_bin.is_file():
        subprocess.run(
            [sys.executable, str(REPO / 'arch' / 'arm64' / 'boot' / 'mkidentity.py'),
             '--blob', str(ident_bin), str(dt_out)],
            check=True,
        )

    items = [
        ('OS', 'rootfs', 'rootfs.manifest', out / 'var.skel'),
        ('Cryptex1,SystemOS', 'cryptex/os', 'cryptex_os.manifest', None),
        ('Cryptex1,AppOS', 'cryptex/app', 'cryptex_app.manifest', None),
    ]
    for key, rel_dir, mname, vs_path in items:
        if key not in ident:
            print(f'win_unpack: skipping absent manifest key {key}', flush=True)
            continue
        dst_dir = out.joinpath(*rel_dir.split('/'))
        done = dst_dir / '.done'
        mpath = out / mname
        if done.is_file() and mpath.is_file() and (vs_path is None or vs_path.is_file()):
            print(f'win_unpack: {rel_dir}: already done', flush=True)
            continue
        member_path = ident[key]['Info']['Path']
        base_name = pathlib.Path(member_path).name
        is_aea = base_name.endswith('.aea')
        dmg_name = base_name[:-4] if is_aea else base_name
        dmg_path = tmp / dmg_name
        if not dmg_path.is_file() or dmg_path.stat().st_size == 0:
            print(f'win_unpack: {"decrypting" if is_aea else "fetching"} {member_path} -> {dmg_path.name}', flush=True)
            if is_aea:
                aea.decrypt(source, member_path, str(dmg_path))
            else:
                aea.get(source, member_path, str(dmg_path))
        extract_apfs(dmg_path, dst_dir, mpath, vs_path)
        done.write_text('ok\n', encoding='utf-8')
        if not args.keep_dmg and dmg_path.is_file():
            dmg_path.unlink()

    dyld_link = out / 'dyld'
    dyld_target = out / 'cryptex' / 'os' / 'System' / 'Library' / 'Caches' / 'com.apple.dyld'
    if not os.path.lexists(dyld_link) and dyld_target.is_dir():
        try:
            os.symlink(str(dyld_target), str(dyld_link))
        except OSError:
            subprocess.run(['cmd', '/c', 'mklink', '/J', str(dyld_link), str(dyld_target)], check=True)
    if tmp.exists() and not any(tmp.iterdir()):
        tmp.rmdir()
    print(f'win_unpack: complete in {out}', flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
