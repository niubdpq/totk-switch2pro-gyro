"""Experimental DSU-only continuous gravity correction for TotK Recomp 0.5.2.
Replaces only motion_fusion.o in the existing runtime archive. Windows only.
Does not edit game data, saves, controller software, or launcher.
"""
import argparse, hashlib, os, pathlib, re, shutil, subprocess, urllib.request

COMMIT = 'a08476d1d70f9b88148bf60b630d14201d849fcb'
BLOB = '136908b20c607c87f6f537240294d232e1cb6500'
URL = f'https://raw.githubusercontent.com/valentderah/totk-pc-recomp/{COMMIT}/runtime/motion_fusion.c'
MARKER = b'DSU continuous gravity v4'
OLD = '''    if (fabs(n - 1) < 0.15) {   // not being accelerated: turn the estimated down toward the measured one
        double kp = fabs(n - 1) < 0.05 && norm3(gyro) < STILL_RATE ? STILL_GAIN : 0.5;'''
NEW = '''    // DSU only: avoid hard transitions at STILL_RATE and at the acceleration gate.
    // Keep the original SDL behaviour and leave the reported gyro rate unmodified.
    static int dsu_mode = -1;
    static double dsu_gain = 0.5;
    if (dsu_mode < 0) {
        const char *mode = getenv("TOTK_DSU");
        dsu_mode = mode && !strcmp(mode, "1");
        if (dsu_mode) {
            const char *value = getenv("TOTK_DSU_GRAVITY_GAIN");
            if (value && *value) {
                char *end;
                double gain = strtod(value, &end);
                if (!*end && isfinite(gain) && gain >= 0.0 && gain <= 4.0) dsu_gain = gain;
            }
            rt_log("motion: DSU continuous gravity v4 (gain %.2f)", dsu_gain);
        }
    }
    double err = fabs(n - 1.0);
    if (err < 0.15) {
        double kp;
        if (dsu_mode) {
            // Smoothly taper gravity feedback between 0.05 G and 0.15 G error.
            double t = (0.15 - err) / 0.10;
            if (t > 1.0) t = 1.0;
            if (t < 0.0) t = 0.0;
            kp = dsu_gain * t * t * (3.0 - 2.0 * t);
        } else {
            kp = err < 0.05 && norm3(gyro) < STILL_RATE ? STILL_GAIN : 0.5;
        }'''

def patch_source(source):
    if source.count(OLD) != 1:
        raise ValueError('Unexpected motion fusion source; refusing to patch.')
    return source.replace(OLD, NEW, 1)

def contains(path, marker):
    if not path.is_file(): return False
    with path.open('rb') as f:
        tail = b''
        for chunk in iter(lambda: f.read(1024*1024), b''):
            if marker in tail + chunk: return True
            tail = chunk[-len(marker):]
    return False

def copy_atomic(source, dest):
    tmp = dest.with_name(dest.name + '.dsuv4.tmp')
    shutil.copy2(source, tmp)
    try: os.replace(tmp, dest)
    finally: tmp.unlink(missing_ok=True)

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--install', default=r'C:\TOTK PC RECOMP\build-cache')
    p.add_argument('--restore', action='store_true')
    p.add_argument('--source', type=pathlib.Path, help='Optional local pinned upstream motion_fusion.c')
    args = p.parse_args()
    if os.name != 'nt': raise SystemExit('Windows only.')
    root = pathlib.Path(args.install).resolve(); kit = root/'build-kit'
    work = root/'build-cache'/'work'/'build'; graph = work/'build.ninja'
    exe = root/'totk.exe'; archive = kit/'runtime'/'libtotkrt.a'; built = work/'totk.exe'
    backup = root/'dsu-before-fusion-v4'; stage = kit/'dsu-fusion-v4-work'
    ninja = kit/'bin'/'ninja.exe'; ar = kit/'llvm'/'bin'/'llvm-ar.exe'
    if args.restore:
        for name in ('totk.exe', 'libtotkrt.a'):
            if not (backup/name).is_file(): raise SystemExit('Incomplete backup: '+name)
        copy_atomic(backup/'totk.exe', exe); copy_atomic(backup/'libtotkrt.a', archive)
        if (backup/'build-totk.exe').is_file(): copy_atomic(backup/'build-totk.exe', built)
        elif built.exists() and contains(built, MARKER): built.unlink()
        print('Previous DSU build restored. Backup retained.'); return
    for f in (exe, archive, graph, ninja, ar):
        if not f.is_file(): raise SystemExit(f'Missing {f}')
    if backup.exists(): raise SystemExit(f'Backup already exists: {backup}. Do not overwrite it.')
    for f in (exe, archive):
        if not contains(f, b'DSU motion waiting'): raise SystemExit(f'Existing DSU patch missing in {f}')
        if contains(f, MARKER): raise SystemExit('V4 is already installed.')
    lines = graph.read_text(encoding='utf-8').splitlines()
    cc = next(l for l in lines if l.startswith('cc = ')); flags = next(l for l in lines if l.startswith('rtflags = '))
    link = [l for l in lines if l.startswith('build ') and ': link_lib ' in l and 'totk.exe:' in l]
    rules = [l for l in lines if '--whole-archive' in l and 'libtotkrt.a' in l]
    if len(link) != 1 or len(rules) != 1 or '-march=x86-64-v2' in flags: raise SystemExit('Unexpected link graph or CPU variant.')
    m = re.search(r'--whole-archive\s+(.*?)\s+-Wl,--no-whole-archive', rules[0])
    if not m or (kit/pathlib.Path(m.group(1).strip('\"\''))).resolve() != archive.resolve(): raise SystemExit('Unexpected runtime archive.')
    target = link[0][6:].split(': link_lib ', 1)[0].replace('$ ', ' ').replace('$:', ':').replace('$$', '$')
    if (kit/target).resolve() != built.resolve(): raise SystemExit('Unexpected executable target.')
    if args.source: data = args.source.read_bytes()
    else:
        print('Fetching pinned upstream motion_fusion.c (source only)...', flush=True)
        with urllib.request.urlopen(URL, timeout=30) as response: data = response.read()
    blob = hashlib.sha1(b'blob '+str(len(data)).encode()+b'\0'+data).hexdigest()
    if blob != BLOB: raise SystemExit(f'Unexpected source blob {blob}; no game files changed.')
    source = patch_source(data.decode('utf-8'))
    stage.mkdir(exist_ok=True)
    (stage/'motion_fusion.c').write_text(source, encoding='utf-8')
    (stage/'build.ninja').write_text(cc+'\n'+flags+'\nrule cc_fusion\n  command = $cc $rtflags -c $in -o $out\nbuild dsu-fusion-v4-work/motion_fusion.o: cc_fusion dsu-fusion-v4-work/motion_fusion.c\n', encoding='utf-8')
    subprocess.run([str(ninja), '-f', 'dsu-fusion-v4-work/build.ninja'], cwd=kit, check=True)
    members = subprocess.check_output([str(ar), 't', str(archive)], cwd=kit, text=True).splitlines()
    if members.count('motion_fusion.o') != 1: raise SystemExit('Expected one motion_fusion.o in runtime archive.')
    staged = stage/'libtotkrt.a'; shutil.copy2(archive, staged)
    subprocess.run([str(ar), 'r', str(staged), str(stage/'motion_fusion.o')], cwd=kit, check=True)
    members = subprocess.check_output([str(ar), 't', str(staged)], cwd=kit, text=True).splitlines()
    if members.count('motion_fusion.o') != 1 or not contains(staged, MARKER) or not contains(staged, b'DSU motion waiting'):
        raise SystemExit('Staged archive validation failed.')
    backup.mkdir(); shutil.copy2(exe, backup/'totk.exe'); shutil.copy2(archive, backup/'libtotkrt.a')
    if built.exists(): shutil.copy2(built, backup/'build-totk.exe')
    try:
        copy_atomic(staged, archive)
        if built.exists(): built.unlink()
        print('Force relinking existing game build...', flush=True)
        subprocess.run([str(ninja), '-f', str(graph), target], cwd=kit, check=True)
        if not contains(built, MARKER) or not contains(built, b'DSU motion waiting'): raise RuntimeError('New executable is missing DSU markers.')
        if contains(backup/'totk.exe', b'DSU fixed cadence v3') and not contains(built, b'DSU fixed cadence v3'):
            raise RuntimeError('New executable lost V3 timing patch.')
        copy_atomic(built, exe)
    except BaseException:
        copy_atomic(backup/'libtotkrt.a', archive)
        if (backup/'build-totk.exe').is_file(): copy_atomic(backup/'build-totk.exe', built)
        elif built.exists(): built.unlink()
        raise
    print('SUCCESS: DSU continuous gravity v4 installed. Default gain 0.5. Launcher unchanged.')
    print('Original DSU build saved in', backup)

if __name__ == '__main__': main()
