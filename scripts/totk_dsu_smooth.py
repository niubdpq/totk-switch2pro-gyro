"""Experimental timing fix for the already-working TotK 0.5.2 DSU patch.
Preserves launcher, saves, axis maps and original backups. Windows only.
"""
import argparse, os, pathlib, re, shutil, subprocess, tempfile
MARKER=b'DSU fixed cadence v3'

def contains(path, marker):
    with path.open('rb') as f:
        tail=b''
        for b in iter(lambda:f.read(1024*1024),b''):
            if marker in tail+b:return True
            tail=b[-len(marker):]
    return False

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--install',default=r'C:\TOTK PC RECOMP\build-cache')
    p.add_argument('--restore',action='store_true')
    args=p.parse_args()
    if os.name!='nt':raise SystemExit('Windows only')
    root=pathlib.Path(args.install).resolve(); kit=root/'build-kit'; work=root/'build-cache'/'work'/'build'
    exe=root/'totk.exe'; archive=kit/'runtime'/'libtotkrt.a'; backup=root/'dsu-before-smoothing'
    src=kit/'dsu-patch-work'/'input.c'; graph=work/'build.ninja'; built=work/'totk.exe'
    ninja=kit/'bin'/'ninja.exe'; ar=kit/'llvm'/'bin'/'llvm-ar.exe'
    if args.restore:
        for f in ('totk.exe','libtotkrt.a'):
            if not (backup/f).is_file():raise SystemExit('Missing backup '+f)
        shutil.copy2(backup/'libtotkrt.a',archive); shutil.copy2(backup/'totk.exe',exe)
        print('Previous working DSU build restored.');return
    for f in (src,graph,exe,archive,ninja,ar):
        if not f.is_file():raise SystemExit(f'Missing {f}')
    if not contains(exe,b'DSU motion waiting') or not contains(archive,b'DSU motion waiting'):raise SystemExit('Existing DSU patch not found')
    if backup.exists():raise SystemExit('Smoothing backup already exists; use --restore if necessary.')
    text=src.read_text(encoding='utf-8')
    old='''            double acc[3], gyro[3];
            if (input_motion_enabled() && dsu_read(acc,gyro))
                motion_feed(motion_global(),acc,gyro,kern_now_ns());
            continue;'''
    new='''            // Match the native SDL polling cadence. Hold the latest validated rate only
            // across short gaps between DSU reports, never across a disconnect.
            static double acc[3], gyro[3];
            static uint64_t received;
            static int announced;
            if (input_motion_enabled()) {
                int fresh = dsu_read(acc,gyro);
                uint64_t now = kern_now_ns();
                if (fresh) {
                    if (received && now - received > 50000000ull)
                        motion_restart(motion_global());
                    received = now;
                    if (!announced) {
                        rt_log("input: DSU fixed cadence v3 (250 Hz polling, 50 ms timeout)");
                        announced = 1;
                    }
                }
                if (received && now - received <= 50000000ull)
                    motion_feed(motion_global(),acc,gyro,now);
            } else {
                if (received) motion_restart(motion_global());
                received = 0;
            }
            continue;'''
    if text.count(old)!=1:raise SystemExit('Unexpected previous DSU source; no files changed.')
    text=text.replace(old,new,1)
    lines=graph.read_text(encoding='utf-8').splitlines()
    cc=next(l for l in lines if l.startswith('cc = ')); flags=next(l for l in lines if l.startswith('rtflags = '))
    link=[l for l in lines if l.startswith('build ') and ': link_lib ' in l and 'totk.exe:' in l]
    rules=[l for l in lines if '--whole-archive' in l and 'libtotkrt.a' in l]
    if len(link)!=1 or len(rules)!=1:raise SystemExit('Unexpected link graph.')
    m=re.search(r'--whole-archive\s+(.*?)\s+-Wl,--no-whole-archive',rules[0])
    if not m or (kit/pathlib.Path(m.group(1).strip('"\''))).resolve()!=archive.resolve():raise SystemExit('Unexpected runtime archive.')
    target=link[0][6:].split(': link_lib ',1)[0].replace('$ ',' ').replace('$:',':').replace('$$','$')
    if (kit/target).resolve()!=built.resolve():raise SystemExit('Unexpected executable target.')
    stage=kit/'dsu-smooth-work';stage.mkdir(exist_ok=True)
    (stage/'input.c').write_text(text,encoding='utf-8')
    (stage/'build.ninja').write_text(cc+'\n'+flags+'\nrule cc_dsu\n  command = $cc $rtflags -c $in -o $out\nbuild dsu-smooth-work/input.o: cc_dsu dsu-smooth-work/input.c\n',encoding='utf-8')
    subprocess.run([str(ninja),'-f','dsu-smooth-work/build.ninja'],cwd=kit,check=True)
    staged=stage/'libtotkrt.a';shutil.copy2(archive,staged)
    subprocess.run([str(ar),'r',str(staged),str(stage/'input.o')],cwd=kit,check=True)
    members=subprocess.check_output([str(ar),'t',str(staged)],cwd=kit,text=True).splitlines()
    if members.count('input.o')!=1 or not contains(staged,MARKER):raise SystemExit('Archive verification failed.')
    backup.mkdir();shutil.copy2(exe,backup/'totk.exe');shutil.copy2(archive,backup/'libtotkrt.a')
    prior=stage/'prior-build.exe';tmp=root/'totk.smooth.new.exe'
    try:
        shutil.copy2(staged,archive)
        if built.exists():os.replace(built,prior)
        subprocess.run([str(ninja),'-f',str(graph),target],cwd=kit,check=True)
        if not contains(built,MARKER):raise RuntimeError('New executable lacks smoothing marker.')
        shutil.copy2(built,tmp);os.replace(tmp,exe)
    except BaseException:
        shutil.copy2(backup/'libtotkrt.a',archive)
        if prior.exists():os.replace(prior,built)
        raise
    print('SUCCESS: DSU timing patch installed. Existing launcher unchanged. Test pitch and yaw at 100% sensitivity.')

if __name__=='__main__':main()
