"""TotK Recomp 0.5.2: experimental DSU-only independent attitude tracking and aim output.
Uses existing installed build tools and V4 source; accepts V4 or V6. No downloads or game data changes.
"""
import argparse, os, pathlib, re, shutil, subprocess

MARKER = b'DSU independent attitude v7'
V4 = b'DSU continuous gravity v4'
V3 = b'DSU fixed cadence v3'
DSU = b'DSU motion waiting'
HELPER = r'''
// DSU-only aiming with independent physical orientation tracking.
// The user's launcher maps the incoming channels to (+X,+Y,+Z). Physical
// angular velocity in the Switch frame has the opposite Z sign. The camera
// convention observed in V4 needs the opposite world-yaw sign back again.
static int dsu_aim_mode_v7(void) {
    static int mode = -1;
    if (mode < 0) {
        const char *dsu = getenv("TOTK_DSU");
        const char *s = getenv("TOTK_DSU_AIM_MODE");
        mode = dsu && !strcmp(dsu,"1") && s && !strcmp(s,"world") ? 1 :
               dsu && !strcmp(dsu,"1") && s && !strcmp(s,"local") ? 2 : 0;
        if (mode) rt_log("motion: DSU independent attitude v7 (%s)",mode==1?"world":"local");
    }
    return mode;
}
static double dsu_cross_v7(void) {
    static double cross = -1.0;
    if (cross < 0.0) {
        const char *s = getenv("TOTK_DSU_CROSS_TALK");
        cross = 0.0;
        if (s && *s) {
            char *end; double v=strtod(s,&end);
            if (!*end && isfinite(v) && v>=0 && v<=0.5) cross=v;
        }
    }
    return cross;
}
static double dsu_dot_v7(const double a[3],const double b[3]) {
    return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
}
static void dsu_right_v7(const double up[3],double right[3]) {
    // Project controller X into the horizontal plane. If X is near vertical,
    // use the controller Y direction to construct a stable fallback.
    right[0]=1-up[0]*up[0]; right[1]=-up[0]*up[1]; right[2]=-up[0]*up[2];
    double n=norm3(right);
    if(n<0.05) {
        const double f[3]={0,1,0}; cross3(f,up,right); n=norm3(right);
    }
    for(int i=0;i<3;i++) right[i]/=n;
}
static double dsu_soft_v7(double x,double amount) {
    double a=fabs(x)-amount; return a>0?copysign(a,x):0.0;
}
static void dsu_rates_v7(const double acc[3],const double gyro[3],
                          const double R[3][3],double dt,int reset,int mode,double out[3]) {
    static double up[3]={0,0,1};
    double n=norm3(acc);
    if(n>=0.5 && (reset || fabs(n-1.0)<0.35)) {
        double k=reset?1.0:1.0-exp(-dt/0.045);
        for(int i=0;i<3;i++) up[i]+=k*(-acc[i]/n-up[i]);
        double l=norm3(up);
        if(l>1e-6) for(int i=0;i<3;i++) up[i]/=l;
        else { up[0]=0;up[1]=0;up[2]=1; }
    }
    double pitch=gyro[0],yaw=gyro[2],roll=gyro[1];
    if(mode==1) {
        double right[3],forward[3],physical[3]={gyro[0],gyro[1],-gyro[2]};
        dsu_right_v7(up,right); cross3(up,right,forward);
        pitch=dsu_dot_v7(physical,right);
        yaw=-dsu_dot_v7(physical,up);
        roll=dsu_dot_v7(physical,forward);
    }
    // Relative soft cross-talk gate, not a speed threshold. Preserve large
    // intentional diagonal movements and suppress small leaked components.
    double cross=dsu_cross_v7();
    double p=dsu_soft_v7(pitch,cross*fmax(fabs(yaw),fabs(roll)));
    double y=dsu_soft_v7(yaw,cross*fmax(fabs(pitch),fabs(roll)));
    // Express the two intended rates in the same moving reference frame that
    // the guest uses to split pitch and yaw. No frozen attitude/acceleration.
    double right[3]; dsu_right_v7(R[2],right);
    for(int i=0;i<3;i++) out[i]=p*right[i]+y*R[2][i];
}
'''

def replace_once(s, old, new):
    if s.count(old) != 1: raise ValueError('Unexpected V4 source anchor: '+old[:85])
    return s.replace(old, new, 1)

def patch_source(s):
    if V4.decode() not in s or MARKER.decode() in s: raise ValueError('Expected unmodified V4 source')
    anchor='void motion_feed(MotionFusion *m, const double acc[3], const double gyro_raw[3], uint64_t now) {'
    s=replace_once(s,anchor,HELPER+'\n'+anchor)
    s=replace_once(s,'    if (m->restart && !reading) goto unlock;', '    int dsu_mode_v7 = dsu_aim_mode_v7();\n    int dsu_reset_v7 = m->restart;\n    if (m->restart && !reading) goto unlock;')
    s=replace_once(s,'    } else integrate(m->R, gyro, acc, dt);\n    MotionState *s', '''    }
    if (dsu_mode_v7) {
        // Integrate the full, unprojected physical rotation. The launcher Z
        // sign is the observed aiming convention, not physical handedness.
        // Never integrate the two-axis output back into the attitude.
        const double physical[3] = {gyro[0], gyro[1], -gyro[2]};
        if (!dsu_reset_v7) integrate(m->R, physical, acc, dt);
        double projected[3];
        dsu_rates_v7(acc, gyro, m->R, dt, dsu_reset_v7, dsu_mode_v7, projected);
        memcpy(gyro, projected, sizeof projected);
    } else if (!dsu_reset_v7) integrate(m->R, gyro, acc, dt);
    MotionState *s''')
    return s

def contains(path, marker):
    if not path.is_file(): return False
    with path.open('rb') as f:
        tail=b''
        for chunk in iter(lambda:f.read(1024*1024),b''):
            if marker in tail+chunk: return True
            tail=chunk[-len(marker):]
    return False

def copy_atomic(src,dst):
    tmp=dst.with_name(dst.name+'.v7.tmp')
    shutil.copy2(src,tmp)
    try: os.replace(tmp,dst)
    finally: tmp.unlink(missing_ok=True)

def launcher_text(text, mode):
    # Preserve existing axis maps and any unrelated launcher configuration.
    lines=text.splitlines()
    lines=[l for l in lines if not re.match(r'\s*set\s+"?TOTK_DSU_(?:AIM_MODE|CROSS_TALK|GRAVITY_GAIN)=', l, re.I)]
    matches=[i for i,l in enumerate(lines) if re.match(r'\s*start\s',l,re.I) and 'totk.exe' in l.lower()]
    if len(matches)!=1: raise ValueError('Cannot find unique totk.exe launch line')
    lines[matches[0]:matches[0]]=['set "TOTK_DSU_GRAVITY_GAIN=0"',f'set "TOTK_DSU_AIM_MODE={mode}"','set "TOTK_DSU_CROSS_TALK=0.00"']
    return '\r\n'.join(lines)+'\r\n'

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--install',default=r'C:\TOTK PC RECOMP\build-cache')
    p.add_argument('--restore',action='store_true')
    p.add_argument('--mode',choices=['world','local','off'],default='world')
    args=p.parse_args()
    if os.name!='nt': raise SystemExit('Windows only')
    root=pathlib.Path(args.install).resolve();kit=root/'build-kit'
    work=root/'build-cache'/'work'/'build'; graph=work/'build.ninja';built=work/'totk.exe'
    exe=root/'totk.exe';archive=kit/'runtime'/'libtotkrt.a';launcher=root/'Launch TOTK with DSU.cmd'
    backup=root/'dsu-before-attitude-v7';stage=kit/'dsu-attitude-v7-work'
    ninja=kit/'bin'/'ninja.exe';ar=kit/'llvm'/'bin'/'llvm-ar.exe'
    src=kit/'dsu-fusion-v4-work'/'motion_fusion.c'
    pairs=[(backup/'totk.exe',exe),(backup/'libtotkrt.a',archive),(backup/'launcher.cmd',launcher)]
    if args.restore:
        if not all(a.is_file() for a,b in pairs): raise SystemExit('Incomplete V7 backup')
        for a,b in pairs: copy_atomic(a,b)
        if (backup/'build-totk.exe').is_file(): copy_atomic(backup/'build-totk.exe',built)
        elif contains(built,MARKER): built.unlink()
        print('Pre-V7 executable, runtime and launcher restored.');return
    for f in (exe,archive,launcher):
        if not f.is_file(): raise SystemExit('Missing '+str(f))
    if contains(exe,MARKER) and contains(archive,MARKER):
        launcher.write_bytes(launcher_text(launcher.read_text(encoding='ascii'),args.mode).encode('ascii'))
        print('V7 already installed; launcher mode:',args.mode);return
    if backup.exists(): raise SystemExit('V7 backup already exists; move dsu-before-attitude-v7 aside before reinstalling. Existing backup retained.')
    for f in (src,graph,ninja,ar):
        if not f.is_file(): raise SystemExit('Missing '+str(f))
    status = {}
    for f in (exe, archive):
        status[f] = {m: contains(f, m) for m in (DSU, V4, V3)}
        print(f'{f.name}: DSU={status[f][DSU]}, V4={status[f][V4]}, V3={status[f][V3]}', flush=True)
        if not status[f][DSU] or not status[f][V4]:
            raise SystemExit('Original DSU or V4 marker missing in '+str(f)+'; no game files changed.')
    if status[exe][V3] and not status[archive][V3]:
        raise SystemExit('Runtime archive lacks the V3 timing patch present in the executable; no game files changed.')
    required = (MARKER, V4, DSU) + ((V3,) if status[archive][V3] else ())
    print('V3 timing patch:', 'retained' if status[archive][V3] else 'not installed (optional)', flush=True)
    launch=launcher_text(launcher.read_text(encoding='ascii'),args.mode)
    for mapping in ('TOTK_DSU_GYRO_MAP=1,2,3','TOTK_DSU_ACCEL_MAP=-1,-2,-3'):
        if mapping not in launch: raise SystemExit('Unexpected launcher mapping: '+mapping)
    lines=graph.read_text(encoding='utf-8').splitlines()
    cc=next(l for l in lines if l.startswith('cc = '));flags=next(l for l in lines if l.startswith('rtflags = '))
    link=[l for l in lines if l.startswith('build ') and ': link_lib ' in l and 'totk.exe:' in l]
    rules=[l for l in lines if '--whole-archive' in l and 'libtotkrt.a' in l]
    if len(link)!=1 or len(rules)!=1 or '-march=x86-64-v2' in flags: raise SystemExit('Unexpected link graph/CPU')
    m=re.search(r'--whole-archive\s+(.*?)\s+-Wl,--no-whole-archive',rules[0])
    if not m or (kit/pathlib.Path(m.group(1).strip('\"\''))).resolve()!=archive.resolve(): raise SystemExit('Unexpected runtime archive')
    target=link[0][6:].split(': link_lib ',1)[0].replace('$ ',' ').replace('$:',':').replace('$$','$')
    if (kit/target).resolve()!=built.resolve(): raise SystemExit('Unexpected executable target')
    stage.mkdir(exist_ok=True)
    (stage/'motion_fusion.c').write_text(patch_source(src.read_text(encoding='utf-8')),encoding='utf-8')
    (stage/'build.ninja').write_text(cc+'\n'+flags+'\nrule cc_fusion\n  command = $cc $rtflags -c $in -o $out\nbuild dsu-attitude-v7-work/motion_fusion.o: cc_fusion dsu-attitude-v7-work/motion_fusion.c\n',encoding='utf-8')
    subprocess.run([str(ninja),'-f','dsu-attitude-v7-work/build.ninja'],cwd=kit,check=True)
    members=subprocess.check_output([str(ar),'t',str(archive)],cwd=kit,text=True).splitlines()
    if members.count('motion_fusion.o')!=1: raise SystemExit('Expected one motion_fusion.o')
    staged=stage/'libtotkrt.a';shutil.copy2(archive,staged)
    subprocess.run([str(ar),'r',str(staged),str(stage/'motion_fusion.o')],cwd=kit,check=True)
    if not all(contains(staged,m) for m in required): raise SystemExit('Staged archive validation failed')
    backup.mkdir()
    for a,b in pairs: shutil.copy2(b,a)
    if built.exists(): shutil.copy2(built,backup/'build-totk.exe')
    try:
        copy_atomic(staged,archive)
        built.unlink(missing_ok=True)
        subprocess.run([str(ninja),'-f',str(graph),target],cwd=kit,check=True)
        if not all(contains(built,m) for m in required): raise RuntimeError('New executable validation failed')
        copy_atomic(built,exe)
        (stage/'launcher.cmd').write_bytes(launch.encode('ascii'))
        copy_atomic(stage/'launcher.cmd',launcher)
    except BaseException:
        for a,b in pairs: copy_atomic(a,b)
        if (backup/'build-totk.exe').is_file(): copy_atomic(backup/'build-totk.exe',built)
        else: built.unlink(missing_ok=True)
        raise
    print('SUCCESS: V7 installed; mode:',args.mode,'; full physical attitude, zero gravity gain, no cross-talk gate. Launch your usual DSU shortcut.')

if __name__=='__main__': main()
