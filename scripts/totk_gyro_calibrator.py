"""TotK Recomp 0.5.2: experimental DSU-only independent attitude tracking and aim output.
Guided DSU calibration and live game tuning for an existing V8 build. No downloads or game data changes.
"""
import argparse, os, pathlib, re, shutil, subprocess

MARKER = b'DSU measured calibration v9'
V4 = b'DSU continuous gravity v4'
V3 = b'DSU fixed cadence v3'
DSU = b'DSU motion waiting'
V8 = b'DSU full roll attitude v8'
HELPER = r'''
#include <stdio.h>
// Calibration profile: version, matrix, bias(rad/s), output normalization,
// pitch/yaw/roll gains, yaw sign, mode, gravity reference time constant.
static double dsu_cal[24]={1, 1,0,0, 0,1,0, 0,0,-1, 0,0,0, 1,1,1, 0.5,2.0,1, 1,0, 0.250,0,0};
static int dsu_cal_enabled(void) {
    static int enabled=-1;
    if(enabled<0) { const char *s=getenv("TOTK_DSU"); enabled=s && !strcmp(s,"1");
        if(enabled) rt_log("motion: DSU measured calibration v9"); }
    return enabled;
}
static void dsu_cal_reload(uint64_t now) {
    static uint64_t last=0;
    if(last && now>=last && now-last<250000000ull) return;
    last=now;
    FILE *f=fopen("dsu_calibration.cfg","r");
    if(!f) return;
    double v[24]; int ok=1;
    for(int i=0;i<24;i++) if(fscanf(f,"%lf",&v[i])!=1 || !isfinite(v[i])) {ok=0;break;}
    fclose(f);
    if(!ok || v[0]!=1 || (v[19]!=1 && v[19]!=-1) || (v[20]!=0 && v[20]!=1 && v[20]!=2) || v[21]<0.005 || v[21]>1) return;
    for(int i=1;i<=9;i++) if(fabs(v[i])>100) return;
    for(int i=10;i<=12;i++) if(fabs(v[i])>3) return;
    for(int i=13;i<=15;i++) if(v[i]<0.001 || v[i]>100) return;
    for(int i=16;i<=18;i++) if(v[i]<0 || v[i]>4) return;
    memcpy(dsu_cal,v,sizeof v);
}
static double dsu_cal_dot(const double a[3],const double b[3]) {return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
static void dsu_cal_right(const double up[3],double r[3]) {
    r[0]=1-up[0]*up[0];r[1]=-up[0]*up[1];r[2]=-up[0]*up[2];
    double n=norm3(r);
    if(n<0.05) {const double f[3]={0,1,0};cross3(f,up,r);n=norm3(r);}
    for(int i=0;i<3;i++)r[i]/=n;
}
static void dsu_cal_physical(const double in[3],double out[3]) {
    double g[3]; for(int i=0;i<3;i++)g[i]=in[i]-dsu_cal[10+i];
    for(int i=0;i<3;i++)out[i]=dsu_cal_dot(dsu_cal+1+i*3,g);
}
static void dsu_cal_output(const double acc[3],const double physical[3],const double R[3][3],double dt,int reset,double out[3]) {
    static double up[3]={0,0,1};
    double n=norm3(acc);
    if(n>=0.5 && (reset || fabs(n-1)<0.35)) {
        double k=reset?1:1-exp(-dt/dsu_cal[21]);
        for(int i=0;i<3;i++)up[i]+=k*(-acc[i]/n-up[i]);
        double l=norm3(up);if(l>1e-6)for(int i=0;i<3;i++)up[i]/=l;
        else {up[0]=0;up[1]=0;up[2]=1;}
    }
    double g[3];for(int i=0;i<3;i++)g[i]=physical[i]*dsu_cal[13+i];
    int mode=(int)dsu_cal[20];
    if(mode==1) { // Native: full body-frame angular velocity; no projection.
        out[0]=g[0]*dsu_cal[16];out[1]=g[1]*dsu_cal[18];out[2]=g[2]*dsu_cal[17]*dsu_cal[19];return;
    }
    double pitch=g[0],yaw=g[2],roll=g[1];
    if(mode==0) {double right[3],forward[3];dsu_cal_right(up,right);cross3(up,right,forward);
        pitch=dsu_cal_dot(g,right);yaw=dsu_cal_dot(g,up);roll=dsu_cal_dot(g,forward);}
    double right[3],forward[3];dsu_cal_right(R[2],right);cross3(R[2],right,forward);
    for(int i=0;i<3;i++)out[i]=pitch*dsu_cal[16]*right[i]+yaw*dsu_cal[17]*dsu_cal[19]*R[2][i]+roll*dsu_cal[18]*forward[i];
}
'''

def replace_once(s, old, new):
    if s.count(old) != 1: raise ValueError('Unexpected V4 source anchor: '+old[:85])
    return s.replace(old, new, 1)

def patch_source(s):
    if V4.decode() not in s or MARKER.decode() in s: raise ValueError('Expected unmodified V4 source')
    anchor='void motion_feed(MotionFusion *m, const double acc[3], const double gyro_raw[3], uint64_t now) {'
    s=replace_once(s,anchor,HELPER+'\n'+anchor)
    s=replace_once(s,'    if (m->restart && !reading) goto unlock;', '    int dsu_cal_on = dsu_cal_enabled();\n    int dsu_reset = m->restart;\n    if (m->restart && !reading) goto unlock;')
    s=replace_once(s,'    } else integrate(m->R, gyro, acc, dt);\n    MotionState *s', '''    }
    if (dsu_cal_on) {
        dsu_cal_reload(now);
        double physical[3], projected[3];
        // Use raw input here: our measured bias replaces runtime bias in DSU mode.
        dsu_cal_physical(gyro_raw,physical);
        if (!dsu_reset) integrate(m->R,physical,acc,dt);
        dsu_cal_output(acc,physical,m->R,dt,dsu_reset,projected);
        memcpy(gyro,projected,sizeof projected);
    } else if (!dsu_reset) integrate(m->R,gyro,acc,dt);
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
    tmp=dst.with_name(dst.name+'.v9.tmp')
    shutil.copy2(src,tmp)
    try: os.replace(tmp,dst)
    finally: tmp.unlink(missing_ok=True)

def launcher_text(text, mode, roll_gain=1.0):
    # Preserve existing axis maps and any unrelated launcher configuration.
    lines=text.splitlines()
    lines=[l for l in lines if not re.match(r'\s*set\s+"?TOTK_DSU_(?:AIM_MODE|CROSS_TALK|GRAVITY_GAIN|ROLL_GAIN)=', l, re.I)]
    matches=[i for i,l in enumerate(lines) if re.match(r'\s*start\s',l,re.I) and 'totk.exe' in l.lower()]
    if len(matches)!=1: raise ValueError('Cannot find unique totk.exe launch line')
    lines[matches[0]:matches[0]]=['set "TOTK_DSU_GRAVITY_GAIN=0"',f'set "TOTK_DSU_AIM_MODE={mode}"','set "TOTK_DSU_CROSS_TALK=0.00"',f'set "TOTK_DSU_ROLL_GAIN={roll_gain:.3f}"']
    return '\r\n'.join(lines)+'\r\n'

def install_main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--install',default=r'C:\TOTK PC RECOMP\build-cache')
    p.add_argument('--restore',action='store_true')
    p.add_argument('--mode',choices=['world','local','off'],default='world')
    p.add_argument('--roll-gain',type=float,default=1.0,help='0 = V7 output; 1 = full roll output')
    args=p.parse_args()
    if not 0 <= args.roll_gain <= 1: p.error('--roll-gain must be between 0 and 1')
    if os.name!='nt': raise SystemExit('Windows only')
    root=pathlib.Path(args.install).resolve();kit=root/'build-kit'
    work=root/'build-cache'/'work'/'build'; graph=work/'build.ninja';built=work/'totk.exe'
    exe=root/'totk.exe';archive=kit/'runtime'/'libtotkrt.a';launcher=root/'Launch TOTK with DSU.cmd'
    backup=root/'dsu-before-calibration-v9';stage=kit/'dsu-calibration-v9-work'
    ninja=kit/'bin'/'ninja.exe';ar=kit/'llvm'/'bin'/'llvm-ar.exe'
    src=kit/'dsu-fusion-v4-work'/'motion_fusion.c'
    pairs=[(backup/'totk.exe',exe),(backup/'libtotkrt.a',archive),(backup/'launcher.cmd',launcher)]
    if args.restore:
        if not all(a.is_file() for a,b in pairs): raise SystemExit('Incomplete V9 backup')
        for a,b in pairs: copy_atomic(a,b)
        if (backup/'build-totk.exe').is_file(): copy_atomic(backup/'build-totk.exe',built)
        elif contains(built,MARKER): built.unlink()
        print('Pre-calibration (V8) executable, runtime and launcher restored.');return
    for f in (exe,archive,launcher):
        if not f.is_file(): raise SystemExit('Missing '+str(f))
    if contains(exe,MARKER) and contains(archive,MARKER):
        launcher.write_bytes(launcher_text(launcher.read_text(encoding='ascii'),args.mode,args.roll_gain).encode('ascii'))
        print('Calibration runtime already installed; launcher mode:',args.mode);return
    if backup.exists(): raise SystemExit('V9 backup already exists; move dsu-before-calibration-v9 aside before reinstalling. Existing backup retained.')
    for f in (src,graph,ninja,ar):
        if not f.is_file(): raise SystemExit('Missing '+str(f))
    status = {}
    for f in (exe, archive):
        status[f] = {m: contains(f, m) for m in (DSU, V4, V3, V8)}
        print(f'{f.name}: DSU={status[f][DSU]}, V4={status[f][V4]}, V3={status[f][V3]}', flush=True)
        if not status[f][DSU] or not status[f][V4] or not status[f][V8]:
            raise SystemExit('Original DSU, V4 or V8 marker missing in '+str(f)+'; no game files changed.')
    if status[exe][V3] and not status[archive][V3]:
        raise SystemExit('Runtime archive lacks the V3 timing patch present in the executable; no game files changed.')
    required = (MARKER, V4, DSU) + ((V3,) if status[archive][V3] else ())
    print('V3 timing patch:', 'retained' if status[archive][V3] else 'not installed (optional)', flush=True)
    launch=launcher_text(launcher.read_text(encoding='ascii'),args.mode,args.roll_gain)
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
    (stage/'build.ninja').write_text(cc+'\n'+flags+'\nrule cc_fusion\n  command = $cc $rtflags -c $in -o $out\nbuild dsu-calibration-v9-work/motion_fusion.o: cc_fusion dsu-calibration-v9-work/motion_fusion.c\n',encoding='utf-8')
    subprocess.run([str(ninja),'-f','dsu-calibration-v9-work/build.ninja'],cwd=kit,check=True)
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
    print('SUCCESS: calibration runtime installed. Launch from the calibration utility or your usual DSU shortcut.')



# ---- Guided DSU sensor measurement and in-game calibration UI ----
import math, csv, secrets, socket, statistics, struct, sys, time, zlib
from pathlib import Path
DEFAULT_ROOT=Path(r'C:\TOTK PC RECOMP\build-cache')
DEFAULT=[1,1,0,0,0,1,0,0,0,-1,0,0,0,1,1,1,0.5,2.0,1,1,0,.250,0,0]

def default_tuning(v):
    result=list(v)
    result[16:22]=DEFAULT[16:22]
    return result
MODES=['World-relative (V8-style)','Native 3-axis','Controller-relative']

def invert(a):
    m=[list(row)+[float(i==j) for j in range(3)] for i,row in enumerate(a)]
    for i in range(3):
        k=max(range(i,3),key=lambda j:abs(m[j][i]))
        if abs(m[k][i])<1e-5: raise ValueError('Axis response is singular: repeat rotations.')
        m[i],m[k]=m[k],m[i]; d=m[i][i];m[i]=[v/d for v in m[i]]
        for j in range(3):
            if j!=i:
                f=m[j][i];m[j]=[x-f*y for x,y in zip(m[j],m[i])]
    return [r[3:] for r in m]

def norm(v):return math.sqrt(sum(x*x for x in v))
def median_vec(rows,offset):return [statistics.median(r[offset+i] for r in rows) for i in range(3)]

def solve_calibration(trials,bias):
    # Each pair is a measured +90 deg physical rotation (yaw is clockwise = -Z).
    cols=[]; quality=[]
    for i,(a,b) in enumerate(trials):
        mean=[(x+y)/2 for x,y in zip(a,b)]
        error=norm([x-y for x,y in zip(a,b)])/max(norm(mean),1e-9)
        quality.append(error)
        if error>0.35:raise ValueError(f'{["Pitch","Roll","Yaw"][i]} repetitions disagree by {error:.0%}; repeat with exact 90° turns. No calibration applied.')
        if norm(mean)<0.5:raise ValueError('Measured rotation too small; repeat the test.')
        cols.append([x/(90 if i<2 else -90) for x in mean])
    response=[[cols[j][i] for j in range(3)] for i in range(3)]
    matrix=invert(response)
    cond=max(sum(abs(x) for x in row) for row in response)*max(sum(abs(x) for x in row) for row in matrix)
    if cond>25 or max(abs(x) for row in matrix for x in row)>100:raise ValueError('Axis measurements are too inconsistent or require excessive gain. No calibration applied.')
    scale=[1/norm(row) for row in matrix]
    return matrix,scale,quality,cond

class Dsu:
    def __init__(self):
        self.server=('127.0.0.1',26760); self.sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1',0));self.sock.settimeout(.05)
        data=struct.pack('<IBB6s',0x100002,1,0,b'\0'*6)
        self.req=bytearray(struct.pack('<4sHHII',b'DSUC',1001,len(data),0,secrets.randbits(32))+data)
        struct.pack_into('<I',self.req,8,zlib.crc32(self.req)); self.seq=None
    def close(self):self.sock.close()
    def capture(self,seconds,go=None):
        # Discard queued packets from the previous dialog/physical setup.
        self.sock.setblocking(False)
        try:
            for _ in range(10000):
                try:self.sock.recvfrom(512)
                except BlockingIOError:break
        finally:self.sock.settimeout(.05)
        start=time.monotonic(); last=-1e9; rows=[]; said=False
        while time.monotonic()-start<seconds:
            t=time.monotonic()-start
            if go and not said and t>=1:go();said=True
            if t-last>=.5:self.sock.sendto(self.req,self.server);last=t
            try:p,addr=self.sock.recvfrom(512)
            except socket.timeout:continue
            if addr!=self.server or len(p)!=100 or p[:4]!=b'DSUS' or p[20]!=0 or p[21]!=2 or not p[31]:continue
            if struct.unpack_from('<I',p,16)[0]!=0x100002 or zlib.crc32(p[:8]+b'\0'*4+p[12:])!=struct.unpack_from('<I',p,8)[0]:continue
            seq=struct.unpack_from('<I',p,32)[0]; stamp=struct.unpack_from('<Q',p,68)[0]
            if self.seq is not None and not 0<((seq-self.seq)&0xffffffff)<0x80000000:continue
            vals=struct.unpack_from('<6f',p,76)
            if not all(math.isfinite(x) for x in vals):continue
            self.seq=seq;rows.append((time.monotonic()-start,stamp,seq,*vals))
        if len(rows)<max(20,seconds*15):raise ValueError('Insufficient DSU data. Close TOTK and Cemu; check ConnectYourPro DSU slot 0.')
        return rows

def integrate_rows(rows,bias):
    total=[0.,0.,0.]; covered=0.; bad=0
    for a,b in zip(rows,rows[1:]):
        dt=(b[1]-a[1])/1e6
        if not 0<dt<=.12:bad+=1;continue
        covered+=dt
        for i in range(3):total[i]+=((a[6+i]+b[6+i])/2-bias[i])*dt
    if covered<rows[-1][0]*.8 or bad>max(3,len(rows)*.03):raise ValueError('DSU timestamps have excessive gaps; repeat the test.')
    return total

def angle_between(a,b):
    return math.degrees(math.acos(max(-1,min(1,sum(x*y for x,y in zip(a,b))/(norm(a)*norm(b))))))

def running():
    if os.name!='nt':return False
    out=subprocess.check_output(['tasklist','/FI','IMAGENAME eq totk.exe','/FO','CSV','/NH'],text=True,errors='replace',creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
    return '"totk.exe"' in out.lower()

def write_profile(path,v):
    if len(v)!=24 or not all(math.isfinite(x) for x in v):raise ValueError('Invalid profile')
    tmp=path.with_suffix('.tmp');tmp.write_text(' '.join(f'{x:.10g}' for x in v)+'\n',encoding='ascii');os.replace(tmp,path)

class App:
    def __init__(self,root,folder):
        import tkinter as tk
        from tkinter import ttk,messagebox
        self.tk=tk;self.ttk=ttk;self.msg=messagebox;self.root=root;self.folder=folder;self.cfg=folder/'dsu_calibration.cfg';self.exe=folder/'totk.exe';self.launcher=folder/'Launch TOTK with DSU.cmd'
        self.v=DEFAULT.copy()
        if self.cfg.is_file():
            try:
                v=[float(x) for x in self.cfg.read_text().split()]
                if len(v)==24 and v[0]==1 and all(math.isfinite(x) for x in v):self.v=v
            except (ValueError,OSError):pass
        root.title('TOTK • DSU Motion Calibrator');root.geometry('760x680');root.minsize(690,620)
        outer=ttk.Frame(root,padding=18);outer.pack(fill='both',expand=True)
        ttk.Label(outer,text='TOTK motion calibration',font=('Segoe UI',19,'bold')).pack(anchor='w')
        ttk.Label(outer,text='Measure your controller, then tune the real game. Gravity gain remains zero.',wraplength=680).pack(anchor='w',pady=(3,12))
        self.state=tk.StringVar();ttk.Label(outer,textvariable=self.state,wraplength=680).pack(anchor='w',pady=(0,8))
        buttons=ttk.Frame(outer);buttons.pack(fill='x')
        ttk.Button(buttons,text='1  Install calibration runtime',command=self.install).pack(side='left',padx=(0,6))
        ttk.Button(buttons,text='2  Measure controller',command=self.measure).pack(side='left',padx=6)
        ttk.Button(buttons,text='3  Launch TOTK',command=self.launch).pack(side='left',padx=6)
        panel=ttk.LabelFrame(outer,text='Live game tuning',padding=12);panel.pack(fill='x',pady=15)
        self.mode=tk.StringVar(value=MODES[int(self.v[20])] if self.v[20] in (0,1,2) else MODES[0]);self.yaw=tk.BooleanVar(value=self.v[19]<0)
        ttk.Label(panel,text='Motion model').grid(row=0,column=0,sticky='w')
        ttk.Combobox(panel,textvariable=self.mode,values=MODES,state='readonly',width=30).grid(row=0,column=1,sticky='w',padx=8)
        ttk.Checkbutton(panel,text='Reverse yaw output',variable=self.yaw).grid(row=0,column=2,sticky='w')
        self.gains=[]
        for row,(label,i,lo,hi) in enumerate([('Pitch gain',16,0,3),('Yaw gain',17,0,3),('Roll gain',18,0,3),('Gravity reference smoothing (s)',21,.005,.25)],1):
            ttk.Label(panel,text=label).grid(row=row,column=0,sticky='w',pady=6)
            var=tk.DoubleVar(value=self.v[i]);read=tk.StringVar(value=f'{var.get():.3f}')
            ttk.Scale(panel,from_=lo,to=hi,variable=var,command=lambda x,r=read:r.set(f'{float(x):.3f}')).grid(row=row,column=1,sticky='ew',padx=8)
            ttk.Label(panel,textvariable=read,width=8).grid(row=row,column=2,sticky='w');self.gains.append((i,var,read))
        panel.columnconfigure(1,weight=1)
        bar=ttk.Frame(panel);bar.grid(row=5,column=0,columnspan=3,sticky='w',pady=(8,0))
        ttk.Button(bar,text='Apply live / save',command=self.apply).pack(side='left',padx=(0,8))
        ttk.Button(bar,text='Reset tuning to defaults',command=self.reset).pack(side='left')
        ttk.Label(outer,text='In-game test: aim at a fixed mark, move up/down, left/right, then draw clockwise and anticlockwise circles. Try Native 3-axis and World-relative, and adjust roll gain. Apply while TOTK runs; no restart for gains or modes.',wraplength=680,justify='left').pack(anchor='w',pady=(0,10))
        self.log=tk.Text(outer,height=8,wrap='word',font=('Consolas',10));self.log.pack(fill='both',expand=True);self.say('Keep ConnectYourPro sensitivity fixed after measuring. Close TOTK and Cemu for measurements. Use this tool for in-game gain changes.')
        foot=ttk.Frame(outer);foot.pack(fill='x',pady=(10,0));ttk.Button(foot,text='Restore previous build',command=self.restore).pack(side='left');ttk.Button(foot,text='Open profile folder',command=lambda:os.startfile(str(folder))).pack(side='right')
        self.refresh()
    def say(self,s):self.log.insert('end',s+'\n');self.log.see('end');self.root.update_idletasks();print(s,flush=True)
    def refresh(self):
        ok=contains(self.exe,MARKER);self.state.set(('Calibration runtime installed' if ok else 'Calibration runtime not installed')+'  |  '+str(self.folder))
    def guard(self):
        if running():raise ValueError('Close TOTK first.')
    def run_runtime(self,restore=False):
        self.guard()
        if not self.msg.askyesno('Runtime change','Restore your previous executable and launcher?' if restore else 'Install a calibration-enabled runtime? Your current executable, archive and launcher will be backed up.'):return
        self.say('Starting '+('restore' if restore else 'installation')+'; see PowerShell for compiler output.')
        self.root.update_idletasks()
        cmd=[sys.executable,str(Path(__file__).resolve()),'--runtime','--install',str(self.folder)]
        if restore:cmd.append('--restore')
        subprocess.run(cmd,check=True)
        self.refresh();self.say('Restore complete.' if restore else 'Runtime installed. You can measure or launch the game.')
    def install(self):
        try:
            self.guard()
            if not self.cfg.exists():write_profile(self.cfg,self.v)
            self.run_runtime()
        except Exception as e:self.msg.showerror('Install failed',str(e));self.say(str(e))
    def restore(self):
        try:self.run_runtime(True)
        except Exception as e:self.msg.showerror('Restore failed',str(e));self.say(str(e))
    def launch(self):
        try:
            if not contains(self.exe,MARKER):raise ValueError('Install the calibration runtime first.')
            if running():raise ValueError('TOTK is already running.')
            self.apply();os.startfile(str(self.launcher));self.say('Game launched. Return here to tune gains live.')
        except Exception as e:self.msg.showerror('Launch failed',str(e))
    def apply(self):
        try:
            for i,var,read in self.gains:self.v[i]=var.get()
            self.v[19]=-1 if self.yaw.get() else 1;self.v[20]=MODES.index(self.mode.get())
            write_profile(self.cfg,self.v);self.say('Profile saved. Live settings reload within ~0.25 s while motion input is active.')
        except Exception as e:self.msg.showerror('Save failed',str(e))
    def reset(self):
        if not self.msg.askyesno('Reset tuning','Apply default tuning while preserving measured sensor calibration?'):return
        self.v=default_tuning(self.v);self.mode.set(MODES[0]);self.yaw.set(False)
        for i,var,read in self.gains:
            var.set(self.v[i]);read.set(f'{var.get():.3f}')
        self.apply()
    def measure(self):
        import winsound
        dsu=None;raw=[]
        try:
            self.guard()
            if not self.msg.askokcancel('Physical calibration','Close Cemu too. Keep ConnectYourPro running at your normal sensitivity and DO NOT change it afterwards.\n\nYou will do six precise 90-degree rotations, two per axis. Use a table and a vertical reference. Do not move until the beep; hold the end position until the next prompt.'):return
            dsu=Dsu();self.say('Measuring stationary gyro bias for 3 seconds...')
            if not self.msg.askokcancel('Stationary bias','Place controller flat, buttons up, top edge away. Keep still for 3 seconds after OK.'):return
            rest=dsu.capture(3);raw.extend(('rest',*r) for r in rest);bias=median_vec(rest,6)
            if any(max(r[6+i] for r in rest)-min(r[6+i] for r in rest)>8 for i in range(3)):raise ValueError('Controller moved during bias measurement. Repeat.')
            self.say('Bias (deg/s): '+', '.join(f'{x:+.3f}' for x in bias))
            trials=[]
            descriptions=[('Pitch','Raise the top edge until the controller is vertical (90°). Keep the bottom edge fixed.'),('Roll','Raise the LEFT edge until the controller is vertical (90°). Keep the right edge fixed.'),('Yaw','Keep it flat on the table and rotate clockwise exactly 90°, viewed from above.')]
            for i,(name,desc) in enumerate(descriptions):
                pair=[]
                for j in range(2):
                    speed='slowly over about 2 seconds' if j==0 else 'in one controlled movement, about 0.7 seconds'
                    if not self.msg.askokcancel(f'{name} • {j+1}/2',f'Reset flat, buttons up, top edge away.\n\nAt beep: {desc}\nMove {speed}; then hold until result.'):return
                    self.say(f'{name} {j+1}: wait for beep...');rows=dsu.capture(5,lambda:winsound.Beep(880,80));raw.extend((f'{name}_{j+1}',*r) for r in rows)
                    first=[r for r in rows if r[0]<.7];last=[r for r in rows if r[0]>4.3]
                    if len(first)<3 or len(last)<3:raise ValueError('Insufficient stationary samples.')
                    a,b=median_vec(first,3),median_vec(last,3)
                    angle=angle_between(a,b)
                    if i<2 and not 65<=angle<=115:raise ValueError(f'{name}: gravity changed {angle:.1f}°, expected near 90°. Repeat.')
                    if i==2 and angle>20:raise ValueError('Yaw test tilted the controller. Keep flat and repeat.')
                    val=integrate_rows(rows,bias);pair.append(val);self.say(f'{name} {j+1}: raw integrated degrees {tuple(round(x,2) for x in val)}; gravity angle {angle:.1f}°')
                trials.append(pair)
            matrix,scale,quality,cond=solve_calibration(trials,bias)
            self.say('Repeatability disagreement: '+', '.join(f'{x:.0%}' for x in quality)+f'; matrix condition {cond:.2f}')
            self.say('Calibration matrix: '+str([[round(x,4) for x in r] for r in matrix]))
            if not self.msg.askyesno('Apply measured calibration','Measurements passed consistency checks. Save the measured bias, axis mixing and physical angular scale? This changes orientation tracking; restart TOTK afterwards.'):return
            self.v[1:10]=[x for row in matrix for x in row];self.v[10:13]=[math.radians(x) for x in bias];self.v[13:16]=scale
            self.apply();self.say('Measured calibration saved. Aim normalization retains approximately the prior sensitivity. Test both motion models in TOTK.')
        except Exception as e:self.msg.showerror('Measurement stopped',str(e));self.say(str(e))
        finally:
            if dsu:dsu.close()
            if raw:
                try:
                    dest=self.folder/'dsu_calibration_samples.csv'
                    with dest.open('w',newline='') as f:
                        w=csv.writer(f);w.writerow(['trial','receive_seconds','sensor_microseconds','sequence','ax','ay','az','gx','gy','gz']);w.writerows(raw)
                    self.say('Raw samples: '+str(dest))
                except OSError as e:self.say('Could not save diagnostic CSV: '+str(e))

def entry():
    if '--runtime' in sys.argv:
        sys.argv.remove('--runtime');install_main();return
    if '--self-test' in sys.argv:
        a=[[.1,.01,0],[0,.2,.01],[.02,0,-.3]]
        trials=[([a[j][i]*(90 if i<2 else -90) for j in range(3)],)*2 for i in range(3)]
        m,sc,q,c=solve_calibration(trials,[0,0,0])
        assert all(abs(sum(m[i][k]*a[k][j] for k in range(3))-(i==j))<1e-9 for i in range(3) for j in range(3))
        try:solve_calibration([([10,0,0],[30,0,0]),trials[1],trials[2]],[0,0,0])
        except ValueError:pass
        else:raise AssertionError('Inconsistent samples not rejected')
        old=DEFAULT.copy();old[1:16]=[float(i) for i in range(1,16)];old[16:22]=[.503,2.003,1,-1,2,.045]
        new=default_tuning(old)
        assert new[:16]==old[:16] and new[22:]==old[22:] and new[16:22]==[.5,2.,1.,1.,0.,.25]
        assert old[16]==.503
        print('Calibration matrix, consistency and default tuning preservation checks passed.');return
    if os.name!='nt':raise SystemExit('Windows only. Use --self-test for mathematical tests.')
    parser=argparse.ArgumentParser();parser.add_argument('--install',type=Path,default=DEFAULT_ROOT);parser.add_argument('--apply-defaults',action='store_true',help='Update tuning only; retain measured sensor calibration.');args=parser.parse_args()
    if not args.install.is_dir():raise SystemExit('Game directory not found: '+str(args.install))
    if args.apply_defaults:
        cfg=args.install/'dsu_calibration.cfg'
        if not cfg.is_file():raise SystemExit('Existing calibration profile not found; open the utility normally to calibrate first.')
        v=[float(x) for x in cfg.read_text().split()]
        if len(v)!=24 or v[0]!=1 or not all(math.isfinite(x) for x in v):raise SystemExit('Invalid existing profile; no changes made.')
        backup=cfg.with_name('dsu_calibration.before-defaults.cfg')
        if not backup.exists():shutil.copy2(cfg,backup)
        write_profile(cfg,default_tuning(v))
        print('Default tuning applied. Measured sensor calibration retained. Backup: '+str(backup))
        return
    import tkinter as tk
    root=tk.Tk();App(root,args.install.resolve());root.mainloop()

if __name__=='__main__':entry()
