"""Experimental Windows-only DSU motion backend for TotK Recomp v0.5.2.
Run with Python 3 on Windows. No game data or keys are downloaded or changed.
"""
import argparse, hashlib, os, pathlib, re, shutil, subprocess, sys, urllib.request

COMMIT = 'a08476d1d70f9b88148bf60b630d14201d849fcb'
BLOB = '06efb9c6a1d3e2e9925287f7df7c9852c44da9b9'
URL = f'https://raw.githubusercontent.com/valentderah/totk-pc-recomp/{COMMIT}/runtime/input.c'
BACKEND = r'''
// Experimental DSU backend: loopback only, motion only, no changes to buttons.
// Enabled by TOTK_DSU=1. Wire protocol version 1001, pad slot zero by default.
static int dsu_enabled(void) {
    const char *s = getenv("TOTK_DSU");
    return s && !strcmp(s, "1");
}
#ifdef _WIN32
static SDL_SharedObject *dsu_dll;
static SOCKET dsu_sock = INVALID_SOCKET;
static int (WSAAPI *dsu_startup)(WORD, LPWSADATA);
static int (WSAAPI *dsu_cleanup)(void);
static SOCKET (WSAAPI *dsu_socket)(int,int,int);
static int (WSAAPI *dsu_connect)(SOCKET,const struct sockaddr *,int);
static int (WSAAPI *dsu_ioctl)(SOCKET,long,u_long *);
static int (WSAAPI *dsu_send)(SOCKET,const char *,int,int);
static int (WSAAPI *dsu_recv)(SOCKET,char *,int,int);
static int (WSAAPI *dsu_close)(SOCKET);
static uint64_t dsu_retry, dsu_request, dsu_last;
static int dsu_live, dsu_have_seq, dsu_slot;
static uint32_t dsu_seq;
static uint32_t dsu_client;
static uint32_t dsu_u32(const unsigned char *b) {
    return (uint32_t)b[0] | (uint32_t)b[1]<<8 | (uint32_t)b[2]<<16 | (uint32_t)b[3]<<24;
}
static void dsu_put32(unsigned char *b, uint32_t n) {
    for (int i=0;i<4;i++) b[i]=(unsigned char)(n>>(8*i));
}
static uint32_t dsu_crc(const unsigned char *b, size_t n) {
    uint32_t c=0xffffffffu;
    for(size_t i=0;i<n;i++) {
        c ^= (i>=8 && i<12) ? 0 : b[i];
        for(int k=0;k<8;k++) c=(c>>1)^((0u-(c&1u))&0xedb88320u);
    }
    return ~c;
}
static float dsu_float(const unsigned char *b) {
    uint32_t n=dsu_u32(b); float f; memcpy(&f,&n,4); return f;
}
static int dsu_open(void) {
    WSADATA w; struct sockaddr_in addr; u_long nonblock=1;
    if (!dsu_dll) {
        dsu_dll=SDL_LoadObject("Ws2_32.dll");
        if (!dsu_dll) return 0;
#define DSU_LOAD(v,n) do { *(SDL_FunctionPointer *)(void *)&v=SDL_LoadFunction(dsu_dll,n); if (!v) goto unload; } while(0)
        DSU_LOAD(dsu_startup,"WSAStartup"); DSU_LOAD(dsu_cleanup,"WSACleanup");
        DSU_LOAD(dsu_socket,"socket"); DSU_LOAD(dsu_connect,"connect");
        DSU_LOAD(dsu_ioctl,"ioctlsocket"); DSU_LOAD(dsu_send,"send");
        DSU_LOAD(dsu_recv,"recv"); DSU_LOAD(dsu_close,"closesocket");
#undef DSU_LOAD
        if(dsu_startup(MAKEWORD(2,2),&w)) goto unload;
    }
    dsu_sock=dsu_socket(AF_INET,SOCK_DGRAM,IPPROTO_UDP);
    if(dsu_sock==INVALID_SOCKET) return 0;
    memset(&addr,0,sizeof addr); addr.sin_family=AF_INET;
    // Network-byte-order constants, without extra Winsock imports.
    { unsigned char *p=(unsigned char *)&addr.sin_port; p[0]=104; p[1]=136; }
    { unsigned char *p=(unsigned char *)&addr.sin_addr; p[0]=127; p[3]=1; }
    if(dsu_ioctl(dsu_sock,FIONBIO,&nonblock) || dsu_connect(dsu_sock,(struct sockaddr *)&addr,sizeof addr)) {
        dsu_close(dsu_sock); dsu_sock=INVALID_SOCKET; return 0;
    }
    const char *slot=getenv("TOTK_DSU_SLOT");
    dsu_slot=slot ? atoi(slot) : 0;
    if(dsu_slot<0 || dsu_slot>3) dsu_slot=0;
    dsu_client=(uint32_t)SDL_GetPerformanceCounter() ^ 0x44535531u;
    dsu_request=0; dsu_have_seq=0;
    rt_log("input: DSU motion waiting on 127.0.0.1:26760 (slot %d)",dsu_slot);
    return 1;
unload:
    SDL_UnloadObject(dsu_dll); dsu_dll=NULL; return 0;
}
static void dsu_map(const char *name,const float raw[3],double out[3],const int def[3],double scale) {
    int m[3]={def[0],def[1],def[2]}, v[3];
    const char *s=getenv(name);
    if(s && sscanf(s,"%d,%d,%d",&v[0],&v[1],&v[2])==3 &&
       v[0]>=-3 && v[0]<=3 && v[0] && v[1]>=-3 && v[1]<=3 && v[1] &&
       v[2]>=-3 && v[2]<=3 && v[2] && abs(v[0])!=abs(v[1]) &&
       abs(v[0])!=abs(v[2]) && abs(v[1])!=abs(v[2])) memcpy(m,v,sizeof m);
    for(int i=0;i<3;i++) out[i]=raw[abs(m[i])-1]*(m[i]<0?-scale:scale);
}
// Return 1 only for a fresh, validated report. Never feed a stale rate on disconnect.
static int dsu_read(double acc[3],double gyro[3]) {
    uint64_t now=plat_now_ns();
    if(dsu_sock==INVALID_SOCKET) {
        if(now<dsu_retry) return 0;
        dsu_retry=now+1000000000ull;
        if(!dsu_open()) { rt_log("input: DSU socket unavailable"); return 0; }
    }
    if(!dsu_request || now-dsu_request>=1000000000ull) {
        unsigned char q[28]={0}; memcpy(q,"DSUC",4); q[4]=0xe9; q[5]=3; q[6]=12;
        dsu_put32(q+12,dsu_client); dsu_put32(q+16,0x100002u);
        q[20]=1; q[21]=(unsigned char)dsu_slot;
        dsu_put32(q+8,dsu_crc(q,sizeof q)); dsu_send(dsu_sock,(const char*)q,sizeof q,0);
        dsu_request=now;
    }
    if(dsu_live && now-dsu_last>500000000ull) {
        dsu_live=0; dsu_have_seq=0; motion_restart(motion_global());
        rt_log("input: DSU motion timed out; waiting for fresh reports");
    }
    int fresh=0;
    for(int i=0;i<64;i++) {
        unsigned char p[512]; int n=dsu_recv(dsu_sock,(char*)p,sizeof p,0);
        if(n<0) break;
        if(n!=100 || memcmp(p,"DSUS",4) || p[4]!=0xe9 || p[5]!=3 ||
           (unsigned)(p[6]|(p[7]<<8))!=(unsigned)n-16 ||
           dsu_u32(p+8)!=dsu_crc(p,(size_t)n) || dsu_u32(p+16)!=0x100002u ||
           p[20]!=dsu_slot || p[21]!=2 || !p[31]) continue;
        uint32_t seq=dsu_u32(p+32);
        if(dsu_have_seq && (int32_t)(seq-dsu_seq)<=0) continue;
        float a[3],g[3]; int valid=1;
        for(int j=0;j<3;j++) {
            a[j]=dsu_float(p+76+4*j); g[j]=dsu_float(p+88+4*j);
            if(!isfinite(a[j]) || !isfinite(g[j]) || fabsf(a[j])>32 || fabsf(g[j])>10000) valid=0;
        }
        if(!valid) continue;
        // DSU acceleration is G, gyro is degrees/second (pitch, yaw, roll).
        // Defaults follow common DSU conventions; signed permutations can be tuned for a particular bridge.
        const int am[3]={-1,3,2}, gm[3]={-1,3,-2};
        dsu_map("TOTK_DSU_ACCEL_MAP",a,acc,am,1.0);
        dsu_map("TOTK_DSU_GYRO_MAP",g,gyro,gm,0.017453292519943295);
        dsu_seq=seq; dsu_have_seq=1; dsu_last=now; fresh=1;
        if(!dsu_live) {
            dsu_live=1; motion_bias_reset(motion_global()); motion_restart(motion_global());
            rt_log("input: DSU motion active (gyro and accelerometer, slot %d)",dsu_slot);
        }
    }
    return fresh;
}
#else
static int dsu_read(double acc[3],double gyro[3]) { (void)acc; (void)gyro; return 0; }
#endif
'''

def patch_source(source):
    def replace(old,new):
        nonlocal source
        if source.count(old)!=1: raise ValueError('Unexpected source layout: '+old[:80])
        source=source.replace(old,new,1)
    replace('#include <math.h>', '#ifdef _WIN32\n#include <winsock2.h>\n#endif\n#include <math.h>')
    replace('// Copy a controller name into cap bytes', BACKEND+'\n// Copy a controller name into cap bytes')
    replace('        plat_wait_ns(4000000);\n        float a[3], g[3];', '''        plat_wait_ns(4000000);
        if (dsu_enabled()) {
            double acc[3], gyro[3];
            if (input_motion_enabled() && dsu_read(acc,gyro))
                motion_feed(motion_global(),acc,gyro,kern_now_ns());
            continue;
        }
        float a[3], g[3];''')
    replace('    const char *why = NULL;\n    SDL_Gamepad *src = motion_thread == 1 ? motion_source() : NULL;', '''    if (dsu_enabled()) {
        rt_log("input: DSU uses bridge calibration; native SDL calibration skipped");
        plat_mutex_unlock(&lock);
        return;
    }
    const char *why = NULL;
    SDL_Gamepad *src = motion_thread == 1 ? motion_source() : NULL;''')
    return source

def run(cmd, cwd):
    print('>', subprocess.list2cmdline([str(x) for x in cmd]),flush=True)
    return subprocess.check_output([str(x) for x in cmd],cwd=cwd,stderr=subprocess.STDOUT,text=True,errors='replace')

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--install', default=r'C:\TOTK PC RECOMP\build-cache')
    p.add_argument('--source', help='optional local unmodified v0.5.2 runtime/input.c')
    p.add_argument('--restore', action='store_true')
    p.add_argument('--no-rebuild', action='store_true',help='patch runtime archive but do not launch rebuild')
    args=p.parse_args()
    if os.name!='nt': raise SystemExit('This patch is for Windows only.')
    root=pathlib.Path(args.install).resolve(); kit=root/'build-kit'; runtime=kit/'runtime'
    exe=root/'totk.exe'; archive=runtime/'libtotkrt.a'; cache=root/'build-cache'; work=cache/'work'
    backup=root/'dsu-original-backup'; launcher=root/'Launch TOTK with DSU.cmd'
    if args.restore:
        for src,dst in [(backup/'libtotkrt.a',archive),(backup/'totk.exe',exe)]:
            if not src.is_file(): raise SystemExit(f'Missing backup: {src}')
            shutil.copy2(src,dst)
        print('Original runtime library and executable restored.'); return
    for f in [exe,archive,work/'build'/'build.ninja',kit/'bin'/'ninja.exe',kit/'llvm'/'bin'/'llvm-ar.exe',cache/'rebuild.txt']:
        if not f.is_file(): raise SystemExit(f'Required installed build file missing: {f}')
    if backup.exists(): raise SystemExit('Backup already exists. Restore first or move the backup directory aside before applying again.')
    if args.source: data=pathlib.Path(args.source).read_bytes()
    else:
        print('Fetching pinned upstream input.c (source code only)...',flush=True)
        with urllib.request.urlopen(URL,timeout=30) as res: data=res.read()
    h=hashlib.sha1(b'blob '+str(len(data)).encode()+b'\0'+data).hexdigest()
    if h!=BLOB: raise SystemExit(f'Source blob hash differs: {h}; refusing to patch.')
    patched=patch_source(data.decode('utf-8'))
    ninja=kit/'bin'/'ninja.exe'; ar=kit/'llvm'/'bin'/'llvm-ar.exe'
    lines=(work/'build'/'build.ninja').read_text(encoding='utf-8').splitlines()
    cc=next(x for x in lines if x.startswith('cc = ')); flags=next(x for x in lines if x.startswith('rtflags = '))
    # The release's existing Ninja file supplies its exact compiler, include paths and CPU flags.
    if '-march=x86-64-v2' in flags: raise SystemExit('This patch currently supports the v3 runtime only.')
    temp=kit/'dsu-patch-work'; temp.mkdir(exist_ok=True)
    (temp/'input.c').write_text(patched,encoding='utf-8',newline='\n')
    # input.c includes headers relative to runtime/, via the existing -I flags.
    (temp/'build.ninja').write_text(cc+'\n'+flags+'\nrule cc_dsu\n  command = $cc $rtflags -c $in -o $out\nbuild dsu-patch-work/input.o: cc_dsu dsu-patch-work/input.c\n',encoding='utf-8')
    try:
        print(run([ninja,'-f','dsu-patch-work/build.ninja'],kit))
        members=run([ar,'t',archive],kit).splitlines()
        if members.count('input.o')!=1: raise RuntimeError('Expected exactly one input.o archive member; found '+str(members.count('input.o')))
        new=temp/'libtotkrt.a'; shutil.copy2(archive,new)
        print(run([ar,'r',new,temp/'input.o'],kit))
        if run([ar,'t',new],kit).splitlines().count('input.o')!=1: raise RuntimeError('Archive member validation failed.')
        backup.mkdir(); shutil.copy2(archive,backup/'libtotkrt.a'); shutil.copy2(exe,backup/'totk.exe')
        shutil.copy2(new,archive)
        launcher.write_text('@echo off\ncd /d "%~dp0"\nset "TOTK_DSU=1"\nset "TOTK_DSU_SLOT=0"\nstart "" "%~dp0totk.exe"\n',encoding='ascii')
        print('Runtime archive patched; original files backed up in',backup,flush=True)
        if not args.no_rebuild:
            command=(cache/'rebuild.txt').read_text(encoding='utf-8').splitlines()
            if len(command)<2: raise RuntimeError('Invalid rebuild command.')
            env=os.environ.copy();env['TOTK_DSU']='1'
            print('Starting the installed rebuild process. Check its result before using the launcher.',flush=True)
            subprocess.Popen(command,cwd=root,env=env)
        else: print('Rebuild required before the launcher will work.')
    except subprocess.CalledProcessError as e:
        print(e.output); raise SystemExit(f'Build command failed (exit {e.returncode}). Original archive not changed unless backup was created.')

if __name__=='__main__': main()
