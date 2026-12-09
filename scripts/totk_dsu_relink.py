"""Force-link existing TotK Recomp 0.5.2 DSU runtime; no game extraction.
Run on Windows with game and setup closed. Keeps original game executable until
new executable has been linked and verified to contain the DSU marker.
"""
import argparse, hashlib, os, pathlib, re, shutil, subprocess, sys
MARKER=b'DSU motion waiting'
def contains(path):
    if not path.is_file(): return False
    with path.open('rb') as f:
        tail=b''
        while True:
            chunk=f.read(1024*1024)
            if not chunk: return False
            if MARKER in tail+chunk: return True
            tail=chunk[-len(MARKER):]
def digest(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''): h.update(b)
    return h.hexdigest()
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--install',default=r'C:\TOTK PC RECOMP\build-cache')
    args=p.parse_args()
    if os.name!='nt': raise SystemExit('Windows only')
    root=pathlib.Path(args.install).resolve(); kit=root/'build-kit'
    archive=kit/'runtime'/'libtotkrt.a'; original=root/'dsu-original-backup'/'totk.exe'
    exe=root/'totk.exe'; work=root/'build-cache'/'work'/'build'; graph=work/'build.ninja'
    ninja=kit/'bin'/'ninja.exe'; built=work/'totk.exe'; saved=work/'totk.before-dsu-relink.exe'
    for f in (archive,original,exe,graph,ninja):
        if not f.is_file(): raise SystemExit(f'Missing required file: {f}')
    print('Installed executable DSU marker:',contains(exe),flush=True)
    print('Runtime archive DSU marker:',contains(archive),flush=True)
    if not contains(archive):
        staged=kit/'dsu-patch-work'/'libtotkrt.a'
        if not contains(staged): raise SystemExit('Neither runtime archive contains the DSU patch. Need original patch compilation output.')
        shutil.copy2(staged,archive)
        print('Restored patched archive from patch work directory.',flush=True)
    lines=graph.read_text(encoding='utf-8').splitlines()
    # Verify that the graph really uses the patched runtime, and locate its explicit link target.
    link=[l for l in lines if l.startswith('build ') and ': link_lib ' in l and 'totk.exe:' in l]
    rule=[l for l in lines if '--whole-archive' in l and 'libtotkrt.a' in l]
    if len(link)!=1 or not rule or any('libtotkrt-v2.a' in l for l in rule):
        raise SystemExit('Unexpected link graph or runtime variant; no changes to game executable.')
    # Resolve the library path actually used by the link rule, rather than assuming it.
    m=re.search(r'--whole-archive\s+(.*?)\s+-Wl,--no-whole-archive',rule[0])
    if not m: raise SystemExit('Cannot verify link library path')
    lib=pathlib.Path(m.group(1).strip('"\'')); lib=(kit/lib).resolve() if not lib.is_absolute() else lib.resolve()
    if lib!=archive.resolve(): raise SystemExit(f'Link graph uses different library: {lib}')
    target=link[0][6:].split(': link_lib ',1)[0].replace('$ ',' ').replace('$:',':').replace('$$','$')
    target_path=(kit/pathlib.Path(target)).resolve()
    if target_path!=built.resolve(): raise SystemExit(f'Unexpected output path: {target_path}')
    if saved.exists(): raise SystemExit(f'Previous relink backup exists: {saved}. Rename it before retrying.')
    if built.exists(): built.rename(saved)
    cmd=[str(ninja),'-f',str(graph),target]
    print('Force rebuilding link target:',target,flush=True)
    try:
        subprocess.run(cmd,cwd=kit,check=True)
        if not contains(built): raise RuntimeError('Linked executable has no DSU marker; original game not changed.')
        temp=root/'totk.dsu.new.exe'; shutil.copy2(built,temp)
        if not contains(temp): raise RuntimeError('Copied executable verification failed')
        os.replace(temp,exe)
    except Exception:
        if saved.exists() and not built.exists(): saved.rename(built)
        raise
    print('Installed executable DSU marker:',contains(exe),flush=True)
    print('SHA256:',digest(exe),flush=True)
    print('Original SHA256:',digest(original),flush=True)
    print('SUCCESS: launch with Launch TOTK with DSU.cmd. Do not run stock setup again before testing.',flush=True)
if __name__=='__main__': main()
