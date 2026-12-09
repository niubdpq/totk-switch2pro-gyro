import pathlib, socket, struct, zlib, time, os
root=pathlib.Path(r'C:\TOTK PC RECOMP\build-cache')
print('=== Executable check ===')
for p in (root/'totk.exe',root/'dsu-original-backup'/'totk.exe'):
    if p.exists():
        with p.open('rb') as f:
            found=False; tail=b''
            while True:
                chunk=f.read(1024*1024)
                if not chunk: break
                data=tail+chunk
                if b'DSU motion waiting' in data: found=True; break
                tail=data[-64:]
        print(p, 'DSU marker:',found,'modified:',time.ctime(p.stat().st_mtime))
    else: print('Missing:',p)
print('=== Launcher ===')
p=root/'Launch TOTK with DSU.cmd'
if p.exists(): print(p.read_text(errors='replace'))
print('=== DSU probe: move controller continuously for 8 seconds ===',flush=True)
s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);s.bind(('127.0.0.1',0));s.settimeout(.15)
client=0x12345678
start=time.monotonic(); last=0; stats={}; samples=0
while time.monotonic()-start<8:
    if time.monotonic()-last>=1:
        for flags,slot in [(0,0),(1,0),(1,1),(1,2),(1,3)]:
            payload=struct.pack('<IBB6s',0x100002,flags,slot,b'\0'*6)
            q=bytearray(struct.pack('<4sHHII',b'DSUC',1001,len(payload),0,client)+payload)
            struct.pack_into('<I',q,8,zlib.crc32(q));s.sendto(q,('127.0.0.1',26760))
        last=time.monotonic()
    try: p,addr=s.recvfrom(4096)
    except socket.timeout: continue
    if len(p)<20: continue
    magic,ver,length,crc,server,kind=struct.unpack_from('<4sHHIII',p)
    actual=zlib.crc32(p[:8]+b'\0'*4+p[12:]); key=(len(p),ver,length,crc==actual,hex(kind),tuple(p[20:24]),p[31] if len(p)>31 else None)
    stats[key]=stats.get(key,0)+1
    if kind==0x100002 and len(p)>=100 and samples<12:
        print('slot',p[20],'accel/gyro',tuple(round(x,3) for x in struct.unpack_from('<6f',p,76)),flush=True);samples+=1
        if samples==12: print('Collecting remaining packets...')
print('Packet groups (length, version, payload length, CRC valid, type, slot/state/model/connection, active):')
for k,v in stats.items(): print(k, 'count=',v)
if not stats: print('NO DSU RESPONSE on 127.0.0.1:26760')
print('=== Recent game log DSU lines ===')
for p in sorted(root.glob('*.log'),key=lambda p:p.stat().st_mtime,reverse=True)[:3]:
    print(p.name)
    for line in p.read_text(errors='replace').splitlines():
        if any(x in line.lower() for x in ('dsu','input: motion','input: gamepad')): print(line)
