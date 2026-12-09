import socket, struct, time, zlib, statistics, secrets
s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
s.bind(('127.0.0.1',0)); s.settimeout(.1)
client=secrets.randbits(32)
payload=struct.pack('<IBB6s',0x100002,1,0,b'\0'*6)
q=bytearray(struct.pack('<4sHHII',b'DSUC',1001,len(payload),0,client)+payload)
struct.pack_into('<I',q,8,zlib.crc32(q))
def capture(seconds):
    end=time.monotonic()+seconds; last=0; rows=[]; seq=None
    while time.monotonic()<end:
        if time.monotonic()-last>=.5:
            s.sendto(q,('127.0.0.1',26760)); last=time.monotonic()
        try: p,addr=s.recvfrom(512)
        except socket.timeout: continue
        if addr!=('127.0.0.1',26760) or len(p)!=100 or p[:4]!=b'DSUS' or p[20]!=0 or p[21]!=2 or not p[31]: continue
        if struct.unpack_from('<I',p,16)[0]!=0x100002 or zlib.crc32(p[:8]+b'\0'*4+p[12:])!=struct.unpack_from('<I',p,8)[0]: continue
        n=struct.unpack_from('<I',p,32)[0]
        if n==seq: continue
        seq=n; rows.append(struct.unpack_from('<6f',p,76))
    return rows
def report(label, rows):
    if not rows: print(label, 'NO PACKETS'); return
    tail=rows[-max(1,len(rows)//4):]
    a=[round(statistics.median(r[i] for r in tail),3) for i in range(3)]
    # Signed peak preserves the direction of the strongest reading per axis.
    g=[round(max((r[i] for r in rows),key=abs),2) for i in range(3,6)]
    print(f'{label}: samples={len(rows)}, final accel={a}, signed gyro peaks={g}',flush=True)
print('Close TOTK; keep ConnectYourPro and DSU running. Use a table as the starting position.\n')
for label, instruction in [
 ('FLAT','Place controller flat, buttons facing ceiling, top edge away from you. Keep still.'),
 ('PITCH_UP','Start flat. After GO, raise the top edge toward the ceiling about 60 degrees, without twisting. Hold there.'),
 ('YAW_RIGHT','Start flat. After GO, turn the top edge to your right (clockwise viewed from above), keeping controller flat. Hold.'),
 ('ROLL_RIGHT','Start flat. After GO, lift the left edge and lower the right edge about 45 degrees, without turning the top edge. Hold.')]:
    input('\n'+instruction+' Press Enter when ready. ')
    capture(.5); print('GO — move now (or stay still for FLAT), then hold until result.',flush=True)
    report(label,capture(5))
print('\nCopy the four result lines into ChatGPT.')
