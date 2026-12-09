"""Read-only DSU pitch test for ConnectYourPro. Close TOTK before running."""
import csv, math, secrets, socket, statistics, struct, time, zlib
from pathlib import Path

SERVER = ('127.0.0.1', 26760)
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.bind(('127.0.0.1', 0)); s.settimeout(.05)
payload = struct.pack('<IBB6s', 0x100002, 1, 0, b'\0'*6)
q = bytearray(struct.pack('<4sHHII', b'DSUC', 1001, len(payload), 0, secrets.randbits(32)) + payload)
struct.pack_into('<I', q, 8, zlib.crc32(q))

def capture(duration):
    start = time.monotonic(); request = 0.; rows = []; prev = None
    while time.monotonic()-start < duration:
        now = time.monotonic()
        if now-request >= .5:
            s.sendto(q, SERVER); request = now
        try: p, addr = s.recvfrom(512)
        except socket.timeout: continue
        if addr != SERVER or len(p)!=100 or p[:4]!=b'DSUS' or p[20]!=0 or p[21]!=2 or not p[31]: continue
        if struct.unpack_from('<I',p,16)[0]!=0x100002 or zlib.crc32(p[:8]+b'\0'*4+p[12:])!=struct.unpack_from('<I',p,8)[0]: continue
        seq=struct.unpack_from('<I',p,32)[0]; stamp=struct.unpack_from('<Q',p,68)[0]
        if prev is not None and not 0 < ((seq-prev)&0xffffffff) < 0x80000000: continue
        values=struct.unpack_from('<6f',p,76)
        if not all(math.isfinite(x) for x in values): continue
        prev=seq; rows.append((time.monotonic()-start,stamp,seq,*values))
    if len(rows)<20: raise SystemExit('Not enough DSU data. Close TOTK/Cemu and check ConnectYourPro DSU.')
    return rows

def tilt(rows):
    y=statistics.median(r[4] for r in rows); z=statistics.median(r[5] for r in rows)
    return math.degrees(math.atan2(y,z))

def summary(name,rows):
    # First and last half second are stationary; sensor time is in microseconds.
    first=[r for r in rows if r[0]<.5]; last=[r for r in rows if r[0]>rows[-1][0]-.5]
    if len(first)<3 or len(last)<3: raise SystemExit('Not enough samples at start/end. Retry.')
    bias=statistics.median(r[6] for r in first)
    total=0.; bad=0; gaps=[]; jumps=[]
    for a,b in zip(rows,rows[1:]):
        dt=(b[1]-a[1])/1e6
        if not 0<dt<.1: bad+=1; continue
        gaps.append(dt); total+=((a[6]+b[6])/2-bias)*dt
        jumps.append(abs(b[6]-a[6]))
    delta=(tilt(last)-tilt(first)+180)%360-180
    ratio=f'{total/delta:.2f}' if abs(delta)>5 else 'n/a'
    peak=max(abs(r[6]-bias) for r in rows)
    print(f'{name}: gravity={delta:+.1f} deg; gyro integral={total:+.1f} deg; gyro/gravity={ratio}; peak={peak:.1f} deg/s; largest sample jump={max(jumps,default=0):.1f} deg/s; median interval={1000*statistics.median(gaps):.1f} ms; invalid/gap intervals={bad}' if gaps else f'{name}: no valid sensor time intervals')

print('Close TOTK/Cemu. Keep ConnectYourPro DSU running. Set its sensitivity to 50% for this test (unity multiplier in the fork).')
print('Use a table, raise the top edge by roughly 45-60 degrees, then hold. Do not rotate left/right.')
allrows=[]
for name, instruction in [('SLOW_UP','raise the top edge slowly over 2 seconds'),('FAST_UP','raise the top edge quickly in one controlled movement'),('FAST_DOWN','start tilted up, lower the top edge quickly to flat')]:
    input(f'\n{name}: position the controller at the starting angle and press Enter. Wait for GO. Then {instruction}. Hold until result. ')
    pre=capture(1)
    print('GO',flush=True)
    after=capture(4)
    rows=pre+[(r[0]+1,*r[1:]) for r in after]
    summary(name,rows); allrows.extend((name,*r) for r in rows)
path=Path(__file__).resolve().with_name('totk_pitch_speed_samples.csv')
with path.open('w',newline='') as f:
    w=csv.writer(f);w.writerow(['test','receive_seconds','sensor_microseconds','sequence','ax','ay','az','gx','gy','gz']);w.writerows(allrows)
print(f'Raw readings saved to {path}. Send the three summary lines and attach this CSV.')
s.close()
