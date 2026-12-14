import sys, time, serial

PORT = "/dev/ttyACM0"
BAUD = 1_000_000
N = 8               # number of servos (IDs 1..N)
DELTA = 300         # counts (~26°)
SPEED, ACC = 800, 50

s = serial.Serial(PORT, BAUD, timeout=0.02)

def xfer(i, inst, params=b""):
    body = bytes([i, len(params) + 2, inst]) + params
    s.reset_input_buffer()
    s.write(b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF]))
    h = s.read(4)
    if len(h) < 4 or h[:2] != b"\xff\xff" or h[2] != i:
        return None
    rest = s.read(h[3])
    return rest[1:-1] if len(rest) == h[3] else None

def read(i, addr, n): return xfer(i, 0x02, bytes([addr, n]))
def write(i, addr, data): return xfer(i, 0x03, bytes([addr]) + bytes(data))
def w16(v): return [v & 0xFF, v >> 8]
def pos(i):
    r = read(i, 56, 2)
    return None if r is None else int.from_bytes(r, "little")

def goto(i, t, wait=1.2):
    write(i, 42, w16(t % 4096))
    time.sleep(wait)

results = {}
for i in range(1, N + 1):
    if xfer(i, 0x01) is None:
        print(f"ID {i}: NO RESPONSE")
        results[i] = False
        continue

    start = pos(i)
    v, t = read(i, 62, 1), read(i, 63, 1)
    print(f"ID {i}: pos={start} V={v[0]/10 if v else '?'} T={t[0] if t else '?'}°C", end="  ")

    write(i, 33, [0])        # position mode
    write(i, 41, [ACC])
    write(i, 46, w16(SPEED))
    write(i, 40, [1])        # torque on

    goto(i, start + DELTA)
    p1 = pos(i)
    goto(i, start - DELTA)
    p2 = pos(i)
    goto(i, start)

    ok = None not in (p1, p2) and abs(p1 - start) > 100 and abs(p2 - start) > 100
    write(i, 40, [0])        # torque off
    results[i] = ok
    print("PASS" if ok else f"FAIL (p+={p1}, p-={p2})")

s.close()
bad = [i for i, ok in results.items() if not ok]
print("ALL PASS" if not bad else f"FAILED: {bad}")