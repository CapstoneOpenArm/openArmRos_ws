import time, serial

PORT = "/dev/ttyACM0"
BAUD = 1_000_000
IDS = list(range(1, 9))
RATE = 50          # Hz
THRESH = 0.3       # degrees; change needed to trigger a print

s = serial.Serial(PORT, BAUD, timeout=0.01)

def read_pos(i):
    body = bytes([i, 4, 0x02, 56, 2])
    s.reset_input_buffer()
    s.write(b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF]))
    h = s.read(4)
    if len(h) < 4 or h[:2] != b"\xff\xff" or h[2] != i:
        return None
    r = s.read(h[3])
    if len(r) != h[3]:
        return None
    return (r[1] | (r[2] << 8)) * 360 / 4096

last = {}
try:
    while True:
        cur = {i: read_pos(i) for i in IDS}
        changed = any(
            cur[i] is not None and (last.get(i) is None or abs(cur[i] - last[i]) > THRESH)
            for i in IDS
        )
        if changed:
            print("  ".join(f"{i}:{cur[i]:6.1f}" if cur[i] is not None else f"{i}:  ----" for i in IDS))
            last = {i: cur[i] if cur[i] is not None else last.get(i) for i in IDS}
        time.sleep(1 / RATE)
except KeyboardInterrupt:
    s.close()