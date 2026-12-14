import sys, time, serial

PORT = "/dev/ttyACM0"
BAUD = 1_000_000
# SID = 2
STEP = 256          # counts per step (22.5°)
SPEED = 1000
ACC = 50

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
def pos(i): return int.from_bytes(read(i, 56, 2), "little")

def goto(i, target, timeout=4):
    write(i, 42, w16(target))
    t0 = time.time()
    while time.time() - t0 < timeout:
        time.sleep(0.05)
        if abs(pos(i) - target) < 15:
            return True
    return False

found = [i for i in range(254) if xfer(i, 0x01) is not None]
if not found:
    sys.exit("No response: check power, wiring, baud rate, adapter mode")

for sid in found:
    print(f"testing ID {sid}...")
    if xfer(sid, 0x01) is None:
        sys.exit(f"ID {sid} not responding")

    write(sid, 33, [0])               # position mode
    write(sid, 40, [1])               # torque on
    write(sid, 41, [ACC])
    write(sid, 46, w16(SPEED))

    print("Homing to 0...")
    goto(sid, 8)
    travelled = 0
    last = pos(sid)

    for target in list(range(STEP, 4096, STEP)) + [4095]:
        ok = goto(sid, target)
        p = pos(sid)
        travelled += p - last
        last = p
        print(f"target={target:4d} actual={p:4d} {p*360/4095:6.1f}° {'OK' if ok else 'TIMEOUT'}")

    time.sleep(0.5)
    print(f"traveled={travelled} counts -> {travelled*360/4095:.1f}°")
    print(f"Total travel: {travelled*360/4095:.1f}° -> {'PASS' if travelled > 4000 else 'FAIL'}")

    goto(sid, 8)
    write(sid, 40, [0])
s.close()