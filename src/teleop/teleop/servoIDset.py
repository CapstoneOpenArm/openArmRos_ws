import sys, time, serial

PORT = "/dev/ttyACM0"
BAUD = 1_000_000
OLD_ID = 1      # current ID (factory default = 1)
NEW_ID = 8      # desired ID (0-253)

s = serial.Serial(PORT, BAUD, timeout=0.02)

def xfer(i, inst, params=b""):
    body = bytes([i, len(params) + 2, inst]) + params
    s.reset_input_buffer()
    s.write(b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF]))
    h = s.read(4)
    if len(h) < 4 or h[:2] != b"\xff\xff" or h[2] != i:
        return None
    return s.read(h[3])

def write(i, addr, val): return xfer(i, 0x03, bytes([addr, val]))

if xfer(OLD_ID, 0x01) is None:
    sys.exit(f"ID {OLD_ID} not responding")
if NEW_ID != OLD_ID and xfer(NEW_ID, 0x01) is not None:
    sys.exit(f"ID {NEW_ID} already in use")
print(f"Changing ID {OLD_ID} -> {NEW_ID}...")

write(OLD_ID, 55, 0)        # unlock EEPROM
write(OLD_ID, 5, NEW_ID)    # set ID
time.sleep(0.1)
write(NEW_ID, 55, 1)        # lock EEPROM (now addressed by new ID)
time.sleep(0.1)

print("OK" if xfer(NEW_ID, 0x01) is not None else "FAILED: no reply on new ID")
s.close()