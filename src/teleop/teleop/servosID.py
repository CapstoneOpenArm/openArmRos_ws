import serial

PORT = "/dev/ttyACM0"
BAUDS = [1_000_000, 500_000, 250_000, 115_200, 57_600, 38_400]

def ping(s, i):
    body = bytes([i, 2, 0x01])
    s.reset_input_buffer()
    s.write(b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF]))
    h = s.read(4)
    if len(h) < 4 or h[:2] != b"\xff\xff" or h[2] != i:
        return False
    s.read(h[3])
    return True

def model(s, i):
    body = bytes([i, 4, 0x02, 3, 2])
    s.reset_input_buffer()
    s.write(b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF]))
    r = s.read(8)
    return int.from_bytes(r[5:7], "little") if len(r) == 8 else None

for baud in BAUDS:
    s = serial.Serial(PORT, baud, timeout=0.02)
    ids = [i for i in range(254) if ping(s, i)]
    if ids:
        print(f"Baud {baud}:")
        for i in ids:
            print(f"  ID {i}  model={model(s, i)}")
        s.close()
        break
    s.close()
else:
    print("No servo found at any baud rate")