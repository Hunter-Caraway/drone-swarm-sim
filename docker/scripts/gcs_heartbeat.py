#!/usr/bin/env python3
"""Stand-in GCS heartbeat (WP-01 SITL helper). PX4 refuses to arm with 'No connection to the ground control station'; we leave
failsafe params at defaults and instead emit a MAVLink2 GCS HEARTBEAT to each instance's local GCS port (18570+i) at 1 Hz. Simulation only."""
import socket, struct, sys, time
def x25(data, crc=0xFFFF):
    for b in data:
        t = b ^ (crc & 0xFF); t = (t ^ (t << 4)) & 0xFF
        crc = ((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xFFFF
    return crc
def heartbeat(seq):
    payload = struct.pack("<IBBBBB", 0, 6, 8, 0, 4, 3)  # type=GCS, autopilot=INVALID, status=ACTIVE
    hdr = struct.pack("<BBBBBBB3s", 0xFD, len(payload), 0, 0, seq & 0xFF, 255, 190, (0).to_bytes(3, "little"))
    crc = x25(hdr[1:] + payload + bytes([50]))
    return hdr + payload + struct.pack("<H", crc)
n = int(sys.argv[1]) if len(sys.argv) > 1 else 1
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); seq = 0
while True:
    for i in range(n): s.sendto(heartbeat(seq), ("127.0.0.1", 18570 + i))
    seq += 1; time.sleep(1)
