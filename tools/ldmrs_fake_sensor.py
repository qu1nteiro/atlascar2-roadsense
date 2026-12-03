#!/usr/bin/env python3
# Fake LD-MRS sensor. Answers the sick_scan_xd startup handshake,
# then streams a recorded raw file on TCP 12002 at real-time rate.
# Usage: python3 ldmrs_fake_sensor.py <raw_file> [bytes_per_second] [loop]

import socket, struct, sys, threading, time

MAGIC = 0xAFFEC0C2
DT_REPLY = 0x2020
DEVICE_ID = 0x01

def header(payload_len, data_type):
    return struct.pack(">IIIBBHII", MAGIC, 0, payload_len, 0, DEVICE_ID, data_type, 0, 0)

def reply(payload):
    return header(len(payload), DT_REPLY) + payload

CMD_NAMES = {0x0000: "Reset", 0x0001: "GetStatus", 0x0002: "SetMode",
             0x0010: "SetParameter", 0x0011: "GetParameter",
             0x0020: "StartMeasure", 0x0021: "StopMeasure"}

def handle_command(cmd, para, value):
    name = CMD_NAMES.get(cmd, "Unknown(0x%04x)" % cmd)
    print("[fake sensor] command received: " + name, flush=True)
    if cmd == 0x0001:   # GetStatus
        return reply(struct.pack("<H15H", cmd,
                     0x0101, 0x0101, 0x0000, 0, 0, 737,
                     0, 0, 0, 0, 0, 0, 0, 0, 0))
    if cmd == 0x0011:   # GetParameter -> echo index, value 0
        return reply(struct.pack("<HHI", cmd, para, value))
    if cmd == 0x0010:   # SetParameter -> acknowledge
        return reply(struct.pack("<HHI", cmd, para, value))
    if cmd in (0x0020, 0x0021, 0x0000):  # Start / Stop / Reset -> acknowledge
        return reply(struct.pack("<HH", cmd, 3))
    return reply(struct.pack("<HH", cmd, 3))  # anything else -> acknowledge

def main():
    file_path = sys.argv[1]
    rate = int(sys.argv[2]) if len(sys.argv) > 2 else 185000
    loop = (len(sys.argv) > 3 and sys.argv[3] == "loop")

    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", 12002))
    srv.listen(1)
    print("[fake sensor] waiting for driver on port 12002 ...", flush=True)
    conn, addr = srv.accept()
    conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    print("[fake sensor] driver connected from %s" % str(addr), flush=True)

    started = threading.Event()
    stopped = threading.Event()
    send_lock = threading.Lock()

    def reader():
        buf = b""
        while not stopped.is_set():
            try:
                data = conn.recv(4096)
            except OSError:
                stopped.set()
                return
            if not data:
                stopped.set()
                return
            buf += data
            while len(buf) >= 24:
                if struct.unpack(">I", buf[0:4])[0] != MAGIC:
                    buf = buf[1:]
                    continue
                if len(buf) < 24:
                    break
                payload_len = struct.unpack(">I", buf[8:12])[0]
                if len(buf) < 24 + payload_len:
                    break
                payload = buf[24:24 + payload_len]
                buf = buf[24 + payload_len:]
                cmd, version = struct.unpack("<HH", payload[0:4])
                para, value = 0, 0
                if cmd in (0x0010, 0x0011) and len(payload) >= 10:
                    para, value = struct.unpack("<HI", payload[4:10])
                elif cmd in (0x0030, 0x0031) and len(payload) >= 12:
                    para, value = struct.unpack("<HI", payload[4:10])
                with send_lock:
                    conn.sendall(handle_command(cmd, para, value))
                if cmd == 0x0020:
                    started.set()

    threading.Thread(target=reader, daemon=True).start()

    # Wait until the driver says StartMeasure, then stream the file.
    while not started.is_set() and not stopped.is_set():
        time.sleep(0.05)
    if stopped.is_set():
        return
    print("[fake sensor] handshake done, streaming %s at %d bytes/s" % (file_path, rate), flush=True)

    chunk = 4096
    while not stopped.is_set():
        with open(file_path, "rb") as f:
            t0 = time.time()
            sent = 0
            while not stopped.is_set():
                block = f.read(chunk)
                if not block:
                    break
                with send_lock:
                    try:
                        conn.sendall(block)
                    except OSError:
                        stopped.set()
                sent += len(block)
                target = sent / rate
                now = time.time() - t0
                if now < target:
                    time.sleep(target - now)
        print("[fake sensor] file finished", flush=True)
        if not loop:
            break

    try:
        conn.close()
    except OSError:
        pass
    print("[fake sensor] done", flush=True)

if __name__ == "__main__":
    main()
