#!/usr/bin/env python3
"""GDB (stdin/stdout) <-> JLinkGDBServer :2331, with RTT text from :19022 injected as GDB console
('O') packets so it shows in the IDE's debug Console. GDB only accepts 'O' packets while the
target runs, so RTT text is held while halted and sent after the next continue/step."""
import os, socket, sys, threading, time

GDB_PORT, RTT_PORT = int(sys.argv[1]), int(sys.argv[2])
BANNER = (b"SEGGER J-Link", b"Process:")
server = socket.create_connection(("127.0.0.1", GDB_PORT))
lock = threading.Lock()
running = False


def units(read):
    """Split a remote-protocol byte stream into whole units: '+', '-', 0x03, or '$...#xx' / '%...#xx'."""
    buf = b""
    while data := read():
        buf += data
        while buf:
            if buf[:1] in (b"$", b"%"):
                end = buf.find(b"#")
                if end < 0 or len(buf) < end + 3:
                    break
                unit, buf = buf[: end + 3], buf[end + 3 :]
            else:
                unit, buf = buf[:1], buf[1:]
            yield unit


def gdb_to_server():
    global running
    for unit in units(lambda: os.read(0, 4096)):
        if unit.startswith((b"$c", b"$C", b"$s", b"$S", b"$vCont;c", b"$vCont;C", b"$vCont;s", b"$vCont;S")):
            with lock:
                running = True
        server.sendall(unit)
    os._exit(0)


def server_to_gdb():
    global running
    for unit in units(lambda: server.recv(4096)):
        with lock:
            if running and unit[:2] in (b"$T", b"$S", b"$W", b"$X"):  # stop reply
                running = False
            os.write(1, unit)
    os._exit(0)


def rtt_to_gdb():
    while True:
        try:
            rtt = socket.create_connection(("127.0.0.1", RTT_PORT))
            break
        except OSError:
            time.sleep(0.3)
    rtt.settimeout(0.1)
    partial, backlog = b"", b""
    while True:
        try:
            data = rtt.recv(1024)
            if not data:
                return
            *lines, partial = (partial + data).split(b"\n")
            backlog += b"".join(line + b"\n" for line in lines if not line.startswith(BANNER))
        except socket.timeout:
            pass
        with lock:
            while running and backlog:
                chunk, backlog = backlog[:1000], backlog[1000:]
                payload = b"O" + chunk.hex().encode()
                os.write(1, b"$%s#%02x" % (payload, sum(payload) & 0xFF))


threading.Thread(target=server_to_gdb, daemon=True).start()
threading.Thread(target=rtt_to_gdb, daemon=True).start()
gdb_to_server()
