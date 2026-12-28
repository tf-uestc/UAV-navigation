"""Memory-only short-lived credential input over the owner's existing SSH standard input."""
import json
import os
from pathlib import Path
import re
import select
import socket
import stat
import struct
import sys
import time


def valid(d):
    return (isinstance(d, dict) and isinstance(d.get("token"), str)
            and re.fullmatch(r"st-[A-Za-z0-9_.:-]{8,1600}", d["token"]) is not None
            and 5 < d.get("expires_at", 0)-time.time() <= 300)


def private(path):
    st = path.parent.stat()
    if st.st_uid != os.getuid() or st.st_mode & 0o077:
        raise PermissionError("private socket directory required")


def peer(conn):
    uid = struct.unpack("3i", conn.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))[1]
    if uid != os.getuid():
        raise PermissionError("unexpected peer")


def serve(path):
    import fcntl
    import resource
    resource.setrlimit(resource.RLIMIT_CORE, (0,0))
    os.umask(0o077)
    private(path)
    with path.with_suffix(".lock").open("ab") as lock, socket.socket(socket.AF_UNIX) as srv:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if path.exists():
            if not stat.S_ISSOCK(path.lstat().st_mode):
                raise PermissionError("unexpected path")
            path.unlink()
        srv.bind(str(path))
        srv.listen(6)
        print("ready",flush=True)
        record = {}
        try:
            while True:
                active, _, _ = select.select([srv, sys.stdin], [], [], 5)
                if sys.stdin in active:
                    raw = sys.stdin.readline(4096)
                    if not raw:
                        return
                    record = json.loads(raw)
                    del raw
                    if not valid(record):
                        raise ValueError("invalid lease")
                if record and record["expires_at"] <= time.time():
                    return
                if srv in active:
                    with srv.accept()[0] as conn:
                        try:
                            conn.settimeout(1)
                            peer(conn)
                            if valid(record):
                                conn.sendall(json.dumps(record).encode())
                        except (PermissionError, OSError):
                            continue
        finally:
            path.unlink(missing_ok=True)


def get(path, wait=15):
    path = Path(path)
    private(path)
    delay = time.monotonic()+wait
    while True:
        try:
            with socket.socket(socket.AF_UNIX) as sock:
                sock.settimeout(2)
                sock.connect(str(path))
                peer(sock)
                with sock.makefile("rb") as f:
                    d = json.loads(f.read(4096))
                if valid(d):
                    return d["token"]
        except (OSError, ValueError):
            pass
        if time.monotonic() >= delay:
            raise RuntimeError("model session unavailable")
        time.sleep(.5)


if __name__ == "__main__":
    serve(Path(sys.argv[1]))
