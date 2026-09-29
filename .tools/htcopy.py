#!/usr/bin/env python3
"""SFTP put/get helper for hightorque@192.168.99.110 (password auth).

Usage:
  python3 .tools/htcopy.py put <local_path> <remote_path>
  python3 .tools/htcopy.py get <remote_path> <local_path>
  python3 .tools/htcopy.py put --mkdir <local_path> <remote_path>
  python3 .tools/htcopy.py sha <remote_path>...

Remote directories are created automatically when the destination is a
directory or ends with '/'.

Env overrides: HT_HOST, HT_USER, HT_PASS, HT_PORT
"""
import os
import posixpath
import sys

import paramiko

HOST = os.environ.get("HT_HOST", "192.168.99.110")
USER = os.environ.get("HT_USER", "hightorque")
PASS = os.environ.get("HT_PASS", "ht")
PORT = int(os.environ.get("HT_PORT", "22"))


def connect():
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(
        HOST,
        port=PORT,
        username=USER,
        password=PASS,
        timeout=15,
        banner_timeout=30,
        auth_timeout=30,
        allow_agent=False,
        look_for_keys=False,
    )
    return client


def makedirs(sftp, remote_dir):
    parts, cur = [], remote_dir
    while cur and cur != "/":
        parts.append(cur)
        cur = posixpath.dirname(cur)
    for path in reversed(parts):
        try:
            sftp.stat(path)
        except IOError:
            sftp.mkdir(path)


def resolve_dest(sftp, local, remote):
    """If remote is an existing dir or ends with '/', append the basename."""
    if remote.endswith("/"):
        return posixpath.join(remote, posixpath.basename(local))
    try:
        if sftp.stat(remote).st_mode & 0o040000:
            return posixpath.join(remote, posixpath.basename(local))
    except IOError:
        pass
    return remote


def main():
    if len(sys.argv) < 3:
        print(__doc__, file=sys.stderr)
        return 2
    mode = sys.argv[1]
    args = [a for a in sys.argv[2:] if a != "--mkdir"]
    auto_mkdir = "--mkdir" in sys.argv

    client = connect()
    try:
        sftp = client.open_sftp()
        if mode == "put":
            local, remote = args[0], args[1]
            dest = resolve_dest(sftp, local, remote)
            if auto_mkdir:
                parent = posixpath.dirname(dest)
                if parent:
                    makedirs(sftp, parent)
            sftp.put(local, dest)
            st = sftp.stat(dest)
            print(f"PUT {local} -> {dest} ({st.st_size} bytes)")
        elif mode == "get":
            remote, local = args[0], args[1]
            parent = os.path.dirname(os.path.abspath(local))
            if parent:
                os.makedirs(parent, exist_ok=True)
            sftp.get(remote, local)
            print(f"GET {remote} -> {local} ({os.path.getsize(local)} bytes)")
        elif mode == "sha":
            for remote in args:
                with sftp.open(remote, "rb") as handle:
                    import hashlib

                    digest = hashlib.sha256()
                    while True:
                        chunk = handle.read(1 << 20)
                        if not chunk:
                            break
                        digest.update(chunk)
                print(f"{digest.hexdigest()}  {remote}")
        else:
            print(f"unknown mode: {mode}", file=sys.stderr)
            return 2
        sftp.close()
    finally:
        client.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
