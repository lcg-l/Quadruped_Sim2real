#!/usr/bin/env python3
"""Reusable SSH helper for hightorque@192.168.99.110 (password auth).

Usage:
  python3 .tools/htssh.py "uname -a"
  python3 .tools/htssh.py <<'EOF'
  uname -a
  nvidia-smi
  EOF
  echo "uname -a" | python3 .tools/htssh.py -

Env overrides: HT_HOST, HT_USER, HT_PASS, HT_PORT
"""
import os
import sys

import paramiko

HOST = os.environ.get("HT_HOST", "192.168.99.110")
USER = os.environ.get("HT_USER", "hightorque")
PASS = os.environ.get("HT_PASS", "ht")
PORT = int(os.environ.get("HT_PORT", "22"))


def main():
    if len(sys.argv) > 1:
        script = " ".join(sys.argv[1:])
    else:
        script = sys.stdin.read()
    script = script.replace("\r\n", "\n").strip()
    if not script or script == "-":
        script = sys.stdin.read().strip()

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
    transport = client.get_transport()
    transport.set_keepalive(15)

    stdin, stdout, stderr = client.exec_command(script, timeout=600, get_pty=False)
    out = stdout.read().decode("utf-8", "replace")
    err = stderr.read().decode("utf-8", "replace")
    rc = stdout.channel.recv_exit_status()

    sys.stdout.write(out)
    if err.strip():
        sys.stderr.write("\n--- STDERR ---\n" + err)
    client.close()
    sys.exit(rc)


if __name__ == "__main__":
    main()
