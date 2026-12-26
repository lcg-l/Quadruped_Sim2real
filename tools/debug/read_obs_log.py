#!/usr/bin/env python3
"""读取 quadruped_deploy_node 写出的 Sim2Real 观测日志。
文件是自描述二进制容器：偏移 0 为 8 字节魔数 S2ROBS01；偏移 8 为小端 uint32 头长度；偏移 12 为包含来源与记录布局的 JSON 头；之后为每条固定 1140 字节的记录。正常关闭时写入 JSON 尾部，最后 4 字节为小端 uint32 尾部长度。
SIGKILL 结束的运行没有尾部，但最后一个不完整记录之前的完整记录仍可恢复。
用法：
    python3 tools/debug/read_obs_log.py ~/sim2real_logs/obs/trot_supermimic-2026-11-22-12-00-00.obslog
    python3 tools/debug/read_obs_log.py <log> --npz /tmp/run.npz
    python3 tools/debug/read_obs_log.py --list ~/sim2real_logs/obs"""
from __future__ import annotations

import argparse
import glob
import json
import os
import struct
import sys

import numpy as np

MAGIC = b"S2ROBS01"
HEADER_PREFIX_BYTES = 12
MAX_HEADER_BYTES = 1024 * 1024

# 字段顺序必须与 include/quadruped_deploy/obs_recorder.h 中的 ObsRecord 一致。
RECORD_FIELDS = [
    ("index", "<u8"),
    ("generation", "<u8"),
    ("fsm_state", "<u4"),
    ("reserved", "<u4"),
    ("policy_time", "<f8"),
    ("monotonic_time", "<f8"),
    ("inference_ms", "<f8"),
    ("policy_input", "<f4", 235),
    ("raw_action", "<f4", 12),
    ("limited_action", "<f4", 12),
    ("joint_target", "<f4", 12),
]
RECORD_BYTES = 1136

# 对应 src/quadruped_fsm/include/quadruped_fsm/fsm_types.h 中的 ControlState。只有 RL_ACTIVE 产生观测记录。
FSM_STATES = {
    0: "PRONE_DISABLED",
    1: "PRONE_ENABLED",
    2: "STANDING_UP",
    3: "STAND_HOLD",
    4: "RL_ACTIVE",
    5: "LYING_DOWN",
    6: "FAULT_STOP",
    7: "FLIP_ACTIVE",
    10: "GET_UP_ACTIVE",
    11: "HANDSTAND_ACTIVE",
    12: "INVERTED_ACTIVE",
    13: "ROLL_LEFT_ACTIVE",
    14: "ROLL_RIGHT_ACTIVE",
}


def build_record_dtype():
    """单条记录的结构化数据类型，itemsize 必须等于 RECORD_BYTES。"""
    fields = []
    for field in RECORD_FIELDS:
        if len(field) == 3:
            name, kind, count = field
            fields.append((name, kind, (count,)))
        else:
            name, kind = field
            fields.append((name, kind))
    dtype = np.dtype(fields, align=True)
    if dtype.itemsize != RECORD_BYTES:
        raise RuntimeError(
            "record dtype is %d bytes but the format defines %d"
            % (dtype.itemsize, RECORD_BYTES)
        )
    return dtype


def read_container(path):
    """返回文件头字典、文件尾字典或 None、原始记录字节及警告列表。"""
    warnings = []
    with open(path, "rb") as handle:
        blob = handle.read()

    if len(blob) < HEADER_PREFIX_BYTES:
        raise ValueError("%s is too short to be an observation log" % path)
    if blob[:8] != MAGIC:
        raise ValueError(
            "%s does not start with the observation log magic %r"
            % (path, MAGIC)
        )

    header_len = struct.unpack_from("<I", blob, 8)[0]
    if header_len > MAX_HEADER_BYTES or 12 + header_len > len(blob):
        raise ValueError("%s has an invalid header length %d" % (path, header_len))
    header = json.loads(blob[12 : 12 + header_len].decode("utf-8"))
    body_start = 12 + header_len

    body_end = len(blob)
    footer = None
    if len(blob) >= body_start + 4:
        footer_len = struct.unpack_from("<I", blob, len(blob) - 4)[0]
        if 0 < footer_len <= MAX_HEADER_BYTES and len(blob) >= body_start + 4 + footer_len:
            candidate_start = len(blob) - 4 - footer_len
            candidate = blob[candidate_start : candidate_start + footer_len]
            if candidate[:1] == b"{":
                try:
                    footer = json.loads(candidate.decode("utf-8"))
                    body_end = candidate_start
                except ValueError:
                    footer = None
    if footer is None:
        warnings.append(
            "no footer: the run did not shut down cleanly, "
            "recovering complete records only"
        )

    record_bytes = blob[body_start:body_end]
    remainder = len(record_bytes) % RECORD_BYTES
    if remainder:
        warnings.append(
            "dropping %d trailing bytes that do not form a whole record"
            % remainder
        )
        record_bytes = record_bytes[: len(record_bytes) - remainder]

    return header, footer, record_bytes, warnings


def load(path):
    """返回文件头、文件尾、NumPy 结构化数组及警告列表。"""
    header, footer, record_bytes, warnings = read_container(path)
    records = np.frombuffer(record_bytes, dtype=build_record_dtype())
    header.setdefault("record_bytes", RECORD_BYTES)
    if header.get("record_bytes") != RECORD_BYTES:
        warnings.append(
            "log declares record_bytes=%s but this reader expects %d"
            % (header.get("record_bytes"), RECORD_BYTES)
        )

    # 写线程分配严格递增的索引，因此不递增的记录来自已取出并清空的环形槽位，不是真实数据。强制结束进程可能在尾部留下此类记录，应将其丢弃，避免污染数据集。
    if len(records) > 1:
        indices = records["index"]
        keep = np.ones(len(indices), dtype=bool)
        last = int(indices[0])
        for position in range(1, len(indices)):
            current = int(indices[position])
            if current <= last:
                keep[position] = False
            else:
                last = current
        rejected = int((~keep).sum())
        if rejected:
            warnings.append(
                "dropped %d trailing/invalid record(s) whose index did not "
                "increase (unwritten ring slots left by an unclean shutdown)"
                % rejected
            )
            records = records[keep]

    return header, footer, records, warnings


def summarize(path, header, footer, records, warnings):
    print("file            %s" % path)
    print("size            %.2f MiB" % (os.path.getsize(path) / 1048576.0))
    print(
        "policy          %s  (%s)"
        % (header.get("policy_name", "?"), header.get("history_order", "?"))
    )
    print("model sha256    %s" % header.get("model_sha256", "?"))
    print(
        "layout          input=%s history=%s action=%s record_bytes=%s"
        % (
            header.get("input_size", "?"),
            header.get("history_length", "?"),
            header.get("action_size", "?"),
            header.get("record_bytes", "?"),
        )
    )
    print("records         %d" % len(records))
    if footer is not None:
        print(
            "footer          records=%s dropped=%s write_failures=%s io_failed=%s"
            % (
                footer.get("records", "?"),
                footer.get("dropped", "?"),
                footer.get("write_failures", "?"),
                footer.get("io_failed", "?"),
            )
        )
    for warning in warnings:
        print("warning         %s" % warning)
    if len(records) == 0:
        return

    span = records["monotonic_time"][-1] - records["monotonic_time"][0]
    print("duration        %.2f s" % span)
    if span > 0:
        print("rate            %.2f Hz" % ((len(records) - 1) / span))

    indices = records["index"]
    if indices[0] != 0 or indices[-1] != len(indices) - 1:
        print(
            "index           %d..%d (expected 0..%d)"
            % (indices[0], indices[-1], len(indices) - 1)
        )
    monotonic = records["monotonic_time"]
    if len(monotonic) > 1 and (monotonic[1:] < monotonic[:-1]).any():
        print("warning         monotonic_time is not monotonically increasing")

    generations = sorted(set(int(g) for g in records["generation"]))
    print("generations     %s" % generations)
    states = sorted(set(int(s) for s in records["fsm_state"]))
    print(
        "fsm states      %s"
        % ", ".join("%d(%s)" % (s, FSM_STATES.get(s, "?")) for s in states)
    )

    inference = records["inference_ms"]
    print(
        "inference ms    min=%.3f med=%.3f p95=%.3f max=%.3f"
        % (
            inference.min(),
            float(np.percentile(inference, 50)),
            float(np.percentile(inference, 95)),
            inference.max(),
        )
    )

    policy_input = records["policy_input"]
    raw = records["raw_action"]
    limited = records["limited_action"]
    print(
        "obs             finite=%s min=%.4f max=%.4f"
        % (
            bool(np.isfinite(policy_input).all()),
            float(policy_input.min()),
            float(policy_input.max()),
        )
    )
    delta = np.abs(raw - limited).max(axis=1)
    clamped = int((delta > 1e-6).sum())
    print(
        "action clamp    %d/%d steps differ between raw and limited action "
        "(max delta %.4f)" % (clamped, len(records), float(delta.max()))
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("log", nargs="?", help="observation log file")
    parser.add_argument("--list", metavar="DIR",
                        help="list observation logs in a directory, newest last")
    parser.add_argument("--npz", metavar="PATH",
                        help="also write the arrays to a compressed .npz")
    parser.add_argument("--quiet", action="store_true",
                        help="suppress the per-record summary")
    args = parser.parse_args()

    if args.list:
        pattern = os.path.join(args.list, "*.obslog")
        paths = sorted(glob.glob(pattern), key=os.path.getmtime)
        if not paths:
            print("no observation logs in %s" % args.list)
            return 1
        for path in paths:
            try:
                header, footer, records, _ = load(path)
            except (ValueError, OSError) as error:
                print("%-60s unreadable (%s)" % (path, error))
                continue
            dropped = footer.get("dropped") if footer else "?"
            print(
                "%-52s %8d records  %-14s dropped=%s"
                % (
                    os.path.basename(path),
                    len(records),
                    header.get("policy_name", "?"),
                    dropped,
                )
            )
        return 0

    if not args.log:
        parser.print_help()
        return 2
    if not os.path.isfile(args.log):
        print("no such file: %s" % args.log, file=sys.stderr)
        return 1

    header, footer, records, warnings = load(args.log)
    if not args.quiet:
        summarize(args.log, header, footer, records, warnings)

    if args.npz:
        np.savez_compressed(
            args.npz,
            policy_input=records["policy_input"],
            raw_action=records["raw_action"],
            limited_action=records["limited_action"],
            joint_target=records["joint_target"],
            policy_time=records["policy_time"],
            monotonic_time=records["monotonic_time"],
            inference_ms=records["inference_ms"],
            generation=records["generation"],
            fsm_state=records["fsm_state"],
            header=json.dumps(header),
            footer=json.dumps(footer) if footer else "",
        )
        print("wrote %s" % args.npz)
    return 0


if __name__ == "__main__":
    sys.exit(main())
