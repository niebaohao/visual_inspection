#!/usr/bin/env python3
"""离线解算 SerialRecorder 录制的串口原始日志（records/serial/*.bin）。

录制端：io/gimbal/serial_recorder.cpp，环境变量 SP_SERIAL_LOG=1 开启。
本脚本只读文件，不碰串口，所以录一次可以反复解算、反复画图。

用法:
    python tools/serval/save/decode_serial_log.py records/serial/serial_2026-11-15_20-30-00.bin
    python tools/serval/save/decode_serial_log.py xxx.bin -o out/ --plot
    python tools/serval/save/decode_serial_log.py xxx.bin --start 10 --end 25 --unit mrad --plot
    python tools/serval/save/decode_serial_log.py --selftest

输出:
    out/tx.csv             下发帧（VisionToGimbal，30 字节）
    out/rx.csv             反馈帧（GimbalToVision，44 字节）
    out/aligned_errors.csv 对齐后的 TX-RX 跟随误差明细
    out/report.json        完整量化指标报告（RMSE/偏差/滞后/阶跃响应/丢包/弹速/四元数）
    out/summary.txt        可读摘要报告
    out/waveform.png       --plot 时生成：Yaw/Pitch 对比、跟随误差、帧间隔
    out/dynamics.png       --plot 时生成：角速度/角加速度、四元数一致性、误差分布直方图
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import struct
import sys
from collections import Counter
from pathlib import Path

for _stream in (sys.stdout, sys.stderr):
    if hasattr(_stream, "reconfigure"):
        try:
            _stream.reconfigure(encoding="utf-8")
        except Exception:
            pass

SERVAL_DIR = str(Path(__file__).resolve().parents[1])
if SERVAL_DIR not in sys.path:
    sys.path.insert(0, SERVAL_DIR)

from lib.analysis import aligned_errors, percentile, response_summary, step_response
from lib.latency import estimate_follow_delay
from lib.protocol import ProtocolError, RX, TX, check_crc16, crc16
from lib.recording import HEADER as HDR, MAGIC, STATUS_ERR, STATUS_HEAD, STATUS_OK, decode_record

DIR_TX, DIR_RX = 0, 1
UNITS = {
    "deg": ("°", 180.0 / math.pi),
    "mrad": ("mrad", 1000.0),
    "rad": ("rad", 1.0),
}


def read_records(path):
    """逐条读记录，遇到截断的尾部就停下（录制被 kill 时会出现）。"""
    total = os.path.getsize(path)
    with open(path, "rb") as f:
        while True:
            head = f.read(HDR.size)
            if len(head) < HDR.size:
                if head:
                    print(f"[warn] 已忽略末尾 {len(head)} 字节的不完整记录头", file=sys.stderr)
                break
            magic, dir_, status, length, t_ns, seq, _ = HDR.unpack(head)
            if magic != MAGIC:
                raise ValueError(f"magic 不符 @ offset {f.tell() - HDR.size}: 0x{magic:08x}")
            if dir_ not in (DIR_TX, DIR_RX) or not 1 <= length <= 64:
                raise ValueError(f"记录头损坏 @ offset {f.tell() - HDR.size}，方向 {dir_}，长度 {length}")
            payload = f.read(length)
            if len(payload) < length:
                print(f"[warn] 尾部记录被截断，已忽略最后 {length - len(payload)} 字节", file=sys.stderr)
                break
            yield dir_, status, t_ns, seq, payload
    print(f"[info] 文件 {path} 共 {total} 字节")


def decode(path):
    rows = ([], [])
    bad_len = {"tx": 0, "rx": 0}
    rejected = {"tx": Counter(), "rx": Counter()}
    crc_bad = write_err = 0
    for direction, status, t_ns, seq, payload in read_records(path):
        name = "tx" if direction == DIR_TX else "rx"
        row = dict(t_s=t_ns * 1e-9, time_ns=t_ns, seq=seq, log_status=f"0x{status:02X}",
                   frame_length=len(payload), valid=0, reject_reason="", raw=payload.hex())
        if direction == DIR_TX:
            row["write_ok"] = int(bool(status & STATUS_OK) and not status & STATUS_ERR)
            write_err += 1 - row["write_ok"]
        try:
            values = decode_record(direction, status, payload)
        except ProtocolError as error:
            row["reject_reason"] = error.code
            rejected[name][error.code] += 1
            row["crc_ok"] = int(payload.startswith(b"SP") and check_crc16(payload))
            expected = TX.size if direction == DIR_TX else RX.size
            if len(payload) != expected:
                bad_len[name] += 1
            elif direction == DIR_RX and not row["crc_ok"]:
                crc_bad += 1
        else:
            row["valid"] = row["crc_ok"] = 1
            yaw, pitch = values.pop("yaw"), values.pop("pitch")
            row.update(values, yaw_deg=math.degrees(yaw), pitch_deg=math.degrees(pitch),
                       yaw_rad=yaw, pitch_rad=pitch)
        rows[direction].append(row)

    return rows[0], rows[1], dict(bad_len=bad_len, crc_bad=crc_bad, write_err=write_err, rejected=rejected)


RECORD_FIELDS = ["time_ns", "log_status", "frame_length", "valid", "reject_reason", "yaw_rad", "pitch_rad"]
TX_FIELDS = ["t_s", "seq", "write_ok", "crc_ok", "mode", "target_id", "yaw_deg", "pitch_deg",
             "yaw_vel", "pitch_vel", "yaw_acc", "pitch_acc", "raw", *RECORD_FIELDS]
RX_FIELDS = ["t_s", "seq", "crc_ok", "mode", "qw", "qx", "qy", "qz", "yaw_deg", "pitch_deg",
             "yaw_vel", "pitch_vel", "bullet_speed", "bullet_count", "enemy_color", "raw",
             *RECORD_FIELDS, "q_norm", "q_yaw", "q_pitch", "q_roll"]
ALIGNED_FIELDS = ["t_s", "tx_t_s", "align_age_ms", "mode", "target_id",
                  "yaw_cmd_deg", "yaw_rx_deg", "yaw_err_deg", "yaw_err_mrad",
                  "pitch_cmd_deg", "pitch_rx_deg", "pitch_err_deg", "pitch_err_mrad"]


def filter_time_window(tx_rows, rx_rows, start_s=None, end_s=None):
    lo = -math.inf if start_s is None else float(start_s)
    hi = math.inf if end_s is None else float(end_s)
    if lo >= hi:
        raise ValueError(f"无效时间范围: start={start_s} >= end={end_s}")
    return (
        [r for r in tx_rows if lo <= r["t_s"] <= hi],
        [r for r in rx_rows if lo <= r["t_s"] <= hi],
    )


def write_csv(path, rows, fields):
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    print(f"[info] 写出 {path} ({len(rows)} 行)")


def timing_points(rows):
    previous = None
    for row in rows:
        if row["valid"] and previous is not None:
            elapsed = row["time_ns"] - previous["time_ns"]
            if elapsed > 0 and ((row["seq"] - previous["seq"]) & 0xffffffff) == 1:
                yield row["t_s"], elapsed * 1e-6
        previous = row if row["valid"] else None


def _build_analysis_frames(tx_rows, rx_rows):
    frames = []
    tx_sorted = sorted(tx_rows, key=lambda r: r["time_ns"])
    rx_sorted = sorted(rx_rows, key=lambda r: r["time_ns"])
    for row in tx_sorted:
        if row["valid"]:
            values = {
                "mode": row["mode"],
                "target_id": row["target_id"],
                "yaw": row["yaw_rad"],
                "pitch": row["pitch_rad"],
            }
        else:
            values = {}
        frames.append(dict(t=row["t_s"], direction="tx", values=values))
    for row in rx_sorted:
        if row["valid"]:
            frames.append(dict(
                t=row["t_s"],
                direction="rx",
                values={
                    "mode": row["mode"],
                    "yaw": row["yaw_rad"],
                    "pitch": row["pitch_rad"],
                },
            ))
    frames.sort(key=lambda f: f["t"])
    return frames


def build_aligned_error_rows(tx_rows, rx_rows):
    """生成对齐后的 TX-RX 跟随误差逐帧表（供 CSV 与量化分析）。"""
    from bisect import bisect_right

    tx_sorted = sorted(tx_rows, key=lambda r: r["time_ns"])
    rx_sorted = sorted((r for r in rx_rows if r["valid"]), key=lambda r: r["time_ns"])
    tx_times = [r["t_s"] for r in tx_sorted]
    out = []
    for rx in rx_sorted:
        idx = bisect_right(tx_times, rx["t_s"]) - 1
        if idx < 0:
            continue
        cmd = tx_sorted[idx]
        if not cmd["valid"] or cmd.get("mode", 0) not in (1, 2):
            continue
        age_ms = (rx["t_s"] - cmd["t_s"]) * 1000.0
        if age_ms > 50.0:
            continue
        y_err = math.remainder(cmd["yaw_rad"] - rx["yaw_rad"], 2.0 * math.pi)
        p_err = cmd["pitch_rad"] - rx["pitch_rad"]
        out.append({
            "t_s": round(rx["t_s"], 9),
            "tx_t_s": round(cmd["t_s"], 9),
            "align_age_ms": round(age_ms, 4),
            "mode": cmd["mode"],
            "target_id": cmd.get("target_id", ""),
            "yaw_cmd_deg": round(cmd["yaw_deg"], 6),
            "yaw_rx_deg": round(rx["yaw_deg"], 6),
            "yaw_err_deg": round(math.degrees(y_err), 6),
            "yaw_err_mrad": round(y_err * 1000.0, 4),
            "pitch_cmd_deg": round(cmd["pitch_deg"], 6),
            "pitch_rx_deg": round(rx["pitch_deg"], 6),
            "pitch_err_deg": round(math.degrees(p_err), 6),
            "pitch_err_mrad": round(p_err * 1000.0, 4),
        })
    return out


def _detect_steps_in_log(frames, start_t, end_t):
    """扫描日志中的孤立阶跃窗口并计算上升时间/超调/稳定时间。"""
    tx = [f for f in frames if f["direction"] == "tx" and f["values"]]
    if len(tx) < 20:
        return []
    detected = []
    last_step_t = -math.inf
    for axis in ("yaw", "pitch"):
        for idx in range(1, len(tx)):
            t_cur = tx[idx]["t"]
            if t_cur - last_step_t < 0.8:
                continue
            prev_v = tx[idx - 1]["values"].get(axis)
            cur_v = tx[idx]["values"].get(axis)
            if prev_v is None or cur_v is None:
                continue
            jump = abs(math.remainder(cur_v - prev_v, 2 * math.pi)) if axis == "yaw" else abs(cur_v - prev_v)
            if jump < math.radians(0.8):
                continue
            w_start = max(start_t, t_cur - 0.35)
            w_end = min(end_t, t_cur + 1.0)
            res = step_response(frames, w_start, w_end, axis)
            if res.get("status") == "ok":
                detected.append({
                    "axis": axis,
                    "step_time_s": round(res["step_time"], 4),
                    "step_deg": round(math.degrees(res["step_rad"]), 3),
                    "rise_ms": round(res["rise_ms"], 2) if res["rise_ms"] is not None else None,
                    "overshoot_percent": round(res["overshoot_percent"], 2),
                    "settling_ms": round(res["settling_ms"], 2) if res["settling_ms"] is not None else None,
                })
                last_step_t = t_cur
                if len(detected) >= 12:
                    return detected
    return detected


def _sequence_health(rows):
    valid_rows = [r for r in rows if r["valid"]]
    missing = 0
    for a, b in zip(rows, rows[1:]):
        delta = (b["seq"] - a["seq"]) & 0xffffffff
        if delta > 1 and delta < 0x80000000:
            missing += delta - 1
    gaps_ms = sorted(v for _, v in timing_points(rows))
    top_gaps = sorted(
        ((t, g) for t, g in timing_points(rows) if g >= 20.0),
        key=lambda item: item[1],
        reverse=True,
    )[:8]
    median_ms = percentile(gaps_ms, 0.5) if gaps_ms else None
    return {
        "total": len(rows),
        "valid": len(valid_rows),
        "rejected": len(rows) - len(valid_rows),
        "missing_seq": missing,
        "interval_median_ms": round(median_ms, 4) if median_ms is not None else None,
        "interval_p95_ms": round(percentile(gaps_ms, 0.95), 4) if gaps_ms else None,
        "interval_p99_ms": round(percentile(gaps_ms, 0.99), 4) if gaps_ms else None,
        "interval_max_ms": round(gaps_ms[-1], 4) if gaps_ms else None,
        "effective_hz": round(1000.0 / median_ms, 2) if median_ms else None,
        "top_gaps": [{"t_s": round(t, 4), "gap_ms": round(g, 2)} for t, g in top_gaps],
    }


def analyze_log(tx_rows, rx_rows, extra):
    """产生完整离线量化分析字典。"""
    all_t = [r["t_s"] for r in tx_rows] + [r["t_s"] for r in rx_rows]
    t_min = min(all_t) if all_t else 0.0
    t_max = max(all_t) if all_t else 0.0
    frames = _build_analysis_frames(tx_rows, rx_rows)
    summary = response_summary(frames, t_min, t_max) if frames else {}

    # 跟踪跟随滞后（仅在有效控制窗口足够长时计算）
    lag = None
    if frames and t_max - t_min >= 0.8:
        try:
            lag = estimate_follow_delay(frames[-min(len(frames), 12000):], t_max)
        except Exception:
            lag = None

    # 误差统计（deg & mrad）
    err_rows = build_aligned_error_rows(tx_rows, rx_rows)
    tracking = {}
    for axis in ("yaw", "pitch"):
        vals_deg = [r[f"{axis}_err_deg"] for r in err_rows]
        vals_mrad = [r[f"{axis}_err_mrad"] for r in err_rows]
        if vals_deg:
            abs_deg = [abs(v) for v in vals_deg]
            tracking[axis] = {
                "samples": len(vals_deg),
                "rmse_deg": round(math.sqrt(sum(v * v for v in vals_deg) / len(vals_deg)), 4),
                "mae_deg": round(sum(abs_deg) / len(abs_deg), 4),
                "bias_deg": round(sum(vals_deg) / len(vals_deg), 4),
                "p95_abs_deg": round(percentile(abs_deg, 0.95), 4),
                "max_abs_deg": round(max(abs_deg), 4),
                "rmse_mrad": round(math.sqrt(sum(v * v for v in vals_mrad) / len(vals_mrad)), 3),
                "max_abs_mrad": round(max(abs(v) for v in vals_mrad), 3),
            }
        else:
            tracking[axis] = {"samples": 0}

    # 模式/目标/弹速/四元数健康检查
    valid_tx = [r for r in tx_rows if r["valid"]]
    valid_rx = [r for r in rx_rows if r["valid"]]
    tx_modes = Counter(r.get("mode") for r in valid_tx)
    targets = [r.get("target_id") for r in valid_tx if r.get("mode") in (1, 2)]
    target_switches = sum(1 for a, b in zip(targets, targets[1:]) if a != b)
    speeds = [r["bullet_speed"] for r in valid_rx if math.isfinite(r.get("bullet_speed", math.nan)) and r["bullet_speed"] > 1.0]
    counts = [r["bullet_count"] for r in valid_rx if r.get("bullet_count") is not None]
    shots = sum(max(0, b - a) for a, b in zip(counts, counts[1:]) if b >= a) if len(counts) >= 2 else 0
    q_norms = [r["q_norm"] for r in valid_rx if math.isfinite(r.get("q_norm", math.nan))]
    q_norm_dev = max((abs(n - 1.0) for n in q_norms), default=None)

    steps = _detect_steps_in_log(frames, t_min, t_max)

    return {
        "duration_s": round(max(0.0, t_max - t_min), 4),
        "t_start_s": round(t_min, 6),
        "t_end_s": round(t_max, 6),
        "link": {
            "tx": _sequence_health(tx_rows),
            "rx": _sequence_health(rx_rows),
            "tx_write_err": extra["write_err"],
            "rx_crc_bad": extra["crc_bad"],
            "tx_rejected_reasons": dict(extra["rejected"]["tx"]),
            "rx_rejected_reasons": dict(extra["rejected"]["rx"]),
        },
        "tracking": tracking,
        "follow_delay": lag,
        "steps_detected": steps,
        "context": {
            "tx_mode_counts": {str(k): v for k, v in sorted(tx_modes.items())},
            "distinct_targets": sorted(set(targets)),
            "target_switches": target_switches,
            "bullet_speed": {
                "samples": len(speeds),
                "min": round(min(speeds), 3) if speeds else None,
                "mean": round(sum(speeds) / len(speeds), 3) if speeds else None,
                "max": round(max(speeds), 3) if speeds else None,
                "shots_counted": shots,
            },
            "q_norm_max_dev": round(q_norm_dev, 6) if q_norm_dev is not None else None,
        },
        "max_alignment_age_ms": round(summary["max_alignment_age_ms"], 3) if summary.get("max_alignment_age_ms") is not None else None,
    }


def format_summary_text(report):
    lines = ["===== 串口离线解算与量化评估报告 ====="]
    lines.append(f"时间范围: {report['t_start_s']:.3f}s ~ {report['t_end_s']:.3f}s (时长 {report['duration_s']:.3f}s)")
    for name in ("tx", "rx"):
        lk = report["link"][name]
        hz = f"{lk['effective_hz']:.1f} Hz" if lk["effective_hz"] is not None else "—"
        med = f"{lk['interval_median_ms']:.3f} ms" if lk["interval_median_ms"] is not None else "—"
        p99 = f"{lk['interval_p99_ms']:.3f} ms" if lk["interval_p99_ms"] is not None else "—"
        lines.append(
            f"{name.upper()}: 共 {lk['total']} 包 · 有效 {lk['valid']} · 拒收 {lk['rejected']} · "
            f"缺序号 {lk['missing_seq']} · 频率 {hz} · 间隔中位 {med} / P99 {p99}"
        )
    lines.append(f"异常统计: TX写失败 {report['link']['tx_write_err']} 包 · RX CRC错 {report['link']['rx_crc_bad']} 包")
    for axis in ("yaw", "pitch"):
        tr = report["tracking"].get(axis, {})
        if tr.get("samples"):
            lines.append(
                f"{axis.upper()} 跟随精度 (n={tr['samples']}): "
                f"RMSE={tr['rmse_deg']:.4f}° ({tr['rmse_mrad']:.2f} mrad) · "
                f"偏差={tr['bias_deg']:+.4f}° · P95={tr['p95_abs_deg']:.4f}° · 最大={tr['max_abs_deg']:.4f}°"
            )
    lag = report.get("follow_delay") or {}
    for axis in ("yaw", "pitch"):
        ax = lag.get(axis) or {}
        if ax.get("status") == "ok":
            lines.append(
                f"{axis.upper()} 闭环滞后估计: {ax['delay_ms']:.2f} ms "
                f"(相关度 {ax['correlation']:.4f}, 区间 {ax['range_ms']})"
            )
    steps = report.get("steps_detected") or []
    if steps:
        lines.append(f"自动识别阶跃响应 ({len(steps)} 次):")
        for st in steps[:6]:
            lines.append(
                f"  - t={st['step_time_s']:.2f}s {st['axis'].upper()} {st['step_deg']:+.2f}°: "
                f"上升={st['rise_ms']}ms · 超调={st['overshoot_percent']:.1f}% · 稳定={st['settling_ms']}ms"
            )
    ctx = report.get("context", {})
    bs = ctx.get("bullet_speed", {})
    if bs.get("samples"):
        lines.append(
            f"弹速统计: mean={bs['mean']} m/s (min={bs['min']}, max={bs['max']}, 计发={bs['shots_counted']})"
        )
    if ctx.get("q_norm_max_dev") is not None:
        lines.append(f"四元数模长最大偏差 |‖q‖-1|: {ctx['q_norm_max_dev']:.6f}")
    lines.append("==========================================")
    return "\n".join(lines)


def summarize(tx_rows, rx_rows, extra, report=None):
    if report is None:
        report = analyze_log(tx_rows, rx_rows, extra)
    print("\n" + format_summary_text(report) + "\n")


def plot_samples(rows, field, command, scale=1.0, wrap_half=180.0):
    times, values = [], []
    previous = None
    for row in rows:
        raw_v = row.get(field, math.nan)
        value = raw_v * scale if math.isfinite(raw_v) else math.nan
        if previous is not None and row["valid"]:
            duration = row["time_ns"] - previous["time_ns"]
            sequential = ((row["seq"] - previous["seq"]) & 0xffffffff) == 1
            if (not sequential or duration > 100_000_000 or
                    (command and row["mode"] != previous["mode"]) or abs(value - previous["_val"]) > wrap_half):
                times.append(row["t_s"])
                values.append(math.nan)
        times.append(row["t_s"])
        values.append(value)
        if row["valid"]:
            previous = dict(row, _val=value)
        else:
            previous = None
    return times, values


def plot(tx_rows, rx_rows, out_path, *, unit="deg", report=None, dynamics_path=None):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.ticker import AutoMinorLocator
    except ImportError:
        print("[warn] 没装 matplotlib，已跳过波形图", file=sys.stderr)
        return

    unit_sym, rad_scale = UNITS.get(unit, UNITS["deg"])
    deg_to_unit = rad_scale / (180.0 / math.pi)
    wrap_half = 180.0 * deg_to_unit

    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "Noto Sans CJK SC", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    tx_sorted = sorted(tx_rows, key=lambda row: row["time_ns"])
    rx_sorted = sorted(rx_rows, key=lambda row: row["time_ns"])
    directions = [("tx", tx_sorted, "#2b7de9"), ("rx", rx_sorted, "#1ea87c")]

    fig, axes = plt.subplots(4, 1, figsize=(13, 10.8), sharex=True)
    for ax, field in zip(axes, ("yaw", "pitch")):
        for direction, rows, color in directions:
            if any(row["valid"] for row in rows):
                x, y = plot_samples(rows, field + "_deg", direction == "tx",
                                    scale=deg_to_unit, wrap_half=wrap_half)
                ax.plot(x, y, color=color, lw=1.4, label=direction.upper(),
                        drawstyle="steps-post" if direction == "tx" else "default")
        rejected = [row["t_s"] for _, rows, _ in directions for row in rows if not row["valid"]]
        if rejected:
            ax.plot(rejected, [.06] * len(rejected), "x", color="#d35c56",
                    transform=ax.get_xaxis_transform(), label="拒收记录")
        ax.set_ylabel(f"{field} ({unit_sym})")
        if report and report["tracking"].get(field, {}).get("samples"):
            tr = report["tracking"][field]
            val = tr["rmse_mrad"] if unit == "mrad" else (math.radians(tr["rmse_deg"]) if unit == "rad" else tr["rmse_deg"])
            ax.text(0.01, 0.93, f"RMSE = {val:.4f} {unit_sym}", transform=ax.transAxes,
                    fontsize=9, va="top", bbox=dict(boxstyle="round,pad=0.25", fc="white", alpha=0.85, ec="0.8"))

    frames = _build_analysis_frames(tx_sorted, rx_sorted)
    t_lo = min((f["t"] for f in frames), default=0.0)
    t_hi = max((f["t"] for f in frames), default=1.0)
    errors = aligned_errors(frames, t_lo, t_hi) if frames else []
    for field, color in (("yaw", "#1ea87c"), ("pitch", "#8b5cf6")):
        if errors:
            axes[2].plot([item["t"] for item in errors],
                         [item[field] * rad_scale for item in errors],
                         ".", markersize=1.8, color=color, label=field)
    axes[2].set_ylabel(f"对齐误差 ({unit_sym})")
    axes[2].axhline(0, color="0.45", lw=.9)
    if not errors:
        axes[2].text(.5, .5, "没有可配对的有效记录", ha="center", transform=axes[2].transAxes)

    for direction, rows, color in directions:
        points = list(timing_points(rows))
        if points:
            x, y = zip(*points)
            axes[3].plot(x, y, ".", markersize=1.8, color=color, label=direction.upper())
    axes[3].set_ylabel("相邻帧间隔 (ms)")
    axes[3].set_xlabel("发送端记录时间 (s)")
    axes[3].ticklabel_format(axis="y", useOffset=False, style="plain")
    for ax in axes:
        ax.minorticks_on()
        ax.xaxis.set_minor_locator(AutoMinorLocator(5))
        ax.yaxis.set_minor_locator(AutoMinorLocator(5))
        ax.grid(which="major", alpha=.35, lw=0.8)
        ax.grid(which="minor", alpha=.14, lw=0.5, ls=":")
        if ax.get_legend_handles_labels()[0]:
            ax.legend(loc="upper right", fontsize=9)
    fig.suptitle(f"串口记录离线解码 · 位置对比与链路质量 ({unit_sym})", fontsize=13)
    fig.tight_layout()
    fig.savefig(out_path, dpi=160)
    plt.close(fig)
    print(f"[info] 波形图 {out_path}")

    if dynamics_path:
        _plot_dynamics(tx_sorted, rx_sorted, errors, dynamics_path, unit_sym, rad_scale, plt, AutoMinorLocator)


def _plot_dynamics(tx_sorted, rx_sorted, errors, out_path, unit_sym, rad_scale, plt, AutoMinorLocator):
    fig, axes = plt.subplots(3, 1, figsize=(13, 9.2))
    valid_tx = [r for r in tx_sorted if r["valid"]]
    valid_rx = [r for r in rx_sorted if r["valid"]]

    # 1. Yaw & Pitch 角速度 (rad/s -> unit/s)
    if valid_tx:
        axes[0].step([r["t_s"] for r in valid_tx], [r["yaw_vel"] * rad_scale for r in valid_tx],
                     where="post", color="#2b7de9", lw=1.1, label="TX yaw_vel")
    if valid_rx:
        axes[0].plot([r["t_s"] for r in valid_rx], [r["yaw_vel"] * rad_scale for r in valid_rx],
                     color="#1ea87c", lw=1.1, label="RX yaw_vel")
    axes[0].set_ylabel(f"Yaw 角速度 ({unit_sym}/s)")

    # 2. 四元数解算角 vs 编码器回传角差值 & q_norm
    if valid_rx:
        t_rx = [r["t_s"] for r in valid_rx]
        q_norms = [r["q_norm"] for r in valid_rx]
        axes[1].plot(t_rx, q_norms, color="#f59e0b", lw=1.1, label="q_norm (理想=1.0)")
        axes[1].axhline(1.0, color="0.5", ls="--", lw=0.8)
        axes[1].set_ylabel("四元数模长 ||q||")
        axes[1].set_xlabel("发送端记录时间 (s)")

    # 3. 跟随误差分布直方图
    if errors:
        y_errs = [e["yaw"] * rad_scale for e in errors]
        p_errs = [e["pitch"] * rad_scale for e in errors]
        axes[2].hist(y_errs, bins=50, alpha=0.55, color="#1ea87c", label="Yaw 误差")
        axes[2].hist(p_errs, bins=50, alpha=0.55, color="#8b5cf6", label="Pitch 误差")
        axes[2].axvline(0, color="0.4", lw=0.9)
        axes[2].set_xlabel(f"对齐跟随误差 ({unit_sym})")
        axes[2].set_ylabel("样本数")
    else:
        axes[2].text(.5, .5, "无有效配对误差样本", ha="center", transform=axes[2].transAxes)

    for ax in axes:
        ax.minorticks_on()
        ax.xaxis.set_minor_locator(AutoMinorLocator(5))
        ax.yaxis.set_minor_locator(AutoMinorLocator(5))
        ax.grid(which="major", alpha=.32, lw=0.8)
        ax.grid(which="minor", alpha=.14, lw=0.5, ls=":")
        if ax.get_legend_handles_labels()[0]:
            ax.legend(loc="upper right", fontsize=9)
    fig.suptitle("串口离线扩展诊断 · 角速度 / 四元数健康 / 误差分布", fontsize=13)
    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)
    print(f"[info] 扩展诊断图 {out_path}")


def selftest(out_dir):
    """造一段假日志，验证解码链路（同时也验证 CRC 实现）。"""
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, "selftest.bin")

    def cmd_deg(i):
        t = i * 0.01
        if t < 0.5:
            return 0.0
        if t < 1.5:
            return 10.0
        if t < 2.5:
            return 4.0
        return -6.0

    def build_tx(cmd_deg_value, mode=1):
        body = struct.pack(
            "<2sB6fB", b"SP", mode, cmd_deg_value / 57.29577951308232, 0.2, 0.0,
            -0.05, 0.0, 0.0, 1)
        return body + struct.pack("<H", crc16(body))

    def build_rx(rx_deg):
        q = (1.0, 0.0, 0.0, 0.0)
        body = struct.pack(
            "<2sB4f5fHB", b"SP", 1, *q, rx_deg / 57.29577951308232, 0.1, -0.05, 0.1,
            22.5, 1000, 0)
        return body + struct.pack("<H", crc16(body))

    rx_deg = 0.0
    with open(path, "wb") as f:
        for i in range(300):
            t_ns = int(i * 1e7)
            cmd = cmd_deg(i)
            rx_deg += 0.25 * (cmd - rx_deg)

            tx = build_tx(cmd)
            f.write(HDR.pack(MAGIC, DIR_TX, STATUS_HEAD | STATUS_OK, len(tx), t_ns, i, 0))
            f.write(tx)

            rx_status = STATUS_HEAD | STATUS_OK
            rx = build_rx(rx_deg)
            if i == 120:
                rx = bytearray(rx)
                rx[12] ^= 0xFF
                rx = bytes(rx)
                rx_status = STATUS_HEAD
            f.write(HDR.pack(MAGIC, DIR_RX, rx_status, len(rx), t_ns + 500_000, i, 0))
            f.write(rx)

    tx_rows, rx_rows, extra = decode(path)
    assert len(tx_rows) == 300 and len(rx_rows) == 300, (len(tx_rows), len(rx_rows))
    assert all(r["crc_ok"] for r in tx_rows), "TX CRC 自检失败"
    bad_count = sum(1 for r in rx_rows if not r["crc_ok"])
    assert bad_count == 1, f"应识别出 1 帧 CRC 错误，实际 {bad_count}"
    assert extra["crc_bad"] == 1, extra["crc_bad"]

    report = analyze_log(tx_rows, rx_rows, extra)
    assert report["tracking"]["yaw"]["samples"] > 200
    assert len(report["steps_detected"]) >= 1
    write_csv(os.path.join(out_dir, "tx.csv"), tx_rows, TX_FIELDS)
    write_csv(os.path.join(out_dir, "rx.csv"), rx_rows, RX_FIELDS)
    write_csv(os.path.join(out_dir, "aligned_errors.csv"), build_aligned_error_rows(tx_rows, rx_rows), ALIGNED_FIELDS)
    with open(os.path.join(out_dir, "report.json"), "w", encoding="utf-8") as f:
        json.dump(report, f, ensure_ascii=False, indent=2)
    plot(tx_rows, rx_rows, os.path.join(out_dir, "waveform.png"), report=report,
         dynamics_path=os.path.join(out_dir, "dynamics.png"))
    print("[ok] selftest 通过：解码、CRC 识别、量化报告、CSV、绘图链路都正常")


def main():
    ap = argparse.ArgumentParser(description="离线解算串口原始日志")
    ap.add_argument("log", nargs="?", help="records/serial/*.bin")
    ap.add_argument("-o", "--out-dir", default=None, help="输出目录，默认与日志同名")
    ap.add_argument("--plot", action="store_true", help="生成 waveform.png 与 dynamics.png")
    ap.add_argument("--no-dynamics", action="store_true", help="配合 --plot 时不生成 dynamics.png")
    ap.add_argument("--start", type=float, default=None, help="仅解析此发送端时刻之后的数据 (秒)")
    ap.add_argument("--end", type=float, default=None, help="仅解析此发送端时刻之前的数据 (秒)")
    ap.add_argument("--unit", choices=("deg", "mrad", "rad"), default="deg", help="波形图角度单位")
    ap.add_argument("--selftest", action="store_true", help="生成假日志并自检")
    args = ap.parse_args()

    if args.selftest:
        selftest(args.out_dir or "out/selftest")
        return 0

    if not args.log:
        ap.error("需要日志路径，或使用 --selftest")

    out_dir = args.out_dir or os.path.splitext(args.log)[0]
    try:
        tx_rows, rx_rows, extra = decode(args.log)
        if args.start is not None or args.end is not None:
            tx_rows, rx_rows = filter_time_window(tx_rows, rx_rows, args.start, args.end)
        if not tx_rows and not rx_rows:
            raise ValueError("记录（或选定时间段）中没有可解码的 TX 或 RX 帧")
        os.makedirs(out_dir, exist_ok=True)
        write_csv(os.path.join(out_dir, "tx.csv"), tx_rows, TX_FIELDS)
        write_csv(os.path.join(out_dir, "rx.csv"), rx_rows, RX_FIELDS)
        err_rows = build_aligned_error_rows(tx_rows, rx_rows)
        write_csv(os.path.join(out_dir, "aligned_errors.csv"), err_rows, ALIGNED_FIELDS)

        report = analyze_log(tx_rows, rx_rows, extra)
        report_path = os.path.join(out_dir, "report.json")
        with open(report_path, "w", encoding="utf-8") as f:
            json.dump(report, f, ensure_ascii=False, indent=2)
        summary_path = os.path.join(out_dir, "summary.txt")
        with open(summary_path, "w", encoding="utf-8") as f:
            f.write(format_summary_text(report) + "\n")
        print(f"[info] 写出 {report_path} 与 {summary_path}")

        summarize(tx_rows, rx_rows, extra, report=report)
        if args.plot:
            dyn_path = None if args.no_dynamics else os.path.join(out_dir, "dynamics.png")
            plot(tx_rows, rx_rows, os.path.join(out_dir, "waveform.png"),
                 unit=args.unit, report=report, dynamics_path=dyn_path)
    except (OSError, ValueError) as error:
        ap.exit(1, f"[error] {error}\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
