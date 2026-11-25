#!/usr/bin/env python3
"""Host acquisition CLI for the CSI2PCD ESP32-C5 four-node Rig."""

from __future__ import annotations

import argparse
import csv
import glob
import json
import os
import signal
import struct
import sys
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Dict, Iterable, List, Optional, Tuple

import numpy as np
import serial

SERIAL_SYNC0 = 0xC5
SERIAL_SYNC1 = 0x5A

SERIAL_CMD_PING = 0x01
SERIAL_CMD_START_ACQ = 0x02
SERIAL_CMD_ABORT = 0x03

SERIAL_MSG_PONG_REPORT = 0x81
SERIAL_MSG_ACQ_STARTED = 0x82
SERIAL_MSG_CSI_RECORD = 0x83
SERIAL_MSG_BLOCK_TRANSITION = 0x84
SERIAL_MSG_ACQ_DONE = 0x85
SERIAL_MSG_STATUS = 0x86

CHANNEL_SEQ = (36, 44, 149, 157)
NUM_SATS = 3
NUM_BLOCKS = 4
DEFAULT_SINK_MAC = "1a:00:00:00:00:00"

CSV_COLUMNS = [
    "t_rel_s",
    "timestamp_us",
    "sender_turn",
    "tx_sat_id",
    "tx_corner_id",
    "rx_corner_id",
    "tx_mac",
    "rx_mac",
    "seq_num",
    "channel",
    "secondary_channel",
    "cwb",
    "sig_mode",
    "mcs",
    "stbc",
    "rssi",
    "noise_floor",
    "agc_gain",
    "fft_gain",
    "rx_state",
    "first_word_invalid",
    "csi_len",
    "csi_iq",
]

CSI_HDR_STRUCT = struct.Struct("<HQQBB6sIBBBIHbbBbBBH")
PONG_REPORT_STRUCT = struct.Struct("<IB3b3I")
ACQ_STARTED_STRUCT = struct.Struct("<HB6sIH")
BLOCK_TRANSITION_STRUCT = struct.Struct("<HBBBBB")
ACQ_DONE_STRUCT = struct.Struct("<HBI12I3I")
START_ACQ_STRUCT = struct.Struct("<HBBIH")
PING_CMD_STRUCT = struct.Struct("<I")


def crc16_ccitt(data: bytes) -> int:
    """Compute CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF)."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def encode_serial_frame(msg_type: int, payload: bytes = b"") -> bytes:
    """Wrap a host->sink command in the CRC16-protected binary envelope."""
    body = struct.pack("<BH", msg_type, len(payload)) + payload
    crc = crc16_ccitt(body)
    return bytes([SERIAL_SYNC0, SERIAL_SYNC1]) + body + struct.pack("<H", crc)


class FrameStreamDecoder:
    """Incremental binary frame parser with 0xC5 0x5A stream resynchronization."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self._pending: deque[Tuple[int, bytes]] = deque()

    def feed(self, chunk: bytes) -> List[Tuple[int, bytes]]:
        self.push(chunk)
        out = list(self._pending)
        self._pending.clear()
        return out

    def push(self, chunk: bytes) -> None:
        if chunk:
            self._buf.extend(chunk)
        sync = bytes([SERIAL_SYNC0, SERIAL_SYNC1])

        while len(self._buf) >= 7:
            idx = self._buf.find(sync)
            if idx < 0:
                if self._buf[-1] == SERIAL_SYNC0:
                    del self._buf[:-1]
                else:
                    self._buf.clear()
                break
            if idx > 0:
                del self._buf[:idx]
            if len(self._buf) < 5:
                break

            msg_type, payload_len = struct.unpack_from("<BH", self._buf, 2)
            if payload_len > 1024:
                del self._buf[:2]
                continue

            total_len = 5 + payload_len + 2
            if len(self._buf) < total_len:
                break

            body = bytes(self._buf[2 : 5 + payload_len])
            expected_crc = struct.unpack_from("<H", self._buf, 5 + payload_len)[0]
            if crc16_ccitt(body) == expected_crc:
                self._pending.append((msg_type, bytes(self._buf[5 : 5 + payload_len])))
                del self._buf[:total_len]
            else:
                del self._buf[:2]

    def pop(self) -> Optional[Tuple[int, bytes]]:
        if self._pending:
            return self._pending.popleft()
        return None


def tx_sat_to_corner(rx_corner: int, tx_sat_id: int) -> int:
    """Map physical Satellite ID (1..3) to logical Corner ID (0..3) per Corner-Swap Table."""
    if rx_corner < 0 or rx_corner > 3:
        raise ValueError(f"rx_corner must be 0..3, got {rx_corner}")
    if tx_sat_id < 1 or tx_sat_id > 3:
        raise ValueError(f"tx_sat_id must be 1..3, got {tx_sat_id}")
    return tx_sat_id - 1 if tx_sat_id <= rx_corner else tx_sat_id


def decode_phy_metadata(cur_bb_format: int, secondary_channel: int, he_siga1: int) -> Tuple[int, int, int, int]:
    """Derive (sig_mode, mcs, cwb, stbc) from ESP32-C5 rx_ctrl fields."""
    if cur_bb_format in (0, 1):
        sig_mode = 0  # non-HT (11b/11g/11a)
    elif cur_bb_format == 2:
        sig_mode = 1  # HT (11n)
    elif cur_bb_format in (3, 11):
        sig_mode = 2  # VHT
    else:
        sig_mode = 3  # HE

    if cur_bb_format == 2:
        mcs = he_siga1 & 0x7F
        cwb = 1 if (secondary_channel != 0 or ((he_siga1 >> 7) & 0x1) == 1) else 0
        stbc = (he_siga1 >> 28) & 0x3
    else:
        mcs = 0
        cwb = 1 if secondary_channel != 0 else 0
        stbc = 0
    return sig_mode, mcs, cwb, stbc


@dataclass
class CsiRecord:
    acq_id: int
    acq_rel_us: int
    hw_timestamp_us: int
    sender_turn: int
    tx_sat_id: int
    tx_mac: str
    seq_num: int
    channel: int
    secondary_channel: int
    cur_bb_format: int
    he_siga1: int
    he_siga2: int
    rssi: int
    noise_floor: int
    agc_gain: int
    fft_gain: int
    rx_state: int
    first_word_invalid: int
    csi_len: int
    csi_iq: np.ndarray

    @classmethod
    def from_payload(cls, payload: bytes) -> "CsiRecord":
        if len(payload) < CSI_HDR_STRUCT.size:
            raise ValueError("CSI payload shorter than header")
        (
            acq_id,
            acq_rel_us,
            hw_ts_us,
            sender_turn,
            tx_sat_id,
            tx_mac_bytes,
            seq_num,
            channel,
            secondary_channel,
            cur_bb_format,
            he_siga1,
            he_siga2,
            rssi,
            noise_floor,
            agc_gain,
            fft_gain,
            rx_state,
            first_word_invalid,
            csi_len,
        ) = CSI_HDR_STRUCT.unpack_from(payload, 0)

        iq_bytes = payload[CSI_HDR_STRUCT.size : CSI_HDR_STRUCT.size + csi_len]
        if len(iq_bytes) != csi_len:
            raise ValueError(f"CSI I/Q length mismatch: expected {csi_len}, got {len(iq_bytes)}")

        return cls(
            acq_id=acq_id,
            acq_rel_us=acq_rel_us,
            hw_timestamp_us=hw_ts_us,
            sender_turn=sender_turn,
            tx_sat_id=tx_sat_id,
            tx_mac=":".join(f"{b:02x}" for b in tx_mac_bytes),
            seq_num=seq_num,
            channel=channel,
            secondary_channel=secondary_channel,
            cur_bb_format=cur_bb_format,
            he_siga1=he_siga1,
            he_siga2=he_siga2,
            rssi=rssi,
            noise_floor=noise_floor,
            agc_gain=agc_gain,
            fft_gain=fft_gain,
            rx_state=rx_state,
            first_word_invalid=first_word_invalid,
            csi_len=csi_len,
            csi_iq=np.frombuffer(iq_bytes, dtype=np.int8).copy(),
        )

    def to_csv_row(self, rx_corner: int, rx_mac: str) -> List[object]:
        sig_mode, mcs, cwb, stbc = decode_phy_metadata(
            self.cur_bb_format, self.secondary_channel, self.he_siga1
        )
        tx_corner = tx_sat_to_corner(rx_corner, self.tx_sat_id)
        iq_json = json.dumps(self.csi_iq.tolist(), separators=(",", ":"))
        return [
            f"{self.acq_rel_us / 1_000_000.0:.6f}",
            self.hw_timestamp_us,
            self.sender_turn,
            self.tx_sat_id,
            tx_corner,
            rx_corner,
            self.tx_mac,
            rx_mac,
            self.seq_num,
            self.channel,
            self.secondary_channel,
            cwb,
            sig_mode,
            mcs,
            stbc,
            self.rssi,
            self.noise_floor,
            self.agc_gain,
            self.fft_gain,
            self.rx_state,
            self.first_word_invalid,
            self.csi_len,
            iq_json,
        ]


def compute_block_normalized_cov(iq_frames: List[np.ndarray]) -> float:
    """Compute mean subcarrier-normalized amplitude CoV across packets in a 5s block."""
    if len(iq_frames) < 2:
        return 0.0
    min_len = min(len(f) for f in iq_frames)
    even_len = (min_len // 2) * 2
    if even_len == 0:
        return 0.0

    mat = np.stack([f[:even_len] for f in iq_frames], axis=0).astype(np.float64)
    imag = mat[:, 0::2]
    real = mat[:, 1::2]
    amp = np.hypot(real, imag)
    norms = np.linalg.norm(amp, axis=1, keepdims=True)
    valid = norms[:, 0] > 1e-9
    if np.count_nonzero(valid) < 2:
        return 0.0
    unit_amp = amp[valid] / norms[valid]
    mean_profile = float(np.mean(unit_amp))
    if mean_profile <= 1e-12:
        return 0.0
    rms_std = float(np.sqrt(np.mean(np.var(unit_amp, axis=0))))
    return rms_std / mean_profile


def discover_serial_port() -> str:
    candidates = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
    if len(candidates) == 1:
        return candidates[0]
    if not candidates:
        raise RuntimeError("No /dev/ttyACM* or /dev/ttyUSB* device found; pass --port explicitly.")
    raise RuntimeError(f"Multiple serial ports found ({', '.join(candidates)}); pass --port explicitly.")


def read_until_message(
    ser: serial.Serial,
    decoder: FrameStreamDecoder,
    target_types: Iterable[int],
    timeout_s: float,
    on_frame: Optional[Callable[[int, bytes], None]] = None,
) -> Optional[Tuple[int, bytes]]:
    targets = set(target_types)
    deadline = time.monotonic() + timeout_s
    while True:
        while True:
            item = decoder.pop()
            if item is None:
                break
            msg_type, payload = item
            if msg_type == SERIAL_MSG_STATUS and payload:
                lvl = payload[0]
                txt = payload[1:].decode("utf-8", errors="replace")
                print(f"[RX_SINK status:{lvl}] {txt}", file=sys.stderr)
            if on_frame is not None:
                on_frame(msg_type, payload)
            if msg_type in targets:
                return msg_type, payload

        if time.monotonic() >= deadline:
            return None
        waiting = getattr(ser, "in_waiting", 0)
        chunk = ser.read(max(1, min(waiting, 4096)))
        if chunk:
            decoder.push(chunk)
        else:
            time.sleep(0.002)


def ping_satellites(ser: serial.Serial, decoder: FrameStreamDecoder, token: int = 1) -> Tuple[int, List[int], List[int]]:
    ser.write(encode_serial_frame(SERIAL_CMD_PING, PING_CMD_STRUCT.pack(token)))
    ser.flush()
    res = read_until_message(ser, decoder, [SERIAL_MSG_PONG_REPORT], timeout_s=1.0)
    if res is None:
        raise TimeoutError("Timed out waiting for RX_SINK PONG_REPORT")
    _, payload = res
    rx_tok, mask, r0, r1, r2, u0, u1, u2 = PONG_REPORT_STRUCT.unpack(payload)
    if rx_tok != token:
        raise RuntimeError(f"Ping token mismatch: expected {token}, got {rx_tok}")
    return mask, [r0, r1, r2], [u0, u1, u2]


def run_acquisition(
    ser: serial.Serial,
    rx_corner: int,
    out_path: Path,
    block_ms: int = 5000,
    rate_hz: int = 100,
    force: bool = False,
    check_only: bool = False,
) -> int:
    decoder = FrameStreamDecoder()
    if hasattr(ser, "reset_input_buffer"):
        ser.reset_input_buffer()

    token = int(time.time()) & 0xFFFFFFFF
    mask, rssis, uptimes = ping_satellites(ser, decoder, token=token)
    print("Pre-flight Ch 36 PING:")
    for idx in range(NUM_SATS):
        ok = bool(mask & (1 << idx))
        status_str = f"OK (RSSI={rssis[idx]} dBm, uptime={uptimes[idx]} ms)" if ok else "UNREACHABLE"
        print(f"  SAT_{idx + 1}: {status_str}")

    if check_only:
        return 0 if mask == 0x07 else 1
    if mask != 0x07 and not force:
        print("Error: Not all satellites responded on Ch 36. Pass --force to override.", file=sys.stderr)
        return 1

    out_path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = out_path.with_suffix(".csv.tmp")
    acq_id = int(time.time()) & 0xFFFF
    if acq_id == 0:
        acq_id = 1

    aborted_by_user = False
    prev_sigint = signal.getsignal(signal.SIGINT)

    def handle_sigint(_sig: int, _frame: object) -> None:
        nonlocal aborted_by_user
        aborted_by_user = True
        try:
            ser.write(encode_serial_frame(SERIAL_CMD_ABORT))
            ser.flush()
        except Exception:
            pass

    signal.signal(signal.SIGINT, handle_sigint)

    rx_mac = DEFAULT_SINK_MAC
    block_iqs: Dict[Tuple[int, int], List[np.ndarray]] = {
        (sat, ch): [] for sat in range(1, NUM_SATS + 1) for ch in CHANNEL_SEQ
    }
    total_written = 0
    done_payload: Optional[bytes] = None

    try:
        start_cmd = START_ACQ_STRUCT.pack(acq_id, rx_corner, 0, block_ms, rate_hz)
        ser.write(encode_serial_frame(SERIAL_CMD_START_ACQ, start_cmd))
        ser.flush()

        started = read_until_message(ser, decoder, [SERIAL_MSG_ACQ_STARTED], timeout_s=2.0)
        if started is None:
            raise TimeoutError("Timed out waiting for RX_SINK ACQ_STARTED")
        _, started_payload = started
        s_acq_id, _, sink_mac_bytes, actual_block_ms, actual_rate_hz = ACQ_STARTED_STRUCT.unpack(started_payload)
        rx_mac = ":".join(f"{b:02x}" for b in sink_mac_bytes)
        total_duration_s = (NUM_SATS * NUM_BLOCKS * actual_block_ms) / 1000.0
        print(
            f"Acquisition started (acq_id={s_acq_id}, rx_corner={rx_corner}, "
            f"duration={total_duration_s:.1f}s, rate={actual_rate_hz} Hz)..."
        )

        with tmp_path.open("w", newline="", encoding="utf-8") as csv_fd:
            writer = csv.writer(csv_fd)
            writer.writerow(CSV_COLUMNS)

            total_timeout = total_duration_s + 10.0

            def handle_stream_frame(msg_type: int, payload: bytes) -> None:
                nonlocal total_written
                if msg_type == SERIAL_MSG_CSI_RECORD:
                    rec = CsiRecord.from_payload(payload)
                    if rec.acq_id != acq_id:
                        return
                    writer.writerow(rec.to_csv_row(rx_corner, rx_mac))
                    total_written += 1
                    key = (rec.tx_sat_id, rec.channel)
                    if key in block_iqs:
                        block_iqs[key].append(rec.csi_iq)
                elif msg_type == SERIAL_MSG_BLOCK_TRANSITION:
                    t_acq, turn, b_idx, ch, ack_ok, retries = BLOCK_TRANSITION_STRUCT.unpack(payload)
                    if t_acq == acq_id:
                        ack_txt = "ACK" if ack_ok else "NO_ACK"
                        print(
                            f"  Turn {turn}/3 Block {b_idx + 1}/4 (Ch {ch:>3}): "
                            f"{ack_txt} (retries={retries})"
                        )

            res = read_until_message(
                ser,
                decoder,
                [SERIAL_MSG_ACQ_DONE],
                timeout_s=total_timeout,
                on_frame=handle_stream_frame,
            )
            if res is None:
                raise TimeoutError("Timed out waiting for RX_SINK ACQ_DONE")
            done_payload = res[1]

        d_acq_id, aborted_flag, fw_total, *tail = ACQ_DONE_STRUCT.unpack(done_payload)
        fw_counts = [tail[i * 4 : (i + 1) * 4] for i in range(NUM_SATS)]
        ringbuf_drops, switch_retries, rescues = tail[12], tail[13], tail[14]

        if aborted_flag or aborted_by_user:
            partial_path = out_path.with_suffix(".partial.csv")
            os.replace(tmp_path, partial_path)
            print(f"Acquisition aborted. Partial data saved to {partial_path} ({total_written} frames).")
            return 2

        os.replace(tmp_path, out_path)

        expected_per_block = max(1, int((actual_block_ms / 1000.0) * actual_rate_hz))
        print(f"\n{total_duration_s:.1f}s COMPLETE -> {out_path}")
        print(
            f"Summary: host_frames={total_written}, fw_frames={fw_total}, "
            f"ringbuf_drops={ringbuf_drops}, switch_retries={switch_retries}, rescues={rescues}"
        )
        print("\nPer-Block Quality & Static Variance Gate (§5.1):")
        print(f"{'Turn':>4} {'SAT':>5} {'Corner':>6} {'Ch':>4} {'HostPkts':>8} {'FwPkts':>7} {'Comp%':>6} {'NormCoV':>8} {'Gate':>8}")

        any_flagged = False
        for sat_idx in range(NUM_SATS):
            sat_id = sat_idx + 1
            tx_corner = tx_sat_to_corner(rx_corner, sat_id)
            for b_idx, ch in enumerate(CHANNEL_SEQ):
                host_pkts = len(block_iqs[(sat_id, ch)])
                fw_pkts = fw_counts[sat_idx][b_idx]
                comp_pct = 100.0 * host_pkts / expected_per_block
                cov = compute_block_normalized_cov(block_iqs[(sat_id, ch)])
                flagged = (comp_pct < 80.0) or (cov > 0.15)
                if flagged:
                    any_flagged = True
                gate = "FLAG" if flagged else "PASS"
                print(
                    f"{sat_id:>4} {'SAT_'+str(sat_id):>5} {tx_corner:>6} {ch:>4} "
                    f"{host_pkts:>8} {fw_pkts:>7} {comp_pct:>5.1f}% {cov:>8.4f} {gate:>8}"
                )

        if any_flagged:
            print("WARNING: One or more Channel Blocks were flagged by the §5.1 Quality Gate.", file=sys.stderr)
        return 0
    finally:
        signal.signal(signal.SIGINT, prev_sigint)


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Remote-trigger 60s CSI2PCD acquisition from RX_SINK and save lossless CSV."
    )
    parser.add_argument("--port", default=None, help="RX_SINK serial port (e.g. /dev/ttyACM0 or /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=921600, help="UART baud rate (default: 921600)")
    parser.add_argument("--rx-corner", type=int, choices=[0, 1, 2, 3], help="Active RX_SINK corner index (0..3)")
    parser.add_argument("--out", type=Path, default=None, help="Explicit output CSV file path")
    parser.add_argument(
        "--config-dir",
        type=Path,
        default=None,
        help="Configuration directory (writes <config-dir>/acquisitions/acq_rx_node<rx_corner>.csv)",
    )
    parser.add_argument("--check-only", action="store_true", help="Ping SAT_1..3 on Home Ch 36 and exit")
    parser.add_argument("--force", action="store_true", help="Proceed even if pre-flight ping misses a satellite")
    parser.add_argument("--block-ms", type=int, default=5000, help="Channel block duration in ms (default: 5000)")
    parser.add_argument("--rate-hz", type=int, default=100, help="CSI packet rate in Hz (default: 100)")
    return parser


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    if not args.check_only:
        if args.rx_corner is None:
            parser.error("--rx-corner {0,1,2,3} is required unless --check-only is set")
        if args.out is None and args.config_dir is None:
            parser.error("Either --out or --config-dir is required unless --check-only is set")

    out_path = args.out
    if out_path is None and args.config_dir is not None:
        out_path = args.config_dir / "acquisitions" / f"acq_rx_node{args.rx_corner}.csv"
    if out_path is None:
        out_path = Path("acq_check.csv")

    port = args.port or discover_serial_port()
    with serial.Serial(port=port, baudrate=args.baud, timeout=0.05) as ser:
        return run_acquisition(
            ser=ser,
            rx_corner=args.rx_corner if args.rx_corner is not None else 0,
            out_path=out_path,
            block_ms=args.block_ms,
            rate_hz=args.rate_hz,
            force=args.force,
            check_only=args.check_only,
        )


if __name__ == "__main__":
    sys.exit(main())
