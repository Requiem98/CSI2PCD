import csv
import io
import json
import struct
import tempfile
import unittest
from pathlib import Path

import numpy as np

from tools import acquire_csi as acq


class MockSerial:
    """In-memory mock serial port simulating RX_SINK responses to host commands."""

    def __init__(self, rx_corner: int, csi_len: int = 256, packets_per_block: int = 5) -> None:
        self.rx_corner = rx_corner
        self.csi_len = csi_len
        self.packets_per_block = packets_per_block
        self._rx_buf = bytearray()
        self._tx_decoder = acq.FrameStreamDecoder()
        self.commands_received = []

    @property
    def in_waiting(self) -> int:
        return len(self._rx_buf)

    def reset_input_buffer(self) -> None:
        pass

    def flush(self) -> None:
        pass

    def read(self, size: int = 1) -> bytes:
        if not self._rx_buf:
            return b""
        chunk = bytes(self._rx_buf[:size])
        del self._rx_buf[:size]
        return chunk

    def write(self, data: bytes) -> int:
        for msg_type, payload in self._tx_decoder.feed(data):
            self.commands_received.append((msg_type, payload))
            if msg_type == acq.SERIAL_CMD_PING:
                (token,) = acq.PING_CMD_STRUCT.unpack(payload)
                rep = acq.PONG_REPORT_STRUCT.pack(token, 0x07, -42, -45, -48, 1200, 1201, 1202)
                self._rx_buf.extend(acq.encode_serial_frame(acq.SERIAL_MSG_PONG_REPORT, rep))
            elif msg_type == acq.SERIAL_CMD_START_ACQ:
                acq_id, rx_c, _, block_ms, rate_hz = acq.START_ACQ_STRUCT.unpack(payload)
                sink_mac = bytes([0x1A, 0x00, 0x00, 0x00, 0x00, 0x00])
                started = acq.ACQ_STARTED_STRUCT.pack(acq_id, rx_c, sink_mac, block_ms, rate_hz)
                self._rx_buf.extend(acq.encode_serial_frame(acq.SERIAL_MSG_ACQ_STARTED, started))

                counts = []
                total = 0
                rel_us = 0
                for sat_id in (1, 2, 3):
                    for b_idx, ch in enumerate(acq.CHANNEL_SEQ):
                        for p_idx in range(self.packets_per_block):
                            iq = np.array([((p_idx + k) % 40) - 20 for k in range(self.csi_len)], dtype=np.int8)
                            # HT40: MCS 0, CBW=1 (bit 7), STBC=0
                            he_siga1 = 0x80
                            hdr = acq.CSI_HDR_STRUCT.pack(
                                acq_id,
                                rel_us,
                                1000000 + rel_us,
                                sat_id,
                                sat_id,
                                bytes([0x1A, 0x00, 0x00, 0x00, 0x00, sat_id]),
                                b_idx * self.packets_per_block + p_idx,
                                ch,
                                1,
                                2,  # RX_BB_FORMAT_HT
                                he_siga1,
                                0,
                                -45,
                                -96,
                                12,
                                24,
                                0,
                                0,
                                self.csi_len,
                            )
                            self._rx_buf.extend(
                                acq.encode_serial_frame(acq.SERIAL_MSG_CSI_RECORD, hdr + iq.tobytes())
                            )
                            rel_us += 10000
                            total += 1
                        trans = acq.BLOCK_TRANSITION_STRUCT.pack(acq_id, sat_id, b_idx, ch, 1, 0)
                        self._rx_buf.extend(acq.encode_serial_frame(acq.SERIAL_MSG_BLOCK_TRANSITION, trans))
                        counts.append(self.packets_per_block)

                done = acq.ACQ_DONE_STRUCT.pack(acq_id, 0, total, *counts, 0, 0, 0)
                self._rx_buf.extend(acq.encode_serial_frame(acq.SERIAL_MSG_ACQ_DONE, done))
        return len(data)


class AcquireCsiTests(unittest.TestCase):
    def test_corner_swap_table_matches_protocol(self) -> None:
        expected = {
            0: {1: 1, 2: 2, 3: 3},
            1: {1: 0, 2: 2, 3: 3},
            2: {1: 0, 2: 1, 3: 3},
            3: {1: 0, 2: 1, 3: 2},
        }
        for rx_corner, sat_map in expected.items():
            for sat_id, corner_id in sat_map.items():
                self.assertEqual(acq.tx_sat_to_corner(rx_corner, sat_id), corner_id)

    def test_frame_stream_resync_and_crc(self) -> None:
        f1 = acq.encode_serial_frame(acq.SERIAL_MSG_STATUS, b"\x00hello")
        f2 = acq.encode_serial_frame(acq.SERIAL_CMD_PING, acq.PING_CMD_STRUCT.pack(0x12345678))
        # Inject noise + partial false sync + corrupted frame + valid frames
        corrupted = bytearray(f1)
        corrupted[-1] ^= 0xFF
        stream = b"\x00\xC5\x00noise" + bytes(corrupted) + b"\x99" + f1 + f2

        decoder = acq.FrameStreamDecoder()
        parsed = []
        for i in range(0, len(stream), 3):
            parsed.extend(decoder.feed(stream[i : i + 3]))

        self.assertEqual(
            parsed,
            [
                (acq.SERIAL_MSG_STATUS, b"\x00hello"),
                (acq.SERIAL_CMD_PING, acq.PING_CMD_STRUCT.pack(0x12345678)),
            ],
        )

    def test_csi_record_roundtrip_and_signed_iq(self) -> None:
        iq = np.array([-128, -1, 0, 1, 127, -42], dtype=np.int8)
        payload = acq.CSI_HDR_STRUCT.pack(
            7,
            1250000,
            999125000,
            2,
            2,
            bytes([0x1A, 0x00, 0x00, 0x00, 0x00, 0x02]),
            42,
            149,
            1,
            2,
            0x30000083,  # mcs=3, cbw=1, stbc=3
            0,
            -51,
            -95,
            14,
            28,
            0,
            1,
            len(iq),
        ) + iq.tobytes()

        rec = acq.CsiRecord.from_payload(payload)
        row = rec.to_csv_row(rx_corner=1, rx_mac="1a:00:00:00:00:00")
        self.assertEqual(len(row), len(acq.CSV_COLUMNS))
        row_map = dict(zip(acq.CSV_COLUMNS, row))
        self.assertEqual(row_map["t_rel_s"], "1.250000")
        self.assertEqual(row_map["tx_corner_id"], 2)
        self.assertEqual(row_map["rx_corner_id"], 1)
        self.assertEqual(row_map["cwb"], 1)
        self.assertEqual(row_map["sig_mode"], 1)
        self.assertEqual(row_map["mcs"], 3)
        self.assertEqual(row_map["stbc"], 3)
        self.assertEqual(row_map["agc_gain"], 14)
        self.assertEqual(row_map["fft_gain"], 28)
        self.assertEqual(row_map["first_word_invalid"], 1)
        self.assertEqual(json.loads(row_map["csi_iq"]), [-128, -1, 0, 1, 127, -42])

    def test_static_variance_gate_distinguishes_static_vs_doppler(self) -> None:
        rng = np.random.default_rng(0)
        base = np.tile(np.array([10, 20, -15, 25], dtype=np.float64), 32)
        static_frames = [
            np.clip(np.round(base + rng.normal(0, 0.3, size=base.shape)), -128, 127).astype(np.int8)
            for _ in range(50)
        ]
        doppler_frames = []
        for idx in range(50):
            mod = base.copy()
            mod[0:32] *= 1.0 + 0.8 * np.sin(idx * 0.4)
            mod[32:64] *= 1.0 - 0.7 * np.cos(idx * 0.4)
            doppler_frames.append(np.clip(np.round(mod), -128, 127).astype(np.int8))

        cov_static = acq.compute_block_normalized_cov(static_frames)
        cov_doppler = acq.compute_block_normalized_cov(doppler_frames)
        self.assertLess(cov_static, 0.05)
        self.assertGreater(cov_doppler, 0.15)

    def test_end_to_end_mock_acquisition_writes_valid_csv(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            out_csv = Path(tmpdir) / "acquisitions" / "acq_rx_node2.csv"
            mock_ser = MockSerial(rx_corner=2, csi_len=256, packets_per_block=5)
            rc = acq.run_acquisition(
                ser=mock_ser,  # type: ignore[arg-type]
                rx_corner=2,
                out_path=out_csv,
                block_ms=50,
                rate_hz=100,
            )
            self.assertEqual(rc, 0)
            self.assertTrue(out_csv.exists())
            with out_csv.open("r", encoding="utf-8") as fd:
                rows = list(csv.DictReader(fd))
            self.assertEqual(len(rows), 3 * 4 * 5)
            self.assertEqual(rows[0]["tx_sat_id"], "1")
            self.assertEqual(rows[0]["tx_corner_id"], "0")
            self.assertEqual(rows[-1]["tx_sat_id"], "3")
            self.assertEqual(rows[-1]["tx_corner_id"], "3")
            self.assertEqual(rows[-1]["channel"], "157")
            self.assertEqual(len(json.loads(rows[0]["csi_iq"])), 256)


if __name__ == "__main__":
    unittest.main()
