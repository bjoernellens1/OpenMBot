"""Hardware-free unit tests for the fast USB installer's pure pieces."""

import binascii
import struct
import unittest

from scripts import usb_install


class ChunkFramingTests(unittest.TestCase):
    def test_encode_chunk_round_trips(self):
        data = b"payload"
        frame = usb_install.encode_chunk(data)
        self.assertEqual(len(frame), 8 + len(data))
        self.assertEqual(frame[:8], struct.pack("<II", len(data), binascii.crc32(data)))
        self.assertTrue(usb_install.chunk_crc(frame[:8], frame[8:]))

    def test_corrupted_payload_fails_crc(self):
        frame = usb_install.encode_chunk(b"payload")
        self.assertFalse(usb_install.chunk_crc(frame[:8], b"payloahd"))

    def test_truncated_header_rejected(self):
        self.assertFalse(usb_install.chunk_crc(b"\x01\x02", b"data"))

    def test_pad_block_fills_with_ff(self):
        padded = usb_install.pad_block(b"abc")
        self.assertEqual(len(padded), usb_install.BLOCK)
        self.assertEqual(padded[:3], b"abc")
        self.assertEqual(padded[3:], b"\xff" * (usb_install.BLOCK - 3))

    def test_pad_block_leaves_full_blocks_alone(self):
        full = bytes(range(256)) * 16
        self.assertEqual(len(full), usb_install.BLOCK)
        self.assertEqual(usb_install.pad_block(full), full)

    def test_block_chunks_pads_only_the_last(self):
        image = bytes(range(200)) * 25 + b"\x01\x02"  # 5002 bytes
        blocks = list(usb_install.block_chunks(image))
        self.assertEqual(len(blocks), 2)
        self.assertEqual(len(blocks[0]), usb_install.BLOCK)
        self.assertEqual(blocks[0], image[:usb_install.BLOCK])
        self.assertEqual(blocks[1][:5002 - usb_install.BLOCK], image[usb_install.BLOCK:])
        self.assertEqual(blocks[1][5002 - usb_install.BLOCK:], b"\xff" * (2 * usb_install.BLOCK - 5002))

    def test_block_chunks_rejects_empty(self):
        with self.assertRaises(ValueError):
            list(usb_install.block_chunks(b""))


class RawPasteSenderTests(unittest.TestCase):
    class FakePort:
        """Scripted port: queues responses for read; records writes."""

        def __init__(self, responses):
            self.responses = list(responses)
            self.written = bytearray()

        def write(self, data):
            self.written.extend(data)

        def read(self, size, timeout_s):
            return self.responses.pop(0) if self.responses else b""

    def _responses(self, window, payload, backpressure=()):
        # enter_raw_paste sees the marker then the window; each write window
        # drains backpressure hints before going quiet.
        return [usb_install._RAW_PASTE_MARKER + struct.pack("<H", window)] \
            + list(backpressure) + [b""] * 32

    def test_sender_respects_window_and_terminates_paste(self):
        payload = bytes(range(256)) * 2  # 512 bytes
        port = self.FakePort(self._responses(64, payload))
        pauses = []
        usb_install.raw_paste(port.write, port.read, payload, pause=pauses.append)
        self.assertEqual(port.written, b"\x05A\x01" + payload + b"\x04")
        self.assertEqual(pauses, [])

    def test_sender_pauses_on_flow_control_byte(self):
        payload = b"x" * 20
        window = 4
        # Window 1 hits a full buffer (0x01), then the device drains and the
        # next window is accepted without backpressure.
        port = self.FakePort(
            [usb_install._RAW_PASTE_MARKER + struct.pack("<H", window),
             b"\x01", b""] + [b""] * 16)
        pauses = []
        usb_install.raw_paste(port.write, port.read, payload, pause=pauses.append)
        self.assertEqual(port.written, b"\x05A\x01" + payload + b"\x04")
        self.assertEqual(pauses, [0.02])

    def test_sender_raises_without_raw_paste_support(self):
        port = self.FakePort([b">", b"", b""])
        with self.assertRaises(ValueError):
            usb_install.raw_paste(port.write, port.read, b"abc")


class NAKResendTests(unittest.TestCase):
    class FakeHandshake:
        def __init__(self, replies):
            self.replies = list(replies)
            self.frames = []

        def write(self, frame):
            self.frames.append(frame)

        def read(self, size, timeout_s):
            return self.replies.pop(0) if self.replies else b""

    def test_ack_first_try(self):
        port = self.FakeHandshake([bytes((usb_install.ACK,))])
        attempts = usb_install.send_chunk(port.write, port.read, b"frame")
        self.assertEqual(attempts, 1)
        self.assertEqual(port.frames, [b"frame"])

    def test_nak_then_ack_resends(self):
        port = self.FakeHandshake(
            [bytes((usb_install.NAK,)), bytes((usb_install.NAK,)), bytes((usb_install.ACK,))])
        attempts = usb_install.send_chunk(port.write, port.read, b"frame")
        self.assertEqual(attempts, 3)
        self.assertEqual(port.frames, [b"frame"] * 3)

    def test_gives_up_after_max_retries(self):
        port = self.FakeHandshake([bytes((usb_install.NAK,))] * 10)
        with self.assertRaises(RuntimeError):
            usb_install.send_chunk(port.write, port.read, b"frame")
        self.assertEqual(len(port.frames), usb_install.MAX_RETRIES + 1)

    def test_no_reply_is_timeout(self):
        port = self.FakeHandshake([b""])
        with self.assertRaises(TimeoutError):
            usb_install.send_chunk(port.write, port.read, b"frame")


class TransportSelectionTests(unittest.TestCase):
    def test_raw_paste_window_selects_fast_path(self):
        self.assertEqual(usb_install.choose_transport(64), "raw-paste")

    def test_missing_raw_paste_falls_back_to_base64(self):
        self.assertEqual(usb_install.choose_transport(None), "base64")

    def test_enter_raw_paste_reports_unsupported_device(self):
        class Plain:
            def write(self, data):
                pass

            def read(self, size, timeout_s):
                return b">>> "

        self.assertIsNone(usb_install.enter_raw_paste(Plain().write, Plain().read, timeout_s=0.05))


class ReceiverProgramTests(unittest.TestCase):
    def test_slot_receiver_compiles_and_targets_next_update(self):
        program = usb_install.receiver_program(slot=True)
        compile(program, "receiver", "exec")
        self.assertIn("get_next_update", program)
        self.assertIn("writeblocks(index, data)", program)
        self.assertIn('stdout.write("\\x06")', program)
        self.assertIn('stdout.write("\\x15")', program)

    def test_file_receiver_compiles_and_renames_via_tmp(self):
        program = usb_install.receiver_program(name="boot.json")
        compile(program, "receiver", "exec")
        self.assertIn("open('/boot.json.tmp', 'wb')", program)
        self.assertIn("f.close()", program)

    def test_file_receiver_needs_a_name(self):
        with self.assertRaises(ValueError):
            usb_install.receiver_program()


if __name__ == "__main__":
    unittest.main()