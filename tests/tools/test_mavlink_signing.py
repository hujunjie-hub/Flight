"""Host-only MAVLink signing and trusted-state tests."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import closing
import shutil
import sqlite3
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.mavlink_signing import (  # noqa: E402
    Peer, SigningError, SigningSession, provision, revoke, rotate,
)


class TestAnchor:
    """Simulates trusted persistence across endpoint restarts."""

    value = None
    fail_updates = False
    interrupt_after_update = False

    def read(self):
        return self.value

    def compare_and_set(self, expected, replacement):
        if self.fail_updates or self.value != expected:
            return False
        self.value = replacement
        if self.interrupt_after_update:
            raise OSError("simulated interruption after durable seal write")
        return True


class SigningTests(unittest.TestCase):
    sender = Peer(42, 191, 3)
    receiver = Peer(1, 1, 4)
    key = bytes(range(32))
    now = 12_000_000
    # pymavlink 2.4.49, dialect v20.minimal, heartbeat(2, 8, 0, 0, 4, 3).
    unsigned = bytes.fromhex("fd090000072abf00000000000000020800040388f2")

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.rx_db = self.root / "rx.sqlite"
        self.tx_db = self.root / "tx.sqlite"
        self.rx_anchor, self.tx_anchor = TestAnchor(), TestAnchor()
        provision(self.rx_db, self.rx_anchor, self.key, self.receiver, self.sender)
        provision(self.tx_db, self.tx_anchor, self.key, self.sender, self.receiver)
        self.rx = self.session(self.rx_db, self.rx_anchor, self.receiver, self.sender)
        self.tx = self.session(self.tx_db, self.tx_anchor, self.sender, self.receiver)

    def session(self, path, anchor, local, remote, key=None, rule=None):
        return SigningSession(path, anchor, self.key if key is None else key,
                              local, remote, {0: 50},
                              rule or (lambda msg_id, payload: msg_id == 0 and bool(payload)))

    def packet(self):
        return self.tx.sign(self.unsigned, self.now)

    def test_wire_vector_and_persisted_replay_after_restart(self):
        packet = self.packet()
        self.assertEqual(packet.hex(),
                         "fd090100072abf0000000000000002080004036f0a03001bb7000000011e6d4d8c90")
        self.assertEqual(self.rx.verify(packet, self.now), (0, self.unsigned[10:-2]))
        self.rx = self.session(self.rx_db, self.rx_anchor, self.receiver, self.sender)
        with self.assertRaises(SigningError):
            self.rx.verify(packet, self.now)
        self.tx = self.session(self.tx_db, self.tx_anchor, self.sender, self.receiver)
        newer = self.packet()
        self.assertEqual(int.from_bytes(newer[-12:-6], "little"), self.now + 1)
        self.assertEqual(self.rx.verify(newer, self.now)[0], 0)

    def test_wire_identity_crc_signature_policy_and_clock(self):
        packet = self.packet()
        for index in (0, 1, 2, 5, 6, 7, 12, 20, 21, 27, 33):
            with self.subTest(index=index), self.assertRaises(SigningError):
                damaged = bytearray(packet)
                damaged[index] ^= 1
                self.rx.verify(bytes(damaged), self.now)
        for frame in (self.unsigned, packet[:-1], packet + b"\x00"):
            with self.assertRaises(SigningError):
                self.rx.verify(frame, self.now)
        for now in (None, 0, self.now + 6_000_001, self.now - 6_000_001):
            with self.assertRaises(SigningError):
                self.rx.verify(packet, now)
        denied = self.session(self.rx_db, self.rx_anchor, self.receiver,
                              self.sender, rule=lambda _mid, _payload: False)
        with self.assertRaises(SigningError):
            denied.verify(packet, self.now)
        self.assertEqual(self.rx.verify(packet, self.now)[0], 0)

    def test_rollback_and_missing_store_recovery_require_a_new_key(self):
        backup = self.root / "backup.sqlite"
        shutil.copyfile(self.rx_db, backup)
        old = self.packet()
        self.rx.verify(old, self.now)
        shutil.copyfile(backup, self.rx_db)
        with self.assertRaises(SigningError):
            self.rx.verify(old, self.now)
        missing = self.root / "repaired.sqlite"
        with self.assertRaises(SigningError):
            provision(missing, self.rx_anchor, self.key, self.receiver, self.sender, replace_lost=True)
        with self.assertRaises(SigningError):
            self.session(missing, self.rx_anchor, self.receiver, self.sender).verify(old, self.now)
        self.assertFalse(missing.exists())
        new_key = bytes(reversed(self.key))
        provision(missing, self.rx_anchor, new_key, self.receiver, self.sender, replace_lost=True)
        repaired = self.session(missing, self.rx_anchor, self.receiver, self.sender, new_key)
        with self.assertRaises(SigningError):
            repaired.verify(old, self.now)
        rotate(self.tx_db, self.tx_anchor, self.key, new_key)
        sender = self.session(self.tx_db, self.tx_anchor, self.sender, self.receiver, new_key)
        self.assertEqual(repaired.verify(sender.sign(self.unsigned, self.now), self.now)[0], 0)

    def test_rotation_and_revocation_invalidate_open_sessions(self):
        old = self.packet()
        new_key = bytes(reversed(self.key))
        rotate(self.rx_db, self.rx_anchor, self.key, new_key)
        with self.assertRaises(SigningError):
            self.rx.verify(old, self.now)
        with self.assertRaises(SigningError):
            rotate(self.rx_db, self.rx_anchor, new_key, self.key)
        revoke(self.rx_db, self.rx_anchor, new_key)
        with self.assertRaises(SigningError):
            self.session(self.rx_db, self.rx_anchor, self.receiver, self.sender, new_key).verify(old, self.now)

    def test_failed_seal_update_does_not_accept_or_advance_the_packet(self):
        packet = self.packet()
        self.rx_anchor.fail_updates = True
        with self.assertRaises(SigningError):
            self.rx.verify(packet, self.now)
        self.rx_anchor.fail_updates = False
        self.assertEqual(self.rx.verify(packet, self.now)[0], 0)

    def test_authentication_does_not_override_target_or_command_admission(self):
        # pymavlink common COMMAND_LONG, REQUEST_MESSAGE, for target 1/1 and 2/1.
        valid = bytes.fromhex("fd200000072abf4c00000000000000000000000000000000"
                              "000000000000000000000000000000020101c997")
        wrong = bytes.fromhex("fd200000072abf4c00000000000000000000000000000000"
                              "000000000000000000000000000000020201ad78")

        def admit(message, payload):
            return (message == 76 and len(payload) >= 32 and
                    int.from_bytes(payload[28:30], "little") == 512 and
                    payload[30:32] == bytes((self.receiver.system, self.receiver.component)))

        sender = SigningSession(self.tx_db, self.tx_anchor, self.key, self.sender,
                                self.receiver, {76: 152}, admit)
        receiver = SigningSession(self.rx_db, self.rx_anchor, self.key, self.receiver,
                                  self.sender, {76: 152}, admit)
        packet = sender.sign(valid, self.now)
        with self.assertRaises(SigningError):
            receiver.verify(sender.sign(wrong, self.now), self.now)
        self.assertEqual(receiver.verify(packet, self.now), (76, valid[10:-2]))

    def test_concurrent_duplicate_only_delivers_once(self):
        packet = self.packet()

        def verify(_):
            try:
                self.rx.verify(packet, self.now)
            except SigningError:
                return False
            return True

        with ThreadPoolExecutor(max_workers=2) as pool:
            self.assertEqual(sum(pool.map(verify, (0, 1))), 1)

    def test_watermark_content_is_bound_to_the_trusted_anchor(self):
        packet = self.packet()
        self.rx.verify(packet, self.now)
        with closing(sqlite3.connect(self.rx_db, isolation_level=None)) as db:
            db.execute("UPDATE signing SET rx=0 WHERE id=1")
        with self.assertRaisesRegex(SigningError, "continuity"):
            self.rx.verify(self.packet(), self.now)

    def test_interruption_after_sealing_requires_local_repair(self):
        packet = self.packet()
        self.rx_anchor.interrupt_after_update = True
        with self.assertRaises(SigningError):
            self.rx.verify(packet, self.now)
        self.rx_anchor.interrupt_after_update = False
        with self.assertRaisesRegex(SigningError, "continuity"):
            self.rx.verify(packet, self.now)


if __name__ == "__main__":
    unittest.main(verbosity=2)
