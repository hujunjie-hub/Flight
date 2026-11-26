"""MAVLink 2 signing for a provisioned Host pair.

The caller supplies a trusted time, a payload admission policy, and an anchor
outside SQLite's rollback domain. An anchor must implement an atomic, durable
compare-and-set. It must distinguish a never-provisioned identity from an
unavailable anchor. This module is called by a local maintenance context for
key lifecycle operations and by a Host gateway for packet operations.
"""

from contextlib import contextmanager
from dataclasses import dataclass
import hashlib
import hmac
import os
from pathlib import Path
import sqlite3
from typing import Protocol


MAX_TIME = (1 << 48) - 1
CLOCK_WINDOW = 6_000_000  # 60 seconds in MAVLink 10 us units.


class SigningError(ValueError):
    """Packet or signing state failed verification."""


@dataclass(frozen=True)
class Peer:
    system: int
    component: int
    link: int

    def __post_init__(self):
        if (any(type(value) is not int for value in (self.system, self.component, self.link))
                or not (1 <= self.system <= 255 and 1 <= self.component <= 255 and 0 <= self.link <= 255)):
            raise SigningError("invalid signing peer")

    def pack(self):
        return bytes((self.system, self.component, self.link))


@dataclass(frozen=True)
class Seal:
    digest: bytes
    active_key: bytes | None
    historical_keys: frozenset[bytes]


class Anchor(Protocol):
    def read(self) -> Seal | None: ...
    def compare_and_set(self, expected: Seal | None, replacement: Seal) -> bool: ...


def _fingerprint(key):
    if type(key) is not bytes or len(key) != 32 or not any(key):
        raise SigningError("a 32-byte signing key is required")
    return hashlib.sha256(key).digest()


def _digest(pair, nonce, tx, rx):
    return hashlib.sha256(b"Flight MAVLink store 1\0" + pair + nonce +
                          tx.to_bytes(6, "little") + rx.to_bytes(6, "little")).digest()


@contextmanager
def _transaction(path):
    db = None
    try:
        db = sqlite3.connect(Path(path).resolve().as_uri() + "?mode=rw", uri=True,
                             isolation_level=None, timeout=1.0)
        db.execute("PRAGMA trusted_schema=OFF")
        db.execute("PRAGMA synchronous=FULL")
        db.execute("BEGIN IMMEDIATE")
        yield db
        db.commit()
    except (sqlite3.Error, OSError) as error:
        raise SigningError("signing state unavailable") from error
    finally:
        if db is not None:
            db.close()  # Rolls back an uncommitted transaction on any exception.


def _read(db, anchor, fingerprint):
    row = db.execute("SELECT pair, nonce, tx, rx FROM signing WHERE id=1").fetchone()
    seal = anchor.read()
    if row is None or seal is None or seal.active_key != fingerprint:
        raise SigningError("signing identity unavailable or retired")
    pair, nonce, tx, rx = row
    if (type(pair) is not bytes or len(pair) != 6 or type(nonce) is not bytes or len(nonce) != 32
            or type(tx) is not int or not 0 <= tx <= MAX_TIME
            or type(rx) is not int or not 0 <= rx <= MAX_TIME
            or not hmac.compare_digest(seal.digest, _digest(pair, nonce, tx, rx))):
        raise SigningError("signing state continuity lost")
    return pair, tx, rx, seal


def _store(db, anchor, old, pair, tx, rx, fingerprint, history):
    nonce = os.urandom(32)
    db.execute("INSERT OR REPLACE INTO signing VALUES (1, ?, ?, ?, ?)", (pair, nonce, tx, rx))
    seal = Seal(_digest(pair, nonce, tx, rx), fingerprint, frozenset(history))
    # Seal first. A power loss before SQLite commits creates a mismatch and
    # requires re-pairing with a fresh key. No frame is released in that state.
    if not anchor.compare_and_set(old, seal):
        raise SigningError("trusted signing state update failed")


def provision(path, anchor: Anchor, key, local: Peer, remote: Peer, *, replace_lost=False):
    """Provision in an authorized local context. Loss recovery uses a new file and key."""
    fingerprint = _fingerprint(key)
    previous = anchor.read()
    if replace_lost != (previous is not None):
        raise SigningError("provisioning and recovery require different anchor states")
    history = previous.historical_keys if previous is not None else frozenset()
    if fingerprint in history:
        raise SigningError("signing key was previously provisioned")
    try:
        os.close(os.open(path, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600))
    except OSError as error:
        raise SigningError("cannot create a new signing store") from error
    with _transaction(path) as db:
        db.execute("CREATE TABLE signing (id INTEGER PRIMARY KEY CHECK(id=1), pair BLOB NOT NULL,"
                   " nonce BLOB NOT NULL, tx INTEGER NOT NULL, rx INTEGER NOT NULL)")
        _store(db, anchor, previous, local.pack() + remote.pack(), 0, 0,
               fingerprint, history | {fingerprint})


def rotate(path, anchor: Anchor, key, replacement):
    """Atomically switch to a fresh key and retire all sessions using the old key."""
    fingerprint = _fingerprint(replacement)
    with _transaction(path) as db:
        pair, _, _, old = _read(db, anchor, _fingerprint(key))
        if fingerprint in old.historical_keys:
            raise SigningError("signing key was previously provisioned")
        _store(db, anchor, old, pair, 0, 0, fingerprint, old.historical_keys | {fingerprint})


def revoke(path, anchor: Anchor, key):
    with _transaction(path) as db:
        pair, tx, rx, old = _read(db, anchor, _fingerprint(key))
        _store(db, anchor, old, pair, tx, rx, None, old.historical_keys)


def _crc(data, extra):
    value = 0xFFFF
    for byte in (*data, extra):
        low = (value ^ byte) & 0xFF
        low ^= (low << 4) & 0xFF
        value = (value >> 8) ^ (low << 8) ^ (low << 3) ^ (low >> 4)
    return value.to_bytes(2, "little")


def _trusted_time(now):
    if type(now) is not int or not 0 < now <= MAX_TIME:
        raise SigningError("trusted signing clock unavailable")


class SigningSession:
    """One persistently bound local channel and one authorized peer.

    `admit(message_id, payload)` validates application-level message and target
    fields against the selected dialect. Returning false rejects the frame.
    """

    def __init__(self, path, anchor: Anchor, key, local: Peer, remote: Peer, crc_extras, admit):
        self._path, self._anchor, self._key = path, anchor, key
        self._fingerprint = _fingerprint(key)
        self._local, self._remote = local.pack(), remote.pack()
        self._crc_extras, self._admit = dict(crc_extras), admit

    def _parse(self, frame, signed):
        trailer = 13 if signed else 0
        if (type(frame) is not bytes or len(frame) < 12 + trailer or frame[0] != 0xFD
                or len(frame) != 12 + frame[1] + trailer or frame[2] != int(signed)):
            raise SigningError("invalid MAVLink 2 framing")
        message = int.from_bytes(frame[7:10], "little")
        extra = self._crc_extras.get(message)
        body_end = 10 + frame[1]
        if extra is None or not 0 <= extra <= 255 or _crc(frame[1:body_end], extra) != frame[body_end:body_end + 2]:
            raise SigningError("invalid MAVLink message or checksum")
        return message, frame[10:body_end], extra

    def _advance(self, now, received=None):
        with _transaction(self._path) as db:
            pair, tx, rx, old = _read(db, self._anchor, self._fingerprint)
            if pair != self._local + self._remote:
                raise SigningError("signing peers differ from the provisioned pair")
            if received is None:
                tx = max(tx + 1, rx, now)
                if tx > min(MAX_TIME, now + CLOCK_WINDOW):
                    raise SigningError("signing clock cannot advance safely")
            else:
                if received <= rx:
                    raise SigningError("replayed MAVLink packet")
                rx = received
            _store(db, self._anchor, old, pair, tx, rx, old.active_key, old.historical_keys)
        return tx

    def sign(self, frame, now):
        """Sign one valid unsigned MAVLink 2 frame with persisted TX time."""
        _trusted_time(now)
        _, _, extra = self._parse(frame, False)
        if frame[5:7] != self._local[:2]:
            raise SigningError("unexpected local MAVLink sender")
        signed = frame[:2] + b"\x01" + frame[3:-2]
        signed += _crc(signed[1:], extra)
        signed += self._local[2:] + self._advance(now).to_bytes(6, "little")
        return signed + hashlib.sha256(self._key + signed).digest()[:6]

    def verify(self, frame, now):
        """Authenticate, check admission and commit RX time before returning payload."""
        _trusted_time(now)
        message, payload, _ = self._parse(frame, True)
        if frame[5:7] + frame[-13:-12] != self._remote:
            raise SigningError("unexpected MAVLink peer")
        if not hmac.compare_digest(hashlib.sha256(self._key + frame[:-6]).digest()[:6], frame[-6:]):
            raise SigningError("invalid MAVLink signature")
        timestamp = int.from_bytes(frame[-12:-6], "little")
        if abs(now - timestamp) > CLOCK_WINDOW or not self._admit(message, payload):
            raise SigningError("packet outside the trusted time or admission policy")
        self._advance(now, timestamp)
        return message, payload
