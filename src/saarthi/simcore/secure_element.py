"""SE050 BEHAVIOURAL TEST DOUBLE. NOT NXP SE050 FIRMWARE.

This class imitates the externally visible behaviour the project documents need: provisioning
states, key slots, a set of cryptographic operations, I2C failure modes and per-operation
latency. It is used by simulation and unit tests only. It does not run NXP code, does not claim
the operation set, timing or error codes of the real part, and must not be used to make
security claims about the hardware.

Documented anchors: SPEC.md s.2 ("SE050 (I2C4, 0x48)", "VAJRA keys wrapped by SE050"),
D6 (SE050 + secure boot + VAJRA on FC), D27/D82/D99 (SE050 on 3V3_DIG, I2C4 at 0x48).
CORRECTIONS.md item 10: VAJRA ChaCha20 runs in software; MAVLink HMAC falls back to software SHA-256.

Not implemented: ML-KEM and ML-DSA. The project documents do not establish any SE050 acceleration
of post-quantum algorithms. Calls to those operations raise SE050Error("UNSUPPORTED").

Check order for every operation: device present, I2C NACK injection, device state, then the key
slot and kind checks, then the simulated latency is booked. A rejected call consumes no device time.

Determinism: keys and random bytes come from a seeded `random.Random`, not OS entropy. Latencies
are simulated seconds returned in `Reply`; nothing sleeps. ECDSA signatures are randomised by the
signing library, so tests verify signatures rather than comparing bytes.
"""
from __future__ import annotations

from dataclasses import dataclass
import random
from typing import Callable

from cryptography.exceptions import InvalidSignature, InvalidTag
from cryptography.hazmat.primitives import hashes, hmac
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.hazmat.primitives.ciphers.aead import AESGCM
from cryptography.hazmat.primitives.keywrap import InvalidUnwrap, aes_key_unwrap, aes_key_wrap
from cryptography.hazmat.primitives.serialization import Encoding, PublicFormat

UNPROVISIONED = "UNPROVISIONED"
PROVISIONED = "PROVISIONED"
LOCKED = "LOCKED"
FAILED = "FAILED"
STATES = (UNPROVISIONED, PROVISIONED, LOCKED, FAILED)

SLOT_COUNT = 8  # PROVISIONAL: number of key slots in the double
KEY_KINDS = ("ECDSA_P256", "ECDH_P256", "AES256", "HMAC_SHA256")
P256_ORDER = 0xFFFFFFFF00000000FFFFFFFFFFFFFFFFBCE6FAADA7179E84F3B9CAC2FC632551

# PROVISIONAL latencies (simulated seconds). Order-of-magnitude placeholders, not measurements.
DEFAULT_LATENCY_S = {
    "info": 0.001, "random": 0.002, "provision": 0.5, "lock": 0.01,
    "generate_key": 0.1, "delete_key": 0.005,
    "ecdsa_sign": 0.05, "ecdsa_verify": 0.1, "ecdh": 0.05,
    "aes_gcm": 0.005, "hmac": 0.002, "wrap": 0.005, "unwrap": 0.005,
}

ERRORS = ("DEVICE_ABSENT", "I2C_NACK", "WRONG_STATE", "KEY_SLOT", "KEY_KIND", "UNWRAP_FAILED", "UNSUPPORTED")

_ANY_PRESENT = (UNPROVISIONED, PROVISIONED, LOCKED, FAILED)
_USE = (PROVISIONED, LOCKED)          # crypto with existing keys
_CREATE = (PROVISIONED,)              # key creation and deletion


class SE050Error(Exception):
    def __init__(self, kind: str, op: str, detail: str = "") -> None:
        if kind not in ERRORS:
            raise ValueError(kind)
        self.kind = kind
        self.op = op
        super().__init__(f"{op}: {kind}{' (' + detail + ')' if detail else ''}")


@dataclass(frozen=True)
class Reply:
    value: object
    t_start: float
    t_done: float


@dataclass
class _Slot:
    kind: str
    material: object  # ec private key, or bytes for symmetric keys


class SE050TestDouble:
    name = "SE050_BEHAVIOURAL_TEST_DOUBLE (not NXP SE050 firmware)"
    pqc_supported = False  # ML-KEM / ML-DSA acceleration: not established by the documents

    def __init__(self, *, seed: int = 1, latency_s: dict | None = None, present: bool = True) -> None:
        self._rng = random.Random(seed)
        self.state = UNPROVISIONED
        self.present = present
        self.latency = dict(DEFAULT_LATENCY_S)
        if latency_s:
            unknown = set(latency_s) - set(DEFAULT_LATENCY_S)
            if unknown:
                raise ValueError(f"unknown latency keys {sorted(unknown)}")
            self.latency.update(latency_s)
        self._nacks_pending = 0
        self._busy_until = 0.0
        self.slots: dict[int, _Slot] = {}
        self.log: list[dict] = []

    # ------------------------------------------------------------ fault injection
    def set_present(self, present: bool) -> None:
        self.present = present

    def inject_nack(self, count: int = 1) -> None:
        """The next `count` transactions fail with an I2C NACK."""
        self._nacks_pending += int(count)

    def fail(self, reason: str = "injected") -> None:
        self.state = FAILED
        self.log.append({"op": "FAIL", "reason": reason})

    # ------------------------------------------------------------ plumbing
    def _op(self, op: str, t: float, allowed: tuple[str, ...], fn: Callable[[], object]) -> Reply:
        """Gate (presence, NACK, state), then run `fn` (slot and kind checks, computation), then book latency."""
        if not self.present:
            raise SE050Error("DEVICE_ABSENT", op)
        if self._nacks_pending > 0:
            self._nacks_pending -= 1
            raise SE050Error("I2C_NACK", op)
        if self.state not in allowed:
            raise SE050Error("WRONG_STATE", op, f"state={self.state}")
        value = fn()
        start = max(float(t), self._busy_until)
        done = start + self.latency[op]
        self._busy_until = done
        self.log.append({"op": op, "t": start, "state": self.state})
        return Reply(value=value, t_start=start, t_done=done)

    def _slot(self, op: str, slot: int, kind: str | None = None) -> _Slot:
        if not 0 <= slot < SLOT_COUNT:
            raise SE050Error("KEY_SLOT", op, f"slot {slot} out of range")
        s = self.slots.get(slot)
        if s is None:
            raise SE050Error("KEY_SLOT", op, f"slot {slot} empty")
        if kind is not None and s.kind != kind:
            raise SE050Error("KEY_KIND", op, f"slot {slot} holds {s.kind}, need {kind}")
        return s

    def _random_bytes(self, n: int) -> bytes:
        return bytes(self._rng.randrange(256) for _ in range(n))

    # ------------------------------------------------------------ lifecycle
    def info(self, t: float) -> Reply:
        """Read state. Allowed in every state while the device is present."""
        return self._op("info", t, _ANY_PRESENT,
                        lambda: {"state": self.state, "slots_used": len(self.slots),
                                 "pqc_supported": self.pqc_supported})

    def provision(self, t: float) -> Reply:
        r = self._op("provision", t, (UNPROVISIONED,), lambda: None)
        self.state = PROVISIONED
        return r

    def lock(self, t: float) -> Reply:
        r = self._op("lock", t, (PROVISIONED,), lambda: None)
        self.state = LOCKED
        return r

    def random(self, t: float, n: int) -> Reply:
        if n <= 0:
            raise ValueError("n must be positive")
        return self._op("random", t, _USE, lambda: self._random_bytes(n))

    # ------------------------------------------------------------ keys
    def generate_key(self, t: float, slot: int, kind: str) -> Reply:
        """Create a key in an empty slot. Only while PROVISIONED (LOCKED forbids new keys)."""
        def make():
            if kind not in KEY_KINDS:
                raise SE050Error("KEY_KIND", "generate_key", kind)
            if not 0 <= slot < SLOT_COUNT:
                raise SE050Error("KEY_SLOT", "generate_key", f"slot {slot} out of range")
            if slot in self.slots:
                raise SE050Error("KEY_SLOT", "generate_key", f"slot {slot} occupied")
            if kind in ("ECDSA_P256", "ECDH_P256"):
                # Scalar drawn from the seeded RNG, reduced into [1, n-1] of P-256.
                d = 1 + self._rng.randrange(P256_ORDER - 1)
                material = ec.derive_private_key(d, ec.SECP256R1())
                pub = material.public_key().public_bytes(Encoding.X962, PublicFormat.UncompressedPoint)
            else:
                material = self._random_bytes(32)
                pub = None
            self.slots[slot] = _Slot(kind=kind, material=material)
            return pub

        return self._op("generate_key", t, _CREATE, make)

    def delete_key(self, t: float, slot: int) -> Reply:
        def remove():
            self._slot("delete_key", slot)
            del self.slots[slot]
            return None

        return self._op("delete_key", t, _CREATE, remove)

    def public_key(self, t: float, slot: int) -> Reply:
        def pub():
            s = self._slot("info", slot, "ECDSA_P256")
            return s.material.public_key().public_bytes(Encoding.X962, PublicFormat.UncompressedPoint)

        return self._op("info", t, _USE, pub)

    # ------------------------------------------------------------ operations
    def ecdsa_sign(self, t: float, slot: int, message: bytes) -> Reply:
        def sign():
            s = self._slot("ecdsa_sign", slot, "ECDSA_P256")
            return s.material.sign(message, ec.ECDSA(hashes.SHA256()))

        return self._op("ecdsa_sign", t, _USE, sign)

    def ecdsa_verify(self, t: float, public_key: bytes, message: bytes, signature: bytes) -> Reply:
        def verify():
            pub = ec.EllipticCurvePublicKey.from_encoded_point(ec.SECP256R1(), public_key)
            try:
                pub.verify(signature, message, ec.ECDSA(hashes.SHA256()))
                return True
            except InvalidSignature:
                return False

        return self._op("ecdsa_verify", t, _USE, verify)

    def ecdh(self, t: float, slot: int, peer_public_key: bytes) -> Reply:
        def agree():
            s = self._slot("ecdh", slot, "ECDH_P256")
            peer = ec.EllipticCurvePublicKey.from_encoded_point(ec.SECP256R1(), peer_public_key)
            return s.material.exchange(ec.ECDH(), peer)

        return self._op("ecdh", t, _USE, agree)

    def hmac_sha256(self, t: float, slot: int, data: bytes) -> Reply:
        def tag():
            s = self._slot("hmac", slot, "HMAC_SHA256")
            h = hmac.HMAC(s.material, hashes.SHA256())
            h.update(data)
            return h.finalize()

        return self._op("hmac", t, _USE, tag)

    def aes_gcm_encrypt(self, t: float, slot: int, nonce: bytes, plaintext: bytes, aad: bytes = b"") -> Reply:
        def enc():
            s = self._slot("aes_gcm", slot, "AES256")
            return AESGCM(s.material).encrypt(nonce, plaintext, aad)

        return self._op("aes_gcm", t, _USE, enc)

    def aes_gcm_decrypt(self, t: float, slot: int, nonce: bytes, ciphertext: bytes, aad: bytes = b"") -> Reply:
        def dec():
            s = self._slot("aes_gcm", slot, "AES256")
            try:
                return AESGCM(s.material).decrypt(nonce, ciphertext, aad)
            except InvalidTag as exc:
                raise SE050Error("UNWRAP_FAILED", "aes_gcm", "authentication tag mismatch") from exc

        return self._op("aes_gcm", t, _USE, dec)

    def wrap_key(self, t: float, kek_slot: int, key_material: bytes) -> Reply:
        """AES key wrap (RFC 3394) of a data key under an AES256 KEK held in the double.
        Used for the VAJRA-keys-wrapped-by-SE050 path. Test keys only."""
        if len(key_material) % 8 or len(key_material) < 16:
            raise ValueError("key material must be a multiple of 8 bytes, at least 16")

        def wrap():
            s = self._slot("wrap", kek_slot, "AES256")
            return aes_key_wrap(s.material, key_material)

        return self._op("wrap", t, _USE, wrap)

    def unwrap_key(self, t: float, kek_slot: int, wrapped: bytes) -> Reply:
        def unwrap():
            s = self._slot("unwrap", kek_slot, "AES256")
            try:
                return aes_key_unwrap(s.material, wrapped)
            except InvalidUnwrap as exc:
                raise SE050Error("UNWRAP_FAILED", "unwrap", "integrity check failed") from exc

        return self._op("unwrap", t, _USE, unwrap)

    # ------------------------------------------------------------ not implemented
    def ml_kem_encapsulate(self, *args, **kwargs):
        raise SE050Error("UNSUPPORTED", "ml_kem", "ML-KEM is not implemented; SE050 PQC acceleration is not established")

    def ml_dsa_sign(self, *args, **kwargs):
        raise SE050Error("UNSUPPORTED", "ml_dsa", "ML-DSA is not implemented; SE050 PQC acceleration is not established")
