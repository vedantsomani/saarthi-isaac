"""SE050 behavioural test double tests. Test keys only; nothing here is NXP SE050 behaviour evidence."""
from __future__ import annotations

import pytest

from saarthi.simcore.secure_element import (
    FAILED, LOCKED, PROVISIONED, SE050Error, SE050TestDouble, UNPROVISIONED,
)


def provisioned(**kw) -> SE050TestDouble:
    dev = SE050TestDouble(**kw)
    dev.provision(0.0)
    return dev


def kinds_of(exc_info) -> str:
    return exc_info.value.kind


def test_label_and_pqc_status_are_explicit():
    dev = SE050TestDouble()
    assert "not NXP SE050 firmware" in dev.name
    assert dev.pqc_supported is False
    with pytest.raises(SE050Error) as e:
        dev.ml_kem_encapsulate()
    assert kinds_of(e) == "UNSUPPORTED"
    with pytest.raises(SE050Error):
        dev.ml_dsa_sign()


# ---------------------------------------------------------------- provisioning states
def test_provisioning_state_machine_and_wrong_state_errors():
    dev = SE050TestDouble()
    assert dev.state == UNPROVISIONED
    with pytest.raises(SE050Error) as e:
        dev.generate_key(0.0, 0, "AES256")
    assert kinds_of(e) == "WRONG_STATE"
    dev.provision(0.0)
    assert dev.state == PROVISIONED
    with pytest.raises(SE050Error) as e:
        dev.provision(1.0)
    assert kinds_of(e) == "WRONG_STATE"
    dev.generate_key(1.0, 0, "AES256")
    dev.lock(2.0)
    assert dev.state == LOCKED


def test_locked_device_refuses_new_keys_but_still_uses_existing_ones():
    dev = provisioned()
    dev.generate_key(0.0, 0, "HMAC_SHA256")
    dev.lock(0.1)
    with pytest.raises(SE050Error) as e:
        dev.generate_key(0.2, 1, "AES256")
    assert kinds_of(e) == "WRONG_STATE"
    tag = dev.hmac_sha256(0.3, 0, b"frame").value
    assert len(tag) == 32


def test_failed_state_only_reports_info():
    dev = provisioned()
    dev.generate_key(0.0, 0, "HMAC_SHA256")
    dev.fail("test")
    assert dev.info(1.0).value["state"] == FAILED
    with pytest.raises(SE050Error) as e:
        dev.hmac_sha256(1.0, 0, b"x")
    assert kinds_of(e) == "WRONG_STATE"
    with pytest.raises(SE050Error):
        dev.random(1.0, 8)


# ---------------------------------------------------------------- device errors
def test_device_absent_raises_for_every_operation():
    dev = provisioned()
    dev.set_present(False)
    with pytest.raises(SE050Error) as e:
        dev.info(0.0)
    assert kinds_of(e) == "DEVICE_ABSENT"
    with pytest.raises(SE050Error) as e:
        dev.random(0.0, 4)
    assert kinds_of(e) == "DEVICE_ABSENT"
    dev.set_present(True)
    assert len(dev.random(0.0, 4).value) == 4


def test_i2c_nack_is_injected_for_the_next_transactions_only():
    dev = provisioned()
    dev.inject_nack(2)
    for _ in range(2):
        with pytest.raises(SE050Error) as e:
            dev.random(0.0, 4)
        assert kinds_of(e) == "I2C_NACK"
    assert len(dev.random(0.0, 4).value) == 4


def test_bus_and_state_errors_take_precedence_over_slot_errors():
    # Empty slot 5 on purpose: the device-level error must still be reported first.
    dev = provisioned()
    dev.set_present(False)
    with pytest.raises(SE050Error) as e:
        dev.hmac_sha256(0.0, 5, b"x")
    assert kinds_of(e) == "DEVICE_ABSENT"
    dev.set_present(True)
    dev.inject_nack(1)
    with pytest.raises(SE050Error) as e:
        dev.hmac_sha256(0.0, 5, b"x")
    assert kinds_of(e) == "I2C_NACK"
    dev.fail("test")
    with pytest.raises(SE050Error) as e:
        dev.hmac_sha256(0.0, 5, b"x")
    assert kinds_of(e) == "WRONG_STATE"
    fresh = SE050TestDouble()
    with pytest.raises(SE050Error) as e:
        fresh.ecdsa_sign(0.0, 5, b"x")
    assert kinds_of(e) == "WRONG_STATE"


def test_rejected_calls_consume_no_device_time():
    dev = provisioned()
    dev.inject_nack(1)
    with pytest.raises(SE050Error):
        dev.random(10.0, 4)
    r = dev.random(10.0, 4)
    assert r.t_start == pytest.approx(10.0)


def test_key_slot_errors():
    dev = provisioned()
    with pytest.raises(SE050Error) as e:
        dev.hmac_sha256(0.0, 3, b"x")  # empty slot
    assert kinds_of(e) == "KEY_SLOT"
    with pytest.raises(SE050Error) as e:
        dev.generate_key(0.0, 99, "AES256")
    assert kinds_of(e) == "KEY_SLOT"
    dev.generate_key(0.0, 3, "AES256")
    with pytest.raises(SE050Error) as e:
        dev.generate_key(0.0, 3, "AES256")  # occupied
    assert kinds_of(e) == "KEY_SLOT"
    with pytest.raises(SE050Error) as e:
        dev.hmac_sha256(0.0, 3, b"x")  # wrong kind
    assert kinds_of(e) == "KEY_KIND"


# ---------------------------------------------------------------- latency
def test_operations_report_configured_latency_and_serialise():
    dev = provisioned(latency_s={"hmac": 0.01})
    dev.generate_key(1.0, 0, "HMAC_SHA256")
    a = dev.hmac_sha256(2.0, 0, b"a")
    assert a.t_done - a.t_start == pytest.approx(0.01)
    assert a.t_start == pytest.approx(2.0)
    b = dev.hmac_sha256(2.0, 0, b"b")  # same request time: waits for the device
    assert b.t_start == pytest.approx(a.t_done)


def test_unknown_latency_key_is_rejected():
    with pytest.raises(ValueError):
        SE050TestDouble(latency_s={"teleport": 1.0})


def test_default_latency_is_simulated_not_wall_clock():
    dev = provisioned()
    r = dev.random(5.0, 16)
    assert r.t_start == pytest.approx(5.0) and r.t_done == pytest.approx(5.002)


# ---------------------------------------------------------------- randomness and determinism
def test_seeded_random_is_repeatable_and_seed_dependent():
    a = provisioned(seed=3).random(0.0, 32).value
    b = provisioned(seed=3).random(0.0, 32).value
    c = provisioned(seed=4).random(0.0, 32).value
    assert a == b and a != c and len(a) == 32


# ---------------------------------------------------------------- signatures and key agreement
def test_ecdsa_sign_then_verify_round_trip_and_tamper_detection():
    dev = provisioned()
    reply = dev.generate_key(0.0, 0, "ECDSA_P256")
    pub = reply.value
    assert len(pub) == 65 and pub[0] == 0x04
    sig = dev.ecdsa_sign(1.0, 0, b"telemetry").value
    assert dev.ecdsa_verify(2.0, pub, b"telemetry", sig).value is True
    assert dev.ecdsa_verify(2.0, pub, b"telemetri", sig).value is False


def test_ecdh_produces_matching_secrets_on_both_sides():
    dev = provisioned()
    pub_a = dev.generate_key(0.0, 0, "ECDH_P256").value
    pub_b = dev.generate_key(0.0, 1, "ECDH_P256").value
    s_a = dev.ecdh(1.0, 0, pub_b).value
    s_b = dev.ecdh(2.0, 1, pub_a).value
    assert s_a == s_b and len(s_a) == 32


def test_ecdsa_slot_cannot_be_used_for_ecdh():
    dev = provisioned()
    pub = dev.generate_key(0.0, 0, "ECDSA_P256").value
    with pytest.raises(SE050Error) as e:
        dev.ecdh(0.0, 0, pub)
    assert kinds_of(e) == "KEY_KIND"


# ---------------------------------------------------------------- symmetric operations
def test_hmac_is_deterministic_for_a_slot_and_depends_on_data():
    dev = provisioned()
    dev.generate_key(0.0, 0, "HMAC_SHA256")
    t1 = dev.hmac_sha256(0.0, 0, b"mavlink frame").value
    t2 = dev.hmac_sha256(0.0, 0, b"mavlink frame").value
    t3 = dev.hmac_sha256(0.0, 0, b"mavlink framf").value
    assert t1 == t2 and t1 != t3 and len(t1) == 32


def test_aes_gcm_round_trip_and_tag_failure():
    dev = provisioned()
    dev.generate_key(0.0, 0, "AES256")
    nonce = b"\x00" * 12
    ct = dev.aes_gcm_encrypt(0.0, 0, nonce, b"vajra block", b"aad").value
    assert dev.aes_gcm_decrypt(0.0, 0, nonce, ct, b"aad").value == b"vajra block"
    bad = bytearray(ct)
    bad[0] ^= 1
    with pytest.raises(SE050Error) as e:
        dev.aes_gcm_decrypt(0.0, 0, nonce, bytes(bad), b"aad")
    assert kinds_of(e) == "UNWRAP_FAILED"


# ---------------------------------------------------------------- VAJRA key wrap
def test_wrap_unwrap_round_trip_for_a_vajra_style_key():
    dev = provisioned()
    dev.generate_key(0.0, 0, "AES256")           # KEK
    vajra_key = dev.random(0.0, 32).value        # test key material only
    wrapped = dev.wrap_key(0.0, 0, vajra_key).value
    assert len(wrapped) == len(vajra_key) + 8
    assert wrapped != vajra_key
    assert dev.unwrap_key(0.0, 0, wrapped).value == vajra_key


def test_unwrap_with_wrong_kek_fails_integrity():
    dev = provisioned()
    dev.generate_key(0.0, 0, "AES256")
    dev.generate_key(0.0, 1, "AES256")
    key = dev.random(0.0, 32).value
    wrapped = dev.wrap_key(0.0, 0, key).value
    with pytest.raises(SE050Error) as e:
        dev.unwrap_key(0.0, 1, wrapped)
    assert kinds_of(e) == "UNWRAP_FAILED"


def test_wrap_rejects_bad_lengths_and_non_kek_slots():
    dev = provisioned()
    dev.generate_key(0.0, 0, "AES256")
    with pytest.raises(ValueError):
        dev.wrap_key(0.0, 0, b"short")
    dev.generate_key(0.0, 1, "ECDSA_P256")
    with pytest.raises(SE050Error) as e:
        dev.wrap_key(0.0, 1, b"\x00" * 32)
    assert kinds_of(e) == "KEY_KIND"


def test_delete_frees_the_slot():
    dev = provisioned()
    dev.generate_key(0.0, 0, "AES256")
    dev.delete_key(0.0, 0)
    dev.generate_key(0.0, 0, "HMAC_SHA256")
    assert dev.info(0.0).value["slots_used"] == 1
