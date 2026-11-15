# Safety MCU, parachute and SE050 models

Integration level: functional model of main/safety MCU interaction, not cycle-accurate emulation; not HIL.

These models are simulator components. They do not describe, verify or qualify the hardware. Every
timing value and every behaviour that the design documents do not state is marked PROVISIONAL in code
(`PROVISIONAL` comments and `status: PROVISIONAL` in the YAML) and in the tables below.

Source documents are read from `C:\Projects\saarthi-v1-pcb\docs` (read-only). Decision IDs are the
`DECISIONS.md` headings. Line references are to the file named.

Code:
- `src/saarthi/simcore/safety_mcu.py` (`G474OutputStage`)
- `src/saarthi/simcore/parachute.py` (`Parachute`)
- `src/saarthi/simcore/secure_element.py` (`SE050TestDouble`)
- `configs/sim/parachute_provisional.yaml`

Tests (no full Simulation; small fakes for `sim`): `tests/simcore/test_safety_mcu.py`,
`tests/simcore/test_parachute.py`, `tests/simcore/test_secure_element.py`.

## 1. Documented anchors

| Behaviour | Source |
|---|---|
| G474 owns all 12 outputs, RC, safety switch, parachute. H7 sends motor requests over the H7-G474 link. | SPEC.md s.2 (Outputs row) |
| OUT_OE_N = NOT(ARM AND WDO AND CORE_PRESENT). Outputs disabled while WDO low. | D74, D476, D481 |
| Any G474 reset pulls WDO low and disables outputs. | D90 |
| TPS3431 CWD preset 200 ms. A G474 halt longer than the watchdog interval gives WDO=0, motor outputs disabled, failover. | D74; P21_bench_additions.md line 11 |
| TPS3431 falling-edge service within 100 ms (G474 side). | OPEN_QUESTIONS.md item 36 |
| H7 heartbeat is a separate pin, PC7 on H7; open contact on the carrier reads as "H7 stopped". | D72; D464 (R4635) |
| "H7 lost": heartbeat edges lost, or G474_H7_CS stuck high, for longer than the G474 link timeout. | reports/D463/firmware_requirements.md, FW-3 |
| H7 lost, with core mated: disarmed -> refuse arming; armed on ground -> disarm; airborne -> run the G474-owned failsafe. The failsafe content is not specified. | reports/D463/firmware_requirements.md, FW-3 |
| G474 H7-loss decision counts as "H7 lost" only after a heartbeat has been accepted since the last restart. | PROVISIONAL reading of FW-3 |
| Actuator frame `time_us` is the sensor sample time used for the step (`firmware/src/fc.c` fc_step), not the tick time. The G474 freshness check therefore includes sensor latency. IMU latency is 0.2 ms (configs/sim/sensors/saarthi_v2_provisional.yaml), well inside the 20 ms stale limit. | firmware/src/fc.c line 630; sensors config |
| G474 link frames carry CRC and sequence counter. | reports/D463/firmware_requirements.md, FW-3 |
| Once jointly armed, G474 alone can fire despite H7 reset/hang/power loss. H7 never-fire clause superseded. | D197 (text), superseded by D200 |
| G474 normal authority; H7 failover only after WDO-latched FAILED; retained joint arm cleared only by G474 disarm or power cycle; no MCU reset disarms; motor disable accompanies firing. | D200 |
| H7 failover only after qualified G474 failure + 50 ms. | P2_parachute.md; P2_fmea.md (Q-P2-12 table) |
| Joint arm: U104 clocks only on CHUTE_ARM_H7 AND CHUTE_ARM_G474 AND MON_POR_N rising edge. | P2_parachute.md, Authority and retention |
| Deployment: G474 drops motor ARM first, then asserts FIRE and emits the validated pulse train. | P2_parachute.md, Firmware and handover contract; D200 |
| Restart firmware keeps motor ARM low until recovery is complete. | P2_parachute.md |
| Total battery/servo-rail loss cannot deploy the v1 latch. Servo latch with no firing reservoir and no continuity circuit (CONTINUITY_SENSE and CHUTE_FET_DRAIN retired). | P2_parachute.md (header and Firmware/handover section). The documents do not mention pyro. |
| Core unplugged while armed: motors off, parachute not fired; arm latch kept for G474-alone fire. | D476 as corrected by D481; FW-3 |
| H7 detects link lost with FAILED not set after watchdog timeout + reset + margin. | D205; P2_fmea.md (N1 table) |
| SE050 on I2C4 at 0x48, moved to 3V3_DIG. VAJRA keys wrapped by SE050. | SPEC.md s.2 (Security row); D27, D82, D99 |
| VAJRA ChaCha20 in software; MAVLink HMAC falls back to software SHA-256. | CORRECTIONS.md item 10 |
| SE050 PQC acceleration | Not established by any document. Not implemented. |

## 2. G474 output stage (`G474OutputStage`)

Output interface: `update(sim, actuator, dt) -> (motors4, armed)`, `status() -> dict`. Only this object
drives ESC outputs (`status()["esc_owner"] == "G474"`). Time is `sim.t`. No wall clock. Message loss uses a
seeded `random.Random`.

### States

| State | Entry condition | Outputs | Source |
|---|---|---|---|
| NORMAL | Heartbeat age <= stale limit, rearm not pending | Follow H7 request (motors clipped to 0..1, armed) | Passthrough behaviour. Sim interface, SPEC s.2 |
| H7_STALE | Heartbeat age in (stale limit, H7 timeout] | Hold last accepted command | PROVISIONAL. Docs do not say whether G474 holds or cuts. |
| FAILSAFE_MOTORS_OFF | Heartbeat age > H7 timeout, or no valid frame yet | Motors disarmed | Motors cut: PROVISIONAL, consistent with FW-3 "disarm" on ground and the undefined airborne failsafe. |
| FAILSAFE_REARM_WAIT | Fresh heartbeat after a failsafe or G474 restart, rearm not yet done | Motors disarmed until H7 sends armed=False, then armed=True | PROVISIONAL. Based on P2_parachute.md restart rule. |
| G474_RESET | G474 in reset window | Motors disarmed, OUT_OE_N high, WDO low | D90; D74 |
| DEPLOY_LOCKED | Chute deployment request accepted by the parachute | Motor ARM latched low. PROVISIONAL: latched for the rest of flight, including after a cancelled request. D200 and D481 require motor disable with firing but do not state the duration. | D200; D481; P2_parachute.md. Duration PROVISIONAL. |

Heartbeat is each valid, fresh H7 frame (`time_us` advancing). A frozen repeat does not refresh it.

### Transitions and responses

| Event | Response | Default | Source |
|---|---|---|---|
| H7 heartbeat missing for less than the H7 timeout | H7_STALE; hold last command | Timeout 100 ms, PROVISIONAL | PROVISIONAL |
| H7 heartbeat missing beyond the H7 timeout | FAILSAFE_MOTORS_OFF. On ground: disarm only. Airborne: chute decision (see below). | Yes | FW-3; PROVISIONAL response |
| Airborne H7 loss, chute decision | Default: no automatic deployment. `h7_loss_chute_deploy=True` requests deployment through G474 (motors disarmed first). | No auto-deploy | FW-3 leaves the failsafe unspecified. Default is PROVISIONAL and is the main open question. |
| Fresh heartbeat after failsafe | FAILSAFE_REARM_WAIT until H7 disarm then arm | Required | PROVISIONAL |
| Stale frame (`time_us` older than last accepted, or aged at arrival > stale limit) | Frame rejected; outputs unchanged; counted; first per episode logged | Stale limit 20 ms | FW-3 (sequence/CRC); PROVISIONAL limit |
| Frozen H7 (REPEAT_LAST) | Repeats rejected as duplicate; heartbeat not refreshed | | Modelled freeze |
| Frozen H7 (SILENT) | No frames; heartbeat ages out | | Modelled freeze |
| H7 reset (duration) | No frames during reset. Recovers. Shorter than timeout: no failsafe. | | Modelled reset |
| Link loss window | Frames dropped in window | | Modelled |
| G474 reset (duration) | G474_RESET; WDO low; WDO fault latch set; RAM state lost; rearm pending; latch cleared `g474_clear_delay_s` after restart | Clear delay 100 ms, PROVISIONAL | D90; D200; P2_parachute.md |
| G474 halt | Outputs hold for min(duration, 200 ms). Longer halt: WDO trip at 200 ms, then G474_RESET until end. | 200 ms documented | D74; P21_bench_additions.md line 11 |
| Core unplug (CORE_PRESENT low) | Motors off, chute kept armed. Not modelled in this stage. | | D476/D481; FW-3 |
| G474 chute request | Refused while G474 is in reset or halted, or when the parachute refuses (not armed, or G474 FAILED latch set). Motor lock is taken only when the parachute accepts the request, through `deploy_disarm`. | P2_parachute.md; D200 |
| Disarm during a pending request | Parachute returns to SAFE and cancels the release. Motor lock remains (PROVISIONAL). | PROVISIONAL |

### Other PROVISIONAL defaults

| Parameter | Default | Note |
|---|---|---|
| `link_delay_ticks` | 1 control tick (1 ms) | Task card default |
| `loss_probability` | 0 | Seeded when non-zero |
| `stale_limit_s` | 0.02 s | PROVISIONAL |
| `h7_timeout_s` | 0.1 s | PROVISIONAL. The documents give no G474 link timeout value. |
| `g474_clear_delay_s` | 0.1 s | PROVISIONAL |
| Boot | Outputs off until first valid frame; no rearm sequence at power-on | PROVISIONAL |

## 3. Parachute (`Parachute`)

Load provider: `update(sim, dt) -> ExternalLoad | None`. Arm and request interface: `arm`, `disarm`,
`request_deploy`, `notify_g474_fault`, `power_loss`, `power_restore`, `inject_failure`.

### States

| State | Meaning | Source |
|---|---|---|
| UNAVAILABLE | No power, or power lost while not released | P2_parachute.md (total power loss cannot deploy) |
| SAFE | Powered, not armed, PWM and FIRE at 0 | P2_parachute.md (standby) |
| ARMED | Joint arm latched | P2_parachute.md, U104 |
| DEPLOY_REQUESTED | Accepted request; waiting for trigger latency and motor disarm | P2_parachute.md; D200 |
| DEPLOYING | Pack released; canopy opening | PROVISIONAL timing |
| DEPLOYED | Fully inflated | PROVISIONAL timing |
| FAILED | Injected failure, or canopy not fully inflated | |

### Transitions

| Event | Response | Source |
|---|---|---|
| Arm from both MCUs in one call | SAFE -> ARMED | P2_parachute.md |
| Arm from one MCU | Rejected (`SINGLE_MCU`) | P2_parachute.md; D200 |
| Arm while unpowered | Rejected | |
| H7 disarm | Rejected. G474 disarm -> SAFE | D200 |
| G474 fault notification | No change to ARMED (latch retained) | P2_parachute.md ("source reset clamps its branch without clearing retained ARMED") |
| H7 request | Rejected unless G474 failure qualified for 50 ms | P2_parachute.md; P2_fmea.md |
| G474 request | Accepted when ARMED. Motors disarmed first (`deploy_disarm`). | P2_parachute.md; D200 |
| G474 request while G474 FAILED latch set | Rejected (`G474_FAILED_LATCH_SET`) until the latch clears | P2_parachute.md (G474 branch requires FAILED_A_N) |
| Release | Waits for trigger latency and for motors disabled (`DEPLOY_WAIT_MOTOR_DISARM`) | P2_parachute.md; trigger latency PROVISIONAL |
| Power loss while ARMED or requested | Retained arm cleared; pending request cancelled | P2_parachute.md (U104 clear on power cycle) |
| Power loss after release | Canopy still inflates mechanically | Modelling choice, PROVISIONAL |
| Power restore | SAFE, not armed | P2_parachute.md |
| Failure injection | See outcome table | |

### Outcome classification

| Outcome | Rule | Source |
|---|---|---|
| IN_ENVELOPE | Released with AGL >= 15 m, air speed <= 25 m/s, descent <= 12 m/s, full inflation with ground not reached | Envelope values PROVISIONAL |
| OUTSIDE_ENVELOPE | Released outside the envelope, and ground not reached before full inflation | PROVISIONAL |
| TOO_LOW | AGL <= 0 before full inflation | Defined by task card |
| FAILED | `SERVO_NO_RELEASE`, `PWM_OPEN_CIRCUIT`, or `CANOPY_FOULED` (canopy at 10 % Cd*A) | Failure kinds PROVISIONAL |

### Physics

- Drag on air-relative velocity: F = -0.5 rho |v_rel| (Cd*A) ramp v_rel, NED. Density from `sim.env.air`. Wind from `sim.env.wind_ned()`.
- Ramp: linear from release to full area over `opening_time_s`.
- Added mass: `canopy_added_mass_kg` from release. The pack mass is assumed inside the aircraft `total_kg` (no mass step at arming).
- AGL is measured at the vehicle origin, which sits about a gear height above the surface in the real sim (`Vehicle.__init__`). Ground contact is `vehicle.on_ground` (or AGL <= 0 for minimal fakes). TOO_LOW and the canopy cut-off use contact, not AGL = 0.
- Canopy force stops at ground contact.
- Expected terminal speed in still air: sqrt(2 (m + m_added) g / (rho Cd A)). Tested within 2 % at 9 s.

### PROVISIONAL values (`configs/sim/parachute_provisional.yaml`)

| Parameter | Value |
|---|---|
| Canopy diameter | 1.5 m |
| Cd | 0.8 |
| Canopy added mass | 0.25 kg |
| Trigger latency | 0.1 s |
| Opening time | 1.2 s |
| Min height AGL at release | 15 m |
| Max air speed at release | 25 m/s |
| Max descent rate at release | 12 m/s |

The H7 50 ms qualification is documented (`H7_FAILOVER_QUALIFY_S`).

Not modelled: the servo latch mechanism, PWM recognition at 3.3 V, pulse qualification, stall current,
harness length. P2_parachute.md requires first-article testing for all of these.

## 4. SE050 behavioural test double (`SE050TestDouble`)

This is a behavioural test double, not NXP SE050 firmware. It is for simulation and tests only.

### States and errors

| State | Allowed operations |
|---|---|
| UNPROVISIONED | `info`, `provision` |
| PROVISIONED | All except `provision` |
| LOCKED | No key generation or deletion. Crypto use of existing keys allowed. |
| FAILED | `info` only |

Errors (`SE050Error.kind`): `DEVICE_ABSENT`, `I2C_NACK` (injected count), `WRONG_STATE`, `KEY_SLOT`,
`KEY_KIND`, `UNWRAP_FAILED`, `UNSUPPORTED`.

### Operations (PROVISIONAL set)

ECDSA P-256 sign and verify; ECDH P-256; HMAC-SHA256; AES-256-GCM encrypt and decrypt; AES key wrap and unwrap
(RFC 3394) for VAJRA-style keys under an AES KEK in a slot; seeded random bytes; key generation (seeded);
key deletion. Eight slots (PROVISIONAL).

The set of operations, their error codes and their latencies are PROVISIONAL. The documents do not list them.

### Timing

Each operation takes a simulated latency (PROVISIONAL). Operations serialise on the device. Nothing sleeps.

### Not implemented

ML-KEM and ML-DSA: raise `SE050Error("UNSUPPORTED")`. SE050 acceleration of post-quantum algorithms is not
established by the project documents.

Determinism: keys and random bytes come from a seeded RNG, not OS entropy. ECDSA signatures are randomised
by the library, so tests verify signatures rather than comparing bytes.

## 5. Open uncertainties

1. Airborne H7 loss: the G474-owned failsafe is not specified (FW-3). The default is no automatic deployment, with motors disarmed. This is the largest open decision.
2. The G474 link timeout value is not in the documents. The 100 ms value is PROVISIONAL.
3. Whether G474 holds or cuts motors during H7_STALE is not specified. Holding is PROVISIONAL.
4. Chute decision on G474 restart, and whether a restart should re-enable a deployed chute, are not specified.
5. The servo latch, its pulse recognition and the handover sequence are not modelled. They need first-article testing (P2_parachute.md).
6. The SE050 operation set and error codes are not established by the documents.
7. Not exercised: `Simulation.step` with these models attached. The unit tests use fakes only. An integration run with the real loop (the frame `time_us`, the ordering of output stage, load provider and recorder) needs an explicitly requested run.
