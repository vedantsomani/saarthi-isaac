# Phase 18 HIL transport

The host-side framed transport uses sequence, microsecond timestamp, payload
length, and CRC-32 validation. It is deterministic and testable with a mock FC;
no real Saarthi H7 connection is claimed.
