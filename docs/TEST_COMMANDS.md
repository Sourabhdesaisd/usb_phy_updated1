# Xcelium commands and current scope

Run from `sim/`. Each entry is incomplete and uncompiled; a zero-error run does not mean the test-plan item is fully implemented. Replace 1 with 0 (LS), 1 (FS), or 2 (HS) where applicable. PHY-22–25 are excluded as requested. PHY-15 is not in the plan.

## PHY-01

```bash
make run TEST=usb_phy_reset_clock_mode_test USB_SPEED=1 SEED=1
```

Partial: Additional TX and RX selected-position by phase loops; exact HS position can shift during phase alignment. Uncompiled and unrun.

## PHY-02

```bash
make run TEST=usb_phy_tx_sie_protocol_test USB_SPEED=1 SEED=1
```

Partial: additional SIE presentation phase cases at 1,2,3,16 bytes and LS/FS inter-byte stalls. More malformed marker/phase/ready overlap combinations remain. Not compiled or run.

## PHY-03

```bash
make run TEST=usb_phy_tx_encoding_test USB_SPEED=1 SEED=1
```

Partial: Added exhaustive 256-byte and cross-byte trailing/leading ones cases; independent wire checker. Uncompiled and unrun.

## PHY-04

```bash
make run TEST=usb_phy_tx_eop_packet_test USB_SPEED=1 SEED=1
```

Partial: lengths, final stuffing and SOF selection; missing close back-to-back timing and release-specific assertions. Not simulator-compiled or run.

## PHY-05

```bash
make run TEST=usb_phy_cdr_lock_recovery_test USB_SPEED=1 SEED=1
```

Partial: CDR v8 standalone directed tests cover first-edge phase behavior, LS/FS jittered tracking/idle, filter N=3 and one speed change; no external lock or enable port; HDL tests uncompiled. Not Xcelium-compiled or run.

## PHY-06

```bash
make run TEST=usb_phy_cdr_timing_stress_test USB_SPEED=1 SEED=1
```

Partial: LS/FS source-rate boundary and phase cases, CDR cadence, out-of-range and early/late jitter characterization; no specified complete analog jitter mask or CDR lock output. Not Xcelium-compiled or run.

## PHY-07

```bash
make run TEST=usb_phy_rx_valid_packet_test USB_SPEED=1 SEED=1
```

Partial: Added exhaustive single-byte values; zero-byte and status contract remains a separate issue. Uncompiled and unrun.

## PHY-08

```bash
make run TEST=usb_phy_rx_sync_guard_test USB_SPEED=1 SEED=1
```

Partial: Added HS SYNC truncation sweep and LS/FS extra-pair sweep; malformed and rearm matrix remains partial. Uncompiled and unrun.

## PHY-09

```bash
make run TEST=usb_phy_rx_eop_line_fault_test USB_SPEED=1 SEED=1
```

Partial: added selected SE1, missing-EOP, stuck-run, partial-byte and malformed LS/FS EOP cases at early/middle/late positions, with no-ghost and clean-recovery checks. Remaining combinations and HS behavior not fully modeled. Not compiled or run.

## PHY-10

```bash
make run TEST=usb_phy_rx_stuff_align_test USB_SPEED=1 SEED=1
```

Partial: added selected partial-byte positions and existing stuffing/dribble cases; complete HS EOP and dribble tolerance oracle remains. Not compiled or run.

## PHY-11

```bash
make run TEST=usb_phy_rx_bus_reset_test USB_SPEED=1 SEED=1
```

Partial: LS/FS shorter-than-threshold, interrupted SE0, longer-than-threshold, clear, HS idle and recovery; exact boundary, HS reset negotiation remain. Not simulator-compiled or run.

## PHY-12

```bash
make run TEST=usb_phy_rx_elastic_flow_test USB_SPEED=1 SEED=1
```

Partial: standalone unit parameter sweep script for DEPTH=8/16/32 and PREFILL=1/2/4, with abstract checker and selected simultaneous push/pop/end cases; parameter results unrun. Not compiled or run.

## PHY-13

```bash
make run TEST=usb_phy_rx_elastic_overflow_test USB_SPEED=1 SEED=1
```

Partial: selected overflow and collision cases with unit token model and parameter sweep; top-level exact drop coverage, random collisions and model validation remain. Not compiled or run.

## PHY-14

```bash
make run TEST=usb_phy_full_path_speed_test USB_SPEED=1 SEED=1
```

Partial: Added mixed-speed TX and injected selected RX faults with recovery; reset and turnaround matrix remains partial. Uncompiled and unrun.

## PHY-16

```bash
make run TEST=usb_phy_tx_random_traffic_test USB_SPEED=1 SEED=1
```

Partial: balanced random packets by speed, 1–256 bytes, TX decoder and source coverage crosses; phase, legal packet framing, full cross closure remain. Not simulator-compiled or run.

## PHY-17

```bash
make run TEST=usb_phy_rx_random_packet_test USB_SPEED=1 SEED=1
```

Partial: Added exhaustive RX bytes and LS/FS receive phase sweep; HS asynchronous phase coverage remains absent. Uncompiled and unrun.

## PHY-18

```bash
make run TEST=usb_phy_rx_random_fault_recovery_test USB_SPEED=1 SEED=1
```

Partial: Added randomized speed, fault-kind and position selection using the directed recovery matrix; not the full fault Cartesian product. Uncompiled and unrun.

## PHY-19

```bash
make run TEST=usb_phy_cdr_random_timing_test USB_SPEED=1 SEED=1
```

Partial: CDR v8 nominal/boundary source checks, selected jitter and out-of-range characterization plus recovery. No lock signal or complete jitter compliance matrix. Not Xcelium-compiled or run.

## PHY-20

```bash
make run TEST=usb_phy_elastic_random_stress_test USB_SPEED=1 SEED=1
```

Partial: random short enable stalls and packet lengths plus byte comparison at selected speed; no overflow randomized model or parameter sweep. Not simulator-compiled or run.

## PHY-21

```bash
make run TEST=usb_phy_mixed_path_random_regression_test USB_SPEED=1 SEED=1
```

Partial: Added mixed-speed TX and injected selected RX faults with recovery; reset and required coverage closure remain incomplete. Uncompiled and unrun.

## PHY-26

```bash
make run TEST=usb_phy_rx_encoding_error_test USB_SPEED=1 SEED=1
```

Partial: same single stuffing fault case as PHY-10, not the full encoding-error test. Not simulator-compiled or run.

## PHY-27

```bash
make run TEST=usb_phy_rx_line_reset_error_test USB_SPEED=1 SEED=1
```

Partial: same single SE1 case as PHY-09, not the full line/reset test. Not simulator-compiled or run.

## PHY-28

```bash
make run TEST=usb_phy_rx_buffer_error_test USB_SPEED=1 SEED=1
```

Partial: same one overflow case as PHY-13; not the full randomized buffer error test. Not simulator-compiled or run.

## PHY-29

```bash
make run TEST=usb_phy_tx_data_rate_clk_test USB_SPEED=1 SEED=1
```

Added PHY clock-derived source rate check with speed/role-dependent USB 2.0 7.1.11 ppm limits; parameter sweep and long-packet drift remain. Not simulator-compiled or run.

## PHY-30

```bash
make run TEST=usb_phy_tx_line_integrity_test USB_SPEED=1 SEED=1
```

Partial: per-clock waveform comparison and no-SE1/unknown assertion; missing reset during TX and released-idle timing checks. Not simulator-compiled or run.

## PHY-31

```bash
make run TEST=usb_phy_tx_inter_packet_gap_test USB_SPEED=1 SEED=1
```

Partial: immediate and four back-to-back TX gap cases, revision-3 2-bit check, optional USB role-based checks; turnaround and full phase matrix remain. Not Xcelium-compiled or run.

## PHY-32

```bash
make run TEST=usb_phy_tx_max_length_test USB_SPEED=1 SEED=1
```

Partial: generated DATA0 PID, CRC16 and maximum LS/FS/HS payload sizes plus patterns; no complete transfer-type/PID matrix or verified timing. Not simulator-compiled or run.

## PHY-33

```bash
make run TEST=usb_phy_tx_sie_contract_violation_test USB_SPEED=1 SEED=1
```

Partial: additional legal-phase/stall matrix; negative cases still need all response policy and phase cross verification. Not compiled or run.

## PHY-34

```bash
make run TEST=usb_phy_tx_latency_phase_test USB_SPEED=1 SEED=1
```

Partial: eight presentation phases, rev3 Part 2 3.9 presentation-to-SYNC bounds, logged last-acceptance-to-EOP; no full EOP bounds/phase verification. Not Xcelium-compiled or run.

