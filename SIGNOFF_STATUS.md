# USB PHY verification status

No sign-off is claimed. The source tree was audited and its file list, package
includes, UVM test names and Makefile expansions were checked statically.
There is no Xcelium, VCS, Questa, Verilator or Icarus executable in this
workspace. Thus none of the following statuses can be marked PASS.

| Category | Status | Evidence available | Remaining issues |
| :-- | :-- | :-- | :-- |
| UVM architecture | Source reviewed | Package includes and agent/scoreboard connections inspected | Compile/elaborate under Xcelium |
| TX verification | Pending simulation | TX wire oracle and directed/random stimulus exist | Run all LS/FS/HS cases and compare bytes/symbols |
| RX verification | Pending LS/FS; HS blocked | Directed RX, short/long SYNC, mid-packet SE1, stuffing, alignment and elastic buffer tests; CDR disables HS | Run LS/FS; close abort priorities, LS keep-alive and exact latency; add HS receive source to RTL for HS |
| CDR verification | Pending simulation | FS/LS CDR RTL and directed CDR test | Jitter, ppm, loss/reacquisition compliance limits unclosed |
| External peer replay | Pending simulation | LS/FS `usb_phy_peer_replay_test` consumes observed TX bytes | Must check completed replay and RX comparison results |
| Direct self-loopback | Unsupported | `analog_enable_req && !tx_valid` squelches own TX | Requires defined RTL/AFE loopback mode |
| Peer BFM | Pending simulation | LS/FS/HS line generation, pin check, turnaround, fault modes | HS receive results unavailable; not an analog PHY model |
| Scoreboard | Pending simulation | TX/RX FIFOs and expected/actual comparisons inspected | Check for unmatched queues and zero errors |
| Assertions | Pending simulation | Eight interface properties in `usb_phy_top_assertions.sv` | Run and review every assertion result |
| Functional coverage | Pending simulation | TX/RX/status covergroups in `usb_phy_coverage.sv` | Collect bins, exclude unreachable HS RX bins, set project targets |
| Constrained random | Pending simulation | Eight randomized packets/test/speed; seed from Makefile | Run multiple seeds and debug failures |
| Regression | Pending simulation | `make -n` expands requested commands | Execute and archive logs, seeds, version and coverage |

## Commands to collect evidence

```sh
cd sim
make compile
make run TEST=usb_phy_peer_replay_test USB_SPEED=0 SEED=1
make run TEST=usb_phy_peer_replay_test USB_SPEED=1 SEED=1
make run TEST=usb_phy_random_path_test USB_SPEED=2 SEED=11
make regression SEED=1
```

Compare UVM_ERROR/FATAL counts, assertion failures, the TX wire checker and RX
scoreboard packet/byte totals, and the resulting coverage report. Record each
failing case and its first counterexample/waveform before editing any expected
behavior. `VERIFICATION_AUDIT.md` explains the design/testbench boundary.
