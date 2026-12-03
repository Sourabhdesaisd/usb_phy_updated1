# USB PHY UVM for Xcelium: working draft

This is an incomplete and uncompiled testbench, not a complete implementation of the supplied test plan. PHY-22 through PHY-25 are excluded from current scope. The remaining test entries also have known gaps; see `docs/testplan_traceability.csv` and `docs/TEST_COMMANDS.md`. No Xcelium simulation was run. Python is not used or included.

From the `sim` directory:

```sh
make run TEST=usb_phy_tx_encoding_test USB_SPEED=1 SEED=1
make run TEST=usb_phy_rx_valid_packet_test USB_SPEED=1 SEED=1
make eb_unit
make eb_sweep
make cdr_unit
```

Speed 0=LS, 1=FS, 2=HS. `make run` invokes Xcelium `xrun` and `check_log.sh` to reject missing UVM summaries or nonzero UVM errors/fatals. The unit targets require their corresponding pass markers. The shell script is only log checking; all stimulus and checkers are SystemVerilog. A clean log is not evidence of complete coverage.

A working Cadence Xcelium installation with UVM support is required. Code has not been compiled with any HDL simulator and may need correction. The original RTL is included; HS receive discrepancies remain failures, not waived tests.

## Scoreboard messages

At the end of a test, the scoreboard prints packet totals, packet byte counts, and each comparable byte's expected value, actual value, and MATCH/MISMATCH for SIE TX, decoded wire TX, and SIE RX. Messages are emitted from the UVM check phase. If a packet or length is missing, the existing UVM error is reported; no data comparison is fabricated. To suppress byte-level information for large runs while keeping packet totals and error checks, add `XRUN_FLAGS=+SCB_BYTES=0` to the make command.

```sh
make run TEST=usb_phy_tx_encoding_test USB_SPEED=1 SEED=1
make run TEST=usb_phy_tx_encoding_test USB_SPEED=1 SEED=1 XRUN_FLAGS=+SCB_BYTES=0
```

This update adds scoreboard information only. It does not claim complete implementation of all plan scenarios. The user reported that the preceding version's FS TX encoding command ran with no errors; this modified version has not been compiled or simulated here.
