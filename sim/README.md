# Run with Xcelium

Requires Cadence Xcelium `xrun` with SystemVerilog and UVM 1.2 compatible support and covergroups. From `sim/`:

```sh
make compile
make run TEST=usb_phy_full_path_test USB_SPEED=1
make run TEST=usb_phy_full_path_test USB_SPEED=2
make run TEST=usb_phy_hs_peer_test USB_SPEED=2
make run TEST=usb_phy_peer_replay_test USB_SPEED=1
make run TEST=usb_phy_random_path_test USB_SPEED=0 SEED=11
make run TEST=usb_phy_fault_test USB_SPEED=0 FAULT=2
make run TEST=usb_phy_fault_test USB_SPEED=1 FAULT=2
make run TEST=usb_phy_reset_test USB_SPEED=1 RESET_CASE=2
make regression
```

`USB_SPEED=0/1/2` selects LS/FS/HS. The HS peer test generates and checks HS line traffic and turnaround; the supplied CDR cannot produce HS RX bytes. `FAULT=1/2/3/4` chooses SE1/missing stuff/long SE0/broken SYNC in the LS/FS RX fault test; the HS peer test generates SE1/stuff/SYNC faults without checking DUT HS RX status. `RESET_CASE=0/1/2` selects initialization/during TX/during RX; RX reset is LS/FS only. `make regression` launches each applicable combination, writing separate `logs/*.log`; the first failure stops the Make target. `make -n regression` prints commands without running. Check UVM_ERROR/UVM_FATAL totals, wire checker packet counters, RX scoreboard checks and actual coverage report before marking results Passed. No simulator was available during creation, so compile and run status is Pending.

For `FAULT=2`, the peer now sends `2D 00 55 00 FF FF 2D`, omitting required stuffed zeros. The first four bytes contain no stuffing trigger and are checked against `DataOut` by `FAULT_PREFIX` messages. The run of ones in the first `FF` then triggers the top-level `rx_stuff_err` check; the normal full-packet comparison is disabled because the controller aborts before the remaining bytes. The bit unstuffer's internal `stuff_err` can remain low when the controller detects and aborts the violating run first.

The filelist references the included RTL by relative path. Do not mix these files with another version of the same modules; substitute your production RTL in `filelist.f` if needed. Keep WIDTH=8 and 480 MHz defaults unless the TB parameters and timing functions are updated together.

`usb_phy_top_assertions.sv` is instantiated from `top_tb` and runs in every
simulation. The LS/FS replay test uses observed DUT TX bytes as stimulus for a
new external peer packet; the top-level local-TX receiver is squelched, so
this is not simultaneous DUT self-loopback. See `../VERIFICATION_AUDIT.md`
for implementation traceability and explicit sign-off exclusions. SimVision
waveforms: SIE valid/ready/data/SOP/EOP; `dut.dut_tx.bit_tick`, FIFO/PISO,
stuff and NRZI internals; `bus_if.bus_dp/bus_dm/device_oe/phy_tx_valid`;
`dut.dut_cdr.recovered_bit_clk`, `dut.dut_rx.sop_det/eop_det`, RxActive,
RxValid, DataOut, RxError and debug statuses. Use `xrun -access +rwc` as in
the Makefile and inspect assertion messages as well as UVM reports.
