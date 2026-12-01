# USB PHY TX Random Test - Root-Cause Fix

## Observed simulation

The supplied Xcelium 20.09 log ran:

```bash
make random_tx TX_RANDOM_PACKETS=100
```

Xcelium command line correctly contained:

```text
+UVM_TESTNAME=usb_phy_tx_random_test
+USB_SPEED=3
+TX_RANDOM_PACKETS=100
-seed 1
```

Compilation completed with zero errors. The test started with `packets=100`.

The first randomized packet completed and passed the independent TX wire checker:

- Packet 1: FS, 8 bytes, `inter_byte_gap=6`
- Wire checker: `MATCH`
- Expected/observed symbols: 76/76

The second packet selected HS, length 57 bytes, `inter_byte_gap=9`. An HS TX underrun then occurred. The log reported a TX wire error followed by `PHY_DRV_TIMEOUT: TX never reached the bus`. The simulation stopped after two packet configurations.

## Root cause

The RTL `phy_tx_top.sv` connects `sie_valid` and `sie_data` directly to the PISO; this path has no TX holding FIFO. In HS mode, the PHY uses one bit per 480 MHz clock and the SIE supplies one byte per 60 MHz clock, i.e. one byte every eight 480 MHz clock cycles.

The old random constraint allowed `inter_byte_gap_cycles` in `[0:10]` for HS. A gap of nine cycles can make the PISO see `fifo_valid=0` at the next byte boundary. The PISO's `no_next` logic treats that as an underrun and terminates the TX burst before the SIE EOP byte is reached.

This is why the test was configured for 100 packets but only two packet configurations were printed.

## Changes in this update

### `test/usb_phy_tx_random_test.sv`

The shared `usb_phy_tx_rand_packet_cfg` constraint is now speed dependent:

- HS: `inter_byte_gap_cycles == 0`
- LS/FS: `inter_byte_gap_cycles` remains randomized in `[0:10]`

The same packet configuration class is used by `usb_phy_loopback_random_test`, so this correction applies to both new random tests.

This does not remove HS randomization. HS speed, payload length, every payload byte, first packet delay, and HS SOF selection remain randomized. Only the HS inter-byte gap is constrained to the legal data-supply cadence required by this direct SIE-to-PISO architecture.

### `apb_agent/phy_driver.sv`

The EOP wait timeout counter is explicitly initialized before its first use. This avoids simulator-dependent behavior from an uninitialized local variable.

### `serial_agent/usb_slave_model.sv`

- The TX wire checker now reports an incomplete SIE packet / likely TX byte-cadence underrun more precisely when the physical TX burst drops before accepted SIE EOP.
- It clears the incomplete packet state after reporting the error to avoid cascading false checker messages.
- Reserved-value enum casts were removed from the checker speed handling. Invalid speed encodings still produce a UVM error; this also removes the strong-enum warning from those casts.

## Run

From the `sim` directory:

```bash
make random_tx TX_RANDOM_PACKETS=100 SEED=1
```

For randomized TX-to-peer-to-RX replay:

```bash
make random_loopback LOOPBACK_RANDOM_PACKETS=25 SEED=2
```

The test still selects packet speed independently for each packet. `USB_SPEED=3` is only the initial top-level requested random speed; the random test then changes the operating speed between packets while the bus is idle.

## Expected evidence after rerun

Look for 100 `TX_RANDOM_PACKET` messages and a final `TX_RANDOM_SUMMARY` with:

```text
packets_requested=100
packets_checked=100
```

The LS/FS/HS packet counts should sum to 100. Each HS packet line should report `inter_byte_gap=0`.

## Validation status

The Makefile dry-run confirms that `TX_RANDOM_PACKETS=100`, `USB_SPEED=3`, and the selected seed are passed to Xcelium. Source-level changes were reviewed against the supplied RTL and log. Xcelium 20.09 was not available in this environment, so the patched SV has not been compiled or simulated here. Run the command above on the user's Cadence server to verify all 100 packets.
