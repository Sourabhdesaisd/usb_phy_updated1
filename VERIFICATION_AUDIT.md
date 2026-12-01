# USB PHY verification audit and source traceability

Status: source-reviewed and static-checked; **compilation, simulation, assertion
results and coverage remain pending**. This is not a verification sign-off.

## Source hierarchy and implemented boundary

The supplied `USB_2_0_PHY_Finaltop_Micro-Architecture_Specification(2).docx`
is the architecture reference, and `USB_2_0_CDR_Micro-Architecture_v6.docx`
defines the CDR boundary. The top-level RTL contract comes from
`rtl/phy_top.sv`; `rtl/phy_tx_top.sv`,
`rtl/phy_rx_top.sv` and `rtl/top.sv` define implemented behavior. The existing
UVM components reside in `apb_agent/`, `serial_agent/`, `env/` and `test/`.
`apb_agent/` is a historical UART-derived folder name: it drives SIE byte
handshakes, not an APB bus. The source tree contains 29 RTL/interface files
and the existing UVM package, tests, scripts and documents. Auxiliary modules
`tb_error_detection` and `tb_oversampler` in two RTL sources are not selected as
the UVM top and are unrelated to this testbench run.

At the default 480 MHz clock, TX uses 320/40/1 system clocks per LS/FS/HS
bit. The included CDR has `en_eff = enable & (speed != HS)` and `phy_top`
connects its sole `recovered_bit_clk` directly to RX `sample_valid`.
**Consequently there is no implemented HS RX data path.** HS peer line stimulus
and HS DUT TX can be exercised; HS DUT RX bytes/error flags cannot be signed off.
The final-top document describes an HS RX input contract. The CDR document
explicitly places the HS receiver, squelch, PLL and chirp detector in an
external PHY that is **not implemented**. The current `phy_top` has no such
interface, so its integration cannot fulfill the document's HS receive goal.

The RX header describes UTMI `{DM,DP}`, whereas the actual RTL assigns
`LineState={d_plus,d_minus}`. Verification follows the RTL bit order as
previously agreed. The input signals `analog_serial` and `analog_d_plus/minus`
are separate CDR inputs; the testbench maps J to serial 1 and K to serial 0 at
LS/FS. Local TX suppression is a testbench AFE assumption:
`analog_enable = analog_enable_req && !tx_valid`. The available pin-level
bench is digital and does not model the USB electrical signaling envelope.

## End-to-end topology

| Direction | Stimulus | Observation and oracle | Limit |
| :-- | :-- | :-- | :-- |
| DUT TX | `phy_simple_tx_seq` or `usb_directed_tx_seq` → `phy_driver` → SIE valid/ready | `usb_tx_wire_checker` samples D+/D-; independently NRZI-decodes the observed pins and compares bytes to accepted SIE bytes in `usb_phy_scb` | Digital one-symbol-per-bit samples; no analog waveform compliance |
| DUT RX | `usb_slave_packet_seq` → `usb_bfm_driver` → resolved bus, `analog_serial` | Peer checks resolved D+/D- and contention; scoreboard compares intended bytes with `DataOut`, SOP/EOP and errors | Byte comparison LS/FS only with current CDR |
| External peer replay | Checker captures actual DUT TX bytes → peer transmits a new packet with those observed bytes | TX checker and DUT RX scoreboard; bounded completion at both ends | LS/FS only; two different packets, not simultaneous internal self-loopback |
| DUT self-loopback | Would need own TX pins to be received while `tx_valid=1` | Not enabled; `top_tb` intentionally squelches the local CDR during TX | Do not claim this path was exercised |

`top_tb` owns clock, reset and both virtual interfaces. The test publishes
`env_cfg`; `usb_phy_env` creates the SIE agent, external peer agent,
scoreboard and coverage component. The peer agent creates `usb_tx_wire_checker`
and routes its decoded TX bytes through `txd_rcvd_ap`. It routes intended RX
bytes from the BFM driver's first packet symbol through `rxd_sent_ap`.
`usb_phy_env.connect_phase` connects these ports, both monitors and the driver's
expected RX packet port to the scoreboard FIFOs.

## UVM class ownership and debug path

| Class/source | Created by | Input → output | First useful debug observation |
| :-- | :-- | :-- | :-- |
| `usb_phy_base_test` | UVM `run_test` | `env_cfg` from `top_tb` → `usb_phy_env` in build phase | Configuration and objection messages |
| `phy_agent` / `phy_driver` | `usb_phy_env` build phase | `phy_transaction` from sequencer → SIE data/valid/tags | `sie_valid && sie_ready`, then `tx_valid` |
| `phy_monitor` | `phy_agent` build phase | Accepted SIE bytes and RX outputs → scoreboard FIFOs | Accepted byte and RxValid event logs |
| `usb_slave_model` | `usb_phy_env` build phase | Peer packet/response sequences → BFM driver; checker and expected RX bytes → analysis ports | Peer symbol logs, TX wire MATCH/MISMATCH |
| `usb_bfm_monitor` | Peer agent build phase | Resolved bus levels and ownership → scoreboard `bus_fifo` | `device_oe`, `phy_tx_valid`, contention |
| `usb_phy_scb` | `usb_phy_env` build phase | Multiple monitor/peer FIFOs → byte/tag/error comparisons | First USB_TX_COMPARE / USB_RX_COMPARE mismatch |
| `usb_phy_coverage` | `usb_phy_env` build phase | Observed SIE/RX interface → TX/RX/status covergroups | Final coverage report and unreachable bins |
| `usb_phy_top_assertions` | `top_tb` static instantiation | Top-level interfaces → eight SVA failures | First failing clock and interface waveform |

The test starts a sequence on its agent's sequencer during `run_phase`. The
driver uses `get_next_item/item_done`; monitors and the TX pin checker publish
transactions through analysis ports; scoreboard tasks consume their FIFOs in
parallel. Tests keep an objection until bounded completion counters arrive.

## Interface connections

| Testbench/source | DUT port | Meaning and clock |
| :-- | :-- | :-- |
| `phy_if.sie_data/valid/sop/eop`, `sof_packet` | Identically named inputs | SIE byte handshake on 480 MHz `clk`; accept only with `sie_ready` |
| `phy_if.sie_ready` | `sie_ready` output | TX backpressure; SIE data and tags remain stable when stalled |
| `phy_if.dp/dm/tx_valid` | TX outputs | DUT owns shared line only during `tx_valid` |
| `bus_if.bus_dp/bus_dm` | `analog_d_plus/minus` | Resolved line: external peer or DUT TX plus weak passive idle bias |
| `phy_if.analog_serial` | `analog_serial` input | Separate LS/FS CDR serial-level model; J=1, K=0 assumption |
| `analog_enable_req && !tx_valid` | `analog_enable` input | Testbench local-TX receiver squelch |
| `phy_if.DataOut/RxValid/RxActive/RxError`, markers and statuses | RX outputs | Sample on `clk`; expected packet queue and interface assertions |
| `phy_if.usb_speed` | `usb_speed` input | Static during packet; reserved encoding mapped to FS in top RTL |
| `bus_if.bit_tick` | `dut.dut_tx.bit_tick` | Testbench observation of TX internal bit enable only |

## Requirement to implementation to check

| Feature | RTL source | Directed/UVM check | Status |
| :-- | :-- | :-- | :-- |
| LS/FS/HS TX FIFO, PISO, SYNC, NRZI, stuffing, EOP | `phy_tx_top.sv`, its children | `usb_tx_wire_checker`, `usb_phy_full_path_test`, `usb_phy_random_path_test` | Pending simulation |
| SIE ready/valid and stall stability | `tx_holding_reg.sv` | TX checker and `a_sie_stall_stable` | Pending simulation |
| HS SOF extended EOP | `eop.sv` | TX checker; full-path and random HS tests | Pending simulation |
| LS/FS RX, CDR, SYNC, NRZI, unstuff, SIPO, EOP | `top.sv`, `phy_rx_top.sv` and children | `usb_phy_slave_rx_test`, `usb_phy_full_path_test`, `usb_phy_random_path_test` | Pending simulation |
| LS/FS TX pins through external peer and back into DUT RX | TX/RX top plus AFE mapping | `usb_phy_peer_replay_test` consumes actually decoded TX bytes | Pending simulation |
| HS peer symbol generation, turnaround and negative patterns | TX/RX top and BFM | `usb_phy_hs_peer_test`; digital pin and contention checks | Pending; no HS RX result |
| LS/FS reset detector and reset during packet | `bus_reset.sv`, TX/RX reset RTL | `usb_phy_reset_test`, `usb_phy_full_path_test` | Pending simulation |
| Error flags, alignment, drain and recovery | `rx_ctrl.sv`, `sync_eop_detector.sv` | `usb_phy_fault_test`, `usb_phy_alignment_test`, status scoreboard | Pending simulation |
| Interface safety and bus ownership | `phy_top.sv` integration | `usb_phy_top_assertions.sv`; scoreboard and peer driver | Pending simulation |
| HS RX decoding | CDR explicitly disables HS and no bypass in `phy_top.sv` | No valid end-to-end test possible | Blocked by RTL/interface |
| HS chirp/negotiation, attach/disconnect, suspend/resume, electrical compliance | No observable implementation in supplied top | None; require architecture/interface decision | Out of implemented scope |

The receive architecture's suggested focus also names truncated/overlong
SYNC, HS dribble and run limits, LS keep-alive, SE0 followed by K, exact
five-clock datapath latency and exhaustively mixed abort priorities. The
existing directed tests cover only selected cases; those remaining corners
are **open verification items**, not implicitly closed by the aggregate
functional covergroup. The RX architecture explicitly delegates packet-length
babble checking to the SIE. The RTL header's broader RxError description does
not establish a babble checker in this top-level PHY.

## Test execution and verification gates

From `sim/`, run `make compile` first; use `make run TEST=<name>
USB_SPEED=<0|1|2>` for targeted tests and `make regression` for the matrix.
`usb_phy_peer_replay_test` runs only at LS/FS; `usb_phy_hs_peer_test` only at
HS. The assertion module is instantiated in `top_tb` and runs with every test.
The random test uses `-seed` from the existing Makefile. No UVM assertions,
covergroup bin or scoreboard comparison may be marked passed without reviewing
the actual tool results. Coverage from `usb_phy_coverage` is observational, not
proof that a property or data comparison passed.

Before sign-off, check at least: compile/elaboration, all applicable tests at
each speed, zero unexpected UVM_ERROR/FATAL and assertion failures, no
unmatched expected scoreboard items, decoded TX packet/byte counts, RX EOP
counts, reachable coverage, and all exclusions above. A locally available
Xcelium installation is needed; none is present in this workspace.
