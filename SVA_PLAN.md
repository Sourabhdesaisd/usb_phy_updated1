# Top-level simulation SVA plan

These eight interface properties run through `env/usb_phy_top_assertions.sv`
instantiated in `top_tb`. They are sampled on the 480 MHz `clk` and disabled
under active-low `rst_n`. All results are **Pending** until Xcelium simulation;
there is no formal proof depth or coverage claim.

| Property | Contract | Failure meaning | Result |
| :-- | :-- | :-- | :-- |
| `a_rx_sop_valid` | An RX SOP marker coincides with `RxValid`. | A first-byte tag was issued with no valid byte. | Pending |
| `a_rx_eop_valid` | An RX EOP marker coincides with `RxValid`. | A last-byte tag was issued with no valid byte. | Pending |
| `a_rx_valid_active` | Every valid RX byte occurs within `RxActive`. | SIE byte arrived outside a packet. | Pending |
| `a_rx_error_active` | `RxError` occurs only while RX is active. | Error status violated RX interface timing. | Pending |
| `a_sie_stall_stable` | While SIE valid is stalled, data, SOP/EOP, SOF and speed remain stable and valid stays high next clock. | Source broke ready/valid backpressure. | Pending |
| `a_no_bus_contention` | DUT TX and the external peer never drive together. | Bus ownership or response timing defect. | Pending |
| `a_local_tx_squelch` | Testbench disables `analog_enable` during local TX. | Testbench AFE model may feed TX into RX. | Pending |
| `a_hs_no_bus_reset` | HS mode never asserts the LS/FS reset detector output. | HS/LS-FS boundary or speed decode defect. | Pending |

The data oracle in `usb_slave_model.sv` checks encoded TX symbols, timing and
decoded bytes. The RX scoreboard checks expected versus actual byte values,
SOP/EOP and error statuses. These SVAs supplement those comparisons; they do
not independently prove packet completeness, USB electrical compliance, or
HS RX functionality absent from the supplied CDR.
