# Current status

The RTL directory has been replaced with the SystemVerilog sources from the supplied PHY_WITH_ALL archive. The interface, top and file list include the new device-control ports and modules. HS initialization now requests attach, reset and hub-chirp negotiation before packet traffic.

Four compact control tests were added. Their checks and remaining gaps are in docs/CONTROL_COVERAGE.md and docs/USB_PHY_Compact_Control_Testplan.xlsx. Existing tests are retained, including the supplied RX scoreboard and missing-EOP wait. Main random speed-change paths now reset and renegotiate the new static capability; reset-in-flight and unusual negative tests still need Xcelium audit.

Cadence Xcelium is unavailable in the authoring environment. This update has not been compiled or simulated. Earlier testplan pass labels do not establish results for the replaced RTL.
