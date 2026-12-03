# Status

The user reported the previous no-Python version ran `usb_phy_tx_encoding_test` at FS with no errors. This scoreboard information update has not been compiled or run. Its new UVM messages print expected and actual byte values for comparisons in check_phase; `+SCB_BYTES=0` suppresses byte-level messages only. Existing pass/fail comparisons remain enabled.

This is still a working draft, not a complete implementation. PHY-22 to PHY-25 are excluded from the requested scope. The 29 remaining entries have classes but missing scenarios, as recorded in docs/testplan_traceability.csv and docs/TEST_COMMANDS.md. No test-plan closure or simulation of the changed source is claimed. No Python scripts are included.
