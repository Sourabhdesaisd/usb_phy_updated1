# PHY test-plan port-control blockers

These requirements remain part of the overall USB 2.0 verification plan. `phy_top` in this package exposes `usb_speed`, digital D+/D- inputs/outputs, TX enable, reset and the SIE byte/status interface. The proposed signal descriptions below describe missing observability/control, not finalized port names. The existing UVM tests for PHY-22 through PHY-25 intentionally raise `UVM_FATAL` with `BLOCKED` rather than passing.

| Plan ID | Feature | What is missing at this DUT boundary | Integration target needed |
|---|---|---|---|
| PHY-22 | HS reset and chirp negotiation | Port role, attach/reset state, chirp K and hub K/J control/detection, FS/HS termination selection, negotiation result and fallback state. A bare `usb_speed` input does not show how speed was negotiated. | Device/host port controller plus AFE control/status and PHY. Verify role-specific reset/chirp timing at the relevant port boundary. |
| PHY-23 | Suspend, resume and remote wakeup | Suspend state/control, resume drive/detection, remote-wakeup enable/request, power-state transitions and role-dependent handling. | Port/power controller, PHY and AFE, with host/hub or device role and applicable wakeup control. |
| PHY-24 | Port connection and detection | Pull-up and termination controls, attach/detach qualification, HS squelch/disconnect comparator status, cable/port role and ownership/arbitration signals. | Integrated port/AFE digital control and comparator-status interface; analog electrical limits need separate verification. |
| PHY-25 | USB electrical test modes and hub signaling | Test-mode entry/exit and mode select, hub force-enable/repeater controls, host frame scheduler and protocol/SIE NAK control where applicable. | Role-specific port, hub repeater and SIE integration; PHY-level receive SYNC tolerance remains testable independently. |

Naming or creating a placeholder in the testbench cannot verify an absent DUT output or control. Once an integration interface and role are provided, connect it to the UVM environment and implement the applicable USB specification checks.
