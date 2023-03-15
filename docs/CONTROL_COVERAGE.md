# Device control updates

The RTL directory is replaced with the SystemVerilog RTL from PHY_WITH_ALL.zip.
The new device-control ports and controller sources are connected in the existing environment.
USB_SPEED now sets the static device capability; HS tests perform reset and hub-chirp setup before packet traffic.

The following compact classes are in tests/usb_control_tests.sv:

* usb_phy_attach_chirp_integration_test: attach, LS/FS reset, nominal HS negotiation, no-response, incomplete, wrong-first and short hub-chirp sequences, FS fallback and detach. It does not sweep every chirp filter/order/timing boundary.
* usb_phy_suspend_resume_wakeup_test: LS/FS/HS idle, host resume and remote wakeup pulse with nominal timing, including one measured idle-to-K minimum check. A timer-phase boundary sweep and clock-stop behavior are not yet checked.
* usb_phy_hs_test_modes_test: Test_J, Test_K, Test_SE0_NAK PHY receive and decoded Test_Packet payload plus repeated-packet gap. Protocol-layer NAK, mode takeover during an active packet and electrical compliance are not checked.
* usb_phy_control_rx_drain_test: LS/FS first stuffing violation, drain entry, a check of 16 recovered J samples, drain exit and clean receive. All ghost-packet tail variations are not covered.

Commands (run from sim):

    make run TEST=usb_phy_attach_chirp_integration_test USB_SPEED=0 SEED=1
    make run TEST=usb_phy_attach_chirp_integration_test USB_SPEED=1 SEED=1
    make run TEST=usb_phy_attach_chirp_integration_test USB_SPEED=2 SEED=1
    make run TEST=usb_phy_suspend_resume_wakeup_test USB_SPEED=0 SEED=1
    make run TEST=usb_phy_suspend_resume_wakeup_test USB_SPEED=1 SEED=1
    make run TEST=usb_phy_suspend_resume_wakeup_test USB_SPEED=2 SEED=1
    make run TEST=usb_phy_hs_test_modes_test USB_SPEED=2 SEED=1
    make run TEST=usb_phy_control_rx_drain_test USB_SPEED=0 SEED=1
    make run TEST=usb_phy_control_rx_drain_test USB_SPEED=1 SEED=1

The main random-speed paths now invoke configure_speed, which resets and reconnects the device and negotiates HS when the selected capability changes. This adds real-time chirp overhead and does not test speed switching without reset. Reset-in-flight and unusual negative scenarios still need an Xcelium audit; no retained test is assumed passing for the new controller.

The peer drives the digital analog-receiver outputs; it is not a complete electrical bidirectional bus model. The tests represent chirp and resume line feedback explicitly where needed. Port voltage, squelch timing, impedance, eye, power current, full USB host scheduling, protocol CRC/PID and IN-to-NAK require analog/protocol/system integration.

Status: Xcelium is unavailable in the authoring environment. Compilation and simulation have not been run. No test is marked passing. The earlier plan statuses do not establish results for this RTL.
