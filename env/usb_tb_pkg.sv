`timescale 1ps/1fs



package usb_tb_pkg;

  import uvm_pkg::*;
  import usb_phy_pkg::*;

  `include "uvm_macros.svh"

  // Transaction types and independent protocol/reference utilities.
  `include "usb_item.sv"
  `include "usb_model.sv"
  `include "usb_wire_decoder.sv"

  // Agents must be declared before the environment that instantiates them.
  `include "sie_agent.sv"
  `include "usb_agent.sv"
`include "usb_power_agent.sv"
  // Analysis consumers and coverage are declared before usb_env.
`include "usb_power_scoreboard.sv"
 
  `include "usb_scoreboard.sv"
  `include "usb_coverage.sv"
  `include "usb_env.sv"

  // Base test and common packet/sequence helpers must precede derived tests.
  `include "usb_tests.sv"
  `include "usb_random_packet_sequences.sv"
  `include "usb_power_sequences.sv"
  `include "usb_power_tests.sv"
  `include "usb_testmode_test.sv"

  // Fault base classes are defined in usb_fault_tests.sv. Keep this before
  // matrix/recovery files that derive from usb_fault_base or its test classes.
  `include "usb_fault_tests.sv"

  // This v2 test derives from usb_phy_reset_inflight_test in usb_fault_tests.sv.
  `include "usb_phy_reset_clock_mode_v2_test.sv"

  // Derived test files: preserve dependency order.
  `include "usb_matrix_tests.sv"
  `include "usb_recovery_tests.sv"
  `include "usb_plan_additions.sv"
  `include "usb_extra_matrix_tests.sv"
  `include "usb_extended_recovery_tests.sv"

endpackage : usb_tb_pkg

