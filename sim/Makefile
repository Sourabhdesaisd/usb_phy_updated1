
#===========================================================
# USB 2.0 PHY UVM Testbench - Xcelium Makefile
#===========================================================

# Simulator
XRUN        ?= xrun
TOP         ?= top_tb
FILELIST    ?= filelist.f

# UVM test selection
TEST        ?= usb_phy_full_path_test

# USB speed:
# 0 = Low Speed
# 1 = Full Speed
# 2 = High Speed
USB_SPEED   ?= 1

# Simulation control
SEED        ?= 1
FAULT       ?= 1
RESET_CASE  ?= 0
UVM_VERBOSITY ?= UVM_MEDIUM

# New standalone constrained-random TX / loopback controls.
RANDOM_USB_SPEED ?= 3
TX_RANDOM_PACKETS ?= 100
LOOPBACK_RANDOM_PACKETS ?= 25
RANDOM_RUNS ?= 10
EXTRA_ARGS ?=

# Output directories
LOG_DIR     ?= logs
WORK_DIR    ?= xcelium_work

# Log file
LOG_FILE    = $(LOG_DIR)/$(TEST)_speed$(USB_SPEED)_fault$(FAULT)_reset$(RESET_CASE)_seed$(SEED).log

# Xcelium options
XRUN_FLAGS  = -64bit -uvm -sv -access +rwc

# Runtime arguments
RUN_ARGS    = +UVM_TESTNAME=$(TEST) \
              +USB_SPEED=$(USB_SPEED) \
              +USB_FAULT=$(FAULT) \
              +RESET_CASE=$(RESET_CASE) \
              +UVM_VERBOSITY=$(UVM_VERBOSITY) \
              -seed $(SEED) \
              $(EXTRA_ARGS)

.PHONY: all run compile ls fs hs regression random_tx random_loopback random_regression clean help

# Default target
all: run

#-----------------------------------------------------------
# Run selected test at selected speed
# Example:
# make run TEST=usb_phy_base_test USB_SPEED=1 SEED=10
#-----------------------------------------------------------
run:
	@mkdir -p $(LOG_DIR)
	@echo "=================================================="
	@echo " USB 2.0 PHY UVM Simulation"
	@echo " Test       : $(TEST)"
	@echo " USB Speed  : $(USB_SPEED)"
	@echo " Seed       : $(SEED)"
	@echo " Log        : $(LOG_FILE)"
	@echo "=================================================="
	$(XRUN) $(XRUN_FLAGS) -f $(FILELIST) -top $(TOP) \
		$(RUN_ARGS) -l $(LOG_FILE)

#-----------------------------------------------------------
# Speed-specific targets
#-----------------------------------------------------------
ls:
	$(MAKE) run USB_SPEED=0

fs:
	$(MAKE) run USB_SPEED=1

hs:
	$(MAKE) run USB_SPEED=2

#-----------------------------------------------------------
# Basic regression: run the selected test at all speeds
# Each speed gets a separate log file.
#-----------------------------------------------------------
regression:
	$(MAKE) run TEST=usb_phy_reset_test USB_SPEED=0 RESET_CASE=0 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_reset_test USB_SPEED=1 RESET_CASE=0 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_reset_test USB_SPEED=2 RESET_CASE=0 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_full_path_test USB_SPEED=0 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_full_path_test USB_SPEED=1 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_full_path_test USB_SPEED=2 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_tx_corner_test USB_SPEED=0 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_tx_corner_test USB_SPEED=1 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_tx_corner_test USB_SPEED=2 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_rx_directed_test USB_SPEED=0 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_rx_directed_test USB_SPEED=1 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_rx_error_corner_test USB_SPEED=0 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_rx_error_corner_test USB_SPEED=1 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_hs_peer_test USB_SPEED=2 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_peer_replay_test USB_SPEED=0 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_peer_replay_test USB_SPEED=1 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_random_path_test USB_SPEED=0 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_random_path_test USB_SPEED=1 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_random_path_test USB_SPEED=2 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_back_to_back_test USB_SPEED=0 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_back_to_back_test USB_SPEED=1 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_back_to_back_test USB_SPEED=2 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_speed_switch_test USB_SPEED=1 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_cdr_test USB_SPEED=0 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_cdr_test USB_SPEED=1 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_alignment_test USB_SPEED=0 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_alignment_test USB_SPEED=1 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_underrun_test USB_SPEED=0 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_underrun_test USB_SPEED=1 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_underrun_test USB_SPEED=2 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_reset_test USB_SPEED=0 RESET_CASE=1 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_reset_test USB_SPEED=1 RESET_CASE=1 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_reset_test USB_SPEED=2 RESET_CASE=1 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_reset_test USB_SPEED=0 RESET_CASE=2 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_reset_test USB_SPEED=1 RESET_CASE=2 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_slave_turnaround_test USB_SPEED=0 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_slave_turnaround_test USB_SPEED=1 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_fault_test USB_SPEED=0 SEED=$(SEED) FAULT=1
	$(MAKE) run TEST=usb_phy_fault_test USB_SPEED=1 SEED=$(SEED) FAULT=1
	$(MAKE) run TEST=usb_phy_fault_test USB_SPEED=0 SEED=$(SEED) FAULT=2
	$(MAKE) run TEST=usb_phy_fault_test USB_SPEED=1 SEED=$(SEED) FAULT=2
	$(MAKE) run TEST=usb_phy_fault_test USB_SPEED=0 SEED=$(SEED) FAULT=3
	$(MAKE) run TEST=usb_phy_fault_test USB_SPEED=1 SEED=$(SEED) FAULT=3
	$(MAKE) run TEST=usb_phy_fault_test USB_SPEED=0 SEED=$(SEED) FAULT=4
	$(MAKE) run TEST=usb_phy_fault_test USB_SPEED=1 SEED=$(SEED) FAULT=4
	$(MAKE) run TEST=usb_phy_elastic_buffer_test USB_SPEED=0 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_elastic_buffer_test USB_SPEED=1 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_elastic_overflow_test USB_SPEED=0 SEED=$(SEED)
	$(MAKE) run TEST=usb_phy_elastic_overflow_test USB_SPEED=1 SEED=$(SEED)

#-----------------------------------------------------------
# New standalone constrained-random TX test.
# The UVM test randomizes speed independently for every packet and
# changes speed only after the previous packet/bus activity is idle.
# USB_SPEED=3 sets a randomized initial speed in top_tb.
#-----------------------------------------------------------
random_tx:
	$(MAKE) run TEST=usb_phy_tx_random_test \
		USB_SPEED=$(RANDOM_USB_SPEED) SEED=$(SEED) \
		EXTRA_ARGS="+TX_RANDOM_PACKETS=$(TX_RANDOM_PACKETS)"

#-----------------------------------------------------------
# New standalone constrained-random external-peer loopback.
# DUT TX is decoded at the pins; the peer replays those actual bytes to RX.
#-----------------------------------------------------------
random_loopback:
	$(MAKE) run TEST=usb_phy_loopback_random_test \
		USB_SPEED=$(RANDOM_USB_SPEED) SEED=$(SEED) \
		EXTRA_ARGS="+LOOPBACK_RANDOM_PACKETS=$(LOOPBACK_RANDOM_PACKETS)"

#-----------------------------------------------------------
# Run only the two new random tests. Generate and save independent seeds.
# Within each simulation, every packet independently randomizes its speed
# (LS/FS/HS), payload and packet timing. Adjacent packets use different speeds.
#-----------------------------------------------------------
random_regression:
	@mkdir -p $(LOG_DIR)
	@set +e; \
	seed_file="$(LOG_DIR)/tx_loopback_random_seeds_$$(date +%Y%m%d_%H%M%S).txt"; \
	: > "$$seed_file"; \
	status=0; \
	run_idx=1; \
	while [ $$run_idx -le $(RANDOM_RUNS) ]; do \
	  tx_seed=$$(od -An -N4 -tu4 /dev/urandom | tr -d ' '); \
	  tx_seed=$$((tx_seed & 2147483647)); \
	  lb_seed=$$(od -An -N4 -tu4 /dev/urandom | tr -d ' '); \
	  lb_seed=$$((lb_seed & 2147483647)); \
	  echo "RUN=$$run_idx TX_SEED=$$tx_seed LOOPBACK_SEED=$$lb_seed USB_SPEED=RANDOM" | tee -a "$$seed_file"; \
	  $(MAKE) --no-print-directory random_tx SEED=$$tx_seed || status=1; \
	  $(MAKE) --no-print-directory random_loopback SEED=$$lb_seed || status=1; \
	  run_idx=$$((run_idx + 1)); \
	done; \
	echo "Random seed schedule: $$seed_file"; \
	exit $$status

#-----------------------------------------------------------
# Optional compile-only target
# - Use this only with the Xcelium elaboration flow.
#-----------------------------------------------------------
compile:
	@mkdir -p $(LOG_DIR)
	$(XRUN) $(XRUN_FLAGS) -f $(FILELIST) -top $(TOP) \
		-elaborate -l $(LOG_DIR)/elaborate.log

#-----------------------------------------------------------
# Clean generated simulation files
#-----------------------------------------------------------
clean:
	rm -rf xcelium.d INCA_libs $(WORK_DIR) *.history
	rm -rf $(LOG_DIR)
	rm -f *.key *.log *.diag

#-----------------------------------------------------------
# Help
#-----------------------------------------------------------
help:
	@echo "USB 2.0 PHY UVM Makefile targets:"
	@echo "  make run                 Run default test at FS"
	@echo "  make ls                  Run at Low Speed"
	@echo "  make fs                  Run at Full Speed"
	@echo "  make hs                  Run at High Speed"
	@echo "  make regression          Run existing directed regression"
	@echo "  make random_tx           Run new constrained-random TX test (random speed by default)"
	@echo "  make random_loopback     Run new constrained-random TX-to-peer-to-RX loopback test"
	@echo "  make random_regression   Run only the two new random tests for RANDOM_RUNS iterations"
	@echo "  make compile             Elaborate the design"
	@echo "  make clean               Remove generated files"
	@echo ""
	@echo "Variables:"
	@echo "  TEST=usb_phy_base_test"
	@echo "  USB_SPEED=0|1|2|3 (3 selects random LS/FS/HS once in top_tb)"
	@echo "  SEED=1"
	@echo "  UVM_VERBOSITY=UVM_MEDIUM"
	@echo "  RANDOM_USB_SPEED=3 (3=random LS/FS/HS, selected once by top_tb)"
	@echo "  TX_RANDOM_PACKETS=100"
	@echo "  LOOPBACK_RANDOM_PACKETS=25"
	@echo "  RANDOM_RUNS=10"

