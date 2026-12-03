XRUN ?= xrun
TEST ?= usb_phy_tx_test
USB_SPEED ?= 1
SEED ?= 1
PACKETS ?= 500
XRUN_FLAGS ?=
LOG ?= $(TEST)_speed$(USB_SPEED)_seed$(SEED).log
EB_LOG ?= eb_model.log
.PHONY: run clean eb_unit eb_model eb_sweep cdr_unit
run:
	$(XRUN) -64bit -uvm -sv -timescale 1ps/1fs -f files.f -top top_tb \
	  +UVM_TESTNAME=$(TEST) +USB_SPEED=$(USB_SPEED) +PACKETS=$(PACKETS) \
	  -svseed $(SEED) -access +rwc $(XRUN_FLAGS) -l $(LOG)
	./check_log.sh $(LOG) UVM

eb_unit:
	$(XRUN) -64bit -sv -timescale 1ps/1fs ../rtl/usb_elbuffer.sv ../unit/eb_overflow_tb.sv -top eb_overflow_tb -l eb_unit.log
	./check_log.sh eb_unit.log EB_OVERFLOW_UNIT_PASS

eb_model:
	$(XRUN) -64bit -sv ../rtl/usb_elbuffer.sv ../unit/eb_model_tb.sv -top eb_model_tb $(XRUN_FLAGS) -l $(EB_LOG)
	./check_log.sh $(EB_LOG) EB_MODEL_UNIT_PASS

eb_sweep:
	@set -e; for depth in 8 16 32; do \
	  for prefill in 1 2 4; do \
	    if [ $$prefill -lt $$((depth - 1)) ]; then \
	      $(MAKE) eb_model XRUN_FLAGS="+define+EB_TEST_DEPTH=$$depth +define+EB_TEST_PREFILL=$$prefill" EB_LOG="eb_model_depth$${depth}_prefill$${prefill}.log"; \
	    fi; \
	  done; \
	done

cdr_unit:
	$(XRUN) -64bit -sv ../rtl/pkg.sv ../rtl/bit_enable.sv ../rtl/phase_acc.sv ../rtl/over.sv ../rtl/sync_deglitch.sv ../rtl/ls_fs_top.sv ../rtl/hs.sv ../rtl/top_ls_fs_hs.sv ../unit/cdr_v8_tb.sv -top cdr_v8_tb -l cdr_unit.log
	./check_log.sh cdr_unit.log CDR_V8_UNIT_PASS

clean:
	rm -rf xcelium.d xrun.log xrun.history xrun.key waves.shm
