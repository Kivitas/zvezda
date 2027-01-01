# ZVEZDA FPGA Avionics Box Makefile
# Targets: lint, sim, sim-verilator, formal, synth, pnr, pack, report, all, clean

PYTHON       ?= python3
VERILATOR    ?= verilator
YOSYS        ?= yosys
NEXTPNR      ?= nextpnr-ice40
ICEPACK      ?= icepack
SBY          ?= sby

BUILD_DIR    := build
RTL_DIR      := rtl
TB_DIR       := tb
FORMAL_DIR   := formal
BOARD_DIR    := boards/icebreaker
REPORT_DIR   := reports

RTL_SRCS := \
	$(RTL_DIR)/sync2.v \
	$(RTL_DIR)/uart_rx.v \
	$(RTL_DIR)/uart_tx.v \
	$(RTL_DIR)/crc16.v \
	$(RTL_DIR)/ccsds_framer.v \
	$(RTL_DIR)/ccsds_deframer.v \
	$(RTL_DIR)/timestamp_unit.v \
	$(RTL_DIR)/sync_pulse.v \
	$(RTL_DIR)/echo_timer.v \
	$(RTL_DIR)/plausibility.v \
	$(RTL_DIR)/cusum_detector.v \
	$(RTL_DIR)/tmr_voter.v \
	$(RTL_DIR)/tmr_reg.v \
	$(RTL_DIR)/dup_compare.v \
	$(RTL_DIR)/fault_injector.v \
	$(RTL_DIR)/supervisor.v \
	$(RTL_DIR)/logic_probe.v \
	$(RTL_DIR)/i2c_master.v \
	$(RTL_DIR)/zvezda_avionics.v

RTL_HDRS     := $(RTL_DIR)/zv_codes.vh $(RTL_DIR)/zv_sup_cfg.vh
TOP_SRC      := $(BOARD_DIR)/top.v
PCF          := $(BOARD_DIR)/icebreaker.pcf

YOSYS_JSON   := $(BUILD_DIR)/zvezda.json
YOSYS_LOG    := $(BUILD_DIR)/yosys.log
NEXTPNR_ASC  := $(BUILD_DIR)/zvezda.asc
NEXTPNR_JSON := $(BUILD_DIR)/nextpnr_report.json
NEXTPNR_LOG  := $(BUILD_DIR)/nextpnr.log
BITSTREAM    := $(BUILD_DIR)/zvezda.bin

UTIL_JSON    ?= $(REPORT_DIR)/utilization.json
UTIL_MD      ?= $(REPORT_DIR)/utilization.md
CI_UTIL_JSON ?= $(REPORT_DIR)/ci_utilization.json
CI_UTIL_MD   ?= $(REPORT_DIR)/ci_utilization.md

VERILATOR_DIR := $(BUILD_DIR)/verilator_obj
VERILATOR_BIN := $(VERILATOR_DIR)/Vzvezda_avionics
REPLAY_TC_BIN := $(BUILD_DIR)/replay_tcs.bin
VERILATOR_TM  := $(BUILD_DIR)/verilator_tm.bin

FORMAL_SPECS := crc16 ccsds_framer plausibility tmr_voter supervisor avionics_safety

.PHONY: all lint sim sim-verilator formal synth pnr pnr-exploratory pnr-report-exploratory pack report report-only clean

all: lint sim sim-verilator formal synth pnr pack report

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

lint:
	$(VERILATOR) --lint-only -Wall -I$(RTL_DIR) -y $(RTL_DIR) \
		--top-module zvezda_avionics $(RTL_DIR)/zvezda_avionics.v
	$(VERILATOR) --lint-only -Wall -I$(RTL_DIR) -y $(RTL_DIR) \
		--top-module fusion_vote $(RTL_DIR)/fusion_vote.v

sim:
	SIM=icarus $(PYTHON) -m pytest -v $(TB_DIR)

sim-verilator: $(BUILD_DIR)
	PYTHONPATH=.:../core:$(TB_DIR) $(PYTHON) $(TB_DIR)/test_avionics_replay.py --emit-tc $(REPLAY_TC_BIN)
	$(VERILATOR) --cc --exe --build -j 0 -Wno-fatal -Wno-WIDTHTRUNC \
		-I$(RTL_DIR) -y $(RTL_DIR) \
		-GCLK_HZ=12000000 -GBAUD=3000000 \
		-GFAULT_INJECT_EN=1 -GREPLAY_EN=1 -GTHERM_PERSIST_TICKS=2 -GPWR_PERSIST_TICKS=2 \
		-GHB_TIMEOUT_TICKS=20 -GAUTO_SELF_TEST=1 -GHB_REQUIRE_FROM_BOOT=1 \
		-GSCRUB_EN=1 -GCUSUM_K=32 -GCUSUM_H=305 -GPROBE_DEPTH=16 \
		-CFLAGS "-O2 -DSIM_CLK_HZ=12000000 -DSIM_BAUD=3000000" \
		--top-module zvezda_avionics \
		--Mdir $(VERILATOR_DIR) \
		$(CURDIR)/$(RTL_DIR)/zvezda_avionics.v $(CURDIR)/$(TB_DIR)/verilator_replay_tb.cpp
	./$(VERILATOR_BIN) $(REPLAY_TC_BIN) $(VERILATOR_TM)
	PYTHONPATH=.:../core:$(TB_DIR) $(PYTHON) $(TB_DIR)/test_avionics_replay.py --compare $(VERILATOR_TM)

formal: | $(BUILD_DIR)
	@mkdir -p $(BUILD_DIR)/sby
	@set -e; for spec in $(FORMAL_SPECS); do \
		echo "=== sby $$spec ==="; \
		(cd $(FORMAL_DIR) && $(SBY) -f --prefix $(CURDIR)/$(BUILD_DIR)/sby/$$spec $$spec.sby); \
	done

# -nocarry avoids rigid vertical SB_CARRY column placement congestion in nextpnr-ice40
# when iCE40UP5K logic-cell utilization approaches capacity (ADR-0005 tracking).
$(YOSYS_JSON): $(RTL_SRCS) $(RTL_HDRS) $(TOP_SRC) | $(BUILD_DIR)
	$(YOSYS) -l $(YOSYS_LOG) -p "\
		read_verilog -I$(RTL_DIR) $(RTL_SRCS) $(TOP_SRC); \
		synth_ice40 -device u -abc9 -nocarry -dffe_min_ce_use 10 -top top -json $(YOSYS_JSON); \
		stat"

synth: $(YOSYS_JSON)

# Default `pnr` enforces the 12 MHz timing gate and fails loudly on timing miss.
# Use `make pnr-exploratory` or `ALLOW_TIMING_FAIL=1` only to collect ADR-0005
# utilization/Fmax tracking reports honestly for over-utilized iCE40UP5K builds.
ALLOW_TIMING_FAIL ?= 0
NEXTPNR_FLAGS     := --up5k --package sg48 --freq 12 --seed 2
ifeq ($(ALLOW_TIMING_FAIL),1)
NEXTPNR_FLAGS     += --timing-allow-fail
endif

pnr: $(YOSYS_JSON) $(PCF)
	$(NEXTPNR) $(NEXTPNR_FLAGS) \
		--json $(YOSYS_JSON) \
		--pcf $(PCF) \
		--asc $(NEXTPNR_ASC) \
		--report $(NEXTPNR_JSON) \
		-l $(NEXTPNR_LOG)

pnr-exploratory: $(YOSYS_JSON)
	$(MAKE) pnr ALLOW_TIMING_FAIL=1

pnr-report-exploratory: $(YOSYS_JSON)
	$(MAKE) pnr ALLOW_TIMING_FAIL=1
	$(MAKE) report-only UTIL_JSON=$(CI_UTIL_JSON) UTIL_MD=$(CI_UTIL_MD)

pack: pnr
	$(ICEPACK) $(NEXTPNR_ASC) $(BITSTREAM)

report-only:
	mkdir -p $(REPORT_DIR)
	$(PYTHON) tools/utilization_report.py \
		--json $(YOSYS_JSON) \
		--report $(NEXTPNR_JSON) \
		--log $(NEXTPNR_LOG) \
		--out-json $(UTIL_JSON) \
		--out-md $(UTIL_MD)

report: pnr
	$(MAKE) report-only

clean:
	rm -rf $(BUILD_DIR) $(TB_DIR)/build
	rm -f $(CI_UTIL_JSON) $(CI_UTIL_MD)
	@for spec in $(FORMAL_SPECS); do rm -rf $(FORMAL_DIR)/$$spec; done
