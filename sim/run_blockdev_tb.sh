#!/usr/bin/env bash
#
# Build and run the block-device testbench (sim/tb_blockdev.sv): gb_host and
# gb_blockdev against a model of the MCU's on-demand file commands. Seconds.
#
#   sim/run_blockdev_tb.sh              # little-endian host packing
#   sim/run_blockdev_tb.sh +host_be     # big-endian host packing
#   sim/run_blockdev_tb.sh +no_floppy   # floppy not selected
#   sim/run_blockdev_tb.sh +od_trace    # print every host command
#   sim/run_blockdev_tb.sh +hd=<image>  # show a real image's first sectors
#   sim/run_blockdev_tb.sh +no_cd       # no CD-ROM selected
#   sim/run_blockdev_tb.sh +cd=<x.cue>  # a cue/bin CD (see sim/make_test_cd.py),
#   sim/run_blockdev_tb.sh +cd=<x.bin>  # selected by its .cue or its .bin
set -euo pipefail
cd "$(dirname "$0")/.."

obj=${SIM_OBJ:-sim/obj_dir_blockdev}
verilator --binary --timing -j 0 -O2 \
	-Wno-fatal -Wno-lint -Wno-style -Wno-TIMESCALEMOD -Isim \
	--top-module tb_blockdev --Mdir "$obj" -o Vtb_blockdev \
	rtl/gamebub/gb_eth_arb.sv rtl/gamebub/gb_host.sv rtl/gamebub/gb_cue.sv rtl/gamebub/gb_blockdev.sv \
	sim/tb_blockdev.sv > "$obj.build.log" 2>&1 || { tail -40 "$obj.build.log"; exit 1; }

exec "$obj/Vtb_blockdev" "$@"
