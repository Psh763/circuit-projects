#!/bin/sh
# Runs the regression suites with Icarus Verilog. Usage: sh scripts/run_iverilog.sh
# The three closed-loop suites take a few minutes each.
cd "$(dirname "$0")/.." || exit 1
mkdir -p sim
CORE="rtl/mrr_tcu_ctrl.v rtl/mrr_metric_engine.v rtl/mrr_tcu_phase2_top.v rtl/mrr_dither_probe.v rtl/mrr_tcu_phase3_top.v rtl/mrr_tcu_phase4_top.v"
run() {  # name, top module, testbench files
  name=$1; top=$2; shift 2
  iverilog -g2005 -s "$top" -o "sim/$name.vvp" $CORE "$@" || { echo "$name: compile failed"; exit 1; }
  vvp "sim/$name.vvp" > "sim/$name.log" || { echo "$name: run failed"; exit 1; }
  echo "$name:$(grep ' RESULT: ' "sim/$name.log")"
}
run controller      tb_mrr_tcu_ctrl      tb/tb_mrr_tcu_ctrl.v
run metric_engine   tb_mrr_metric_engine tb/tb_mrr_metric_engine.v
run observer        tb_mrr_dither_probe  tb/tb_mrr_dither_probe.v
run restart_ns16    tb_b4_epoch          tb/tb_b4_epoch.v
run restart_ns4096  tb_b4_epoch_ns4096   tb/tb_b4_epoch.v tb/tb_b4_cfg_ns4096.v
run restart_ns16384 tb_b4_epoch_ns16384  tb/tb_b4_epoch.v tb/tb_b4_cfg_ns16384.v
run closed_loop     tb_mrr_tcu_phase2    tb/tb_mrr_tcu_phase2.v
run observer_loop   tb_mrr_tcu_phase3    tb/tb_mrr_tcu_phase3.v
run integration     tb_mrr_tcu_phase4    tb/tb_mrr_tcu_phase4.v
