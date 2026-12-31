# Questa wave window 'inf_end' (cycles 98950..98967)
#   vsim -view tb/timing_doc/out/scenario.wlf -do tb/timing_doc/out/wave_inf_end.do
onerror {resume}
delete wave *
add wave -noupdate scenario:/nemo_timing_scenario_tb/clk
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/u_ann_controller/state
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/u_ann_controller/col_cnt
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/u_ann_controller/step_cnt
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/u_ann_controller/inf_cyc
add wave -noupdate -radix hexadecimal scenario:/nemo_timing_scenario_tb/sel_WL
add wave -noupdate -radix hexadecimal scenario:/nemo_timing_scenario_tb/sel_BL
add wave -noupdate -radix hexadecimal scenario:/nemo_timing_scenario_tb/sel_COL_MUX
add wave -noupdate scenario:/nemo_timing_scenario_tb/pulses
add wave -noupdate scenario:/nemo_timing_scenario_tb/analog_data_clk
add wave -noupdate scenario:/nemo_timing_scenario_tb/start
add wave -noupdate scenario:/nemo_timing_scenario_tb/tree_result_valid
add wave -noupdate scenario:/nemo_timing_scenario_tb/act_start
add wave -noupdate scenario:/nemo_timing_scenario_tb/act_valid
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/cols_captured
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/u_ann_controller/compute_done
add wave -noupdate scenario:/nemo_timing_scenario_tb/irq
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/ctrl_busy
configure wave -signalnamewidth 1
wave zoom range 989495ns 989675ns
update
