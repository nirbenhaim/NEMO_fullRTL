# Questa wave window 'inf_start' (cycles 98828..98869)
#   vsim -view tb/timing_doc/out/scenario.wlf -do tb/timing_doc/out/wave_inf_start.do
onerror {resume}
delete wave *
add wave -noupdate scenario:/nemo_timing_scenario_tb/clk
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/host_data
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/ctrl_valid
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/u_ann_controller/pixel_cnt
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/buf_read_write
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/ctrl_inf_start
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/u_ann_controller/state
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/u_ann_controller/inf_pre
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/u_ann_controller/step_cnt
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/u_ann_controller/inf_cyc
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/buf_bit_sel
add wave -noupdate -radix hexadecimal scenario:/nemo_timing_scenario_tb/sel_WL
add wave -noupdate -radix hexadecimal scenario:/nemo_timing_scenario_tb/sel_BL
add wave -noupdate -radix hexadecimal scenario:/nemo_timing_scenario_tb/sel_COL_MUX
add wave -noupdate scenario:/nemo_timing_scenario_tb/pulses
add wave -noupdate scenario:/nemo_timing_scenario_tb/analog_data_clk
add wave -noupdate scenario:/nemo_timing_scenario_tb/start
add wave -noupdate scenario:/nemo_timing_scenario_tb/tree_result_valid
add wave -noupdate scenario:/nemo_timing_scenario_tb/dsa_clear
add wave -noupdate scenario:/nemo_timing_scenario_tb/act_start
add wave -noupdate scenario:/nemo_timing_scenario_tb/act_valid
configure wave -signalnamewidth 1
wave zoom range 988275ns 988695ns
update
