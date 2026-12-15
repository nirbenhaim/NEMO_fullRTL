# Questa wave window 'read' (cycles 1153..1166)
#   vsim -view tb/timing_doc/out/scenario.wlf -do tb/timing_doc/out/wave_read.do
onerror {resume}
delete wave *
add wave -noupdate scenario:/nemo_timing_scenario_tb/clk
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/host_cmd
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/host_data
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/ctrl_valid
add wave -noupdate scenario:/nemo_timing_scenario_tb/op_done
add wave -noupdate scenario:/nemo_timing_scenario_tb/weight_read_data
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/u_ann_controller/state
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/u_ann_controller/rd_go
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/ctrl_read_done
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/ctrl_read_data
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/ctrl_read_match
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/ctrl_busy
add wave -noupdate -radix hexadecimal scenario:/nemo_timing_scenario_tb/sel_WL
add wave -noupdate -radix hexadecimal scenario:/nemo_timing_scenario_tb/sel_BL
add wave -noupdate scenario:/nemo_timing_scenario_tb/pulses
add wave -noupdate scenario:/nemo_timing_scenario_tb/analog_data_clk
configure wave -signalnamewidth 1
wave zoom range 11525ns 11665ns
update
