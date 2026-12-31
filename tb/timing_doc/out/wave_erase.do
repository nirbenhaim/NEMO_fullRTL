# Questa wave window 'erase' (cycles 759..778)
#   vsim -view tb/timing_doc/out/scenario.wlf -do tb/timing_doc/out/wave_erase.do
onerror {resume}
delete wave *
add wave -noupdate scenario:/nemo_timing_scenario_tb/clk
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/host_cmd
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/host_data
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/ctrl_valid
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/host_pulse_num
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/host_pulse_width
add wave -noupdate scenario:/nemo_timing_scenario_tb/op_done
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/u_ann_controller/state
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/u_ann_controller/pe_state
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/u_ann_controller/pe_left
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/ctrl_busy
add wave -noupdate -radix hexadecimal scenario:/nemo_timing_scenario_tb/sel_WL
add wave -noupdate -radix hexadecimal scenario:/nemo_timing_scenario_tb/sel_BL
add wave -noupdate scenario:/nemo_timing_scenario_tb/pulses
add wave -noupdate scenario:/nemo_timing_scenario_tb/analog_data_clk
configure wave -signalnamewidth 1
wave zoom range 7585ns 7785ns
update
