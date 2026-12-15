# Questa wave window 'entry' (cycles 328..372)
#   vsim -view tb/timing_doc/out/scenario.wlf -do tb/timing_doc/out/wave_entry.do
onerror {resume}
delete wave *
add wave -noupdate scenario:/nemo_timing_scenario_tb/clk
add wave -noupdate scenario:/nemo_timing_scenario_tb/csn
add wave -noupdate scenario:/nemo_timing_scenario_tb/sclk
add wave -noupdate scenario:/nemo_timing_scenario_tb/mosi
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/frame_done_clk
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/host_valid
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/host_cmd
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/host_data
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/pi_valid_out
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/ctrl_valid
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/u_ann_controller/state
add wave -noupdate scenario:/nemo_timing_scenario_tb/dut/ctrl_busy
configure wave -signalnamewidth 1
wave zoom range 3275ns 3725ns
update
