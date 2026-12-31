onerror {resume}
quietly WaveActivateNextPane {} 0
add wave -noupdate -expand -group {0 Test} -label {test step} -radix ascii {/full_chip_modes_tb/test_txt}
add wave -noupdate -expand -group {0 Test} -label {clk cycle} -radix unsigned {/full_chip_modes_tb/cyc}
add wave -noupdate -expand -group {0 Test} -label {op_done model} {/full_chip_modes_tb/od_mode}
add wave -noupdate -group {1 Chip pads: host SPI} -label {clk} {/full_chip_modes_tb/clk}
add wave -noupdate -group {1 Chip pads: host SPI} -label {rst_n} {/full_chip_modes_tb/rst_n}
add wave -noupdate -group {1 Chip pads: host SPI} -label {csn} {/full_chip_modes_tb/csn}
add wave -noupdate -group {1 Chip pads: host SPI} -label {sclk} {/full_chip_modes_tb/sclk}
add wave -noupdate -group {1 Chip pads: host SPI} -label {mosi} {/full_chip_modes_tb/mosi}
add wave -noupdate -group {1 Chip pads: host SPI} -label {miso} {/full_chip_modes_tb/miso}
add wave -noupdate -group {1 Chip pads: host SPI} -label {irq} {/full_chip_modes_tb/irq}
add wave -noupdate -group {1 Chip pads: host SPI} -label {piso_out} {/full_chip_modes_tb/piso_out}
add wave -noupdate -expand -group {2 Wrapper: SPI frame to command} -label {frame_done_clk} {/full_chip_modes_tb/dut/u_wrapper/frame_done_clk}
add wave -noupdate -expand -group {2 Wrapper: SPI frame to command} -label {host_valid} {/full_chip_modes_tb/dut/u_wrapper/host_valid}
add wave -noupdate -expand -group {2 Wrapper: SPI frame to command} -label {host_cmd} -radix binary {/full_chip_modes_tb/dut/u_wrapper/host_cmd}
add wave -noupdate -expand -group {2 Wrapper: SPI frame to command} -label {host_data} -radix hexadecimal {/full_chip_modes_tb/dut/u_wrapper/host_data}
add wave -noupdate -expand -group {2 Wrapper: SPI frame to command} -label {host_data[31:24] pulse_num (PROG/ERASE) | pixel (INF) | exp. weight in [27:24] (READ)} -radix unsigned {/full_chip_modes_tb/dut/u_wrapper/host_data[31:24]}
add wave -noupdate -expand -group {2 Wrapper: SPI frame to command} -label {host_data[23:22] PE} -radix unsigned {/full_chip_modes_tb/dut/u_wrapper/host_data[23:22]}
add wave -noupdate -expand -group {2 Wrapper: SPI frame to command} -label {host_data[21:18] SA} -radix unsigned {/full_chip_modes_tb/dut/u_wrapper/host_data[21:18]}
add wave -noupdate -expand -group {2 Wrapper: SPI frame to command} -label {host_data[17:14] ROW} -radix unsigned {/full_chip_modes_tb/dut/u_wrapper/host_data[17:14]}
add wave -noupdate -expand -group {2 Wrapper: SPI frame to command} -label {host_data[13:8] COL} -radix unsigned {/full_chip_modes_tb/dut/u_wrapper/host_data[13:8]}
add wave -noupdate -expand -group {2 Wrapper: SPI frame to command} -label {host_data[7:0] pulse_width (PROG/ERASE) | reserved, 0 (READ/INF)} -radix unsigned {/full_chip_modes_tb/dut/u_wrapper/host_data[7:0]}
add wave -noupdate -expand -group {2 Wrapper: SPI frame to command} -label {host_pulse_num} -radix unsigned {/full_chip_modes_tb/dut/u_wrapper/host_pulse_num}
add wave -noupdate -expand -group {2 Wrapper: SPI frame to command} -label {host_pulse_width} -radix unsigned {/full_chip_modes_tb/dut/u_wrapper/host_pulse_width}
add wave -noupdate -expand -group {2 Wrapper: SPI frame to command} -label {pi_valid_out (word OK)} {/full_chip_modes_tb/dut/u_wrapper/pi_valid_out}
add wave -noupdate -expand -group {2 Wrapper: SPI frame to command} -label {ctrl_valid (to controller)} {/full_chip_modes_tb/dut/u_wrapper/ctrl_valid}
add wave -noupdate -group {3 Wrapper: input buffer} -label {buf_read_write} {/full_chip_modes_tb/dut/u_wrapper/buf_read_write}
add wave -noupdate -group {3 Wrapper: input buffer} -label {buf_reg_add} -radix unsigned {/full_chip_modes_tb/dut/u_wrapper/buf_reg_add}
add wave -noupdate -group {3 Wrapper: input buffer} -label {buf_data_to_buf} -radix unsigned {/full_chip_modes_tb/dut/u_wrapper/buf_data_to_buf}
add wave -noupdate -group {3 Wrapper: input buffer} -label {pixel_cnt} -radix unsigned {/full_chip_modes_tb/dut/u_wrapper/u_ann_controller/pixel_cnt}
add wave -noupdate -expand -group {4 Controller} -label {state} {/full_chip_modes_tb/dut/u_wrapper/u_ann_controller/state}
add wave -noupdate -expand -group {4 Controller} -label {pe_state} {/full_chip_modes_tb/dut/u_wrapper/u_ann_controller/pe_state}
add wave -noupdate -expand -group {4 Controller} -label {accept} {/full_chip_modes_tb/dut/u_wrapper/u_ann_controller/accept}
add wave -noupdate -expand -group {4 Controller} -label {busy} {/full_chip_modes_tb/dut/u_wrapper/ctrl_busy}
add wave -noupdate -expand -group {4 Controller} -label {pulses left} -radix unsigned {/full_chip_modes_tb/dut/u_wrapper/u_ann_controller/pe_left}
add wave -noupdate -expand -group {4 Controller} -label {READ on} {/full_chip_modes_tb/dut/u_wrapper/u_ann_controller/rd_on}
add wave -noupdate -expand -group {4 Controller} -label {read_done} {/full_chip_modes_tb/dut/u_wrapper/ctrl_read_done}
add wave -noupdate -expand -group {4 Controller} -label {read_data} -radix unsigned {/full_chip_modes_tb/dut/u_wrapper/ctrl_read_data}
add wave -noupdate -expand -group {4 Controller} -label {read_match} {/full_chip_modes_tb/dut/u_wrapper/ctrl_read_match}
add wave -noupdate -expand -group {4 Controller} -label {inf_start} {/full_chip_modes_tb/dut/u_wrapper/ctrl_inf_start}
add wave -noupdate -expand -group {4 Controller} -label {column position k} -radix unsigned {/full_chip_modes_tb/dut/u_wrapper/ctrl_col_sel}
add wave -noupdate -expand -group {4 Controller} -label {compute_done} {/full_chip_modes_tb/dut/u_wrapper/u_ann_controller/compute_done}
add wave -noupdate -expand -group {4 Controller} -label {watchdog counter} -radix unsigned {/full_chip_modes_tb/dut/u_wrapper/u_ann_controller/wd_cnt}
add wave -noupdate -expand -group {4 Controller} -label {error (op_timeout)} {/full_chip_modes_tb/dut/u_wrapper/ctrl_error}
add wave -noupdate -expand -group {5 Analog interface (wrapper <-> analog core)} -label {pulses (mode)} {/full_chip_modes_tb/pulses_mode}
add wave -noupdate -expand -group {5 Analog interface (wrapper <-> analog core)} -label {pulses [2:0]} -radix binary {/full_chip_modes_tb/dut/u_wrapper/pulses}
add wave -noupdate -expand -group {5 Analog interface (wrapper <-> analog core)} -label {analog_data_clk} {/full_chip_modes_tb/dut/analog_data_clk}
add wave -noupdate -expand -group {5 Analog interface (wrapper <-> analog core)} -label {sel_WL [255:0]} -radix hexadecimal {/full_chip_modes_tb/dut/u_wrapper/sel_WL}
add wave -noupdate -expand -group {5 Analog interface (wrapper <-> analog core)} -label {sel_WL lowest bit} -radix decimal {/full_chip_modes_tb/sel_wl_bit}
add wave -noupdate -expand -group {5 Analog interface (wrapper <-> analog core)} -label {sel_WL bits on} -radix unsigned {/full_chip_modes_tb/sel_wl_count}
add wave -noupdate -expand -group {5 Analog interface (wrapper <-> analog core)} -label {INF bit-plane on sel_WL} -radix decimal {/full_chip_modes_tb/inf_plane}
add wave -noupdate -expand -group {5 Analog interface (wrapper <-> analog core)} -label {sel_BL [255:0]} -radix hexadecimal {/full_chip_modes_tb/dut/u_wrapper/sel_BL}
add wave -noupdate -expand -group {5 Analog interface (wrapper <-> analog core)} -label {sel_BL lowest bit} -radix decimal {/full_chip_modes_tb/sel_bl_bit}
add wave -noupdate -expand -group {5 Analog interface (wrapper <-> analog core)} -label {sel_BL bits on} -radix unsigned {/full_chip_modes_tb/sel_bl_count}
add wave -noupdate -expand -group {5 Analog interface (wrapper <-> analog core)} -label {sel_COL_MUX} -radix hexadecimal {/full_chip_modes_tb/dut/u_wrapper/sel_COL_MUX}
add wave -noupdate -expand -group {5 Analog interface (wrapper <-> analog core)} -label {INF column position} -radix decimal {/full_chip_modes_tb/inf_col_pos}
add wave -noupdate -expand -group {5 Analog interface (wrapper <-> analog core)} -label {op_done (from analog)} {/full_chip_modes_tb/op_done}
add wave -noupdate -expand -group {5 Analog interface (wrapper <-> analog core)} -label {weight_read_data (from analog)} -radix unsigned {/full_chip_modes_tb/dut/u_wrapper/weight_read_data}
add wave -noupdate -expand -group {6 Analog model: cells and ADCs} -label {weight of the addressed cell} -radix unsigned {/full_chip_modes_tb/cell_weight}
add wave -noupdate -expand -group {6 Analog model: cells and ADCs} -label {selected cell index} -radix decimal {/full_chip_modes_tb/dut/u_array/sel_idx}
add wave -noupdate -expand -group {6 Analog model: cells and ADCs} -label {ADC 0 of SA 0..15 in PE 1 (tree 4 inputs)} -radix unsigned {/full_chip_modes_tb/adc_probe}
add wave -noupdate -expand -group {6 Analog model: cells and ADCs} -label {ADC codes clipped} -radix unsigned {/full_chip_modes_tb/dut/u_array/adc_clip_cnt}
add wave -noupdate -expand -group {7 Digital RTL: tree, DSA, activation} -label {start} {/full_chip_modes_tb/dut/u_wrapper/start}
add wave -noupdate -expand -group {7 Digital RTL: tree, DSA, activation} -label {dsa_clear} {/full_chip_modes_tb/dut/u_wrapper/dsa_clear}
add wave -noupdate -expand -group {7 Digital RTL: tree, DSA, activation} -label {act_start} {/full_chip_modes_tb/dut/u_wrapper/act_start}
add wave -noupdate -expand -group {7 Digital RTL: tree, DSA, activation} -label {tree out_valid [15:0]} -radix binary {/full_chip_modes_tb/dut/tree_result_valid}
add wave -noupdate -expand -group {7 Digital RTL: tree, DSA, activation} -label {tree 4 sum} -radix unsigned {/full_chip_modes_tb/tree_sum[4]}
add wave -noupdate -expand -group {7 Digital RTL: tree, DSA, activation} -label {tree 4 acc_out (DSA)} -radix unsigned {/full_chip_modes_tb/tree_acc[4]}
add wave -noupdate -expand -group {7 Digital RTL: tree, DSA, activation} -label {act_valid [15:0]} -radix binary {/full_chip_modes_tb/dut/act_valid}
add wave -noupdate -expand -group {7 Digital RTL: tree, DSA, activation} -label {tree 4 act_out} -radix unsigned {/full_chip_modes_tb/tree_act[4]}
add wave -noupdate -expand -group {7 Digital RTL: tree, DSA, activation} -label {tree sum, all 16} -radix unsigned {/full_chip_modes_tb/tree_sum}
add wave -noupdate -expand -group {7 Digital RTL: tree, DSA, activation} -label {acc_out, all 16} -radix unsigned {/full_chip_modes_tb/tree_acc}
add wave -noupdate -expand -group {7 Digital RTL: tree, DSA, activation} -label {act_out, all 16} -radix unsigned {/full_chip_modes_tb/tree_act}
add wave -noupdate -expand -group {8 Wrapper: output buffer, MISO, PISO} -label {columns stored} -radix unsigned {/full_chip_modes_tb/dut/u_wrapper/cols_captured}
add wave -noupdate -expand -group {8 Wrapper: output buffer, MISO, PISO} -label {result_valid} {/full_chip_modes_tb/dut/u_wrapper/result_valid}
add wave -noupdate -expand -group {8 Wrapper: output buffer, MISO, PISO} -label {output 71} -radix unsigned {/full_chip_modes_tb/out_buf[71]}
add wave -noupdate -expand -group {8 Wrapper: output buffer, MISO, PISO} -label {output buffer, 256 bytes} -radix unsigned {/full_chip_modes_tb/out_buf}
add wave -noupdate -expand -group {8 Wrapper: output buffer, MISO, PISO} -label {irq_flag} {/full_chip_modes_tb/dut/u_wrapper/irq_flag}
add wave -noupdate -expand -group {8 Wrapper: output buffer, MISO, PISO} -label {next MISO frame = READ answer} {/full_chip_modes_tb/dut/u_wrapper/rsp_is_read}
add wave -noupdate -expand -group {8 Wrapper: output buffer, MISO, PISO} -label {next MISO frame = result word} -radix unsigned {/full_chip_modes_tb/dut/u_wrapper/rsp_word}
add wave -noupdate -expand -group {8 Wrapper: output buffer, MISO, PISO} -label {miso_word (35 bits)} -radix hexadecimal {/full_chip_modes_tb/dut/u_wrapper/miso_word}
add wave -noupdate -expand -group {8 Wrapper: output buffer, MISO, PISO} -label {PISO running} {/full_chip_modes_tb/dut/u_wrapper/piso_running}
add wave -noupdate -expand -group {8 Wrapper: output buffer, MISO, PISO} -label {PISO bit counter} -radix unsigned {/full_chip_modes_tb/dut/u_wrapper/piso_cnt}
add wave -noupdate -expand -group {8 Wrapper: output buffer, MISO, PISO} -label {bits seen on piso_out} -radix hexadecimal {/full_chip_modes_tb/piso_cap}
TreeUpdate [SetDefaultTree]
WaveRestoreCursors {{pixel255_frame} {972945 ns} 1} {{last_pixel_accept} {976481 ns} 1} {{readback} {979615 ns} 1} {{piso_start} {979321 ns} 1} {{readback_done} {1226615 ns} 1} {{pixel255_frame} {2199415 ns} 1} {{last_pixel_accept} {2202951 ns} 1} {{readback} {2206085 ns} 1} {{piso_start} {2205791 ns} 1} {{readback_done} {2453085 ns} 1} {{pixel255_frame} {3425885 ns} 1} {{last_pixel_accept} {3429421 ns} 1} {{readback} {3432555 ns} 1} {{piso_start} {3432261 ns} 1} {{readback_done} {3679555 ns} 1}
configure wave -namecolwidth 460 -valuecolwidth 160 -justifyvalue left -signalnamewidth 0
configure wave -snapdistance 10 -datasetprefix 0 -rowmargin 4 -childrowmargin 2 -timelineunits ns
WaveRestoreZoom {976381 ns} {979581 ns}
update
