//------------------------------------------------------------------------------
// Controller RTL File List for Verification
//------------------------------------------------------------------------------
// This file lists all RTL source files needed for Controller verification
//------------------------------------------------------------------------------

// Common files
rtl/common/macros.svh
rtl/common/ann_arch_pkg.sv

// Parallel Interface (dependency)
rtl/Parallel_Interface/parallel_interface_pkg.sv
rtl/Parallel_Interface/parallel_interface.sv

// Input Buffer (dependency)
rtl/Input_Buffer/input_buffer_pkg.sv
rtl/Input_Buffer/input_buffer.sv

// Controller RTL
rtl/Controller/controller_pkg.sv
rtl/Controller/analog_clk_gate.sv
rtl/Controller/controller.sv

