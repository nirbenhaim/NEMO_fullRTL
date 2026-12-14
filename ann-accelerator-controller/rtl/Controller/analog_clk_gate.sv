`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// analog_clk_gate
//
// Glitch-free clock gate for the analog clock (analog_data_clk).
//
//   gclk = ~clk & en_lat
//
// The output is the INVERTED core clock, so its rising edge sits at the
// falling edge of clk: half a cycle after the controller launches the mode
// and selectors (posedge clk), i.e. in the middle of the stable data.
//
// en_lat is a latch that is transparent while clk = 1 (gclk is 0 then, so a
// changing or glitching 'en' cannot reach the output) and holds while
// clk = 0 (gclk = 1 only during that half).  Every gclk pulse is therefore a
// full half period; the first one starts at the falling edge of the first
// cycle with en = 1, and the last one ends at the rising edge after it.
//
// For synthesis, replace the body with the library's integrated clock-gating
// cell (latch + AND, negative-edge / inverted-output type) and declare
// analog_data_clk as a generated clock of clk (inverted, gated).
// -----------------------------------------------------------------------------
module analog_clk_gate (
    input  logic clk,
    input  logic rst_n,     // async, active low: output held low
    input  logic en,        // from the controller, changes after posedge clk
    output logic gclk
);
    logic en_lat;

    always_latch begin
        if (!rst_n)
            en_lat = 1'b0;
        else if (clk)
            en_lat = en;
    end

    assign gclk = ~clk & en_lat;
endmodule
