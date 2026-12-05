`timescale 1ns / 1ps
`default_nettype none

module led (
    input logic CLK, // PIN 14
    input logic INPUT, // PIN 13
    output logic [3:0] OUTPUT // OUTPUT[0..3]: PIN 17 19 21 25
);
    logic main_clock;

`ifdef SYNTHESIS
    // Routable globals in the MachXO2-2000 database; automatic DCC0
    // placement fails dedicated routing for this design.
    (* BEL = "X13/Y8/DCC2" *)
    DCCA main_clock_buffer (.CLKI(CLK), .CE(1'b1), .CLKO(main_clock));
`else
    assign main_clock = CLK;
`endif
    logic encoded_neg = '0;
    logic encoded_pos = '0;
    logic encoded;
    // Dual-edge hold: each edge publishes the CURRENT INPUT value.
    // Only one encoded register changes per edge, so no clock-driven
    // output mux is required. This uses fabric FFs, not native DDR.
    // posedge: (INPUT ^ encoded_neg) ^ encoded_neg == INPUT
    // negedge: encoded_pos ^ (INPUT ^ encoded_pos) == INPUT
    always_ff @(posedge main_clock)
        encoded_pos <= INPUT ^ encoded_neg;

    always_ff @(negedge main_clock)
        encoded_neg <= INPUT ^ encoded_pos;

    assign encoded = encoded_pos ^ encoded_neg;
    assign OUTPUT = {4{encoded}};
endmodule

`default_nettype wire
