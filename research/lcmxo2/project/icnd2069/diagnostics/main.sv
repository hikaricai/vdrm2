`timescale 1ns / 1ps
`default_nettype none

module led (
    input wire CLK,
    input wire [2:0] SEL, R, G, B,
    output wire [5:0] R1, G1, B1,
    output wire [5:0] R2, G2, B2,
    output wire [5:0] R3, G3, B3
);
    wire [5:0] routed [0:2][0:2];
    wire main_clock;
    logic clock_toggle = '0;
`ifdef SYNTHESIS
    DCCA main_clock_buffer (.CLKI(CLK), .CE(1'b1), .CLKO(main_clock));
`else
    assign main_clock = CLK;
`endif
    always_ff @(posedge main_clock)
        clock_toggle <= !clock_toggle;
    assign {B1, G1, R1} = {routed[0][2], routed[0][1], routed[0][0]};
    assign {B2, G2, R2} = {routed[1][2], routed[1][1], routed[1][0]};
    assign {B3, G3, R3} = {routed[2][2], routed[2][1], routed[2][0]};

    for (genvar bank = 0; bank < 3; bank++) begin : banks
        wire [2:0] address, filled;
        wire [6:0] history;
        wire commit_toggle;
        wire [2:0] rgb = {B[bank], G[bank], R[bank]};
        select_address selector (
            .clk(main_clock), .serial(SEL[bank]), .address(address),
            .history(history), .filled(filled), .commit_toggle(commit_toggle)
        );
        for (genvar channel = 0; channel < 3; channel++) begin : channels
            // Suffix 7 keeps the user's successful fixed-address baseline.
            assign routed[bank][channel][3] = rgb[channel];
            assign routed[bank][channel][0] = history[channel];
            assign routed[bank][channel][1] = history[channel + 3];
            assign routed[bank][channel][4] = address[channel];
        end
        assign routed[bank][0][2] = history[6];
        assign routed[bank][1][2] = filled[0];
        assign routed[bank][2][2] = filled[1];
        assign routed[bank][0][5] = clock_toggle;
        assign routed[bank][1][5] = filled[2];
        assign routed[bank][2][5] = commit_toggle;
    end
endmodule

`default_nettype wire
