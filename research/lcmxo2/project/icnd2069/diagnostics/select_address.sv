`timescale 1ns / 1ps
`default_nettype none

// Same receiver as rtl/select_address.sv, with state connected to probe pins.
module select_address (
    input wire clk,
    input wire serial,
    output logic [2:0] address = '0,
    output logic [6:0] history = '0,
    output logic [2:0] filled = '0,
    output logic commit_toggle = '0
);
    always_ff @(posedge clk) begin
        history <= {history[5:0], serial};
        if (filled != 3'd7)
            filled <= filled + 1'b1;
        if (filled == 3'd7 && history[3:0] == 4'b0111 && serial) begin
            address <= history[6:4];
            commit_toggle <= !commit_toggle;
        end
    end
endmodule

`default_nettype wire
