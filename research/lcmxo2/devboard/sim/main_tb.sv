`timescale 1ns / 1ps
`default_nettype none

module main_tb;
    logic clk = 0;
    logic data_in = 0;
    wire [3:0] data_out;
    logic held = 0;
    logic [15:0] sequence_bits = 16'hace1;
    integer checks = 0;

    led dut (.CLK(clk), .INPUT(data_in), .OUTPUT(data_out));

    task automatic check_output;
        if (data_out !== {4{held}})
            $fatal(1, "t=%0t clk=%b input=%b expected=%b actual=%b",
                   $time, clk, data_in, {4{held}}, data_out);
        checks++;
    endtask

    initial begin
        #1;
        check_output();
        // Check both sample polarities, repeated data, and changes between
        // edges. Input changes must not reach the output until the next edge.
        repeat (2048) begin
            data_in = ~held;
            #5;
            check_output();
            data_in = sequence_bits[0];
            sequence_bits = {sequence_bits[14:0],
                             sequence_bits[15] ^ sequence_bits[13] ^
                             sequence_bits[12] ^ sequence_bits[10]};
            #5;
            check_output();
            held = data_in;
            clk = ~clk;
            #1;
            check_output();
            #19;
            check_output();
        end
        $display("PASS: %0d checks, 1024 rising and 1024 falling samples", checks);
        $finish;
    end
endmodule

`default_nettype wire
