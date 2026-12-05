`timescale 1ns / 1ps
module tb_address_probe;
    reg CLK = 0;
    reg [2:0] SEL = 0, R = 0, G = 0, B = 0;
    wire [5:0] R1,G1,B1,R2,G2,B2,R3,G3,B3;
    led dut (.CLK(CLK),.SEL(SEL),.R(R),.G(G),.B(B),
             .R1(R1),.G1(G1),.B1(B1),.R2(R2),.G2(G2),.B2(B2),
             .R3(R3),.G3(G3),.B3(B3));
    integer repeats = 1;
    integer expected_address;
    reg [7:0] packet;
    reg [5:0] expected;
    task tick;
        #20 CLK = 1;
        #20 CLK = 0;
    endtask
    initial begin
        if (!$value$plusargs("repeats=%d", repeats)) repeats = 1;
        for (integer n=0;n<8;n++) tick();
        for (integer address=0;address<8;address++) begin
            R=0; G=0; B=0; SEL=0;
            for (integer n=0;n<8;n++) tick();
            packet=(address << 5) | 15;
            for (integer bit_index=7;bit_index>=0;bit_index--) begin
                SEL={3{packet[bit_index]}};
                for (integer n=0;n<repeats;n++) tick();
            end
            SEL=0; R=7; G=7; B=7;
            #5;
            if (repeats==1) expected_address=address;
            else if (repeats==2) expected_address=(address & 1)*6;
            else if (repeats==3) expected_address=(address & 1)*4;
            else expected_address=0;
            expected=expected_address<6 ? (6'b1<<expected_address) : 6'b111111;
            $display("samples_per_bit=%0d sent=%0d decoded_output=%06b expected_address=%0d",
                     repeats,address,R1,expected_address);
            if ({R1,G1,B1,R2,G2,B2,R3,G3,B3} !== {9{expected}})
                $fatal(1,"route mismatch");
        end
        $display("PASS address probe");
        $finish;
    end
endmodule
