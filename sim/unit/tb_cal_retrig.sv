`timescale 1ns/1ps
// Validates rifl_cal_retrig with shrunken timers:
//  A: en=0 -> start never asserts (inert)
//  B: healthy epoch -> exactly one pulse after DELAY, then quiet (link good)
//  C: stuck epoch (never good) -> exactly MAX_ATTEMPTS pulses, then gives up
//  D: calibration never completes -> arm-timeout path still pulses
module tb_cal_retrig;
    logic clk=0; always #5 clk=~clk;   // 100MHz
    logic rst=1, en=0, cal_done=0, good=0, start;
    int pulses=0; logic start_d=0;
    rifl_cal_retrig #(.DELAY_LOG2(6),.CHECK_LOG2(7),.ARM_TO_LOG2(9),.MAX_ATTEMPTS(3),.PULSE_LEN(8)) dut
        (.clk(clk),.rst(rst),.en(en),.cal_done_i(cal_done),.link_good_i(good),.start_o(start));
    always_ff @(posedge clk) begin start_d<=start; if(start & ~start_d) pulses++; end
    task epoch(input logic e); begin rst=1; en=e; cal_done=0; good=0; pulses=0; repeat(5)@(posedge clk); rst=0; end endtask
    initial begin
        // A: disabled
        epoch(0); repeat(3000)@(posedge clk);
        if (pulses!=0) begin $display("FAIL A: %0d pulses while disabled",pulses); $finish; end
        $display("A: disabled -> inert PASS");
        // B: healthy
        epoch(1); repeat(20)@(posedge clk); cal_done=1;  // first cal completes
        repeat(200)@(posedge clk);                       // DELAY(64)+PULSE window passes
        if (pulses!=1) begin $display("FAIL B1: expected 1 pulse, got %0d",pulses); $finish; end
        good=1; repeat(400)@(posedge clk);               // health check sees good -> stop
        if (pulses!=1) begin $display("FAIL B2: extra pulses after good (%0d)",pulses); $finish; end
        $display("B: healthy -> exactly one guaranteed pulse PASS");
        // C: stuck
        epoch(1); repeat(20)@(posedge clk); cal_done=1;
        repeat(3000)@(posedge clk);                      // never good: retries then cap
        if (pulses!=3) begin $display("FAIL C: expected 3 pulses (cap), got %0d",pulses); $finish; end
        $display("C: stuck -> retries to cap then stops PASS");
        // D: cal never completes
        epoch(1); repeat(3000)@(posedge clk);
        if (pulses<1) begin $display("FAIL D: arm-timeout never pulsed"); $finish; end
        $display("D: cal-wedged -> arm timeout pulses PASS");
        $display("=== DONE: ALL PASS");
        $finish;
    end
    initial begin #2000000; $display("WATCHDOG"); $finish; end
endmodule
