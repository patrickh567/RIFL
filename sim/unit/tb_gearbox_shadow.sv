`timescale 1ns/1ps
// Validates rifl_gearbox_shadow: primary + shadow rx_dwidth_conv in lockstep.
// Phase 1: realistic framed stream (4x64b frames, sof-led, meta on sof word),
//          100k frames -> ZERO mismatch pulses.
// Phase 2: force one bit of the shadow's internal shift register -> mismatch
//          must fire; after release + frame re-lock the copies re-converge and
//          go silent again (the gearbox state is fully flushed every frame).
module tb_gearbox_shadow;
    localparam int DW=64, FW=256, PW=240, CW=2;
    logic clk=0; always #1.28 clk=~clk;
    logic rst=1;
    logic [CW-1:0] clk_cnt=0; always_ff @(posedge clk) clk_cnt<=clk_cnt+1'b1;

    logic [DW-1:0] din='0; logic sof=0, crcg=1, dvld=0;
    logic [PW-1:0] p_tdata; logic [PW/8-1:0] p_tkeep; logic p_tlast,p_tvalid;

    rx_dwidth_conv #(.DWIDTH(DW),.FRAME_WIDTH(FW),.PAYLOAD_WIDTH(PW),.CNT_WIDTH(CW)) u_prim (
        .clk(clk),.rst(rst),.clk_cnt(clk_cnt),.din(din),.data_sof(sof),.crc_good(crcg),.din_valid(dvld),
        .dwidth_conv_out_tdata(p_tdata),.dwidth_conv_out_tkeep(p_tkeep),
        .dwidth_conv_out_tlast(p_tlast),.dwidth_conv_out_tvalid(p_tvalid));

    logic mm;
    rifl_gearbox_shadow #(.DWIDTH(DW),.FRAME_WIDTH(FW),.PAYLOAD_WIDTH(PW),.CNT_WIDTH(CW)) dut (
        .clk(clk),.rst(rst),.clk_cnt(clk_cnt),.din(din),.data_sof(sof),.crc_good(crcg),.din_valid(dvld),
        .prim_tdata(p_tdata),.prim_tkeep(p_tkeep),.prim_tlast(p_tlast),.prim_tvalid(p_tvalid),
        .mismatch_o(mm));

    int mm_cnt=0;
    always_ff @(posedge clk) if (mm) mm_cnt++;

    // driver: continuous frames, word index tracks clk_cnt so sof lands on cnt wrap
    logic [31:0] lfsr = 32'hACE1_BEEF;
    int wordi = 0;
    always_ff @(posedge clk) begin
        if (!rst) begin
            dvld <= 1'b1;
            sof  <= (wordi == 0);
            lfsr <= {lfsr[30:0], lfsr[31]^lfsr[21]^lfsr[1]^lfsr[0]};
            if (wordi == 0)
                din <= {2'b01, 2'b01, {28{1'b0}}, lfsr};   // vcode + meta=01 (valid,ABV)
            else
                din <= {lfsr, lfsr ^ 32'h5A5A_5A5A};
            wordi <= (wordi == 3) ? 0 : wordi + 1;
        end
    end

    initial begin
        repeat (12) @(posedge clk);
        rst = 0;
        repeat (400000) @(posedge clk);   // 100k frames
        if (mm_cnt != 0) begin $display("FAIL: %0d mismatches during clean lockstep", mm_cnt); $finish; end
        $display("PHASE1: 100k frames clean lockstep, 0 mismatches -- PASS");
        // corrupt one shadow state bit
        force dut.u_shadow.genblk1.int_reg = {192{1'b1}};
        repeat (20) @(posedge clk);
        release dut.u_shadow.genblk1.int_reg;
        repeat (40) @(posedge clk);
        if (mm_cnt == 0) begin $display("FAIL: forced shadow corruption produced no mismatch"); $finish; end
        $display("PHASE2: forced corruption detected (%0d pulses) -- PASS", mm_cnt);
        // re-convergence: state flushes within a frame; count must go quiet
        begin
            int settled;
            settled = mm_cnt;
            repeat (100000) @(posedge clk);
            if (mm_cnt != settled) begin
                $display("FAIL: %0d mismatches after re-lock (no re-convergence)", mm_cnt-settled); $finish;
            end
        end
        $display("PHASE3: copies re-converged, silent for 25k frames -- PASS");
        $display("=== DONE: ALL PASS");
        $finish;
    end
    initial begin #4000000; $display("WATCHDOG"); $finish; end
endmodule
