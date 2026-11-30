// PRBS-31 stream generator / checker, bit-identical to v/rifl_prbs_bist.sv, the pattern generator of
// the rifl_bringup test harness.
//   x^31 + x^28 + 1, 256 bits per beat, bits[0] is the earliest position,
//   seed loaded from a 32-bit value (low 31 bits, never all-zero),
//   full beats (tkeep all ones), TLAST every PKT_BEATS beats.
`timescale 1ps/1fs

package prbs_pkg;
  localparam int W = 256;
  localparam int SW = 31;

  // advance the state 256 steps, return {next_state, 256 emitted bits}
  function automatic logic [SW+W-1:0] prbs_step(input logic [SW-1:0] s_in);
    logic [SW-1:0] s;
    logic [W-1:0]  bits;
    logic fb;
    begin
      s = s_in;
      for (int k = 0; k < W; k++) begin
        bits[k] = s[SW-1];
        fb      = s[SW-1] ^ s[SW-4];
        s       = {s[SW-2:0], fb};
      end
      prbs_step = {s, bits};
    end
  endfunction

  function automatic logic [SW-1:0] prbs_seed(input logic [31:0] seed_i);
    logic [SW-1:0] s;
    begin
      s = seed_i[SW-1:0];
      prbs_seed = (s == '0) ? SW'(1) : s;
    end
  endfunction
endpackage

// ---------------------------------------------------------------------------
// Source: continuous PRBS-31, full beats.  Density is set by PKT_BEATS back to
// back followed by GAP idle clocks (GAP = 0 gives a dense, never-idle stream).
// ---------------------------------------------------------------------------
module prbs_src #(parameter int W = 256)
  (input  logic clk
  ,input  logic rst                 // active high, synchronous
  ,input  logic en                  // level: run
  ,input  logic [31:0] seed
  ,input  logic [31:0] pkt_beats    // beats per packet (TLAST on the last)
  ,input  logic [31:0] gap          // idle clocks between packets
  ,output logic [W-1:0] tdata
  ,output logic [W/8-1:0] tkeep
  ,output logic tlast
  ,output logic tvalid
  ,input  logic tready
  ,output logic [63:0] beats_accepted
  );
  import prbs_pkg::*;
  logic [30:0]  state;
  logic [31:0]  beat_in_pkt;
  logic [31:0]  gap_cnt;
  logic         primed;

  assign tkeep = '1;

  always_ff @(posedge clk) begin
    if (rst) begin
      state          <= prbs_seed(seed);
      beat_in_pkt    <= '0;
      gap_cnt        <= '0;
      tvalid         <= 1'b0;
      tdata          <= '0;
      tlast          <= 1'b0;
      primed         <= 1'b0;
      beats_accepted <= '0;
    end
    else if (!en) begin
      tvalid <= 1'b0;
      primed <= 1'b0;
      state  <= prbs_seed(seed);
      beat_in_pkt <= '0;
      gap_cnt <= '0;
      beats_accepted <= '0;
    end
    else begin
      if (!primed) begin
        {state, tdata} <= prbs_step(state);
        tlast  <= (pkt_beats == 32'd1);
        tvalid <= 1'b1;
        primed <= 1'b1;
        beat_in_pkt <= 32'd1;
      end
      else if (tvalid && tready) begin
        beats_accepted <= beats_accepted + 1;
        if (tlast && gap != 0) begin
          tvalid      <= 1'b0;
          gap_cnt     <= gap;
          beat_in_pkt <= '0;
        end
        else begin
          {state, tdata} <= prbs_step(state);
          tlast <= ((beat_in_pkt + 1) == pkt_beats);
          beat_in_pkt <= ((beat_in_pkt + 1) == pkt_beats) ? '0 : beat_in_pkt + 1;
          tvalid <= 1'b1;
        end
      end
      else if (!tvalid) begin
        if (gap_cnt != 0) gap_cnt <= gap_cnt - 1;
        else begin
          {state, tdata} <= prbs_step(state);
          tlast <= (pkt_beats == 32'd1);
          beat_in_pkt <= 32'd1;
          tvalid <= 1'b1;
        end
      end
    end
  end
endmodule

// ---------------------------------------------------------------------------
// Sink: regenerate the same PRBS beat-by-beat and compare every accepted beat.
// Position-exact (NOT self-synchronising): a slipped or spliced beat shows up
// as a mismatch, which is what we want to classify.  Optional ready stalls.
// ---------------------------------------------------------------------------
module prbs_sink #(parameter int W = 256)
  (input  logic clk
  ,input  logic rst
  ,input  logic en
  ,input  logic [31:0] seed
  ,input  logic [31:0] stall_period  // 0 = never stall
  ,input  logic [31:0] stall_len
  // when set, ignore stall_len and take the stall length in turn from the
  // sequence 1,2,3,5,6,7 user clocks (none of them a multiple of four)
  ,input  logic        stall_cycle
  ,input  logic [W-1:0] tdata
  ,input  logic [W/8-1:0] tkeep
  ,input  logic tlast
  ,input  logic tvalid
  ,output logic tready
  ,output logic [63:0] beats_received
  ,output logic [63:0] beats_wrong
  ,output logic [W-1:0] exp_data
  ,output logic         beat_stb      // registered: a beat was accepted last clock
  ,output logic         beat_wrong    // qualified by beat_stb
  // combinational view, valid in the SAME clock cycle as the handshake -- use
  // these for logging so the record is not skewed by a non-blocking update
  ,output logic         acc_now       // tvalid & tready this cycle
  ,output logic [W-1:0] exp_now       // the PRBS word this cycle's beat should be
  ,output logic [63:0]  idx_now       // its 0-based position in the stream
  );
  import prbs_pkg::*;
  logic [30:0] state;
  logic [31:0] since;
  logic [31:0] stalling;
  logic [2:0]  stall_ix;
  logic [31:0] stall_tab [6];
  initial begin
    stall_tab[0]=1; stall_tab[1]=2; stall_tab[2]=3;
    stall_tab[3]=5; stall_tab[4]=6; stall_tab[5]=7;
  end

  always_comb tready = en & (stalling == 0);
  always_comb acc_now = tvalid & tready;
  always_comb idx_now = beats_received;
  always_comb begin
    logic [30:0] ns_c;
    {ns_c, exp_now} = prbs_step(state);
  end

  always_ff @(posedge clk) begin
    if (rst || !en) begin
      state          <= prbs_seed(seed);
      exp_data       <= '0;
      beats_received <= '0;
      beats_wrong    <= '0;
      since          <= '0;
      stalling       <= '0;
      stall_ix       <= '0;
      beat_stb       <= 1'b0;
      beat_wrong     <= 1'b0;
    end
    else begin
      beat_stb   <= 1'b0;
      beat_wrong <= 1'b0;
      // stall scheduler
      if (stalling != 0) stalling <= stalling - 1;
      else if (stall_period != 0) begin
        if (since + 1 >= stall_period) begin
          since    <= '0;
          stalling <= stall_cycle ? stall_tab[stall_ix] : stall_len;
          if (stall_cycle) stall_ix <= (stall_ix == 3'd5) ? 3'd0 : stall_ix + 3'd1;
        end
        else since <= since + 1;
      end
      if (tvalid && tready) begin
        logic [30:0] ns;
        logic [W-1:0] ex;
        {ns, ex} = prbs_step(state);
        state          <= ns;
        exp_data       <= ex;
        beats_received <= beats_received + 1;
        beat_stb       <= 1'b1;
        if (tdata !== ex) begin
          beats_wrong <= beats_wrong + 1;
          beat_wrong  <= 1'b1;
        end
      end
    end
  end
endmodule
