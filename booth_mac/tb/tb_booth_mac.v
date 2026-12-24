// ============================================================================
// Testbench for booth_mac_seq
//   Provided : clock, reset, DUT, run_op task, compare and PASS/FAIL count
//   Written  : golden model, 9T completion-timing checks, directed /
//              saturation / hold / busy-input / reset / E10 / random tests
//   "*" and "+" are allowed in this file only (it is not hardware).
//
//   Counting
//     PASS / FAIL : one per Result comparison (check task)
//     protocol    : out_valid / held-Result / reset checks; every protocol
//                   error is also added to FAIL
// ============================================================================
`timescale 1ns/1ps
module tb_booth_mac;

    reg                clk = 1'b0;
    reg                rst_n;
    reg                in_valid;
    reg         [1:0]  op;
    reg  signed [15:0] A, B;
    wire               out_valid;
    wire signed [39:0] Result;

    reg  signed [39:0] ref_result;     // expected Result (golden model)
    integer            n_pass, n_fail, k;

    // golden-model work variables
    reg  signed [31:0] product_ref;    // signed 16 x 16 product
    reg  signed [40:0] wide_ref;       // 41-bit result before saturation
    localparam signed [40:0] MAX40 = 41'sd549755813887;   //  2^39 - 1
    localparam signed [40:0] MIN40 = -41'sd549755813888;  // -2^39

    // statistics
    integer n_prot_ok, n_prot_err;     // protocol checks
    integer n_sat_pos, n_sat_neg;      // operations that clamped
    integer n_op [0:3];                // operations per op code
    integer seed, j2, t, i;
    reg [1:0]          op_rand;
    reg signed [15:0]  a_rand, b_rand;
    reg signed [39:0]  held2;

    // ------------------------------------------------------------------
    // DUT
    // ------------------------------------------------------------------
    booth_mac_seq dut (
        .clk(clk), .rst_n(rst_n), .in_valid(in_valid), .op(op),
        .A(A), .B(B), .out_valid(out_valid), .Result(Result)
    );

    // clock: 10 ns period (simulation only; the real period is set in the sdc)
    always #5 clk = ~clk;

    // ------------------------------------------------------------------
    // Golden model: update ref_result for one operation
    //   41-bit signed arithmetic, then saturation to the 40-bit range
    // ------------------------------------------------------------------
    task golden(input [1:0] t_op, input signed [15:0] t_a, input signed [15:0] t_b);
        begin
            product_ref = t_a * t_b;
            case (t_op)
                2'b00: wide_ref = {{9{product_ref[31]}}, product_ref};
                2'b01: wide_ref = {ref_result[39], ref_result}
                                + {{9{product_ref[31]}}, product_ref};
                2'b10: wide_ref = {ref_result[39], ref_result}
                                - {{9{product_ref[31]}}, product_ref};
                default: wide_ref = 41'sd0;
            endcase
            if (wide_ref > MAX40) begin
                ref_result = MAX40[39:0];
                n_sat_pos  = n_sat_pos + 1;
            end else if (wide_ref < MIN40) begin
                ref_result = MIN40[39:0];
                n_sat_neg  = n_sat_neg + 1;
            end else
                ref_result = wide_ref[39:0];
            n_op[t_op] = n_op[t_op] + 1;
        end
    endtask

    // ------------------------------------------------------------------
    // Compare Result with ref_result (X/Z rejected by ===)
    // ------------------------------------------------------------------
    task check(input [1:0] t_op, input signed [15:0] t_a, input signed [15:0] t_b);
        begin
            if (Result === ref_result)
                n_pass = n_pass + 1;
            else begin
                n_fail = n_fail + 1;
                $display("FAIL op=%b A=%0d B=%0d : Result=%0d expected=%0d (t=%0t)",
                         t_op, t_a, t_b, Result, ref_result, $time);
            end
        end
    endtask

    // protocol check helper
    task pcheck(input ok, input [8*48-1:0] what);
        begin
            if (ok) n_prot_ok = n_prot_ok + 1;
            else begin
                n_prot_err = n_prot_err + 1;
                n_fail     = n_fail + 1;
                $display("PROTOCOL FAIL: %0s (t=%0t, out_valid=%b, Result=%0d)",
                         what, $time, out_valid, Result);
            end
        end
    endtask

    // ------------------------------------------------------------------
    // Wait E1..E9 after the request edge E0 and check the 9T contract:
    //   out_valid = 0 and Result held at E1..E8, out_valid = 1 at E9,
    //   Result compared at E9, out_valid back to 0 at E10.
    //   Called right after the falling edge that follows E0.
    // ------------------------------------------------------------------
    task wait_done(input [1:0] t_op, input signed [15:0] t_a, input signed [15:0] t_b,
                   input signed [39:0] held_result, input check_e10);
        integer j;
        begin
            for (j = 1; j <= 9; j = j + 1) begin
                @(posedge clk); #1;
                pcheck(out_valid === (j == 9), "out_valid must be 1 only at E9");
                if (j < 9)
                    pcheck(Result === held_result, "Result must hold during CALC");
            end
            check(t_op, t_a, t_b);
            if (check_e10) begin
                @(posedge clk); #1;
                pcheck(out_valid === 1'b0, "out_valid must clear at E10");
            end
        end
    endtask

    // ------------------------------------------------------------------
    // Run one operation: drive in_valid for one cycle, check 9T completion
    // ------------------------------------------------------------------
    task run_op(input [1:0] t_op, input signed [15:0] t_a, input signed [15:0] t_b);
        reg signed [39:0] held_result;
        begin
            @(negedge clk);
            op = t_op; A = t_a; B = t_b; in_valid = 1'b1;
            @(negedge clk);                 // E0 has passed: request accepted
            in_valid = 1'b0;
            held_result = Result;
            golden(t_op, t_a, t_b);
            wait_done(t_op, t_a, t_b, held_result, 1'b1);
        end
    endtask

    // apply an asynchronous reset in the middle of a cycle and check it
    task do_reset(input [8*24-1:0] where);
        begin
            rst_n = 1'b0;
            #1;
            pcheck(Result === 40'sd0 && out_valid === 1'b0, "reset clears Result/out_valid");
            ref_result = 40'sd0;
            repeat (2) @(negedge clk);
            rst_n = 1'b1;
            // an aborted operation must never produce a later pulse
            for (t = 0; t < 14; t = t + 1) begin
                @(posedge clk); #1;
                pcheck(out_valid === 1'b0 && Result === 40'sd0, "no pulse after reset");
            end
            $display("  reset during %0s : checked", where);
        end
    endtask

    // ------------------------------------------------------------------
    // Test sequence
    // ------------------------------------------------------------------
    initial begin
`ifdef DUMP
        $dumpfile("tb.vcd");              // waveform only with: iverilog -DDUMP ...
        $dumpvars(0, tb_booth_mac);
`endif
        n_pass = 0; n_fail = 0; n_prot_ok = 0; n_prot_err = 0;
        n_sat_pos = 0; n_sat_neg = 0;
        for (i = 0; i < 4; i = i + 1) n_op[i] = 0;
        rst_n = 1'b0; in_valid = 1'b0; op = 2'b00; A = 16'sd0; B = 16'sd0;
        ref_result = 40'sd0;
        repeat (3) @(negedge clk);
        rst_n = 1'b1;

        // ---- 1. lecture example and starter sequence -------------------
        $display("[1] lecture example + starter sequence");
        run_op(2'b00, 16'sd3, 16'sd27);     // MUL  : 81
        run_op(2'b00, 16'sd3, 16'sd4);      // MUL  : 12
        run_op(2'b01, 16'sd5, 16'sd6);      // MAC  : 42
        run_op(2'b10, 16'sd2, 16'sd2);      // MSUB : 38
        run_op(2'b11, 16'sd0, 16'sd0);      // CLR  : 0
        // lecture successive example: 81 -> 91 -> 85 -> 0
        run_op(2'b00, 16'sd3, 16'sd27);
        run_op(2'b01, 16'sd2, 16'sd5);
        run_op(2'b10, 16'sd2, 16'sd3);
        run_op(2'b11, 16'sd0, 16'sd0);
        $display("    after [1]: PASS %0d FAIL %0d", n_pass, n_fail);

        // ---- 2. directed: signed operand limits -------------------------
        $display("[2] directed boundary operands");
        run_op(2'b00, -16'sd32768, -16'sd32768);   //  1073741824
        run_op(2'b00, -16'sd32768,  16'sd32767);   // -1073709056
        run_op(2'b00,  16'sd32767, -16'sd32768);
        run_op(2'b00,  16'sd32767,  16'sd32767);
        run_op(2'b00, -16'sd1, -16'sd1);           //  1
        run_op(2'b00,  16'sd0,  16'sd32767);       //  0
        // all pairs of a boundary set, MUL then MAC then MSUB chains
        begin : boundary_pairs
            reg signed [15:0] bv [0:9];
            integer x, y;
            bv[0] = -16'sd32768; bv[1] = -16'sd32767; bv[2] = -16'sd16384;
            bv[3] = -16'sd2;     bv[4] = -16'sd1;     bv[5] = 16'sd0;
            bv[6] =  16'sd1;     bv[7] =  16'sd2;     bv[8] = 16'sd16383;
            bv[9] =  16'sd32767;
            for (x = 0; x < 10; x = x + 1)
                for (y = 0; y < 10; y = y + 1)
                    run_op(2'b00, bv[x], bv[y]);           // MUL
            for (x = 0; x < 10; x = x + 1)
                for (y = 0; y < 10; y = y + 1)
                    run_op(2'b01, bv[x], bv[y]);           // MAC chain
            for (x = 0; x < 10; x = x + 1)
                for (y = 0; y < 10; y = y + 1)
                    run_op(2'b10, bv[y], bv[x]);           // MSUB chain
        end
        // MUL -> MAC -> MAC -> MSUB -> CLR
        run_op(2'b00, 16'sd1234,  -16'sd567);
        run_op(2'b01, -16'sd32768, 16'sd32767);
        run_op(2'b01, 16'sd32767,  16'sd32767);
        run_op(2'b10, -16'sd300,   16'sd25000);
        run_op(2'b11, 16'sd77,     16'sd88);
        $display("    after [2]: PASS %0d FAIL %0d", n_pass, n_fail);

        // ---- 3. saturation ----------------------------------------------
        $display("[3] saturation (positive, negative, recovery)");
        run_op(2'b11, 16'sd0, 16'sd0);
        repeat (512) run_op(2'b01, 16'sh8000, 16'sh8000);   // 512 x 2^30 -> MAX40
        if (ref_result !== MAX40[39:0]) begin
            n_fail = n_fail + 1; $display("FAIL: positive saturation not reached");
        end
        run_op(2'b01, 16'sd32767, 16'sd32767);              // stays at MAX40
        run_op(2'b10, 16'sd1, 16'sd1);                       // MAX40 - 1
        run_op(2'b01, 16'sd1, 16'sd1);                       // MAX40 again (exact)
        run_op(2'b01, 16'sd1, 16'sd1);                       // MAX40 + 1 -> MAX40
        run_op(2'b01, -16'sd32768, 16'sd32767);              // recovery by a negative product
        run_op(2'b11, 16'sd0, 16'sd0);
        repeat (513) run_op(2'b10, 16'sh8000, 16'sh8000);   // -> MIN40 (exact at 512, clamp at 513)
        if (ref_result !== MIN40[39:0]) begin
            n_fail = n_fail + 1; $display("FAIL: negative saturation not reached");
        end
        run_op(2'b10, 16'sd32767, -16'sd32768);              // more negative: stays MIN40
        run_op(2'b01, 16'sd1, 16'sd1);                       // MIN40 + 1
        run_op(2'b10, 16'sd1, 16'sd1);                       // MIN40 (exact)
        run_op(2'b10, 16'sd1, 16'sd1);                       // MIN40 - 1 -> MIN40
        run_op(2'b01, -16'sd32768, -16'sd32768);             // recovery
        // MUL right after saturation replaces Result
        run_op(2'b00, -16'sd5, 16'sd7);
        // drift test: biased random MAC/MSUB that crosses the limits many times
        seed = 32'h2468ACE1;
        //   |A|, |B| >= 16384 so every product is 2^28 .. 2^30; 7 of 8 requests
        //   are MAC, so Result drifts to MAX40, bounces there, then drifts to MIN40
        for (k = 0; k < 2000; k = k + 1) begin
            a_rand = $random(seed); b_rand = $random(seed);
            a_rand = {2'b10, a_rand[13:0]}; b_rand = {2'b10, b_rand[13:0]}; // product > 0
            run_op(((k % 8) == 7) ? 2'b10 : 2'b01, a_rand, b_rand);
        end
        for (k = 0; k < 4000; k = k + 1) begin
            a_rand = $random(seed); b_rand = $random(seed);
            a_rand = {2'b10, a_rand[13:0]}; b_rand = {2'b01, b_rand[13:0]}; // product < 0
            run_op(((k % 8) == 7) ? 2'b10 : 2'b01, a_rand, b_rand);
        end
        $display("    after [3]: PASS %0d FAIL %0d  (clamped: +%0d / -%0d)",
                 n_pass, n_fail, n_sat_pos, n_sat_neg);

        // ---- 4. Result held while in_valid = 0 --------------------------
        $display("[4] idle hold (inputs toggling, in_valid = 0)");
        run_op(2'b00, 16'sd1234, 16'sd5678);
        held2 = Result;
        for (t = 0; t < 30; t = t + 1) begin
            @(negedge clk);
            op = $random(seed); A = $random(seed); B = $random(seed); in_valid = 1'b0;
            @(posedge clk); #1;
            pcheck(out_valid === 1'b0 && Result === held2, "idle: Result held, no pulse");
        end

        // ---- 5. inputs during CALC / DONE are ignored -------------------
        $display("[5] busy inputs ignored (in_valid kept 1 with new A, B, op)");
        for (k = 0; k < 20; k = k + 1) begin
            op_rand = $random(seed); a_rand = $random(seed); b_rand = $random(seed);
            @(negedge clk);
            op = op_rand; A = a_rand; B = b_rand; in_valid = 1'b1;
            @(negedge clk);                                   // E0 passed
            held2 = Result;
            golden(op_rand, a_rand, b_rand);
            for (j2 = 1; j2 <= 9; j2 = j2 + 1) begin
                op = $random(seed); A = $random(seed); B = $random(seed); // in_valid stays 1
                @(posedge clk); #1;
                pcheck(out_valid === (j2 == 9), "busy: out_valid only at E9");
                if (j2 < 9) pcheck(Result === held2, "busy: Result held");
            end
            check(op_rand, a_rand, b_rand);                   // original request only
            in_valid = 1'b0;                                  // dropped before E10
            held2 = Result;
            for (j2 = 0; j2 < 12; j2 = j2 + 1) begin
                @(posedge clk); #1;
                pcheck(out_valid === 1'b0 && Result === held2, "busy: no extra request");
            end
        end

        // ---- 6. new request exactly at the E10 edge ---------------------
        $display("[6] back-to-back request accepted at E10, output at E19");
        for (k = 0; k < 20; k = k + 1) begin
            op_rand = $random(seed); a_rand = $random(seed); b_rand = $random(seed);
            @(negedge clk);
            op = op_rand; A = a_rand; B = b_rand; in_valid = 1'b1;
            @(negedge clk);
            in_valid = 1'b0;
            held2 = Result;
            golden(op_rand, a_rand, b_rand);
            wait_done(op_rand, a_rand, b_rand, held2, 1'b0); // now at E9 + 1 ns
            op_rand = $random(seed); a_rand = $random(seed); b_rand = $random(seed);
            op = op_rand; A = a_rand; B = b_rand; in_valid = 1'b1;  // valid before E10
            @(posedge clk); #1;                                     // E10: accepted
            pcheck(out_valid === 1'b0, "E10: out_valid cleared");
            @(negedge clk);
            in_valid = 1'b0;
            held2 = Result;
            golden(op_rand, a_rand, b_rand);
            wait_done(op_rand, a_rand, b_rand, held2, 1'b1); // E11..E19, E20
        end

        // ---- 7. reset in IDLE / CALC / DONE / at the out_valid pulse ---
        $display("[7] reset in each state");
        run_op(2'b00, 16'sd1111, 16'sd2222);                 // Result != 0
        @(negedge clk); do_reset("IDLE");
        run_op(2'b00, -16'sd3333, 16'sd4444);
        // reset during CALC (after E4)
        @(negedge clk); op = 2'b01; A = 16'sd123; B = -16'sd456; in_valid = 1'b1;
        @(negedge clk); in_valid = 1'b0;
        repeat (4) @(posedge clk);
        @(negedge clk); do_reset("CALC (E4)");
        run_op(2'b01, 16'sd100, 16'sd200);                    // works from R = 0
        // reset during the first CALC cycle (right after E0)
        @(negedge clk); op = 2'b00; A = 16'sd77; B = 16'sd99; in_valid = 1'b1;
        @(negedge clk); in_valid = 1'b0; do_reset("CALC (E0)");
        run_op(2'b00, 16'sd5, -16'sd6);
        // reset during DONE (between E8 and E9)
        @(negedge clk); op = 2'b10; A = 16'sd321; B = 16'sd654; in_valid = 1'b1;
        @(negedge clk); in_valid = 1'b0;
        repeat (8) @(posedge clk);
        @(negedge clk); do_reset("DONE (E8-E9)");
        run_op(2'b10, 16'sd321, 16'sd654);
        // reset while out_valid = 1 (after E9)
        @(negedge clk); op = 2'b00; A = 16'sd9; B = 16'sd9; in_valid = 1'b1;
        @(negedge clk); in_valid = 1'b0; held2 = Result; golden(2'b00, 16'sd9, 16'sd9);
        wait_done(2'b00, 16'sd9, 16'sd9, held2, 1'b0);       // E9 + 1 ns, pulse high
        do_reset("out_valid pulse (E9)");
        // reset with in_valid held high: request must not start during reset
        @(negedge clk); op = 2'b00; A = 16'sd10; B = 16'sd10; in_valid = 1'b1;
        rst_n = 1'b0; #1;
        pcheck(Result === 40'sd0 && out_valid === 1'b0, "reset with in_valid=1");
        ref_result = 40'sd0;
        @(negedge clk); in_valid = 1'b0; @(negedge clk); rst_n = 1'b1;
        for (t = 0; t < 14; t = t + 1) begin
            @(posedge clk); #1;
            pcheck(out_valid === 1'b0, "no pulse from a request held in reset");
        end
        run_op(2'b01, 16'sd12, 16'sd12);
        $display("    after [7]: PASS %0d FAIL %0d", n_pass, n_fail);

        // ---- 8. random tests --------------------------------------------
        seed = 32'h13579BDF;
        $display("[8] random: 5000 requests, seed = 32'h13579BDF");
        for (k = 0; k < 5000; k = k + 1) begin
            op_rand = $random(seed); a_rand = $random(seed); b_rand = $random(seed);
            run_op(op_rand, a_rand, b_rand);
        end
        // random with operands biased to the boundaries
        $display("[8b] random boundary-biased: 2000 requests");
        for (k = 0; k < 2000; k = k + 1) begin
            op_rand = $random(seed); a_rand = $random(seed); b_rand = $random(seed);
            case (a_rand[1:0]) 2'd0: a_rand = -16'sd32768; 2'd1: a_rand = 16'sd32767;
                               2'd2: a_rand = -16'sd1;     default: ; endcase
            case (b_rand[1:0]) 2'd0: b_rand = -16'sd32768; 2'd1: b_rand = 16'sd32767;
                               2'd2: b_rand = 16'sd1;      default: ; endcase
            run_op(op_rand, a_rand, b_rand);
        end

        $display("ops: MUL %0d  MAC %0d  MSUB %0d  CLR %0d | clamped +%0d -%0d | protocol checks %0d (errors %0d)",
                 n_op[0], n_op[1], n_op[2], n_op[3], n_sat_pos, n_sat_neg, n_prot_ok + n_prot_err, n_prot_err);
        $display("PASS %0d  FAIL %0d", n_pass, n_fail);
        if (n_fail == 0) $display("ALL TESTS PASSED");
        $finish;
    end

endmodule
