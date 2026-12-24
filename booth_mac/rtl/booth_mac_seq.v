`timescale 1ns/1ps
// ============================================================================
// Project #3: Radix-4 Booth Arithmetic Unit -- final (Step 5, c35b)
//   Step 4 datapath (carry-save frame, digit 0 preloaded at E0, 2-bit retire into
//   lo_q, 16-bit conditional-sum/Ling final adder split over the last CALC cycle
//   and DONE, hi_0 +/-1 with precomputed carries) plus:
//   Step 5: narrow biased carry-save frame (20 bit instead of 32 bit).
//     Booth sign extension is replaced by a bias (Baugh-Wooley / Bewick):
//     PP + 2^16 = {~s, p[15:0]} is non-negative, and the bias constants plus the
//     base bits Result[31:19] enter the frame top two bits per cycle, so every
//     CSA input is non-negative and the frame value stays below 2^20.
//   Async reset (skeleton behaviour): FSM incl. cnt, Result, out_valid, st_can.
// ============================================================================
module booth_mac_seq (
    input                    clk,
    input                    rst_n,
    input                    in_valid,
    input             [1:0]  op,
    input  signed     [15:0] A,
    input  signed     [15:0] B,
    output reg               out_valid,
    output reg signed [39:0] Result
);

    // FSM and output registers (async reset, same as skeleton)
    reg        st_idle, st_calc, st_calc_bn, st_done, st_done_n;
    reg [2:0]         cnt;

    // Datapath registers (no reset)
    reg               sub_r, use_base_r;
    reg signed [15:0] a_r;
    reg               sp1_r, sp2_r, sn1_r, sn2_r, cin_r, sign_lo_r;
    reg        [19:0] Fs;   // narrow biased carry-save frame (20 bit)
    reg        [19:0] Fc;
    reg               cy;
    reg        [15:0] lo_q;
    reg        [7:0]  hi_0;
    reg               can_ovf_pos, can_ovf_neg;
    reg               st_can_pos_r, st_can_neg_r;
    reg               inc_c2_r, inc_c4_r, inc_c6_r;
    reg               dec_c2_r, dec_c4_r, dec_c6_r;

    // last CALC cycle -> DONE pipeline registers (retimed final addition)
    reg        [7:0]  mid_lo_r;
    reg        [7:0]  mid_hi_c0_r;
    reg               c_b1_r, c24_r, mid_hi_p4_r, mid_hi_p6_r;
    reg               is_p1_c0_r, is_m1_c0_r, is_p1_c1_r, is_m1_c1_r;

    // Input decode (E0)
    wire is_clr   = (op == 2'b11);
    wire use_base = (op == 2'b01) | (op == 2'b10);
    wire sub_in   = (op == 2'b10);

    // E0: digit 0 -> preloaded into Fc and cy
    wire one_i0, two_i0, neg_i0;
    booth_enc u_enc_i0 (.bits({B[1:0], 1'b0}), .one(one_i0), .two(two_i0), .neg(neg_i0));
    wire        nz_i0   = (one_i0 | two_i0) & ~is_clr;
    wire        negx_i0 = (neg_i0 ^ sub_in) & nz_i0;
    wire        sp1_i0  = one_i0 & ~negx_i0 & ~is_clr;
    wire        sn1_i0  = one_i0 &  negx_i0 & ~is_clr;
    wire        sp2_i0  = two_i0 & ~negx_i0 & ~is_clr;
    wire        sn2_i0  = two_i0 &  negx_i0 & ~is_clr;
    wire [15:0] an_in   = ~A;
    wire [16:0] pp_i0   = ({17{sp1_i0}} & {A[15], A})
                        | ({17{sp2_i0}} & {A, 1'b0})
                        | ({17{sn1_i0}} & {an_in[15], an_in})
                        | ({17{sn2_i0}} & {an_in, 1'b1});
    wire        sign_i0 = ((sp1_i0 | sp2_i0) & A[15]) | ((sn1_i0 | sn2_i0) & an_in[15]);
    // biased digit 0: PP0 + 2^16 (unsigned) + 3 x 2^16 (bias bits 16,17) = {~s, s, s, p[15:0]}
    wire [19:0] fc_init = {1'b0, ~sign_i0, sign_i0, sign_i0, pp_i0[15:0]};

    // E0 Digit 1 -> pre-encoded for CALC cycle 0 + precomputed sign_i1
    wire one_i1, two_i1, neg_i1;
    booth_enc u_enc_i1 (.bits(B[3:1]), .one(one_i1), .two(two_i1), .neg(neg_i1));
    wire nz_i1   = (one_i1 | two_i1) & ~is_clr;
    wire negx_i1 = (neg_i1 ^ sub_in) & nz_i1;
    wire sp1_i1  = one_i1 & ~negx_i1 & ~is_clr;
    wire sn1_i1  = one_i1 &  negx_i1 & ~is_clr;
    wire sp2_i1  = two_i1 & ~negx_i1 & ~is_clr;
    wire sn2_i1  = two_i1 &  negx_i1 & ~is_clr;
    wire sign_i1 = ((sp1_i1 | sp2_i1) & A[15]) | ((sn1_i1 | sn2_i1) & an_in[15]);

    // CALC Booth Encode for next digit (from merged lo_q[2:0]) + precomputed sign_next
    wire one_c, two_c, neg_c;
    booth_enc u_enc_c (.bits(lo_q[2:0]), .one(one_c), .two(two_c), .neg(neg_c));
    wire nz_c      = one_c | two_c;
    wire negx_c    = (neg_c ^ sub_r) & nz_c;
    wire sp1_c     = one_c & ~negx_c;
    wire sn1_c     = one_c &  negx_c;
    wire sp2_c     = two_c & ~negx_c;
    wire sn2_c     = two_c &  negx_c;
    wire sign_next = ((sp1_c | sp2_c) & a_r[15]) | ((sn1_c | sn2_c) & ~a_r[15]);

    // CALC: Booth select + 20-bit CSA
    wire [15:0] an_calc = ~a_r;
    wire [16:0] pp_c    = ({17{sp1_r}} & {a_r[15], a_r})
                        | ({17{sp2_r}} & {a_r, 1'b0})
                        | ({17{sn1_r}} & {an_calc[15], an_calc})
                        | ({17{sn2_r}} & {an_calc, 1'b1});
    // Narrow biased frame: every CSA input is non-negative. Each CALC cycle injects
    // the next two base bits Result[2c+20:2c+19] plus the bias bit 2^(2c+19) as a
    // 3-bit value at [19:17]; Booth sign extension is replaced by ~sign at bit 16.
    // inj_br holds the two base bits for the CURRENT CALC cycle; it is loaded one
    // cycle earlier (IDLE -> Result[20:19], CALC cnt=c -> bits for cycle c+1), so the
    // cnt-indexed selection is off the CSA path. Gating and the +1 bias are applied
    // after the register, on the CSA's top bits [19:17], which have large slack.
    reg  [1:0] inj_br;
    reg  [1:0] inj_nb;
    always @(st_calc or cnt or Result) begin
        if (!st_calc)
            inj_nb = Result[20:19];
        else begin
            case (cnt)
                3'd0:    inj_nb = Result[22:21];
                3'd1:    inj_nb = Result[24:23];
                3'd2:    inj_nb = Result[26:25];
                3'd3:    inj_nb = Result[28:27];
                3'd4:    inj_nb = Result[30:29];
                default: inj_nb = {1'b0, Result[31]};
            endcase
        end
    end
    wire [1:0]  inj_g = inj_br & {2{use_base_r}};
    wire [2:0]  inj   = {inj_g[1] & inj_g[0], inj_g[1] ^ inj_g[0], ~inj_g[0]};   // bits + 1
    wire [19:0] Y     = {inj, ~sign_lo_r, pp_c[15:0]};

    wire [19:0] x_csa = {2'b00, Fs[19:2]};
    wire [19:0] y_csa = {2'b00, Fc[19:2]};
    wire [19:0] cs_s, cs_c;
    csa #(.W(20)) u_csa (
        .x(x_csa), .y(y_csa), .z(Y), .s(cs_s), .c(cs_c)
    );
    wire [19:0] c2 = {cs_c[18:0], cin_r};   // cs_c[19] is always 0 (no overflow)

    // Parallel 2-bit LSB retirement with OR-propagate on k0/k1
    wire t0 = Fs[0] ^ Fc[0] ^ cy;
    wire k0 = (Fs[0] & Fc[0]) | (cy & (Fs[0] | Fc[0]));
    wire t1 = Fs[1] ^ Fc[1] ^ k0;
    wire k1 = (Fs[1] & Fc[1]) | (k0 & (Fs[1] | Fc[1]));

    // Zero-CSA E8: 10b low + 8b high Dual-Ling + Bedrij carry-select
    wire [3:0] s0_b0, s1_b0, s0_b1, s1_b1_un, s0_b2, s1_b2_un, s0_b3, s1_b3;
    wire       G_b0, T_b0, h_b0_un, h1_b0_un, i_b0_un, t3_b0_un, px_b0;
    wire       G_b1, T_b1, h_b1_un, h1_b1_un, i_b1_un, t3_b1_un, px_b1;
    wire       G_b2_un, T_b2_un, H_b2_0, H_b2_1, i_b2_un, t13, px_b2;
    wire       G_b3_un, T_b3_un, H_b3, h1_b3_un, I_b3_3, t17, px_b3;
    wire [1:0] plo_b0, plo_b1, plo_b2, plo_b3;

    cond_sum_4b u_b0 (.a(Fs[5:2]),   .b(Fc[5:2]),   .s0(s0_b0), .s1(s1_b0),    .gb(G_b0),    .tb(T_b0),    .h_ling(h_b0_un), .h_ling1(h1_b0_un), .i_ling(i_b0_un), .t3(t3_b0_un), .pb_xor(px_b0), .p_lo(plo_b0));
    cond_sum_4b u_b1 (.a(Fs[9:6]),   .b(Fc[9:6]),   .s0(s0_b1), .s1(s1_b1_un), .gb(G_b1),    .tb(T_b1),    .h_ling(h_b1_un), .h_ling1(h1_b1_un), .i_ling(i_b1_un), .t3(t3_b1_un), .pb_xor(px_b1), .p_lo(plo_b1));
    cond_sum_4b u_b2 (.a(Fs[13:10]), .b(Fc[13:10]), .s0(s0_b2), .s1(s1_b2_un), .gb(G_b2_un), .tb(T_b2_un), .h_ling(H_b2_0),  .h_ling1(H_b2_1),   .i_ling(i_b2_un), .t3(t13),      .pb_xor(px_b2), .p_lo(plo_b2));
    cond_sum_4b u_b3 (.a(Fs[17:14]), .b(Fc[17:14]), .s0(s0_b3), .s1(s1_b3),    .gb(G_b3_un), .tb(T_b3_un), .h_ling(H_b3),    .h_ling1(h1_b3_un), .i_ling(I_b3_3),  .t3(t17),      .pb_xor(px_b3), .p_lo(plo_b3));

    // Low 8-bit sum: u_b0 completes in E8; u_b1 stores s0_b1 and retimes +c_b1_r into DONE
    wire       c_b1     = G_b0 | (T_b0 & k1);
    wire       c24_w    = G_b1 | (T_b1 & G_b0) | (T_b1 & T_b0 & k1);
    wire [7:0] mid_lo_w = { s0_b1, (k1 ? s1_b0 : s0_b0) };

    // High 8-bit conditional sum for c24=0 (Result[31:24]) + exact P-propagate bits
    wire       G_b2        = t13 & H_b2_0;
    wire [7:0] mid_hi_c0_w = { (G_b2 ? s1_b3 : s0_b3), s0_b2 };
    wire       mid_hi_p4_w = px_b2;
    wire       mid_hi_p6_w = px_b2 & plo_b3[1] & plo_b3[0];

    // Dual-Ling (Ling 1981) across BOTH u_b2 and u_b3 + folded t[17]
    wire I_b3_b2 = I_b3_3 & t13;
    wire H17_c0  = H_b3 | (I_b3_b2 & H_b2_0);
    wire H17_c1  = H_b3 | (I_b3_b2 & H_b2_1);

    wire p18 = Fs[18] ^ Fc[18];
    wire g18 = Fs[18] & Fc[18];
    wire p19 = Fs[19] ^ Fc[19];

    wire d0_b0 = p18;
    wire d0_b1 = p19 ^ g18;
    wire d1_b0 = ~p18;
    wire d1_b1 = p19 ^ (g18 | p18);

    // biased frame: sum[19:18] = (carry into bit 32) + 1  ->  10 = +1, 01 = 0, 00 = -1
    wire p1_d0 = d0_b1 & ~d0_b0;
    wire m1_d0 = ~(d0_b1 | d0_b0);
    wire p1_d1 = d1_b1 & ~d1_b0;
    wire m1_d1 = ~(d1_b1 | d1_b0);

    wire p1_h1 = t17 ? p1_d1 : p1_d0;
    wire m1_h1 = t17 ? m1_d1 : m1_d0;

    wire is_p1_c0_w = H17_c0 ? p1_h1 : p1_d0;
    wire is_m1_c0_w = H17_c0 ? m1_h1 : m1_d0;
    wire is_p1_c1_w = H17_c1 ? p1_h1 : p1_d0;
    wire is_m1_c1_w = H17_c1 ? m1_h1 : m1_d0;

    // ========================================================================
    // DONE datapath (includes retimed 4-bit +c_b1_r increment on Result[23:20])
    // ========================================================================
    wire [3:0] mlo_hi_fin;
    wire       ml_p2 = mid_lo_r[5] & mid_lo_r[4];
    wire       ml_p3 = mid_lo_r[6] & ml_p2;
    assign mlo_hi_fin[0] = mid_lo_r[4] ^ c_b1_r;
    assign mlo_hi_fin[1] = mid_lo_r[5] ^ (c_b1_r & mid_lo_r[4]);
    assign mlo_hi_fin[2] = mid_lo_r[6] ^ (c_b1_r & ml_p2);
    assign mlo_hi_fin[3] = mid_lo_r[7] ^ (c_b1_r & ml_p3);
    wire [7:0] mlo_fin   = { mlo_hi_fin, mid_lo_r[3:0] };

    wire [7:0] mid_hi_fin;
    wire       mh_p2 = mid_hi_c0_r[1] & mid_hi_c0_r[0];
    wire       mh_p3 = mid_hi_c0_r[2] & mh_p2;
    wire       mh_p5 = mid_hi_p4_r    & mid_hi_c0_r[4];
    wire       mh_p7 = mid_hi_p6_r    & mid_hi_c0_r[6];
    assign mid_hi_fin[0] = mid_hi_c0_r[0] ^ c24_r;
    assign mid_hi_fin[1] = mid_hi_c0_r[1] ^ (c24_r & mid_hi_c0_r[0]);
    assign mid_hi_fin[2] = mid_hi_c0_r[2] ^ (c24_r & mh_p2);
    assign mid_hi_fin[3] = mid_hi_c0_r[3] ^ (c24_r & mh_p3);
    assign mid_hi_fin[4] = mid_hi_c0_r[4] ^ (c24_r & mid_hi_p4_r);
    assign mid_hi_fin[5] = mid_hi_c0_r[5] ^ (c24_r & mh_p5);
    assign mid_hi_fin[6] = mid_hi_c0_r[6] ^ (c24_r & mid_hi_p6_r);
    assign mid_hi_fin[7] = mid_hi_c0_r[7] ^ (c24_r & mh_p7);

    wire [7:0] nhi_0 = ~hi_0;
    wire [7:0] hi_p1_w, hi_m1_w;
    assign hi_p1_w[0] = ~hi_0[0];
    assign hi_p1_w[1] = hi_0[1] ^ hi_0[0];
    assign hi_p1_w[2] = hi_0[2] ^ inc_c2_r;
    assign hi_p1_w[3] = hi_0[3] ^ (hi_0[2] & inc_c2_r);
    assign hi_p1_w[4] = hi_0[4] ^ inc_c4_r;
    assign hi_p1_w[5] = hi_0[5] ^ (hi_0[4] & inc_c4_r);
    assign hi_p1_w[6] = hi_0[6] ^ inc_c6_r;
    assign hi_p1_w[7] = hi_0[7] ^ (hi_0[6] & inc_c6_r);

    assign hi_m1_w[0] = ~hi_0[0];
    assign hi_m1_w[1] = hi_0[1] ^ nhi_0[0];
    assign hi_m1_w[2] = hi_0[2] ^ dec_c2_r;
    assign hi_m1_w[3] = hi_0[3] ^ (nhi_0[2] & dec_c2_r);
    assign hi_m1_w[4] = hi_0[4] ^ dec_c4_r;
    assign hi_m1_w[5] = hi_0[5] ^ (nhi_0[4] & dec_c4_r);
    assign hi_m1_w[6] = hi_0[6] ^ dec_c6_r;
    assign hi_m1_w[7] = hi_0[7] ^ (nhi_0[6] & dec_c6_r);

    wire ovf_pos_c0 = st_can_pos_r & is_p1_c0_r;
    wire ovf_neg_c0 = st_can_neg_r & is_m1_c0_r;
    wire ovf_pos_c1 = st_can_pos_r & is_p1_c1_r;
    wire ovf_neg_c1 = st_can_neg_r & is_m1_c1_r;

    wire ovf_pos    = c24_r ? ovf_pos_c1 : ovf_pos_c0;
    wire ovf_neg    = c24_r ? ovf_neg_c1 : ovf_neg_c0;

    wire do_inc_c0  = is_p1_c0_r & ~can_ovf_pos;
    wire do_dec_c0  = is_m1_c0_r & ~can_ovf_neg;
    wire do_inc_c1  = is_p1_c1_r & ~can_ovf_pos;
    wire do_dec_c1  = is_m1_c1_r & ~can_ovf_neg;

    wire [7:0] hi_sel_c0 = do_dec_c0 ? hi_m1_w : (do_inc_c0 ? hi_p1_w : hi_0);
    wire [7:0] hi_sel_c1 = do_dec_c1 ? hi_m1_w : (do_inc_c1 ? hi_p1_w : hi_0);
    wire [7:0] hi_sel    = c24_r     ? hi_sel_c1 : hi_sel_c0;

    wire [15:0] lo_cand   = ({16{st_done}} & lo_q)       | ({16{st_done_n}} & Result[15:0]);
    wire [7:0]  mlo_cand  = ({8{st_done}}  & mlo_fin)    | ({8{st_done_n}}  & Result[23:16]);
    wire [7:0]  mhi_cand  = ({8{st_done}}  & mid_hi_fin) | ({8{st_done_n}}  & Result[31:24]);
    wire [7:0]  hi_next   = ({8{st_done}}  & hi_sel)     | ({8{st_done_n}}  & Result[39:32]);

    wire [15:0] lo_next   = (lo_cand  & {16{~ovf_neg}}) | {16{ovf_pos}};
    wire [7:0]  mlo_next  = (mlo_cand & {8{~ovf_neg}})  | {8{ovf_pos}};
    wire [7:0]  mhi_next  = (mhi_cand & {8{~ovf_neg}})  | {8{ovf_pos}};

    // FSM (incl. cnt) & Output registers: async reset, same as skeleton
    wire start_calc = st_idle & in_valid;
    wire enter_done = st_calc & (cnt == 3'd7);
    wire next_calc  = start_calc | (st_calc & ~(cnt == 3'd7));

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st_idle    <= 1'b1;
            st_calc    <= 1'b0;
            st_calc_bn <= 1'b1;
            st_done    <= 1'b0;
            st_done_n  <= 1'b1;
            out_valid  <= 1'b0;
            Result     <= 40'sd0;
            st_can_pos_r <= 1'b0;
            st_can_neg_r <= 1'b0;
            cnt        <= 3'd0;
        end else begin
            if (st_idle)
                cnt <= 3'd0;
            else if (st_calc)
                cnt <= cnt + 3'd1;
            Result     <= {hi_next, mhi_next, mlo_next, lo_next};
            out_valid  <= st_done;
            st_can_pos_r <= enter_done & can_ovf_pos;
            st_can_neg_r <= enter_done & can_ovf_neg;
            st_done    <= enter_done;
            st_done_n  <= ~enter_done;
            st_calc    <= next_calc;
            st_calc_bn <= ~next_calc;
            if (st_idle) begin
                if (in_valid) begin
                    st_idle <= 1'b0;
                end
            end else if (st_done) begin
                st_idle <= 1'b1;
            end else if (!st_calc) begin
                st_idle <= 1'b1;
            end
        end
    end

    // Plain DFFs (datapath only; FSM cnt keeps its async reset)
    always @(posedge clk) begin
        inj_br       <= inj_nb;
        Fs           <= st_calc    ? cs_s : (use_base ? {1'b0, Result[18:0]} : 20'd0);
        hi_0         <= st_calc    ? hi_0 : (use_base ? Result[39:32] : 8'd0);
        use_base_r   <= st_calc    ? use_base_r : use_base;

        Fc           <= st_calc_bn ? fc_init : c2;

        cy           <= st_idle    ? negx_i0 : k1;
        lo_q         <= st_idle    ? {3'b000, is_clr ? 13'd0 : B[15:3]} : {t1, t0, lo_q[15:2]};
        a_r          <= st_idle    ? (is_clr ? 16'sd0 : A) : a_r;
        sub_r        <= st_idle    ? sub_in  : sub_r;

        sp1_r        <= st_idle    ? sp1_i1  : sp1_c;
        sp2_r        <= st_idle    ? sp2_i1  : sp2_c;
        sn1_r        <= st_idle    ? sn1_i1  : sn1_c;
        sn2_r        <= st_idle    ? sn2_i1  : sn2_c;
        cin_r        <= st_idle    ? negx_i1 : negx_c;
        sign_lo_r    <= st_idle    ? sign_i1 : sign_next;

        // 4-cycle pipelined overflow & inc/dec precompute (3-input ANDs)
        inc_c2_r     <= hi_0[1] & hi_0[0];
        inc_c4_r     <= inc_c2_r & hi_0[3] & hi_0[2];
        inc_c6_r     <= inc_c4_r & hi_0[5] & hi_0[4];
        can_ovf_pos  <= use_base_r & (~hi_0[7]) & hi_0[6] & inc_c6_r;

        dec_c2_r     <= nhi_0[1] & nhi_0[0];
        dec_c4_r     <= dec_c2_r & nhi_0[3] & nhi_0[2];
        dec_c6_r     <= dec_c4_r & nhi_0[5] & nhi_0[4];
        can_ovf_neg  <= use_base_r & hi_0[7] & (~hi_0[6]) & dec_c6_r;


        mid_lo_r     <= mid_lo_w;
        mid_hi_c0_r  <= mid_hi_c0_w;
        c_b1_r       <= c_b1;
        c24_r        <= c24_w;
        mid_hi_p4_r  <= mid_hi_p4_w;
        mid_hi_p6_r  <= mid_hi_p6_w;
        is_p1_c0_r   <= is_p1_c0_w;
        is_m1_c0_r   <= is_m1_c0_w;
        is_p1_c1_r   <= is_p1_c1_w;
        is_m1_c1_r   <= is_m1_c1_w;
    end

endmodule
