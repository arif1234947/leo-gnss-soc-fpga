`timescale 1ns / 1ps
// -----------------------------------------------------------------------------
// Modul   : gnss_hil_4sat
// Gorev   : Donanim-ici dogrulama (HIL) icin 4 LEO uydulu CDMA sinyal ureteci.
//           Her uyduya farkli PRN kodu, yayilim gecikmesi ve Doppler kaymasi
//           uygulayarak 8-bit birlesik I/Q tabanbant akisi uretir.
// -----------------------------------------------------------------------------

module gnss_hil_4sat #(
    parameter integer HCHIP_W         = 11,
    parameter integer HCHIP_PER_EPOCH = 2046
) (
    input  wire                   clk,
    input  wire                   rst,
    input  wire                   en,
    input  wire                   sample_en,
    output reg  signed [7:0]      hil_i,
    output reg  signed [7:0]      hil_q,
    output reg  [HCHIP_W-1:0]     master_hchip    // Referans verici zaman sayaci
);

    localparam [31:0]        NOM_CODE_FCW = 32'h7FE00000;
    localparam [HCHIP_W-1:0] LAST_HCHIP   = HCHIP_PER_EPOCH - 1;

    // Uydu parametreleri: gecikmeler (240, 520, 860, 1240 yari-chip) ve Doppler FCW
    wire [9:0]         sat_seed_w  [0:3];
    wire [HCHIP_W-1:0] sat_delay_w [0:3];
    wire [31:0]        sat_cfcw_w  [0:3];

    assign sat_seed_w[0]  = 10'h3EC;
    assign sat_seed_w[1]  = 10'h3D8;
    assign sat_seed_w[2]  = 10'h3C4;
    assign sat_seed_w[3]  = 10'h3B0;

    assign sat_delay_w[0] = 11'd240;   // +1250 Hz
    assign sat_delay_w[1] = 11'd520;   //  -950 Hz
    assign sat_delay_w[2] = 11'd860;   // +2100 Hz
    assign sat_delay_w[3] = 11'd1240;  // -1650 Hz

    assign sat_cfcw_w[0]  = 32'h00140000;
    assign sat_cfcw_w[1]  = 32'hFFF0CCCD;
    assign sat_cfcw_w[2]  = 32'h0021999A;
    assign sat_cfcw_w[3]  = 32'hFFE5999A;

    // Referans kod NCO'su ve master_hchip kronometresi
    reg  [31:0] master_nco_q;
    wire [32:0] master_sum_w   = {1'b0, master_nco_q} + {1'b0, NOM_CODE_FCW};
    wire        master_carry_w = master_sum_w[32];

    always @(posedge clk) begin
        if (rst || !en) begin
            master_nco_q <= 32'd0;
            master_hchip <= {HCHIP_W{1'b0}};
        end else if (sample_en) begin
            master_nco_q <= master_sum_w[31:0];
            if (master_carry_w) begin
                if (master_hchip == LAST_HCHIP) begin
                    master_hchip <= {HCHIP_W{1'b0}};
                end else begin
                    master_hchip <= master_hchip + {{(HCHIP_W-1){1'b0}}, 1'b1};
                end
            end
        end
    end

    // +-15 genlikli tasiyici yardimci fonksiyonlari
    function automatic signed [5:0] lut_cos16;
        input [3:0] idx;
        begin
            case (idx)
                4'h0: lut_cos16 =  6'sd15;
                4'h1: lut_cos16 =  6'sd14;
                4'h2: lut_cos16 =  6'sd11;
                4'h3: lut_cos16 =  6'sd6;
                4'h4: lut_cos16 =  6'sd0;
                4'h5: lut_cos16 = -6'sd6;
                4'h6: lut_cos16 = -6'sd11;
                4'h7: lut_cos16 = -6'sd14;
                4'h8: lut_cos16 = -6'sd15;
                4'h9: lut_cos16 = -6'sd14;
                4'hA: lut_cos16 = -6'sd11;
                4'hB: lut_cos16 = -6'sd6;
                4'hC: lut_cos16 =  6'sd0;
                4'hD: lut_cos16 =  6'sd6;
                4'hE: lut_cos16 =  6'sd11;
                4'hF: lut_cos16 =  6'sd14;
            endcase
        end
    endfunction

    function automatic signed [5:0] lut_sin16;
        input [3:0] idx;
        begin
            case (idx)
                4'h0: lut_sin16 =  6'sd0;
                4'h1: lut_sin16 =  6'sd6;
                4'h2: lut_sin16 =  6'sd11;
                4'h3: lut_sin16 =  6'sd14;
                4'h4: lut_sin16 =  6'sd15;
                4'h5: lut_sin16 =  6'sd14;
                4'h6: lut_sin16 =  6'sd11;
                4'h7: lut_sin16 =  6'sd6;
                4'h8: lut_sin16 =  6'sd0;
                4'h9: lut_sin16 = -6'sd6;
                4'hA: lut_sin16 = -6'sd11;
                4'hB: lut_sin16 = -6'sd14;
                4'hC: lut_sin16 = -6'sd15;
                4'hD: lut_sin16 = -6'sd14;
                4'hE: lut_sin16 = -6'sd11;
                4'hF: lut_sin16 = -6'sd6;
            endcase
        end
    endfunction

    // 4 paralel uydu kanali: baslangicta kendi gecikmesi kadar yari-chip bekletilir
    reg  [HCHIP_W-1:0] delay_rem_q [0:3];
    reg  [31:0]        sat_carr_q  [0:3];
    wire               sat_prn_p_w [0:3];
    wire signed [7:0]  sat_i_w     [0:3];
    wire signed [7:0]  sat_q_w     [0:3];

    genvar s;
    generate
        for (s = 0; s < 4; s = s + 1) begin : g_sat
            wire sat_hold_w = en && (delay_rem_q[s] > {{(HCHIP_W-1){1'b0}}, 1'b1});

            always @(posedge clk) begin
                if (rst || !en) begin
                    delay_rem_q[s] <= sat_delay_w[s];
                    sat_carr_q[s]  <= 32'd0;
                end else if (sample_en) begin
                    sat_carr_q[s] <= sat_carr_q[s] + sat_cfcw_w[s];
                    if (master_carry_w && (delay_rem_q[s] != {HCHIP_W{1'b0}})) begin
                        delay_rem_q[s] <= delay_rem_q[s] - {{(HCHIP_W-1){1'b0}}, 1'b1};
                    end
                end
            end

            gnss_prn_epl #(
                .HCHIP_W        (HCHIP_W),
                .HCHIP_PER_EPOCH(HCHIP_PER_EPOCH)
            ) u_sat_prn (
                .clk            (clk),
                .rst            (rst),
                .en             (en),
                .sample_en      (sample_en),
                .slew_w1p       (sat_hold_w),
                .meas_tic       (1'b0),
                .code_fcw       (NOM_CODE_FCW),
                .g2_seed        (sat_seed_w[s]),
                .prn_e          (),
                .prn_p          (sat_prn_p_w[s]),
                .prn_l          (),
                .hchip_cnt      (),
                .snap_hchip     (),
                .prn_epoch_end  ()
            );

            wire signed [5:0] c_val_w = lut_cos16(sat_carr_q[s][31:28]);
            wire signed [5:0] s_val_w = lut_sin16(sat_carr_q[s][31:28]);
            wire signed [5:0] mod_i_w = sat_prn_p_w[s] ? -c_val_w : c_val_w;
            wire signed [5:0] mod_q_w = sat_prn_p_w[s] ? -s_val_w : s_val_w;

            assign sat_i_w[s] = {{2{mod_i_w[5]}}, mod_i_w};
            assign sat_q_w[s] = {{2{mod_q_w[5]}}, mod_q_w};
        end
    endgenerate

    // 4 uydunun CDMA toplami (+-60 araligi 8-bit isaretli cikisa tasmadan sigar)
    wire signed [7:0] sum_i_w = sat_i_w[0] + sat_i_w[1] + sat_i_w[2] + sat_i_w[3];
    wire signed [7:0] sum_q_w = sat_q_w[0] + sat_q_w[1] + sat_q_w[2] + sat_q_w[3];

    always @(posedge clk) begin
        if (rst || !en) begin
            hil_i <= 8'sd0;
            hil_q <= 8'sd0;
        end else begin
            hil_i <= sum_i_w;
            hil_q <= sum_q_w;
        end
    end

endmodule