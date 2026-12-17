`timescale 1ns / 1ps
// -----------------------------------------------------------------------------
// Modul   : gnss_prn_epl
// Gorev   : GPS C/A Gold kodu ureteci (G1/G2 LFSR), 0.5-chip aralikli
//           Early-Prompt-Late (E/P/L) cikislari, kod NCO ve faz sayaci.
// Saat    : 100 MHz sistem saati, 4.096 MHz sample_en darbesi ile surulur.
// -----------------------------------------------------------------------------

module gnss_prn_epl #(
    parameter integer HCHIP_W         = 11,
    parameter integer HCHIP_PER_EPOCH = 2046
) (
    input  wire               clk,
    input  wire               rst,
    input  wire               en,
    input  wire               sample_en,      // 4.096 MHz ornekleme izni
    input  wire               slew_w1p,       // 1 cevrimlik 0.5-chip geciktirme istegi
    input  wire               meas_tic,       // Atomik faz dondurma darbesi
    input  wire [31:0]        code_fcw,       // 2.046 MHz yari-chip NCO frekans kelimesi
    input  wire [9:0]         g2_seed,        // Uydu secimi icin G2 LFSR baslangic degeri
    output wire               prn_e,          // Early  (0.5 chip erken)
    output wire               prn_p,          // Prompt (anlik hizali)
    output wire               prn_l,          // Late   (0.5 chip gec)
    output reg  [HCHIP_W-1:0] hchip_cnt,      // 0..2045 yari-chip faz sayaci
    output reg  [HCHIP_W-1:0] snap_hchip,     // meas_tic aninda kilitlenen faz degeri
    output reg                prn_epoch_end   // 1023 chip (2046 yari-chip) tur sonu darbesi
);

    // LFSR kilitlenmesini onlemek icin 0 tohum gelirse tam-1 kullanilir
    wire [9:0] safe_seed_w = (g2_seed == 10'd0) ? 10'h3FF : g2_seed;

    // 32-bit kod NCO'su: 4.096 MHz altinda 0x7FE00000 FCW ile 2.046 MHz tasma uretir
    reg  [31:0] code_nco_q;
    wire [32:0] nco_sum_w   = {1'b0, code_nco_q} + {1'b0, code_fcw};
    wire        nco_carry_w = nco_sum_w[32];

    // AXI tarafindan gelen tek cevrimlik slew_w1p istegini bir sonraki NCO tasmasina kadar tutar
    reg  slew_pend_q;
    wire hchip_tick_w = en && sample_en && nco_carry_w && (!slew_pend_q);

    // G1: 1 + x^3 + x^10  |  G2: 1 + x^2 + x^3 + x^6 + x^8 + x^9 + x^10
    reg  [9:0] g1_q;
    reg  [9:0] g2_q;
    wire       g1_fb_w    = g1_q[9] ^ g1_q[2];
    wire       g2_fb_w    = g2_q[9] ^ g2_q[8] ^ g2_q[7] ^ g2_q[5] ^ g2_q[2] ^ g2_q[1];
    wire       gold_bit_w = g1_q[9] ^ g2_q[9];

    // E/P/L kaydirma hatti: her hchip_tick_w darbesi 0.5 chip gecikmeye karsilik gelir
    reg prn_p_q;
    reg prn_l_q;

    assign prn_e = gold_bit_w;
    assign prn_p = prn_p_q;
    assign prn_l = prn_l_q;

    localparam [HCHIP_W-1:0] LAST_HCHIP = HCHIP_PER_EPOCH - 1;

    always @(posedge clk) begin
        if (rst) begin
            code_nco_q    <= 32'd0;
            slew_pend_q   <= 1'b0;
            g1_q          <= 10'h3FF;
            g2_q          <= 10'h3FF;
            prn_p_q       <= 1'b0;
            prn_l_q       <= 1'b0;
            hchip_cnt     <= {HCHIP_W{1'b0}};
            snap_hchip    <= {HCHIP_W{1'b0}};
            prn_epoch_end <= 1'b0;
        end else begin
            prn_epoch_end <= 1'b0;

            // Faz olcum aninda canli sayaci cikis yazmacina dondur
            if (meas_tic) begin
                snap_hchip <= hchip_cnt;
            end

            if (!en) begin
                // Kanal aktif edilmeden once yazilan g2_seed degerini LFSR'a yukle
                code_nco_q  <= 32'd0;
                slew_pend_q <= 1'b0;
                g1_q        <= 10'h3FF;
                g2_q        <= safe_seed_w;
                prn_p_q     <= 1'b0;
                prn_l_q     <= 1'b0;
                hchip_cnt   <= {HCHIP_W{1'b0}};
            end else begin
                // Slew istegi yakalama ve tek yari-chip yutma mantigi
                if (slew_w1p) begin
                    slew_pend_q <= 1'b1;
                end else if (sample_en && nco_carry_w) begin
                    slew_pend_q <= 1'b0;
                end

                // Kod NCO akümülatoru her 4.096 MHz orneginde ilerler
                if (sample_en) begin
                    code_nco_q <= nco_sum_w[31:0];
                end

                // Slew yoksa her NCO tasmasinda (0.5 chip) E->P->L kayar; her 2 adimda LFSR ilerler
                if (hchip_tick_w) begin
                    prn_p_q <= prn_e;
                    prn_l_q <= prn_p_q;

                    if (hchip_cnt == LAST_HCHIP) begin
                        hchip_cnt     <= {HCHIP_W{1'b0}};
                        g1_q          <= 10'h3FF;
                        g2_q          <= safe_seed_w;
                        prn_epoch_end <= 1'b1;
                    end else begin
                        hchip_cnt <= hchip_cnt + {{(HCHIP_W-1){1'b0}}, 1'b1};
                        if (hchip_cnt[0] == 1'b1) begin
                            g1_q <= {g1_q[8:0], g1_fb_w};
                            g2_q <= {g2_q[8:0], g2_fb_w};
                        end
                    end
                end
            end
        end
    end

endmodule