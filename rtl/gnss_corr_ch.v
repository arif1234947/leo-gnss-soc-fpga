`timescale 1ns / 1ps
// -----------------------------------------------------------------------------
// Modul   : gnss_corr_ch
// Gorev   : Tek kanalli dijital tabanbant GNSS korelatoru.
//           Tasiyici NCO + karmasik (I/Q) mikser ile Doppler kaymasini siler,
//           gnss_prn_epl uzerinden Early/Prompt/Late (6 kol) 1 ms entegrasyon yapar.
// -----------------------------------------------------------------------------

module gnss_corr_ch #(
    parameter integer HCHIP_W         = 11,
    parameter integer HCHIP_PER_EPOCH = 2046
) (
    input  wire                   clk,
    input  wire                   rst,
    input  wire                   ch_en,
    input  wire                   sample_en,      // 4.096 MHz ornekleme darbesi
    input  wire                   epoch_last,     // 1 ms penceresinin son ornegi (4095)
    input  wire                   slew_w1p,       // 0.5-chip kod geciktirme istegi
    input  wire                   meas_tic,       // Atomik faz yakalama darbesi
    input  wire [31:0]            carr_fcw,       // Tasiyici Doppler NCO frekans kelimesi
    input  wire [31:0]            code_fcw,       // PRN kod NCO frekans kelimesi
    input  wire [9:0]             g2_seed,        // Uydu PRN G2 baslangic tohumu
    input  wire signed [7:0]      rx_i,           // Giris tabanbant I ornegi
    input  wire signed [7:0]      rx_q,           // Giris tabanbant Q ornegi
    output reg  signed [31:0]     corr_ie,        // 1 ms muhurlu Early  I sonucu
    output reg  signed [31:0]     corr_qe,        // 1 ms muhurlu Early  Q sonucu
    output reg  signed [31:0]     corr_ip,        // 1 ms muhurlu Prompt I sonucu
    output reg  signed [31:0]     corr_qp,        // 1 ms muhurlu Prompt Q sonucu
    output reg  signed [31:0]     corr_il,        // 1 ms muhurlu Late   I sonucu
    output reg  signed [31:0]     corr_ql,        // 1 ms muhurlu Late   Q sonucu
    output wire [HCHIP_W-1:0]     hchip_cnt,      // Canli yari-chip sayaci
    output wire [HCHIP_W-1:0]     snap_hchip,     // Dondurulmus yari-chip sayaci
    output wire                   prn_epoch_end
);

    // Tasiyici NCO faz akümülatoru (ust 4 bit 16 noktalik sin/cos tablosunu adresler)
    reg [31:0] carr_nco_q;

    always @(posedge clk) begin
        if (rst || !ch_en) begin
            carr_nco_q <= 32'd0;
        end else if (sample_en) begin
            carr_nco_q <= carr_nco_q + carr_fcw;
        end
    end

    // +-15 genlikli yerel osilator (LO) sin/cos tablosu
    reg signed [5:0] lo_cos_r;
    reg signed [5:0] lo_sin_r;

    always @(*) begin
        case (carr_nco_q[31:28])
            4'h0: begin lo_cos_r =  6'sd15; lo_sin_r =  6'sd0;  end
            4'h1: begin lo_cos_r =  6'sd14; lo_sin_r =  6'sd6;  end
            4'h2: begin lo_cos_r =  6'sd11; lo_sin_r =  6'sd11; end
            4'h3: begin lo_cos_r =  6'sd6;  lo_sin_r =  6'sd14; end
            4'h4: begin lo_cos_r =  6'sd0;  lo_sin_r =  6'sd15; end
            4'h5: begin lo_cos_r = -6'sd6;  lo_sin_r =  6'sd14; end
            4'h6: begin lo_cos_r = -6'sd11; lo_sin_r =  6'sd11; end
            4'h7: begin lo_cos_r = -6'sd14; lo_sin_r =  6'sd6;  end
            4'h8: begin lo_cos_r = -6'sd15; lo_sin_r =  6'sd0;  end
            4'h9: begin lo_cos_r = -6'sd14; lo_sin_r = -6'sd6;  end
            4'hA: begin lo_cos_r = -6'sd11; lo_sin_r = -6'sd11; end
            4'hB: begin lo_cos_r = -6'sd6;  lo_sin_r = -6'sd14; end
            4'hC: begin lo_cos_r =  6'sd0;  lo_sin_r = -6'sd15; end
            4'hD: begin lo_cos_r =  6'sd6;  lo_sin_r = -6'sd14; end
            4'hE: begin lo_cos_r =  6'sd11; lo_sin_r = -6'sd11; end
            4'hF: begin lo_cos_r =  6'sd14; lo_sin_r = -6'sd6;  end
        endcase
    end

    // Karmasik asagi donusum: (rx_i + j*rx_q) * (lo_cos - j*lo_sin)
    wire signed [14:0] prod_ii_w   = rx_i * lo_cos_r;
    wire signed [14:0] prod_qq_w   = rx_q * lo_sin_r;
    wire signed [14:0] prod_qi_w   = rx_q * lo_cos_r;
    wire signed [14:0] prod_iq_w   = rx_i * lo_sin_r;

    wire signed [15:0] mix_i_w     = prod_ii_w + prod_qq_w;
    wire signed [15:0] mix_q_w     = prod_qi_w - prod_iq_w;
    wire signed [31:0] mix_i_ext_w = {{16{mix_i_w[15]}}, mix_i_w};
    wire signed [31:0] mix_q_ext_w = {{16{mix_q_w[15]}}, mix_q_w};

    // Yerel PRN kod ureteci (Early, Prompt, Late)
    wire prn_e_w;
    wire prn_p_w;
    wire prn_l_w;

    gnss_prn_epl #(
        .HCHIP_W        (HCHIP_W),
        .HCHIP_PER_EPOCH(HCHIP_PER_EPOCH)
    ) u_prn_epl (
        .clk            (clk),
        .rst            (rst),
        .en             (ch_en),
        .sample_en      (sample_en),
        .slew_w1p       (slew_w1p),
        .meas_tic       (meas_tic),
        .code_fcw       (code_fcw),
        .g2_seed        (g2_seed),
        .prn_e          (prn_e_w),
        .prn_p          (prn_p_w),
        .prn_l          (prn_l_w),
        .hchip_cnt      (hchip_cnt),
        .snap_hchip     (snap_hchip),
        .prn_epoch_end  (prn_epoch_end)
    );

    // BPSK kod cozme (0 -> +1, 1 -> -1)
    wire signed [31:0] term_ie_w = prn_e_w ? -mix_i_ext_w : mix_i_ext_w;
    wire signed [31:0] term_qe_w = prn_e_w ? -mix_q_ext_w : mix_q_ext_w;
    wire signed [31:0] term_ip_w = prn_p_w ? -mix_i_ext_w : mix_i_ext_w;
    wire signed [31:0] term_qp_w = prn_p_w ? -mix_q_ext_w : mix_q_ext_w;
    wire signed [31:0] term_il_w = prn_l_w ? -mix_i_ext_w : mix_i_ext_w;
    wire signed [31:0] term_ql_w = prn_l_w ? -mix_q_ext_w : mix_q_ext_w;

    // 6-kollu Integrate-and-Dump akümülatorleri
    reg signed [31:0] acc_ie_q;
    reg signed [31:0] acc_qe_q;
    reg signed [31:0] acc_ip_q;
    reg signed [31:0] acc_qp_q;
    reg signed [31:0] acc_il_q;
    reg signed [31:0] acc_ql_q;

    wire signed [31:0] next_ie_w = acc_ie_q + term_ie_w;
    wire signed [31:0] next_qe_w = acc_qe_q + term_qe_w;
    wire signed [31:0] next_ip_w = acc_ip_q + term_ip_w;
    wire signed [31:0] next_qp_w = acc_qp_q + term_qp_w;
    wire signed [31:0] next_il_w = acc_il_q + term_il_w;
    wire signed [31:0] next_ql_w = acc_ql_q + term_ql_w;

    always @(posedge clk) begin
        if (rst || !ch_en) begin
            acc_ie_q <= 32'sd0;
            acc_qe_q <= 32'sd0;
            acc_ip_q <= 32'sd0;
            acc_qp_q <= 32'sd0;
            acc_il_q <= 32'sd0;
            acc_ql_q <= 32'sd0;
            corr_ie  <= 32'sd0;
            corr_qe  <= 32'sd0;
            corr_ip  <= 32'sd0;
            corr_qp  <= 32'sd0;
            corr_il  <= 32'sd0;
            corr_ql  <= 32'sd0;
        end else if (sample_en) begin
            if (epoch_last) begin
                // 4096. ornegi sonuca dahil ederek cikis yazmaclarina kilitle ve sifirla
                corr_ie  <= next_ie_w;
                corr_qe  <= next_qe_w;
                corr_ip  <= next_ip_w;
                corr_qp  <= next_qp_w;
                corr_il  <= next_il_w;
                corr_ql  <= next_ql_w;

                acc_ie_q <= 32'sd0;
                acc_qe_q <= 32'sd0;
                acc_ip_q <= 32'sd0;
                acc_qp_q <= 32'sd0;
                acc_il_q <= 32'sd0;
                acc_ql_q <= 32'sd0;
            end else begin
                acc_ie_q <= next_ie_w;
                acc_qe_q <= next_qe_w;
                acc_ip_q <= next_ip_w;
                acc_qp_q <= next_qp_w;
                acc_il_q <= next_il_w;
                acc_ql_q <= next_ql_w;
            end
        end
    end

endmodule