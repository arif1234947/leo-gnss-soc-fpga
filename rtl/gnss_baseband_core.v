`timescale 1ns / 1ps
// -----------------------------------------------------------------------------
// Modul   : gnss_baseband_core
// Gorev   : 4-kanalli GNSS tabanbant alici cekirdegi ve zaman tabani.
//           100 MHz sistem saatinden 4.096 MHz kesirli sample_en (128/3125) ve
//           1 ms epoch zamanlamasini uretir; HIL sinyal kaynagi ile 4 paralel
//           korelator kanalini tek bir saf RTL blok altinda birlestirir.
// -----------------------------------------------------------------------------

module gnss_baseband_core #(
    parameter integer HCHIP_W         = 11,
    parameter integer HCHIP_PER_EPOCH = 2046
) (
    input  wire                     clk,
    input  wire                     aresetn,
    input  wire                     hil_en,
    input  wire                     soft_rst,
    input  wire                     meas_tic_w1p,
    input  wire                     clr_epoch_w1p,

    input  wire [3:0]               ch_en,
    input  wire [3:0]               ch_slew_w1p,
    input  wire [4*32-1:0]          ch_carr_fcw_bus,
    input  wire [4*32-1:0]          ch_code_fcw_bus,
    input  wire [4*10-1:0]          ch_g2_seed_bus,

    output reg                      epoch_flag,
    output reg                      irq_epoch,
    output reg  [31:0]              epoch_cnt,
    output reg  [HCHIP_W-1:0]       snap_master,
    output wire [HCHIP_W-1:0]       live_master,
    output reg  [3:0]               ch_prn_seen,

    output wire [4*32-1:0]          ch_corr_ie_bus,
    output wire [4*32-1:0]          ch_corr_qe_bus,
    output wire [4*32-1:0]          ch_corr_ip_bus,
    output wire [4*32-1:0]          ch_corr_qp_bus,
    output wire [4*32-1:0]          ch_corr_il_bus,
    output wire [4*32-1:0]          ch_corr_ql_bus,
    output wire [4*HCHIP_W-1:0]     ch_snap_hchip_bus,
    output wire [4*HCHIP_W-1:0]     ch_live_hchip_bus
);

    wire sys_rst_w = (!aresetn) || soft_rst;

    // 100 MHz -> 4.096 MHz kesirli saat izni (4096 / 100000 = 128 / 3125)
    reg  [11:0] sample_acc_q;
    reg         sample_en_q;
    reg  [11:0] sample_cnt_q;

    wire [12:0] sample_acc_next_w = {1'b0, sample_acc_q} + 13'd128;
    wire        sample_tick_w     = (sample_acc_next_w >= 13'd3125);
    wire [12:0] sample_acc_sub_w  = sample_acc_next_w - 13'd3125;
    wire        epoch_last_w      = (sample_cnt_q == 12'd4095);

    wire signed [7:0]  hil_i_w;
    wire signed [7:0]  hil_q_w;
    wire [HCHIP_W-1:0] master_hchip_w;
    wire [3:0]         ch_prn_end_w;

    assign live_master = master_hchip_w;

    integer c;
    always @(posedge clk) begin
        if (sys_rst_w) begin
            sample_acc_q <= 12'd0;
            sample_en_q  <= 1'b0;
            sample_cnt_q <= 12'd0;
            epoch_cnt    <= 32'd0;
            epoch_flag   <= 1'b0;
            irq_epoch    <= 1'b0;
            snap_master  <= {HCHIP_W{1'b0}};
            ch_prn_seen  <= 4'b0000;
        end else begin
            if (!hil_en) begin
                sample_acc_q <= 12'd0;
                sample_en_q  <= 1'b0;
                sample_cnt_q <= 12'd0;
            end else begin
                if (sample_tick_w) begin
                    sample_acc_q <= sample_acc_sub_w[11:0];
                    sample_en_q  <= 1'b1;
                end else begin
                    sample_acc_q <= sample_acc_next_w[11:0];
                    sample_en_q  <= 1'b0;
                end

                if (sample_en_q) begin
                    if (epoch_last_w) begin
                        sample_cnt_q <= 12'd0;
                        epoch_cnt    <= epoch_cnt + 32'd1;
                    end else begin
                        sample_cnt_q <= sample_cnt_q + 12'd1;
                    end
                end
            end

            // 1 ms entegrasyon tamamlanma bayragi (set oncelikli)
            if (hil_en && sample_en_q && epoch_last_w) begin
                epoch_flag <= 1'b1;
                irq_epoch  <= 1'b1;
            end else if (clr_epoch_w1p) begin
                epoch_flag <= 1'b0;
                irq_epoch  <= 1'b0;
            end

            // Olcum darbesinde referans verici sayacini kilitle
            if (meas_tic_w1p) begin
                snap_master <= master_hchip_w;
            end

            for (c = 0; c < 4; c = c + 1) begin
                if (!ch_en[c]) begin
                    ch_prn_seen[c] <= 1'b0;
                end else if (ch_prn_end_w[c]) begin
                    ch_prn_seen[c] <= 1'b1;
                end
            end
        end
    end

    // Dahili 4-uydulu HIL tabanbant sinyal kaynagi
    gnss_hil_4sat #(
        .HCHIP_W        (HCHIP_W),
        .HCHIP_PER_EPOCH(HCHIP_PER_EPOCH)
    ) u_hil_4sat (
        .clk            (clk),
        .rst            (sys_rst_w),
        .en             (hil_en),
        .sample_en      (sample_en_q),
        .hil_i          (hil_i_w),
        .hil_q          (hil_q_w),
        .master_hchip   (master_hchip_w)
    );

    // 4 paralel korelator kanali (CH0 .. CH3)
    genvar g;
    generate
        for (g = 0; g < 4; g = g + 1) begin : g_ch
            wire signed [31:0] ie_w, qe_w, ip_w, qp_w, il_w, ql_w;
            wire [HCHIP_W-1:0] live_hc_w, snap_hc_w;

            gnss_corr_ch #(
                .HCHIP_W        (HCHIP_W),
                .HCHIP_PER_EPOCH(HCHIP_PER_EPOCH)
            ) u_corr_ch (
                .clk            (clk),
                .rst            (sys_rst_w),
                .ch_en          (ch_en[g]),
                .sample_en      (sample_en_q),
                .epoch_last     (epoch_last_w),
                .slew_w1p       (ch_slew_w1p[g]),
                .meas_tic       (meas_tic_w1p),
                .carr_fcw       (ch_carr_fcw_bus[g*32 +: 32]),
                .code_fcw       (ch_code_fcw_bus[g*32 +: 32]),
                .g2_seed        (ch_g2_seed_bus[g*10 +: 10]),
                .rx_i           (hil_i_w),
                .rx_q           (hil_q_w),
                .corr_ie        (ie_w),
                .corr_qe        (qe_w),
                .corr_ip        (ip_w),
                .corr_qp        (qp_w),
                .corr_il        (il_w),
                .corr_ql        (ql_w),
                .hchip_cnt      (live_hc_w),
                .snap_hchip     (snap_hc_w),
                .prn_epoch_end  (ch_prn_end_w[g])
            );

            assign ch_corr_ie_bus[g*32 +: 32]          = ie_w;
            assign ch_corr_qe_bus[g*32 +: 32]          = qe_w;
            assign ch_corr_ip_bus[g*32 +: 32]          = ip_w;
            assign ch_corr_qp_bus[g*32 +: 32]          = qp_w;
            assign ch_corr_il_bus[g*32 +: 32]          = il_w;
            assign ch_corr_ql_bus[g*32 +: 32]          = ql_w;
            assign ch_live_hchip_bus[g*HCHIP_W +: HCHIP_W] = live_hc_w;
            assign ch_snap_hchip_bus[g*HCHIP_W +: HCHIP_W] = snap_hc_w;
        end
    endgenerate

endmodule