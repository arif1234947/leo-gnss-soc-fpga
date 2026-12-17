#include <stdint.h>
#include <math.h>

// -----------------------------------------------------------------------------
// Modul   : nav_solver_hls
// Gorev   : 4-uydulu sozde-mesafe (pseudorange) olcumlerinden Gauss-Newton
//           iteratif dogrusallastirma ve kismi pivotlamali Gauss elemesi ile
//           yerel ENU (X, Y, Z) alici konumu ve saat hatasi (bias) cozumu.
// Hedef   : Vitis HLS 2020.2 - Artix-7 (xc7a35tcpg236-1) @ 100 MHz
// -----------------------------------------------------------------------------

#define GN_MAX_ITERS      6
#define C_LEO_MS_AMB      2.0f            // LEO ~600-780 km menzil icin 2 ms tam periyot
#define C_EPOCH_RANGE_M   299792.458f     // 1 ms isik yolu (metre)
#define C_HCHIP_RANGE_M   146.526123f     // 0.5 C/A chip isik yolu (c / 2.046e6)

// Yerel ENU referans cercevesinde 4 LEO uydusunun anlik koordinatlari (metre)
static const float SAT_X[4] = {  81250.0f,    321250.0f,   -358750.0f,   -148750.0f   };
static const float SAT_Y[4] = {  59160.0f,   -180840.0f,    239160.0f,   -520840.0f   };
static const float SAT_Z[4] = { 612556.875f,  550410.25f,   564742.125f,  543602.6875f };

void nav_solver_hls(
    uint32_t  dhchip0,
    uint32_t  dhchip1,
    uint32_t  dhchip2,
    uint32_t  dhchip3,
    int32_t  *pos_x_cm,
    int32_t  *pos_y_cm,
    int32_t  *pos_z_cm,
    int32_t  *clk_bias_cm,
    uint32_t *solve_valid
) {
    // AXI4-Lite kontrol ve veri yazmac haritasi (sabit ofsetli CTRL paketi)
#pragma HLS INTERFACE s_axilite port=dhchip0     offset=0x10 bundle=CTRL
#pragma HLS INTERFACE s_axilite port=dhchip1     offset=0x18 bundle=CTRL
#pragma HLS INTERFACE s_axilite port=dhchip2     offset=0x20 bundle=CTRL
#pragma HLS INTERFACE s_axilite port=dhchip3     offset=0x28 bundle=CTRL
#pragma HLS INTERFACE s_axilite port=pos_x_cm    offset=0x30 bundle=CTRL
#pragma HLS INTERFACE s_axilite port=pos_y_cm    offset=0x40 bundle=CTRL
#pragma HLS INTERFACE s_axilite port=pos_z_cm    offset=0x50 bundle=CTRL
#pragma HLS INTERFACE s_axilite port=clk_bias_cm offset=0x60 bundle=CTRL
#pragma HLS INTERFACE s_axilite port=solve_valid offset=0x70 bundle=CTRL
#pragma HLS INTERFACE s_axilite port=return                  bundle=CTRL

    // Kucuk matris/vektor tamponlarini BRAM yerine dogrudan FF yazmaclarina bol
    uint32_t dh_raw[4];
    float    pr_m[4];
    float    aug[4][5];
    float    delta[4];

#pragma HLS ARRAY_PARTITION variable=dh_raw complete dim=1
#pragma HLS ARRAY_PARTITION variable=pr_m   complete dim=1
#pragma HLS ARRAY_PARTITION variable=aug    complete dim=0
#pragma HLS ARRAY_PARTITION variable=delta  complete dim=1

    dh_raw[0] = dhchip0;
    dh_raw[1] = dhchip1;
    dh_raw[2] = dhchip2;
    dh_raw[3] = dhchip3;

    // 1. Giris sinir kontrolu ve yari-chip -> metre sozde-mesafe donusumu
    uint32_t    valid_in   = 1U;
    const float base_amb_m = C_LEO_MS_AMB * C_EPOCH_RANGE_M;

    PR_CONV_LOOP:
    for (int i = 0; i < 4; i++) {
#pragma HLS PIPELINE II=1
        if (dh_raw[i] >= 2046U) {
            valid_in = 0U;
        }
        pr_m[i] = base_amb_m + ((float)dh_raw[i] * C_HCHIP_RANGE_M);
    }

    // 2. Baslangic durum kestirimi: ENU orijini (0, 0, 0) ve sifir saat kaymasi
    float    est_x   = 0.0f;
    float    est_y   = 0.0f;
    float    est_z   = 0.0f;
    float    est_b   = 0.0f;
    uint32_t geom_ok = valid_in;

    // 3. Gauss-Newton iterasyonu: H * dx = d_rho
    GN_ITER_LOOP:
    for (int iter = 0; iter < GN_MAX_ITERS; iter++) {

        // Geometri matrisi H (birim LOS vektorleri) ve olcum artik vektoru
        BUILD_H_LOOP:
        for (int i = 0; i < 4; i++) {
#pragma HLS PIPELINE II=1
            float dx    = SAT_X[i] - est_x;
            float dy    = SAT_Y[i] - est_y;
            float dz    = SAT_Z[i] - est_z;
            float r_sq  = (dx * dx) + (dy * dy) + (dz * dz);
            float r_est = sqrtf(r_sq);

            if (r_est < 1.0f) {
                geom_ok = 0U;
                r_est   = 1.0f;
            }

            float inv_r = 1.0f / r_est;

            aug[i][0] = -dx * inv_r;
            aug[i][1] = -dy * inv_r;
            aug[i][2] = -dz * inv_r;
            aug[i][3] = 1.0f;
            aug[i][4] = pr_m[i] - (r_est + est_b);
        }

        // Kismi pivotlamali 4x4 ileri Gauss elemesi
        GAUSS_COL_LOOP:
        for (int col = 0; col < 4; col++) {
            int   piv_row = col;
            float max_val = fabsf(aug[col][col]);

            PIVOT_FIND_LOOP:
            for (int r = col + 1; r < 4; r++) {
                float cand = fabsf(aug[r][col]);
                if (cand > max_val) {
                    max_val = cand;
                    piv_row = r;
                }
            }

            if (max_val < 1.0e-5f) {
                geom_ok = 0U;
            } else {
                if (piv_row != col) {
                    PIVOT_SWAP_LOOP:
                    for (int c = col; c < 5; c++) {
#pragma HLS PIPELINE II=1
                        float tmp       = aug[col][c];
                        aug[col][c]     = aug[piv_row][c];
                        aug[piv_row][c] = tmp;
                    }
                }

                float inv_piv = 1.0f / aug[col][col];
                ELIM_ROW_LOOP:
                for (int r = col + 1; r < 4; r++) {
                    float factor = aug[r][col] * inv_piv;
                    ELIM_COL_LOOP:
                    for (int c = col; c < 5; c++) {
#pragma HLS PIPELINE II=1
                        aug[r][c] -= factor * aug[col][c];
                    }
                }
            }
        }

        // Geriye yerine koyma (ust ucgensel matris cozumu)
        BACK_SUB_LOOP:
        for (int i = 3; i >= 0; i--) {
            float sum = aug[i][4];
            BACK_INNER_LOOP:
            for (int j = i + 1; j < 4; j++) {
                sum -= aug[i][j] * delta[j];
            }
            if (geom_ok != 0U) {
                delta[i] = sum / aug[i][i];
            } else {
                delta[i] = 0.0f;
            }
        }

        // Durum vektoru guncellemesi
        if (geom_ok != 0U) {
            est_x += delta[0];
            est_y += delta[1];
            est_z += delta[2];
            est_b += delta[3];
        }
    }

    // 4. Yakinsama denetimi ve santimetre (int32_t) simetrik yuvarlama
    float last_step_sq = (delta[0] * delta[0]) +
                         (delta[1] * delta[1]) +
                         (delta[2] * delta[2]);
    uint32_t conv_ok   = ((geom_ok != 0U) && (last_step_sq < 1.0f)) ? 1U : 0U;

    if (conv_ok != 0U) {
        float x_cm_f = est_x * 100.0f;
        float y_cm_f = est_y * 100.0f;
        float z_cm_f = est_z * 100.0f;
        float b_cm_f = est_b * 100.0f;

        *pos_x_cm    = (int32_t)(x_cm_f + ((x_cm_f >= 0.0f) ? 0.5f : -0.5f));
        *pos_y_cm    = (int32_t)(y_cm_f + ((y_cm_f >= 0.0f) ? 0.5f : -0.5f));
        *pos_z_cm    = (int32_t)(z_cm_f + ((z_cm_f >= 0.0f) ? 0.5f : -0.5f));
        *clk_bias_cm = (int32_t)(b_cm_f + ((b_cm_f >= 0.0f) ? 0.5f : -0.5f));
        *solve_valid = 1U;
    } else {
        *pos_x_cm    = 0;
        *pos_y_cm    = 0;
        *pos_z_cm    = 0;
        *clk_bias_cm = 0;
        *solve_valid = 0U;
    }
}