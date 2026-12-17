#include <stdint.h>
#include "xparameters.h"
#include "xil_io.h"
#include "xil_printf.h"

/* =========================================================================
 * 1. XPARAMETERS.H TABAN ADRESLERI
 * ========================================================================= */
#define GNSS_BASE               XPAR_GNSS_AXI_IP_0_S00_AXI_BASEADDR
#define HLS_BASE                XPAR_NAV_SOLVER_HLS_0_S_AXI_CTRL_BASEADDR

/* =========================================================================
 * 2. GNSS_AXI_IP (S00_AXI.v) DOGRULANMIS YAZMAC HARITASI
 * ========================================================================= */
#define GLB_CTRL_OFF            0x000U  /* RW: bit0=hil_en, bit1=soft_rst    */
#define GLB_CMD_OFF             0x004U  /* W1P: bit0=meas_tic, bit1=clr_epoch*/
#define GLB_STATUS_OFF          0x008U  /* RO: bit0=hil_en, bit1=epoch_flag  */
#define GLB_EPOCH_CNT_OFF       0x00CU  /* RO: 32-bit epoch_cnt_w            */
#define GLB_SNAP_MASTER_OFF     0x010U  /* RO: snap_master_w [10:0]          */
#define GLB_LIVE_MASTER_OFF     0x014U  /* RO: live_master_w [10:0]          */
#define GLB_CORE_ID_OFF         0x018U  /* RO: 0x474E5334 ("GNS4")           */

#define CH_BASE_OFF             0x040U  /* CH0=0x040, CH1=0x080, CH2=0x0C0.. */
#define CH_STRIDE               0x040U
#define NUM_CHANNELS            4U

#define CH_CTRL_OFF             0x00U   /* RW bit0=ch_en, RO bit1=prn_seen   */
#define CH_CARR_FCW_OFF         0x04U   /* RW 32-bit ch_carr_fcw             */
#define CH_CODE_FCW_OFF         0x08U   /* RW 32-bit ch_code_fcw             */
#define CH_G2_SEED_OFF          0x0CU   /* RW 10-bit ch_g2_seed [9:0]        */
#define CH_SLEW_W1P_OFF         0x10U   /* W1P bit0=ch_slew_w1p              */
#define CH_CORR_IE_OFF          0x14U   /* RO signed 32-bit Early  I         */
#define CH_CORR_QE_OFF          0x18U   /* RO signed 32-bit Early  Q         */
#define CH_CORR_IP_OFF          0x1CU   /* RO signed 32-bit Prompt I         */
#define CH_CORR_QP_OFF          0x20U   /* RO signed 32-bit Prompt Q         */
#define CH_CORR_IL_OFF          0x24U   /* RO signed 32-bit Late   I         */
#define CH_CORR_QL_OFF          0x28U   /* RO signed 32-bit Late   Q         */
#define CH_SNAP_HC_OFF          0x2CU   /* RO ch_snap_hchip [10:0]           */

/* Zamanlama ve NCO Sabitleri (fs = 4.096 MHz -> 1 Hz = 1048.576 LSB)        */
#define NOM_CODE_FCW            0x7FE00000U  /* 2.046 MHz nominal yarim-chip */
#define ACQ_SLIDE_DELTA         0x00100000U  /* 1.0 yarim-chip / 1 ms tarama */
#define FCW_500_HZ              524288       /* 0x00080000 = tam 500.0 Hz    */
#define FCW_50_HZ               52429        /* ~50.0 Hz ince cekme adimi    */
#define FCW_5_HZ                5243         /* ~5.0 Hz hassas merkezleme    */
#define HCHIP_MOD               2046

/* =========================================================================
 * 3. NAV_SOLVER_HLS (s_axi_CTRL) YAZMAC HARITASI
 * ========================================================================= */
#define HLS_AP_CTRL_OFF         0x00U
#define HLS_DHCHIP0_OFF         0x10U
#define HLS_DHCHIP1_OFF         0x18U
#define HLS_DHCHIP2_OFF         0x20U
#define HLS_DHCHIP3_OFF         0x28U
#define HLS_POS_X_CM_OFF        0x30U
#define HLS_POS_Y_CM_OFF        0x40U
#define HLS_POS_Z_CM_OFF        0x50U
#define HLS_CLK_BIAS_CM_OFF     0x60U
#define HLS_SOLVE_VALID_OFF     0x70U

/* gnss_hil_4sat.v icindeki 4 uydunun G2 PRN tohumlari */
static const uint32_t SAT_G2_SEEDS[NUM_CHANNELS] = {
    0x3ECU, 0x3D8U, 0x3C4U, 0x3B0U
};

/* 2B soguk-baslangic Doppler arama kutulari (Hz) */
#define NUM_DOPPLER_BINS        11U
static const int32_t DOPPLER_BINS_HZ[NUM_DOPPLER_BINS] = {
    0, 500, -500, 1000, -1000, 1500, -1500, 2000, -2000, 2500, -2500
};

/* =========================================================================
 * 4. KANAL DURUM MAKINESI (2D ACQ -> FINE PULL-IN -> DLL/PLL TRACK)
 * ========================================================================= */
typedef enum {
    CH_STATE_ACQ    = 0,
    CH_STATE_PULLIN = 1,
    CH_STATE_TRACK  = 2
} ch_state_t;

typedef struct {
    ch_state_t state;
    uint32_t   code_fcw;
    int32_t    carr_fcw;
    int32_t    coarse_fcw;
    int32_t    best_fcw;
    uint32_t   best_mag;
    uint32_t   acq_thresh;
    uint32_t   bin_idx;
    uint32_t   sweep_cnt;
    uint32_t   pullin_step;
    uint8_t    loss_cnt;
} gnss_ch_ctx_t;

static gnss_ch_ctx_t g_ch[NUM_CHANNELS];
static uint32_t      g_last_hw_epoch = 0U;

/* =========================================================================
 * 5. DONANIM ERISIM VE SABIT NOKTALI MATEMATIK YARDIMCILARI
 * ========================================================================= */
static inline uint32_t ch_addr(uint32_t ch, uint32_t reg_off)
{
    return GNSS_BASE + CH_BASE_OFF + (ch * CH_STRIDE) + reg_off;
}

static inline int32_t hz_to_fcw(int32_t hz)
{
    return (int32_t)(((int64_t)hz * 524288LL) / 500LL);
}

static inline int32_t fcw_to_hz(int32_t fcw)
{
    return (int32_t)(((int64_t)fcw * 500LL) / 524288LL);
}

static inline void pulse_w1p(uint32_t addr, uint32_t mask)
{
    Xil_Out32(addr, mask);
    Xil_Out32(addr, 0x00U);
}

static uint32_t abs_u32(int32_t v)
{
    return (v < 0) ? (uint32_t)(-(int64_t)v) : (uint32_t)v;
}

static uint32_t mag_approx(int32_t i_val, int32_t q_val)
{
    uint32_t ai = abs_u32(i_val);
    uint32_t aq = abs_u32(q_val);
    uint32_t mx = (ai > aq) ? ai : aq;
    uint32_t mn = (ai > aq) ? aq : ai;
    return mx + ((mn * 3U) >> 3);
}

static uint32_t max3_u32(uint32_t a, uint32_t b, uint32_t c)
{
    uint32_t m = (a > b) ? a : b;
    return (m > c) ? m : c;
}

static int32_t calc_dhchip_mod(uint32_t master_hc, uint32_t ch_hc)
{
    int32_t diff = (int32_t)master_hc - (int32_t)ch_hc;
    diff %= HCHIP_MOD;
    if (diff < 0) {
        diff += HCHIP_MOD;
    }
    return diff;
}

static void print_cm_as_m(int32_t cm)
{
    uint32_t abs_cm;
    if (cm < 0) {
        xil_printf("-");
        abs_cm = (uint32_t)(-(int64_t)cm);
    } else {
        abs_cm = (uint32_t)cm;
    }
    xil_printf("%d.%02d", (int)(abs_cm / 100U), (int)(abs_cm % 100U));
}

/* 1 ms donanim epoch senkronizasyonu (epoch_flag bit1 + epoch_cnt korumali) */
static void gnss_wait_epoch(void)
{
    while (1) {
        uint32_t st  = Xil_In32(GNSS_BASE + GLB_STATUS_OFF);
        uint32_t cnt = Xil_In32(GNSS_BASE + GLB_EPOCH_CNT_OFF);
        if (((st & 0x02U) != 0U) || (cnt != g_last_hw_epoch)) {
            g_last_hw_epoch = cnt;
            break;
        }
    }
    pulse_w1p(GNSS_BASE + GLB_CMD_OFF, 0x02U); /* clr_epoch_w1p */
}

/* =========================================================================
 * 6. CEKIRDEK BASLATMA VE YAN-LOB (OS-CFAR) ESIK KALIBRASYONU
 * ========================================================================= */
static void gnss_hw_init(void)
{
    uint32_t ch, d, p;
    volatile uint32_t delay_i;
    const int32_t cal_dopplers[4] = {-2000, -1000, 1000, 2000};
    uint32_t max1[NUM_CHANNELS] = {0, 0, 0, 0};
    uint32_t max2[NUM_CHANNELS] = {0, 0, 0, 0};

    uint32_t core_id = Xil_In32(GNSS_BASE + GLB_CORE_ID_OFF);
    xil_printf("[HW] Core ID = 0x%08X\r\n", (unsigned int)core_id);

    /* 1. Temiz yazilimsal reset darbesi (bit1 = soft_rst) */
    Xil_Out32(GNSS_BASE + GLB_CTRL_OFF, 0x02U);
    for (delay_i = 0; delay_i < 2000U; delay_i++) { }
    Xil_Out32(GNSS_BASE + GLB_CTRL_OFF, 0x00U);

    /* 2. 4 kanalin PRN G2 tohumlarini ve baslangic NCO degerlerini yukle */
    for (ch = 0; ch < NUM_CHANNELS; ch++) {
        g_ch[ch].state       = CH_STATE_ACQ;
        g_ch[ch].bin_idx     = 0U;
        g_ch[ch].sweep_cnt   = 0U;
        g_ch[ch].carr_fcw    = hz_to_fcw(DOPPLER_BINS_HZ[0]);
        g_ch[ch].code_fcw    = NOM_CODE_FCW - ACQ_SLIDE_DELTA;
        g_ch[ch].acq_thresh  = 1000U;
        g_ch[ch].loss_cnt    = 0U;

        Xil_Out32(ch_addr(ch, CH_G2_SEED_OFF),  SAT_G2_SEEDS[ch]);
        Xil_Out32(ch_addr(ch, CH_CARR_FCW_OFF), 0U);
        Xil_Out32(ch_addr(ch, CH_CODE_FCW_OFF), NOM_CODE_FCW);
        Xil_Out32(ch_addr(ch, CH_CTRL_OFF),     0x01U); /* ch_en = 1 */
    }

    /* 3. HIL sinyal uretecini baslat (bit0 = hil_en = 1, bit1 = soft_rst = 0) */
    Xil_Out32(GNSS_BASE + GLB_CTRL_OFF, 0x01U);
    g_last_hw_epoch = Xil_In32(GNSS_BASE + GLB_EPOCH_CNT_OFF);

    /* En buyuk uydu gecikmesi (1240 hchip = 0.61 ms) otursun diye 3 ms bekle */
    gnss_wait_epoch();
    gnss_wait_epoch();
    gnss_wait_epoch();

    /*
     * 4. Olcek-bagimsiz yan-lob kalibrasyonu (4 Doppler x 4 kod fazi = 16 ornek):
     * Coherent Gold yan-lob + 4-uydu CDMA MAI tabaninin tepe harici en yuksek
     * degerini (max2) olcer ve esigi bunun 4 kati olarak ayarlar.
     */
    for (d = 0; d < 4U; d++) {
        int32_t test_cfcw = hz_to_fcw(cal_dopplers[d]);
        for (ch = 0; ch < NUM_CHANNELS; ch++) {
            Xil_Out32(ch_addr(ch, CH_CARR_FCW_OFF), (uint32_t)test_cfcw);
            Xil_Out32(ch_addr(ch, CH_CODE_FCW_OFF), NOM_CODE_FCW - (ACQ_SLIDE_DELTA * 16U));
        }
        gnss_wait_epoch(); /* 16 yarim-chip hizli faz atlama */

        for (ch = 0; ch < NUM_CHANNELS; ch++) {
            Xil_Out32(ch_addr(ch, CH_CODE_FCW_OFF), NOM_CODE_FCW);
        }

        for (p = 0; p < 4U; p++) {
            gnss_wait_epoch();
            for (ch = 0; ch < NUM_CHANNELS; ch++) {
                int32_t ip = (int32_t)Xil_In32(ch_addr(ch, CH_CORR_IP_OFF));
                int32_t qp = (int32_t)Xil_In32(ch_addr(ch, CH_CORR_QP_OFF));
                uint32_t m = mag_approx(ip, qp);
                if (m > max1[ch]) {
                    max2[ch] = max1[ch];
                    max1[ch] = m;
                } else if (m > max2[ch]) {
                    max2[ch] = m;
                }
                pulse_w1p(ch_addr(ch, CH_SLEW_W1P_OFF), 0x01U);
            }
        }
    }

    /* 5. Kalibrasyon tamamlandi: 2B ACQ taramasini baslat */
    for (ch = 0; ch < NUM_CHANNELS; ch++) {
        uint32_t th = max2[ch] * 4U;
        if (th < 500U) {
            th = 500U;
        }
        g_ch[ch].acq_thresh = th;
        g_ch[ch].carr_fcw   = hz_to_fcw(DOPPLER_BINS_HZ[0]);
        g_ch[ch].code_fcw   = NOM_CODE_FCW - ACQ_SLIDE_DELTA;

        Xil_Out32(ch_addr(ch, CH_CARR_FCW_OFF), (uint32_t)g_ch[ch].carr_fcw);
        Xil_Out32(ch_addr(ch, CH_CODE_FCW_OFF), g_ch[ch].code_fcw);

        xil_printf("[CAL] CH%d Seed=0x%03X Yan-Lob=%d -> Esik=%d\r\n",
                   (int)ch, (unsigned int)SAT_G2_SEEDS[ch],
                   (int)max2[ch], (int)th);
    }
}

/* =========================================================================
 * 7. HLS GAUSS-NEWTON KONUM COZUCU TETIKLEME
 * ========================================================================= */
static void gnss_run_nav_fix(uint32_t fix_idx)
{
    uint32_t master_hc;
    uint32_t ch_hc[NUM_CHANNELS];
    int32_t  dhchip[NUM_CHANNELS];
    uint32_t ch;
    uint32_t timeout = 0U;

    /* Atomik meas_tic_w1p darbesiyle tum kanallarin hchip sayacini dondur */
    pulse_w1p(GNSS_BASE + GLB_CMD_OFF, 0x01U);

    master_hc = Xil_In32(GNSS_BASE + GLB_SNAP_MASTER_OFF) & 0x7FFU;
    for (ch = 0; ch < NUM_CHANNELS; ch++) {
        ch_hc[ch]  = Xil_In32(ch_addr(ch, CH_SNAP_HC_OFF)) & 0x7FFU;
        dhchip[ch] = calc_dhchip_mod(master_hc, ch_hc[ch]);
    }

    Xil_Out32(HLS_BASE + HLS_DHCHIP0_OFF, (uint32_t)dhchip[0]);
    Xil_Out32(HLS_BASE + HLS_DHCHIP1_OFF, (uint32_t)dhchip[1]);
    Xil_Out32(HLS_BASE + HLS_DHCHIP2_OFF, (uint32_t)dhchip[2]);
    Xil_Out32(HLS_BASE + HLS_DHCHIP3_OFF, (uint32_t)dhchip[3]);

    Xil_Out32(HLS_BASE + HLS_AP_CTRL_OFF, 0x01U);
    while (((Xil_In32(HLS_BASE + HLS_AP_CTRL_OFF) & 0x02U) == 0U) &&
           (timeout < 200000U)) {
        timeout++;
    }

    if (timeout >= 200000U) {
        xil_printf("[HLS] UYARI: ap_done zaman asimi!\r\n");
        return;
    }

    int32_t  pos_x_cm    = (int32_t)Xil_In32(HLS_BASE + HLS_POS_X_CM_OFF);
    int32_t  pos_y_cm    = (int32_t)Xil_In32(HLS_BASE + HLS_POS_Y_CM_OFF);
    int32_t  pos_z_cm    = (int32_t)Xil_In32(HLS_BASE + HLS_POS_Z_CM_OFF);
    int32_t  clk_bias_cm = (int32_t)Xil_In32(HLS_BASE + HLS_CLK_BIAS_CM_OFF);
    uint32_t solve_valid = Xil_In32(HLS_BASE + HLS_SOLVE_VALID_OFF) & 0x01U;

    xil_printf("[%s #%d] dHC=[%d,%d,%d,%d] | X=",
               solve_valid ? "3D FIX" : "NO FIX",
               (int)fix_idx,
               (int)dhchip[0], (int)dhchip[1],
               (int)dhchip[2], (int)dhchip[3]);
    print_cm_as_m(pos_x_cm);
    xil_printf("m Y=");
    print_cm_as_m(pos_y_cm);
    xil_printf("m Z=");
    print_cm_as_m(pos_z_cm);
    xil_printf("m B=");
    print_cm_as_m(clk_bias_cm);
    xil_printf("m\r\n");
}

/* =========================================================================
 * 8. ANA GERCEK ZAMANLI ALICI DONGUSU (1 kHz EPOCH)
 * ========================================================================= */
int main(void)
{
    uint32_t sw_epoch = 0U;
    uint32_t fix_cnt  = 0U;
    uint32_t ch;

    xil_printf("\r\n================================================\r\n");
    xil_printf(" LEO GNSS SoC - 4ch Baseband + HLS Gauss-Newton\r\n");
    xil_printf(" GNSS_BASE=0x%08X | HLS_BASE=0x%08X\r\n",
               (unsigned int)GNSS_BASE, (unsigned int)HLS_BASE);
    xil_printf("================================================\r\n");

    gnss_hw_init();

    while (1) {
        uint32_t locked_mask = 0U;
        uint32_t cur_mag_p[NUM_CHANNELS] = {0, 0, 0, 0};

        gnss_wait_epoch();
        sw_epoch++;

        for (ch = 0; ch < NUM_CHANNELS; ch++) {
            int32_t ie = (int32_t)Xil_In32(ch_addr(ch, CH_CORR_IE_OFF));
            int32_t qe = (int32_t)Xil_In32(ch_addr(ch, CH_CORR_QE_OFF));
            int32_t ip = (int32_t)Xil_In32(ch_addr(ch, CH_CORR_IP_OFF));
            int32_t qp = (int32_t)Xil_In32(ch_addr(ch, CH_CORR_QP_OFF));
            int32_t il = (int32_t)Xil_In32(ch_addr(ch, CH_CORR_IL_OFF));
            int32_t ql = (int32_t)Xil_In32(ch_addr(ch, CH_CORR_QL_OFF));

            uint32_t mag_e   = mag_approx(ie, qe);
            uint32_t mag_p   = mag_approx(ip, qp);
            uint32_t mag_l   = mag_approx(il, ql);
            uint32_t mag_max = max3_u32(mag_e, mag_p, mag_l);
            cur_mag_p[ch]    = mag_p;

            /* Normalize Early-Late DLL ayristiricisi */
            int32_t e_minus_l = (int32_t)mag_e - (int32_t)mag_l;
            int32_t e_plus_l  = (int32_t)mag_e + (int32_t)mag_l + 1;
            int32_t dll_q10   = (e_minus_l * 1024) / e_plus_l;

            if (g_ch[ch].state == CH_STATE_ACQ) {
                if (mag_max >= g_ch[ch].acq_thresh) {
                    /* Tepe yakalandi: kod kaydirmayi durdur ve 28 ms ince Doppler cekmesine gec */
                    g_ch[ch].state       = CH_STATE_PULLIN;
                    g_ch[ch].coarse_fcw  = g_ch[ch].carr_fcw;
                    g_ch[ch].best_fcw    = g_ch[ch].carr_fcw;
                    g_ch[ch].best_mag    = mag_p;
                    g_ch[ch].pullin_step = 0U;
                    g_ch[ch].code_fcw    = NOM_CODE_FCW;
                    Xil_Out32(ch_addr(ch, CH_CODE_FCW_OFF), NOM_CODE_FCW);
                } else {
                    g_ch[ch].sweep_cnt++;
                    if (g_ch[ch].sweep_cnt >= 2100U) {
                        /* 2046 yarim-chip tarandi, siradaki Doppler kutusuna gec */
                        g_ch[ch].sweep_cnt = 0U;
                        g_ch[ch].bin_idx   = (g_ch[ch].bin_idx + 1U) % NUM_DOPPLER_BINS;
                        g_ch[ch].carr_fcw  = hz_to_fcw(DOPPLER_BINS_HZ[g_ch[ch].bin_idx]);
                        Xil_Out32(ch_addr(ch, CH_CARR_FCW_OFF), (uint32_t)g_ch[ch].carr_fcw);
                    }
                }
            } else if (g_ch[ch].state == CH_STATE_PULLIN) {
                /* DLL ile kodu tepeye merkezlerken Doppler'i +-2.5 Hz hassasiyetle bul */
                g_ch[ch].code_fcw = (uint32_t)((int64_t)NOM_CODE_FCW + ((int64_t)dll_q10 * 48LL));
                Xil_Out32(ch_addr(ch, CH_CODE_FCW_OFF), g_ch[ch].code_fcw);

                uint32_t st = g_ch[ch].pullin_step;
                if (st == 3U) {
                    if (mag_max < ((g_ch[ch].acq_thresh * 3U) >> 2)) {
                        /* Yanlis alarm: ACQ taramasina geri don */
                        g_ch[ch].state    = CH_STATE_ACQ;
                        g_ch[ch].carr_fcw = g_ch[ch].coarse_fcw;
                        g_ch[ch].code_fcw = NOM_CODE_FCW - ACQ_SLIDE_DELTA;
                        Xil_Out32(ch_addr(ch, CH_CARR_FCW_OFF), (uint32_t)g_ch[ch].carr_fcw);
                        Xil_Out32(ch_addr(ch, CH_CODE_FCW_OFF), g_ch[ch].code_fcw);
                        continue;
                    }
                    g_ch[ch].best_mag = 0U;
                    g_ch[ch].carr_fcw = g_ch[ch].coarse_fcw - (6 * FCW_50_HZ);
                    Xil_Out32(ch_addr(ch, CH_CARR_FCW_OFF), (uint32_t)g_ch[ch].carr_fcw);
                } else if ((st >= 4U) && (st <= 16U)) {
                    /* 50 Hz adimli tarama (-300 Hz .. +300 Hz) */
                    if (mag_p > g_ch[ch].best_mag) {
                        g_ch[ch].best_mag = mag_p;
                        g_ch[ch].best_fcw = g_ch[ch].carr_fcw;
                    }
                    if (st < 16U) {
                        int32_t next_k = (int32_t)(st - 3U) - 6;
                        g_ch[ch].carr_fcw = g_ch[ch].coarse_fcw + (next_k * FCW_50_HZ);
                    } else {
                        /* 5 Hz hassas tarama baslangici (-25 Hz .. +25 Hz) */
                        g_ch[ch].coarse_fcw = g_ch[ch].best_fcw;
                        g_ch[ch].best_mag   = 0U;
                        g_ch[ch].carr_fcw   = g_ch[ch].coarse_fcw - (5 * FCW_5_HZ);
                    }
                    Xil_Out32(ch_addr(ch, CH_CARR_FCW_OFF), (uint32_t)g_ch[ch].carr_fcw);
                } else if ((st >= 17U) && (st <= 27U)) {
                    if (mag_p > g_ch[ch].best_mag) {
                        g_ch[ch].best_mag = mag_p;
                        g_ch[ch].best_fcw = g_ch[ch].carr_fcw;
                    }
                    if (st < 27U) {
                        int32_t next_m = (int32_t)(st - 16U) - 5;
                        g_ch[ch].carr_fcw = g_ch[ch].coarse_fcw + (next_m * FCW_5_HZ);
                        Xil_Out32(ch_addr(ch, CH_CARR_FCW_OFF), (uint32_t)g_ch[ch].carr_fcw);
                    } else {
                        g_ch[ch].carr_fcw = g_ch[ch].best_fcw;
                        g_ch[ch].state    = CH_STATE_TRACK;
                        g_ch[ch].loss_cnt = 0U;
                        Xil_Out32(ch_addr(ch, CH_CARR_FCW_OFF), (uint32_t)g_ch[ch].carr_fcw);
                        xil_printf("[LOCK] CH%d kilitlendi! Doppler=%d Hz | Prompt=%d\r\n",
                                   (int)ch, (int)fcw_to_hz(g_ch[ch].carr_fcw),
                                   (int)g_ch[ch].best_mag);
                    }
                }
                g_ch[ch].pullin_step++;
            } else {
                /* CH_STATE_TRACK: Sürekli DLL + Korumali Costas Tasiyici Takibi */
                if (mag_p < (g_ch[ch].acq_thresh >> 1)) {
                    g_ch[ch].loss_cnt++;
                    if (g_ch[ch].loss_cnt >= 20U) {
                        g_ch[ch].state     = CH_STATE_ACQ;
                        g_ch[ch].sweep_cnt = 0U;
                        g_ch[ch].carr_fcw  = hz_to_fcw(DOPPLER_BINS_HZ[g_ch[ch].bin_idx]);
                        g_ch[ch].code_fcw  = NOM_CODE_FCW - ACQ_SLIDE_DELTA;
                        Xil_Out32(ch_addr(ch, CH_CARR_FCW_OFF), (uint32_t)g_ch[ch].carr_fcw);
                        Xil_Out32(ch_addr(ch, CH_CODE_FCW_OFF), g_ch[ch].code_fcw);
                        xil_printf("[UNLOCK] CH%d kilit kaybetti, yeniden araniyor.\r\n", (int)ch);
                        continue;
                    }
                } else {
                    g_ch[ch].loss_cnt = 0U;
                    locked_mask |= (1U << ch);
                }

                g_ch[ch].code_fcw = (uint32_t)((int64_t)NOM_CODE_FCW + ((int64_t)dll_q10 * 32LL));
                Xil_Out32(ch_addr(ch, CH_CODE_FCW_OFF), g_ch[ch].code_fcw);

                int32_t costas_err = (ip >= 0) ? qp : -qp;
                int32_t pll_q10    = (costas_err * 1024) / ((int32_t)mag_p + 1);
                int32_t carr_trim  = pll_q10 * 4;
                if (carr_trim > FCW_5_HZ)  carr_trim = FCW_5_HZ;
                if (carr_trim < -FCW_5_HZ) carr_trim = -FCW_5_HZ;

                g_ch[ch].carr_fcw = g_ch[ch].best_fcw + carr_trim;
                Xil_Out32(ch_addr(ch, CH_CARR_FCW_OFF), (uint32_t)g_ch[ch].carr_fcw);
            }
        }

        /* 4 kanal da TRACK modundaysa 10 Hz (100 ms = 100 epoch) HLS konum coz */
        if (locked_mask == 0x0FU) {
            if ((sw_epoch % 100U) == 0U) {
                fix_cnt++;
                gnss_run_nav_fix(fix_cnt);
            }
        } else if ((sw_epoch % 1000U) == 0U) {
            xil_printf("[ACQ %ds] Mask=0x%X | Bin=%dHz | P=[%d,%d,%d,%d]\r\n",
                       (int)(sw_epoch / 1000U),
                       (unsigned int)locked_mask,
                       (int)DOPPLER_BINS_HZ[g_ch[0].bin_idx],
                       (int)cur_mag_p[0], (int)cur_mag_p[1],
                       (int)cur_mag_p[2], (int)cur_mag_p[3]);
        }
    }

    return 0;
}
