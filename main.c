/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : V24 - independent vertical reference; V23 trigger retained
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "st7365p_async.h"
#include "tft_gfx.h"
#include <stdio.h>
#include <math.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SCOPE_W            480u
#define SCOPE_H            320u
#define SCOPE_ROTATION     3u   /* 270 derajat / landscape */
#define STRIP_H            32u
/* Compact text-only UI; large waveform area. */
#define PLOT_TOP           38
#define PLOT_BOTTOM        281
#define PLOT_CENTER        ((PLOT_TOP + PLOT_BOTTOM) / 2)
#define GRID_DX            40
#define GRID_DY            40
#define GRID_COLOR         0x4208u
#define AXIS_COLOR         0x8410u
#define UI_FONT_W          7u
#define UI_FONT_H          10u
#define UI_FONT_ADVANCE    (UI_FONT_W + 3u)
#define UI_COL_LEFT        10
#define UI_COL_CENTER      180
#define UI_COL_RIGHT       350
#define UI_ROW_TOP         4
#define UI_ROW_SECOND      22
_Static_assert(UI_FONT_W > 0 && UI_FONT_H > 0, "Invalid font dimensions");
#define WAVE_STEP          24u
/* Estimate the command/IRQ overhead as 48 RGB666 pixels. */
#define PATCH_OVERHEAD_PX  48u
#define FRAME_INTERVAL_MS  30u
#define SELF_CLEAN_COLS    24u
#define SELF_CLEAN_MS      50u
#define ROLL_MIN_TDIV_NS   10000000u
#define ROLL_GUARD_WORDS   8u
#define TEXT_EVERY_FRAMES  8u
#define FREQ_AVG_FRAMES    8u
#define FREQ_RESET_PERCENT 2u
#define FREQ_MIN_PERIOD_FAST 2.4f /* experimental high-frequency crossing limit */
#define FREQ_MIN_PERIOD_SLOW 3.0f
/* V19: require consistent periods for BOTH ordinary crossing paths.
 * High-frequency FFT retains its independent validation. */
#define CROSS_MIN_INTERVALS 2u
#define CROSS_MAX_JITTER_PERMILLE 200u
/* V20: retry inconsistent low-frequency crossing with sustained Schmitt
 * states. Keep the original valid crossing and high-frequency FFT paths.
 * Three consecutive raw samples outside each band qualify a state; do not
 * use recovery for a record whose raw or recovered period is <16 samples. */
#define CROSS_QUAL_SAMPLES 3u
#define CROSS_QUAL_MIN_PERIOD 16.0f
/* V21: display-only A/B switch; 0 restores V20 plot mapping. */
#define SCOPE_VISUAL_SUBSAMPLE 1u
/* V22: display-only A/B switch. 0 retains the complete V21 renderer. */
#define SCOPE_VISUAL_EDGE_RASTER 1u
#define VISUAL_EDGE_MIN_DY 16u
#define VISUAL_EDGE_SLOPE 8u
#define VISUAL_MIN_PERIOD 16.0
/* V23: display-only reference tracking. Change scope_visual_lock_enable
 * in Live Expressions for A/B comparison on the next fresh RUN frame. */
#define SCOPE_VISUAL_LOCK_DEFAULT 1u
#define VISUAL_LOCK_CONFIRM 3u
#define VISUAL_LOCK_TRACK_DIV 8u
/* V24: vertical coordinate reference is independent of V23 trigger tracking.
 * A/B via Live Expressions; applied on the next fresh eligible frame. */
#define SCOPE_VISUAL_VERTICAL_DEFAULT 1u
#define VISUAL_VERTICAL_HOLD_PX 5u
#define VISUAL_VERTICAL_MAX_HOLD_MV 150u
#define VISUAL_VERTICAL_CONFIRM_FRAMES 6u
/* Internal PWM stays OFF for external DAC tests. Set 1 for PWM regression. */
#define SCOPE_TEST_PWM_ENABLE 1u
#define FFT_MAX_N          2048u
#define FFT_MIN_N          128u
#define FFT_SWITCH_HZ      1500000u
#define PLOT_H             (PLOT_BOTTOM - PLOT_TOP + 1u)
#define ADC_PROBE_WORDS    4096u
#define SNAP_WORDS         (ADC_PROBE_WORDS / 2u)
#define SNAP_SAMPLES       (SNAP_WORDS * 2u)
#define TIM6_CLOCK_HZ      250000000u /* APB1 /1 in this IOC */
#define TIMER_SPAN_SAMPLES 1440u
/* V19: 400 ns minimum trigger period at 250 MHz. Preserve ADC sampling
 * time and resolution; this cap applies only to timer-triggered single ADC. */
#define SLOW_MAX_RATE_SPS 2500000u
#define SLOW_MIN_TIMER_TICKS ((TIM6_CLOCK_HZ + SLOW_MAX_RATE_SPS - 1u) / SLOW_MAX_RATE_SPS)
#define SLOW_RATE_WINDOW_MS 1000u
#define SLOW_RATE_MAX_WINDOW_MS 3000u
#define SLOW_RATE_TOL_PERMILLE 20u
#define FAST_MAX_TDIV_NS   25000u
#define ENC_EDGES_PER_STEP 4
#define ENC_DIRECTION      -1
#define BUTTON_DEBOUNCE_MS 25u
#define SINGLE_HOLD_MS     800u
#define SINGLE_CHUNK_WORDS 512u
#define SINGLE_GUARD_WORDS 8u
#define SINGLE_MIN_CODES   32u
/* V18: acquire real, contiguous samples for a full FFT even at 2 us/div. */
#define SINGLE_FAST_MIN_SAMPLES FFT_MAX_N
_Static_assert(SINGLE_FAST_MIN_SAMPLES <= SNAP_SAMPLES, "Single Shot buffer too small");
/* Temporary A/B DC noise experiment. Same scheduled sampling in both phases. */
#define NOISE_TEST_MS       60000u
#define NOISE_INTERVAL_MS   31u
#define NOISE_DRAIN_MS      3000u
#define NOISE_SPIKE_UV      10000u
#define NOISE_BIG_SPIKE_UV  50000u
/* 3 tick increments guarantee at least about 2 ms quiet at 1 ms tick. */
#define QUIET_SETTLE_TICKS  3u

static const uint32_t tdiv_table_ns[] = {
    2000u, 4000u, 6000u, 10000u, 20000u, 40000u,
    100000u, 200000u, 500000u, 1000000u, 2000000u, 5000000u,
    10000000u, 20000000u, 50000000u, 100000000u, 200000000u, 500000000u
};
_Static_assert(WAVE_STEP * PLOT_H <= SCOPE_W * STRIP_H, "Tile too large");
_Static_assert(WAVE_STEP == 24u, "Patch planner uses two 12-column fallback tiles");
_Static_assert(SELF_CLEAN_COLS > 0u && SELF_CLEAN_COLS <= SCOPE_W &&
               SELF_CLEAN_COLS * PLOT_H <= SCOPE_W * STRIP_H, "Self-clean strip too large");
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;
DMA_NodeTypeDef Node_GPDMA1_Channel1;
DMA_QListTypeDef List_GPDMA1_Channel1;
DMA_HandleTypeDef handle_GPDMA1_Channel1;

SPI_HandleTypeDef hspi1;
DMA_HandleTypeDef handle_GPDMA1_Channel0;

TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim6;
TIM_HandleTypeDef htim7;

/* USER CODE BEGIN PV */
static uint16_t ui_pixels[SCOPE_W * STRIP_H];
static GFX_Canvas ui_canvas = {ui_pixels, SCOPE_W, STRIP_H, SCOPE_W};
static uint16_t ui_next_y = 0;
static volatile uint8_t ui_complete = 0;
static volatile TFT_Result tft_begin_result;
static volatile TFT_Result ui_result;
static volatile TFT_Stats tft_stats;
static volatile uint32_t loop_count;
static volatile uint32_t wave_tiles, wave_sweeps;
static volatile TFT_Result wave_result;
/* Scope settings are writable in Live Expressions. All voltage values refer
 * to PA1, not an uncalibrated external attenuator. */
volatile uint32_t scope_tdiv_ns = 2000u; /* requested via debugger */
volatile uint32_t scope_tdiv_applied_ns = 2000u;
volatile uint32_t scope_adc_mode = 0u; /* 0=DUAL, 1=TIM6 single ADC */
volatile uint32_t scope_timer_rate_sps, scope_timer_psc, scope_timer_arr;
volatile uint32_t scope_mode_error; /* 1=stop, 2=config, 3=cal, 4=start, 5=timer */
volatile uint32_t scope_mode_changes;
volatile uint64_t scope_frequency_millihz;
/* Display-only frequency average; raw measurement remains available. */
volatile uint64_t scope_display_frequency_millihz;
volatile uint32_t scope_freq_avg_count;
static uint64_t freq_avg_ring[FREQ_AVG_FRAMES];
static uint32_t freq_avg_head, freq_avg_method;
static uint64_t freq_avg_sum;
/* 0=invalid, 1=crossing, 2=FFT, 3=FFT rejected. Diagnostics in Hz. */
volatile uint32_t scope_frequency_method, scope_cross_frequency_hz;
/* Read-only crossing diagnostics; jitter = worst interval deviation/mean. */
volatile uint32_t scope_cross_intervals, scope_cross_jitter_permille;
volatile uint32_t scope_cross_consistent;
/* V20 diagnostics: 0=ordinary path, 1=qualified recovery accepted,
 * 2=qualified recovery attempted but rejected. Raw diagnostics precede retry. */
volatile uint32_t scope_cross_qualified, scope_cross_raw_hz;
volatile uint32_t scope_cross_raw_jitter_permille, scope_cross_raw_intervals;
volatile uint32_t scope_fft_peak_hz, scope_fft_quality_permille;
volatile uint32_t scope_fft_length; /* actual FFT points, 0=no FFT */
/* FFT diagnostics: power ratio x1000 (999999 = capped/no competitor).
 * Reject bitmask: 1=length/rate, 2=peak invalid, 4=energy, 8=ratio,
 * 16=below band, 32=above band, 64=ambiguous Nyquist bin.
 * 0 means no rejection on a completed ordinary FFT. */
volatile uint32_t scope_fft_second_hz, scope_fft_ratio_permille;
volatile uint32_t scope_fft_reject_mask;
/* Experimental, NOT a valid frequency measurement. A Nyquist-bin peak can
 * be alternating ADC offset, a real tone, or an aliased signal.
 * 0=no candidate, 1=strong Nyquist-bin activity, 2=quality rejected. */
volatile uint32_t scope_nyquist_status, scope_nyquist_candidate_hz;
static float fft_re[FFT_MAX_N], fft_im[FFT_MAX_N];
/* Read-only Dual ADC diagnostics. Mean in 1/1000 ADC code; skew in ps.
 * Gain ratio = ADC2/ADC1 x1000; fit = explained tone power x1000. */
volatile uint32_t scope_adc_diag_seq, scope_adc_diag_status;
volatile uint32_t scope_adc_diag_mean1_mcode, scope_adc_diag_mean2_mcode;
volatile int32_t scope_adc_diag_offset_mcode, scope_adc_diag_skew_ps;
volatile uint32_t scope_adc_diag_vpp1_code, scope_adc_diag_vpp2_code;
volatile uint32_t scope_adc_diag_ref_hz, scope_adc_diag_gain_permille;
volatile uint32_t scope_adc_diag_fit1_permille, scope_adc_diag_fit2_permille;
volatile uint32_t scope_adc_diag_clipped;
static uint32_t adc_diag_last_ms;

static uint32_t timer_ticks, adc_activity_event, adc_activity_ms;
static bool redraw_wait = true;
static uint32_t last_requested_tdiv = 2000u;
volatile uint32_t scope_vdiv_mv = 500u;
volatile uint32_t scope_vref_mv = 3292u;
volatile uint32_t scope_center_mv = 1650u;
volatile uint32_t scope_snapshot_ok, scope_snapshot_rejected;
volatile uint32_t scope_frequency_hz, scope_min_mv, scope_max_mv;
volatile uint32_t scope_vpp_mv, scope_avg_mv, scope_rms_mv;
volatile uint32_t scope_duty_permille, scope_frequency_valid, scope_duty_valid;
volatile uint32_t scope_capture_samples, scope_clipped, scope_frame_rate_sps;
static volatile uint32_t adc_event;
static uint32_t snap_words[SNAP_WORDS];
static uint16_t snap[SNAP_SAMPLES];
static int16_t new_lo[SCOPE_W], new_hi[SCOPE_W];
static int16_t old_lo[SCOPE_W], old_hi[SCOPE_W];
static uint8_t old_valid[SCOPE_W], new_valid[SCOPE_W];
static uint8_t frame_valid, frame_stage;
static uint16_t frame_x;
static uint32_t frame_last_ms, last_event, frame_tdiv_ns, frame_vdiv_mv;
static char header[6][24], footer[6][24];
static char last_header[6][24], last_footer[6][24];
static uint8_t text_valid[12], text_color_sel[12];
static uint8_t text_index, text_frames;
static uint32_t saved_n, saved_rate, last_roll_w = UINT32_MAX;
/* V21: 0=legacy/free-run/shot/roll, 1=periodic subpixel point mapping,
 * 2=periodic fractional min/max bins, 3=V22 sample-point raster.
 * Trigger position is Q16 sample units. */
volatile uint32_t scope_visual_mode, scope_visual_trigger_q16;
/* V23: diagnostic state 0=V22/bypass, 1=acquired/reacquired,
 * 2=held, 3=tracking, 4=no qualified visual edge (V22 fallback).
 * Only lock_enable is writable. All others describe the completed analysis.
 * Fraction is Q16 within one sample, NOT physical trigger jitter. */
volatile uint32_t scope_visual_lock_enable=SCOPE_VISUAL_LOCK_DEFAULT;
volatile uint32_t scope_visual_lock_state, scope_visual_level_code;
volatile uint32_t scope_visual_raw_center_mv, scope_visual_phase_q16;
volatile uint32_t scope_visual_relocks, scope_visual_fallbacks;
volatile uint32_t scope_visual_changed_cols, scope_visual_changed_pixels;
volatile uint32_t scope_visual_compare_valid;
volatile uint32_t scope_visual_frame_seq;
static bool visual_lock_valid;
static uint32_t visual_lock_level, visual_lock_range, visual_lock_td;
static uint32_t visual_lock_adc_mode, visual_lock_ref;
static uint64_t visual_lock_freq;
/* V24: 0=bypass, 1=initialized, 2=held, 3=change pending, 4=recentered.
 * Only vertical_enable is writable. Center is a drawing coordinate, not AVG. */
volatile uint32_t scope_visual_vertical_enable=SCOPE_VISUAL_VERTICAL_DEFAULT;
volatile uint32_t scope_visual_vertical_state, scope_visual_vertical_hold_mv;
volatile uint32_t scope_visual_vertical_pending, scope_visual_vertical_recenters;
static bool visual_vertical_valid;
static uint32_t visual_vertical_center, visual_vertical_td, visual_vertical_ref;
static uint32_t visual_vertical_adc_mode;
static int8_t visual_vertical_direction;

static uint32_t saved_shot_span; /* 0=ordinary RUN; otherwise frozen display count */
static uint16_t grid_rows[8][SCOPE_W];
static uint8_t grid_row_id[PLOT_H];
/* One tile at a time. Patches use non-overlapping rectangles; all borrowed pixel
 * storage is held until TFT_Idle(). No full-frame framebuffer needed. */
typedef struct { uint16_t x, y, w, h; } ScopePatch;
static ScopePatch wave_patches[PLOT_H];
static uint32_t dirty_rows[PLOT_H];
static uint16_t patch_count, patch_next;
static uint16_t clean_right=SCOPE_W;
static uint32_t clean_last_ms;
volatile uint32_t scope_clean_strips, scope_clean_sweeps;
/* RUN/STOP freezes the displayed snapshot, not the ADC hardware. */
volatile uint32_t scope_running=1u, scope_selected=0u;
volatile uint32_t scope_encoder_steps, scope_encoder_invalid;
static const uint32_t vdiv_table_mv[]={50u,100u,200u,500u,1000u,2000u};
static uint8_t enc_prev;
static int8_t enc_acc;
typedef struct {uint8_t raw, stable; uint32_t changed;} ScopeButton;
static ScopeButton enc_button, run_button;
static bool control_dirty;
/* Single Shot: 0=idle, 1=armed, 2=collecting, 3=captured,
 * 4=acquisition fault or lost DMA history. V18: a longer contiguous
 * fast record is retained for analysis; the display starts at the original trigger. */
volatile uint32_t scope_single_status, scope_single_trigger_code;
volatile uint32_t scope_single_view_samples; /* requested visible samples in this shot */
volatile uint32_t scope_single_analysis_samples; /* completed analysis record, 0 until ready */
static uint16_t single_samples[SNAP_SAMPLES];
static uint32_t single_cursor, single_target, single_count, single_rate;
static uint32_t single_press_ms;
static uint16_t single_prev, single_floor, single_level, single_hyst;
static bool single_ready, single_cursor_valid, single_have_prev;
static bool single_fixed_level, single_low_seen, single_press_active, single_long_handled;
/* Auto Setup only. Status: 0=idle, 1=scanning, 2=scales selected,
 * 3=no stable frequency (original timebase restored), 4=cancelled, 5=error. */
volatile uint32_t scope_auto_status, scope_auto_step;
volatile uint64_t scope_auto_detected_millihz;
static const uint32_t auto_scan_ns[]={20000u,100000u,500000u,2000000u,
    10000000u,50000000u,200000000u,500000000u};
static uint32_t auto_old_tdiv, auto_stage_ms;
static uint64_t auto_candidate_mhz;
static uint32_t auto_last_vpp, auto_capture_count;
static bool auto_have_vpp;
/* Automatic startup; retry after a failed scan only on a new signal.
 * A manual scale adjustment disables further automatic setup until reset. */
static bool auto_manual_override, auto_retry_armed;
static uint8_t auto_signal_frames;
/* ADC diagnostic: allocate for both legacy byte-count and newer word-count HAL.
 * This probe deliberately requests 4096 units. Never enlarge the argument
 * until the actual linked-list block length has been confirmed. */
static volatile uint32_t adc_probe_buffer[ADC_PROBE_WORDS] __attribute__((aligned(4)));
/* Watch these in Live Expressions. Status: 0=not started, 1=running,
 * 2=ADC1 calibration failed, 3=ADC2 calibration failed,
 * 4=DMA start failed, 5=unexpected node length, 6=ADC/DMA error. */
volatile uint32_t adc_test_status, adc_block_bytes, adc_samples_per_block;
volatile uint32_t adc_half_count, adc_full_count, adc_error_count;
volatile uint32_t adc_hal_error, adc_dma_error, adc_rate_sps;
volatile uint32_t adc1_raw, adc2_raw, adc_raw_word, adc_bad_word;
volatile uint32_t adc1_isr, adc2_isr, adc_dma_remaining;
static uint32_t adc_rate_last_count;
/* V19: slow throughput from coherent DMA head differences (one sample/word).
 * 0=dual/not applicable, 1=warming, 2=within tolerance, 3=unverified/fault.
 * Error is absolute; observed throughput is never a frequency correction. */
volatile uint32_t scope_slow_rate_state, scope_slow_rate_error_permille;
volatile uint32_t scope_slow_rate_rejected, scope_slow_rate_window_samples;
static uint32_t slow_rate_anchor_head, slow_rate_anchor_ms;
static bool slow_rate_have_anchor;
/* Fast-rate measurement: timestamp complete DMA blocks, not foreground polls.
 * 0=uninitialized, 1=warming up, 2=DWT valid, 3=coarse tick fallback,
 * 4=rejected window, 5=slow-mode DMA-head throughput (see scope_slow_rate_state).
 * DWT timestamps use the core clock, NOT an independently calibrated clock. */
volatile uint32_t adc_rate_status, adc_rate_dwt_enabled, adc_rate_ref_hz;
volatile uint32_t adc_rate_window_us, adc_rate_window_blocks, adc_rate_rejected;
static volatile uint32_t adc_rate_irq_cycle, adc_rate_irq_ms, adc_rate_irq_half;
static uint32_t adc_rate_anchor_cycle, adc_rate_anchor_ms, adc_rate_anchor_half;
static bool adc_rate_have_anchor;
/* V14: write ONLY noise_test_start (1=start A/B, 2=cancel).
 * status: 0=idle, 1=A/TFT on, 2=draining, 3=B/TFT off, 4=done, 5=aborted.
 * error: 1=precondition, 2=ADC/settings changed, 3=TFT fault/drain timeout,
 * 4=user cancel. The display resumes automatically after either result.
 * Results are independent of ordinary Scope_Analyze() and use raw samples.
 * Each accepted window: 4096 samples; spike counts are WINDOWS, not pulses. */
typedef struct {
    uint32_t frame_count, rejected_count, missed_slots;
    uint32_t spike_count, big_spike_count, max_vpp_uv, avg_vpp_uv;
    uint32_t rms_noise_uv, avg_adc1_mcode, avg_adc2_mcode;
    uint32_t busy_frames, tft_jobs, tft_pixel_bytes;
} NoiseResult;
volatile uint32_t noise_test_start, noise_test_status, noise_test_error;
volatile uint32_t noise_elapsed_ms, noise_result_seq;
volatile uint32_t scope_render_enable=1u; /* read-only actual scheduling state */
volatile uint32_t noise_slots_per_phase=NOISE_TEST_MS/NOISE_INTERVAL_MS;
volatile NoiseResult noise_on, noise_off, noise_quiet;
/* V15: read-only. Quiet scheduling affects ordinary fast RUN captures only.
 * 0=idle, 1=settling, 2=waiting for fresh complete DMA half. */
volatile uint32_t quiet_state, quiet_frames, quiet_rejected;
static uint32_t quiet_start_ms, quiet_anchor_event;
/* V17: separate counts; V15 dual-ADC noise test retains its original meaning. */
volatile uint32_t slow_quiet_frames, slow_quiet_rejected;
static uint32_t quiet_anchor_word;
static bool quiet_clean_done; /* allow at most one pre-capture self-clean */
typedef struct { uint64_t vpp, var, sum1, sum2; } NoiseTotals;
static NoiseTotals noise_totals, quiet_totals;
static uint32_t noise_phase_ms, noise_next_slot, noise_last_event;
static uint32_t noise_jobs_start, noise_bytes_start, noise_ref;
static uint32_t noise_pending_slot; /* number of slots already attempted or skipped */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_GPDMA1_Init(void);
static void MX_ICACHE_Init(void);
static void MX_SPI1_Init(void);
static void MX_ADC1_Init(void);
static void MX_ADC2_Init(void);
static void MX_TIM6_Init(void);
static void MX_TIM7_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi)
{
    TFT_OnTxComplete(hspi);
}
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    TFT_OnError(hspi);
}
/* Scale the existing 5x7 font to 7x10 without modifying the library.
 * The tiny glyph buffer is CPU-only. */
static void UI_Text(uint16_t y0, int16_t x, int16_t y,
                    const char *s, uint16_t color)
{
    if (y >= (int)y0 + ui_canvas.h ||
        y + (int)UI_FONT_H <= (int)y0) return;
    uint16_t glyph_pixels[5u * 7u];
    GFX_Canvas glyph = {glyph_pixels, 5, 7, 5};
    char ch[2] = {0, 0};
    int32_t pos = x;
    for (; *s && pos < ui_canvas.w; ++s, pos += UI_FONT_ADVANCE)
    {
        ch[0] = *s;
        GFX_Clear(&glyph, TFT_BLACK);
        GFX_Text(&glyph, 0, 0, ch, 1, color, TFT_BLACK, false);
        for (uint32_t dy = 0; dy < UI_FONT_H; ++dy)
        {
            int32_t yy = (int32_t)y - y0 + (int32_t)dy;
            if (yy < 0 || yy >= ui_canvas.h) continue;
            uint32_t sy = (2u * dy + 1u) * 7u / (2u * UI_FONT_H);
            for (uint32_t dx = 0; dx < UI_FONT_W; ++dx)
            {
                uint32_t sx = (2u * dx + 1u) * 5u / (2u * UI_FONT_W);
                if (glyph_pixels[sy * 5u + sx] != TFT_BLACK)
                    GFX_Pixel(&ui_canvas, pos + (int32_t)dx, yy, color);
            }
        }
    }
}
static uint16_t UI_Background(int x, int y)
{
    if (y < PLOT_TOP || y > PLOT_BOTTOM) return TFT_BLACK;
    if (y == PLOT_CENTER ||
        ((y >= PLOT_CENTER - 2 && y <= PLOT_CENTER + 2) && x % 10 == 0))
        return TFT_YELLOW;
    if (x == (int)SCOPE_W / 2) return AXIS_COLOR;
    if ((((x % GRID_DX == 0) || x == (int)SCOPE_W - 1) &&
          ((y - PLOT_TOP) % 4 == 0)) ||
        (((y - PLOT_TOP) % GRID_DY == 0) && (x % 4 == 0)))
        return GRID_COLOR;
    return TFT_BLACK;
}
/* Precompute unique grid rows. At most 8 types for this grid. */
static void UI_BuildGrid(void)
{
    uint16_t row[SCOPE_W];
    unsigned used=0;
    for(int y=PLOT_TOP;y<=PLOT_BOTTOM;++y) {
        for(int x=0;x<(int)SCOPE_W;++x) row[x]=UI_Background(x,y);
        unsigned i=0;
        for(;i<used;++i) if(!memcmp(row,grid_rows[i],sizeof(row))) break;
        if(i==used) {
            if(used>=8u) { Error_Handler(); return; }
            memcpy(grid_rows[used++],row,sizeof(row));
        }
        grid_row_id[y-PLOT_TOP]=(uint8_t)i;
    }
}
static void UI_DrawStrip(uint16_t y0)
{
    for (uint16_t row = 0; row < ui_canvas.h; ++row)
    {
        uint16_t *p = ui_canvas.pixels + (uint32_t)row * ui_canvas.stride;
        int y=(int)y0+row;
        if(y>=PLOT_TOP && y<=PLOT_BOTTOM)
            memcpy(p,grid_rows[grid_row_id[y-PLOT_TOP]],SCOPE_W*sizeof(uint16_t));
        else memset(p,0,SCOPE_W*sizeof(uint16_t));
    }
    UI_Text(y0, UI_COL_LEFT, UI_ROW_TOP, "MAX: ---", TFT_YELLOW);
    UI_Text(y0, UI_COL_LEFT, UI_ROW_SECOND, "MIN: ---", TFT_CYAN);
    UI_Text(y0, UI_COL_CENTER, UI_ROW_TOP, "FRQ: ---", TFT_WHITE);
    UI_Text(y0, UI_COL_CENTER, UI_ROW_SECOND, "PER: ---", TFT_WHITE);
    UI_Text(y0, UI_COL_RIGHT, UI_ROW_TOP, "VPP: ---", TFT_YELLOW);
    UI_Text(y0, UI_COL_RIGHT, UI_ROW_SECOND, "AVG: ---", TFT_CYAN);
    UI_Text(y0, 10, 289, "DTY: ---", TFT_WHITE);
    UI_Text(y0, 10, 304, "V/DIV: ---", TFT_WHITE);
    UI_Text(y0, 205, 289, "RUN", TFT_GREEN);
    UI_Text(y0, 330, 289, "RMS: ---", TFT_WHITE);
    UI_Text(y0, 330, 304, "T/DIV: ---", TFT_YELLOW);
}
static void Scope_UI_Task(void)
{
    if (tft_begin_result != TFT_OK || ui_complete || !TFT_Idle()) return;
    if (ui_next_y >= SCOPE_H)
    {
        ui_complete = 1;
        return;
    }
    if (TFT_Width() != SCOPE_W || TFT_Height() != SCOPE_H)
    {
        ui_result = TFT_INVALID;
        return;
    }
    uint16_t remain = SCOPE_H - ui_next_y;
    ui_canvas.h = (remain < STRIP_H) ? remain : STRIP_H;
    UI_DrawStrip(ui_next_y);
    ui_result = GFX_Flush(&ui_canvas, 0, (int16_t)ui_next_y);
    if (ui_result == TFT_OK) ui_next_y += ui_canvas.h;
}
/* Acquisition and rendering are deliberately decoupled. Read only the
 * completed half. Check both the IRQ generation and DMA remaining bytes
 * before and after copy, rejecting a half if DMA has begun reusing it. */
static uint32_t ADC_Remaining(void)
{
    return handle_GPDMA1_Channel1.Instance->CBR1 & DMA_CBR1_BNDT;
}
static bool ADC_HalfSafe(uint32_t half, uint32_t rem)
{
    uint32_t mid = adc_block_bytes / 2u;
    return half == 0u ? (rem > 0u && rem <= mid) :
                       (rem > mid && rem <= adc_block_bytes);
}
static uint32_t Scope_Snapshot(void)
{
    uint32_t event = adc_event;
    if (!event || event == last_event || adc_test_status != 1u ||
        adc_block_bytes != sizeof(adc_probe_buffer)) return 0u;
    last_event = event;
    uint32_t half = event & 1u;
    uint32_t before = ADC_Remaining();
    if (!ADC_HalfSafe(half, before)) goto reject;
    __DMB();
    for (uint32_t i = 0; i < SNAP_WORDS; ++i)
        snap_words[i] = adc_probe_buffer[half * SNAP_WORDS + i];
    __DMB();
    uint32_t after = ADC_Remaining();
    if (event != adc_event || !ADC_HalfSafe(half, after) ||
        after > before || adc_test_status != 1u) goto reject;
    uint32_t mask=scope_adc_mode?0xfffff000u:0xf000f000u;
    for(uint32_t i=0;i<SNAP_WORDS;++i) if(snap_words[i]&mask) goto reject;
    for (uint32_t i = 0; i < SNAP_WORDS; ++i) {
        uint32_t v = snap_words[i];
        if (scope_adc_mode == 0u) {
            snap[2u*i] = (uint16_t)(v & 0xfffu);
            snap[2u*i+1u] = (uint16_t)((v >> 16u) & 0xfffu);
        } else {
            snap[i] = (uint16_t)(v & 0xfffu);
        }
    }
    ++scope_snapshot_ok;
    return scope_adc_mode == 0u ? SNAP_SAMPLES : SNAP_WORDS;
reject:
    ++scope_snapshot_rejected;
    return 0u;
}
/* Old-style roll: take the most recent complete screen window without waiting
 * for an entire half-buffer. Keep a guard from the DMA write head. */
static uint32_t Scope_RollSnapshot(void)
{
    if(adc_test_status!=1u || !scope_adc_mode || adc_block_bytes!=sizeof(adc_probe_buffer)) return 0u;
    uint32_t event=adc_event, before=ADC_Remaining();
    if(!before || before>adc_block_bytes || (before&3u)) return 0u;
    uint32_t w=(adc_block_bytes-before)/4u;
    if(w==last_roll_w && event==last_event) return 0u;
    last_roll_w=w;last_event=event; /* at most one attempt per write position */
    uint32_t n=(uint32_t)(((uint64_t)TIM6_CLOCK_HZ*scope_tdiv_applied_ns*12u+
        (uint64_t)timer_ticks*500000000ull)/((uint64_t)timer_ticks*1000000000ull));
    if(n<2u || n>SNAP_WORDS) return 0u;
    /* At startup, use only the completed, contiguous real samples behind
     * the guard. Unwritten slots contain UINT32_MAX (set by Scope_ArmADC).
     * The full timebase is retained by Scope_Analyze; no zero padding. */
    uint32_t end=(w+ADC_PROBE_WORDS-ROLL_GUARD_WORDS)%ADC_PROBE_WORDS;
    uint32_t valid=0u;
    while(valid<n) {
        uint32_t pos=(end+ADC_PROBE_WORDS-1u-valid)%ADC_PROBE_WORDS;
        if(adc_probe_buffer[pos]&0xfffff000u) break;
        ++valid;
    }
    if(!valid) return 0u;
    n=valid;
    uint32_t start=(end+ADC_PROBE_WORDS-n)%ADC_PROBE_WORDS;
    __DMB();
    for(uint32_t i=0;i<n;++i) snap_words[i]=adc_probe_buffer[(start+i)%ADC_PROBE_WORDS];
    __DMB();
    uint32_t after=ADC_Remaining();
    if(event!=adc_event || !after || after>before || (after&3u) ||
       (before-after)/4u>=ADC_PROBE_WORDS-n-ROLL_GUARD_WORDS || adc_test_status!=1u) goto reject;
    /* At startup the unwritten portion is UINT32_MAX, never valid ADC data. */
    for(uint32_t i=0;i<n;++i) if(snap_words[i]&0xfffff000u) goto reject;
    for(uint32_t i=0;i<n;++i) snap[i]=(uint16_t)snap_words[i];
    last_roll_w=w;last_event=event;++scope_snapshot_ok;return n;
reject:
    ++scope_snapshot_rejected;return 0u;
}
static uint32_t Code_mV(uint32_t code, uint32_t ref)
{
    return (code * ref + 2047u) / 4095u;
}
static int16_t Scope_Y(uint16_t code, uint32_t ref, uint32_t center, uint32_t div)
{
    int32_t delta = (int32_t)code*(int32_t)ref - (int32_t)center*4095;
    int32_t y = PLOT_CENTER - delta * GRID_DY / ((int32_t)div*4095);
    if (y < PLOT_TOP) y = PLOT_TOP;
    if (y > PLOT_BOTTOM) y = PLOT_BOTTOM;
    return (int16_t)y;
}
static void VoltageText(char *dst, const char *name, uint32_t mv)
{
    snprintf(dst, 24, "%s: %lu.%03luV", name,
             (unsigned long)(mv/1000u), (unsigned long)(mv%1000u));
}
static void Scope_ControlLabels(void)
{
    strcpy(footer[2],(scope_single_status==1u || scope_single_status==2u)?"SINGLE":(scope_running?"RUN":"STOP"));
    footer[3][0]='\0';
}
/* Clear history without changing the currently frozen display. */
static void Scope_FreqReset(void)
{
    freq_avg_head=0u;scope_freq_avg_count=0u;freq_avg_sum=0u;freq_avg_method=0u;
}

/* Called only once per fresh valid capture, never for V/DIV redraws. */
static void Scope_FreqUpdate(bool single_capture)
{
    uint64_t raw=scope_frequency_millihz;
    if(!scope_frequency_valid || !raw) {
        Scope_FreqReset();scope_display_frequency_millihz=0u;return;
    }
    if(single_capture) {
        Scope_FreqReset();scope_display_frequency_millihz=raw;return;
    }
    if(freq_avg_method!=scope_frequency_method) Scope_FreqReset();
    freq_avg_method=scope_frequency_method;
    uint32_t count=scope_freq_avg_count;
    if(count) {
        uint64_t mean=(freq_avg_sum+count/2u)/count;
        uint64_t diff=raw>mean?raw-mean:mean-raw;
        /* Compare against the previous average, using wide arithmetic. */
        if((uint64_t)diff*100u>(uint64_t)mean*FREQ_RESET_PERCENT) {
            Scope_FreqReset();count=0u;
        }
    }
    if(count==FREQ_AVG_FRAMES) freq_avg_sum-=freq_avg_ring[freq_avg_head];
    else ++count;
    freq_avg_ring[freq_avg_head]=raw;
    freq_avg_sum+=raw;
    freq_avg_head=(freq_avg_head+1u)%FREQ_AVG_FRAMES;
    scope_freq_avg_count=count;
    scope_display_frequency_millihz=(freq_avg_sum+count/2u)/count;
}

static void Scope_Labels(void)
{
    if (frame_valid) {
        VoltageText(header[0], "MAX", scope_max_mv);
        VoltageText(header[1], "MIN", scope_min_mv);
        VoltageText(header[4], "VPP", scope_vpp_mv);
        VoltageText(header[5], "AVG", scope_avg_mv);
        VoltageText(footer[4], "RMS", scope_rms_mv);
    } else {
        strcpy(header[0], "MAX: ---"); strcpy(header[1], "MIN: ---");
        strcpy(header[4], "VPP: ---"); strcpy(header[5], "AVG: ---");
        strcpy(footer[4], "RMS: ---");
    }
    strcpy(header[2], "FRQ: ---"); strcpy(header[3], "PER: ---");
    strcpy(footer[0], "DTY: ---");
    if (frame_valid && scope_frequency_valid && scope_display_frequency_millihz) {
        uint64_t mhz = scope_display_frequency_millihz;
        uint32_t f = (uint32_t)(((uint64_t)mhz+500u)/1000u);
        uint64_t ns = (1000000000000ull + mhz/2u)/mhz;
        if (f >= 1000000u) {
            /* Round directly from millihertz to kHz (0.001 MHz).
             * Avoid double rounding; do not modify the measured value. */
            uint64_t rounded_khz = (mhz + 500000ull) / 1000000ull;
            snprintf(header[2],24,"FRQ:%lu.%03luMHz",(unsigned long)(rounded_khz/1000ull),(unsigned long)(rounded_khz%1000ull));
        }
        else if (f >= 1000u)
            snprintf(header[2],24,"FRQ:%lu.%03lukHz",(unsigned long)(f/1000u),(unsigned long)(f%1000u));
        else snprintf(header[2],24,"FRQ:%lu.%03luHz",(unsigned long)(mhz/1000u),(unsigned long)(mhz%1000u));
        if (ns >= 1000000000ull)
            snprintf(header[3],24,"PER:%lu.%03lus",(unsigned long)(ns/1000000000ull),(unsigned long)((ns/1000000ull)%1000u));
        else if (ns >= 1000000u)
            snprintf(header[3],24,"PER:%lu.%03lums",(unsigned long)(ns/1000000u),(unsigned long)((ns/1000u)%1000u));
        else snprintf(header[3],24,"PER:%lu.%03luus",(unsigned long)(ns/1000u),(unsigned long)(ns%1000u));
    }
    /* Distinguish a spectral candidate from a measured frequency. PER and
     * the ordinary FRQ validity/average remain unavailable at Nyquist. */
    if(frame_valid && !scope_frequency_valid && scope_nyquist_status==1u) {
        uint32_t khz=(scope_nyquist_candidate_hz+500u)/1000u;
        snprintf(header[2],24,"NYQ?:%lu.%03luMHz",(unsigned long)(khz/1000u),(unsigned long)(khz%1000u));
    }
    if (frame_valid && scope_duty_valid)
        snprintf(footer[0],24,"DTY: %lu.%lu%%",(unsigned long)(scope_duty_permille/10u),(unsigned long)(scope_duty_permille%10u));
    if (frame_vdiv_mv >= 1000u)
    {
        snprintf(footer[1], 24, "V/DIV:%luV",
                 (unsigned long)(frame_vdiv_mv / 1000u));
    }
    else
    {
        snprintf(footer[1], 24, "V/DIV:%lumV",
                 (unsigned long)frame_vdiv_mv);
    }
    Scope_ControlLabels();
    if (frame_tdiv_ns >= 1000000u)
        snprintf(footer[5],24,"T/DIV:%lums",(unsigned long)(frame_tdiv_ns/1000000u));
    else snprintf(footer[5],24,"T/DIV:%luus",(unsigned long)(frame_tdiv_ns/1000u));
}
/* Bounded radix-2 FFT, foreground only. No acquisition changes or CMSIS-DSP
 * dependency. Hann window suppresses leakage; log-parabolic peak refinement
 * estimates sub-bin frequency. A spectral peak is not proof against aliasing. */
static bool Scope_FFTFrequency(uint32_t n, uint32_t rate, double *frequency)
{
    uint32_t len=FFT_MAX_N;
    while(len>n) len>>=1u;
    if(len<FFT_MIN_N || !rate) {scope_fft_reject_mask=1u;return false;}
    scope_fft_length=len;
    uint32_t sum=0u;
    for(uint32_t i=0;i<len;++i) sum+=snap[i];
    float mean=(float)sum/(float)len;
    /* Symmetric Hann using a rotation recurrence; periodically re-anchor to
     * limit float drift. Bit reversal is integrated into the input copy. */
    float angle=6.283185307179586f/(float)(len-1u);
    float wc=cosf(angle), ws=sinf(angle), c=1.0f, s=0.0f;
    uint32_t j=0u;
    for(uint32_t i=0;i<len;++i) {
        if((i&127u)==0u) {c=cosf(angle*(float)i);s=sinf(angle*(float)i);}
        fft_re[j]=((float)snap[i]-mean)*(0.5f-0.5f*c);
        fft_im[j]=0.0f;
        float next=c*wc-s*ws;s=s*wc+c*ws;c=next;
        uint32_t bit=len>>1u;
        while(bit && (j&bit)) {j^=bit;bit>>=1u;}
        j^=bit;
    }
    for(uint32_t size=2u;size<=len;size<<=1u) {
        uint32_t half=size>>1u;
        float a=-6.283185307179586f/(float)size;
        float rc=cosf(a), rs=sinf(a), wr=1.0f, wi=0.0f;
        for(uint32_t k=0;k<half;++k) {
            if((k&127u)==0u) {wr=cosf(a*(float)k);wi=sinf(a*(float)k);}
            for(uint32_t i=k;i<len;i+=size) {
                uint32_t q=i+half;
                float tr=wr*fft_re[q]-wi*fft_im[q];
                float ti=wr*fft_im[q]+wi*fft_re[q];
                float ur=fft_re[i], ui=fft_im[i];
                fft_re[i]=ur+tr;fft_im[i]=ui+ti;
                fft_re[q]=ur-tr;fft_im[q]=ui-ti;
            }
            float next=wr*rc-wi*rs;wi=wi*rc+wr*rs;wr=next;
        }
    }
    /* Search the entire positive-frequency spectrum, not merely the desired
     * high-frequency band. Reject ambiguous peaks and very weak periodicity. */
    uint32_t peak=0u;
    float maxp=0.0f,total=0.0f;
    for(uint32_t k=1u;k<=len/2u;++k) {
        float p=fft_re[k]*fft_re[k]+fft_im[k]*fft_im[k];
        fft_re[k]=p;total+=p;
        if(p>maxp) {maxp=p;peak=k;}
    }
    /* No interpolation at the real-valued Nyquist endpoint. Report only
     * a candidate, NEVER a valid input frequency. Keep the ordinary path
     * and its thresholds untouched. For this special branch use one-sided
     * energy (interior bins x2; the Nyquist endpoint x1). */
    if(peak==len/2u && maxp>0.0f && total>0.0f) {
        float main_power=maxp, weighted_total=maxp, second=0.0f;
        uint32_t second_bin=0u;
        for(uint32_t k=1u;k<peak;++k) {
            float power=2.0f*fft_re[k];
            weighted_total+=power;
            if(peak-k<=2u) main_power+=power;
            else if(power>second) {second=power;second_bin=k;}
        }
        scope_nyquist_candidate_hz=(rate+1u)/2u;
        scope_fft_peak_hz=scope_nyquist_candidate_hz; /* bin center only */
        scope_fft_second_hz=(uint32_t)(((uint64_t)second_bin*rate+len/2u)/len);
        scope_fft_quality_permille=(uint32_t)(1000.0f*main_power/weighted_total+0.5f);
        scope_fft_ratio_permille=second>0.0f ?
            (uint32_t)fminf(999999.0f,1000.0f*(maxp/second)+0.5f) : 999999u;
        uint32_t reject=64u; /* fundamentally ambiguous, always invalid */
        if(len<FFT_MAX_N) reject|=1u; /* require full diagnostic FFT */
        if(main_power<0.35f*weighted_total) reject|=4u;
        if(maxp<1.5f*second) reject|=8u;
        scope_fft_reject_mask=reject;
        scope_nyquist_status=(reject==64u)?1u:2u;
        return false;
    }
    if(peak<2u || peak>=len/2u-1u || !(maxp>0.0f) || !(total>0.0f)) {
        scope_fft_reject_mask=2u;return false;
    }
    float second=0.0f, main_power=0.0f;
    uint32_t second_bin=0u;
    for(uint32_t k=1u;k<=len/2u;++k) {
        uint32_t d=k>peak?k-peak:peak-k;
        if(d<=2u) main_power+=fft_re[k];
        else if(fft_re[k]>second) {second=fft_re[k];second_bin=k;}
    }
    scope_fft_quality_permille=(uint32_t)(1000.0f*main_power/total+0.5f);
    float l=logf(fmaxf(fft_re[peak-1u],1.0e-20f));
    float m=logf(maxp), r=logf(fmaxf(fft_re[peak+1u],1.0e-20f));
    float den=l-2.0f*m+r, delta=0.0f;
    if(den< -1.0e-6f) delta=0.5f*(l-r)/den;
    if(delta>0.5f) delta=0.5f;
    if(delta< -0.5f) delta=-0.5f;
    double hz=((double)peak+(double)delta)*(double)rate/(double)len;
    scope_fft_peak_hz=(uint32_t)(hz+0.5);
    /* At least 35% of spectral energy in the main lobe, and peak >= 1.5x
     * competing peak power. Experimental ordinary-frequency upper limit remains 0.495 Fs. */
    scope_fft_second_hz=(uint32_t)(((uint64_t)second_bin*rate+len/2u)/len);
    /* Cap before conversion; avoid division by zero and integer overflow. */
    scope_fft_ratio_permille=second>0.0f ?
        (uint32_t)fminf(999999.0f,1000.0f*(maxp/second)+0.5f) : 999999u;
    uint32_t reject=0u;
    if(main_power<0.35f*total) reject|=4u;
    if(maxp<1.5f*second) reject|=8u;
    if(hz<FFT_SWITCH_HZ) reject|=16u;
    if(hz>0.495*(double)rate) reject|=32u;
    scope_fft_reject_mask=reject;
    if(reject) return false;
    *frequency=hz;return true;
}

/* Diagnostic only: analyze the two ADC streams in the immutable snapshot.
 * No correction is applied to snap[], FFT, voltage measurements or rendering.
 * Tone fitting assumes a known single tone at the candidate frequency; a PWM
 * result is exploratory because harmonics can alias. No claim of calibration. */
typedef struct { float y, yy, yc, ys; } ScopeDiagAccum;
static void Scope_DualDiag(uint32_t n, uint32_t rate, uint32_t now)
{
    if(scope_adc_mode || n<2048u || !rate) {scope_adc_diag_status=0u;return;}
    if(scope_adc_diag_seq && (uint32_t)(now-adc_diag_last_ms)<250u) return;
    adc_diag_last_ms=now;
    const uint32_t pairs=1024u;
    uint32_t sum1=0u,sum2=0u;
    uint16_t lo1=4095u,hi1=0u,lo2=4095u,hi2=0u;
    for(uint32_t i=0;i<pairs;++i) {
        uint16_t a=snap[2u*i],b=snap[2u*i+1u];
        sum1+=a;sum2+=b;
        if(a<lo1)lo1=a;
        if(a>hi1)hi1=a;
        if(b<lo2)lo2=b;
        if(b>hi2)hi2=b;
    }
    scope_adc_diag_mean1_mcode=(sum1*1000u+pairs/2u)/pairs;
    scope_adc_diag_mean2_mcode=(sum2*1000u+pairs/2u)/pairs;
    scope_adc_diag_offset_mcode=(int32_t)scope_adc_diag_mean2_mcode-(int32_t)scope_adc_diag_mean1_mcode;
    scope_adc_diag_vpp1_code=hi1-lo1;scope_adc_diag_vpp2_code=hi2-lo2;
    scope_adc_diag_clipped=(lo1<=1u || lo2<=1u || hi1>=4094u || hi2>=4094u);
    scope_adc_diag_ref_hz=0u;scope_adc_diag_gain_permille=0u;
    scope_adc_diag_skew_ps=0;scope_adc_diag_fit1_permille=0u;scope_adc_diag_fit2_permille=0u;
    /* Use the spectral candidate even if its ratio validation failed; this
     * does not change the published frequency or make that candidate valid. */
    uint32_t f=scope_fft_peak_hz?scope_fft_peak_hz:scope_cross_frequency_hz;
    uint32_t status=1u; /* means only, including DC; no usable tone fit */
    if(f>=20000u && (double)f<0.495*(double)rate &&
       fabs((double)f-0.25*(double)rate)>0.002*(double)rate &&
       hi1-lo1>=32 && hi2-lo2>=32) {
        scope_adc_diag_ref_hz=f;
        /* Pair index has sample rate Fs/2. Use the SAME time origin for both
         * channels; their fitted phase difference contains the ADC2 delay. */
        const float pi=3.14159265358979323846f;
        float w=(float)(4.0*3.14159265358979323846*(double)f/(double)rate);
        float rc=cosf(w),rs=sinf(w),c=1.0f,s=0.0f;
        float sc=0.0f,ss=0.0f,scc=0.0f,sss=0.0f,scs=0.0f;
        ScopeDiagAccum ch[2]={{0}};
        for(uint32_t i=0;i<pairs;++i) {
            if((i&127u)==0u) {c=cosf(w*(float)i);s=sinf(w*(float)i);}
            sc+=c;ss+=s;scc+=c*c;sss+=s*s;scs+=c*s;
            for(uint32_t k=0;k<2u;++k) {
                float y=(float)snap[2u*i+k]-2048.0f;
                ch[k].y+=y;ch[k].yy+=y*y;ch[k].yc+=y*c;ch[k].ys+=y*s;
            }
            float next=c*rc-s*rs;s=s*rc+c*rs;c=next;
        }
        float inv=1.0f/(float)pairs;
        float cc=scc-sc*sc*inv,cs=scs-sc*ss*inv,ss2=sss-ss*ss*inv;
        float det=cc*ss2-cs*cs;
        if(det>0.01f*(float)pairs*(float)pairs) {
            float amp[2],phase[2],fit[2];
            for(uint32_t k=0;k<2u;++k) {
                float yc=ch[k].yc-ch[k].y*sc*inv,ys=ch[k].ys-ch[k].y*ss*inv;
                float a=(yc*ss2-ys*cs)/det,b=(ys*cc-yc*cs)/det;
                amp[k]=sqrtf(a*a+b*b);phase[k]=atan2f(-b,a);
                float var=ch[k].yy-ch[k].y*ch[k].y*inv;
                fit[k]=var>0.0f?fminf(1.0f,fmaxf(0.0f,(a*yc+b*ys)/var)):0.0f;
            }
            scope_adc_diag_fit1_permille=(uint32_t)(1000.0f*fit[0]+0.5f);
            scope_adc_diag_fit2_permille=(uint32_t)(1000.0f*fit[1]+0.5f);
            if(amp[0]>=8.0f && amp[1]>=8.0f && fit[0]>=0.50f && fit[1]>=0.50f) {
                float d=phase[1]-phase[0]-0.5f*w;
                while(d>pi)d-=2.0f*pi;
                while(d< -pi)d+=2.0f*pi;
                double skew=(double)d*1.0e12/(6.283185307179586*(double)f);
                scope_adc_diag_skew_ps=(int32_t)(skew+(skew>=0.0?0.5:-0.5));
                scope_adc_diag_gain_permille=(uint32_t)(1000.0f*amp[1]/amp[0]+0.5f);
                status=2u; /* estimate, NOT a validated calibration */
            } else status=3u; /* weak or poor fit */
        } else status=3u;
    }
    scope_adc_diag_status=status;
    ++scope_adc_diag_seq; /* publish last; don't reset fields on every frame */
}

static bool Scope_CrossConsistency(uint32_t intervals, float period,
                                   float shortest, float longest)
{
    scope_cross_intervals=intervals;
    scope_cross_jitter_permille=0u;
    scope_cross_consistent=0u;
    if(!intervals || !(period>0.0f)) return false;
    float deviation=fmaxf(fabsf(shortest-period),fabsf(longest-period));
    float jitter=1000.0f*deviation/period;
    scope_cross_jitter_permille=(uint32_t)fminf(4294967040.0f,jitter+0.5f);
    scope_cross_consistent=(intervals>=CROSS_MIN_INTERVALS &&
        jitter<=(float)CROSS_MAX_JITTER_PERMILLE)?1u:0u;
    return scope_cross_consistent!=0u;
}

/* No filtering, averaging or edits to snap[]. A midpoint timestamp is
 * provisional until the opposite hysteresis band has been held for three
 * consecutive samples. A short excursion cannot by itself change state.
 * Latest direction-appropriate midpoint crossing is used for interpolation.
 * State 0 is unknown until an initial stable band is observed. */
typedef struct {
    float first, last, shortest, longest, fall, high_sum, duty_period;
    uint32_t edges, duty_cycles;
    bool have_fall;
    uint32_t trigger;
    float trigger_frac;
    bool trigger_found;
} ScopeQualifiedCross;

static ScopeQualifiedCross Scope_QualifiedCross(uint32_t n, uint32_t mid,
                                                uint32_t h, uint32_t span)
{
    ScopeQualifiedCross q={0};
    q.shortest=1.0e30f;
    uint32_t state=0u, lo_count=0u, hi_count=0u;
    float rise_t=0.0f, fall_t=0.0f;
    bool rise_pending=false, fall_pending=false;
    for(uint32_t i=0u;i<n;++i) {
        uint32_t b=snap[i];
        lo_count=b<=mid-h ? (lo_count<CROSS_QUAL_SAMPLES?lo_count+1u:lo_count):0u;
        hi_count=b>=mid+h ? (hi_count<CROSS_QUAL_SAMPLES?hi_count+1u:hi_count):0u;
        if(i) {
            uint32_t a=snap[i-1u];
            if(state==1u && a<mid && b>=mid && b>a) {
                rise_t=(float)(i-1u)+(float)(mid-a)/(float)(b-a);
                rise_pending=true;
            }
            if(state==2u && a>mid && b<=mid && a>b) {
                fall_t=(float)(i-1u)+(float)(a-mid)/(float)(a-b);
                fall_pending=true;
            }
        }
        if(lo_count==CROSS_QUAL_SAMPLES && state!=1u) {
            if(state==2u && fall_pending && q.edges) {
                q.fall=fall_t;q.have_fall=true;
            }
            state=1u;rise_pending=false;
        }
        if(hi_count==CROSS_QUAL_SAMPLES && state!=2u) {
            if(state==1u && rise_pending) {
                float t=rise_t;
                uint32_t pos=(uint32_t)t;
                if(!q.trigger_found && pos+span<n) {
                    q.trigger=pos;q.trigger_frac=t-(float)pos;q.trigger_found=true;
                }
                if(!q.edges) q.first=t;
                else {
                    float interval=t-q.last;
                    if(interval<q.shortest)q.shortest=interval;
                    if(interval>q.longest)q.longest=interval;
                    if(q.have_fall && q.fall>q.last && q.fall<t) {
                        q.high_sum+=q.fall-q.last;q.duty_period+=interval;++q.duty_cycles;
                    }
                }
                q.last=t;++q.edges;q.have_fall=false;
            }
            state=2u;fall_pending=false;
        }
    }
    return q;
}

/* V21: piecewise-linear boundary evaluation, with every REAL sample inside
 * each pixel interval retained in the extrema. Never modify snap[]. q is
 * relative to trigger, in Q16 samples. Caller proves the last endpoint exists. */
static uint16_t Scope_VisualAt(uint32_t trigger, uint32_t q)
{
    uint32_t i=trigger+(q>>16u), f=q&65535u;
    uint32_t a=snap[i];
    if(!f) return (uint16_t)a;
    return (uint16_t)((a*(65536u-f)+(uint32_t)snap[i+1u]*f+32768u)>>16u);
}
static void Scope_VisualExtrema(uint32_t trigger,uint32_t a,uint32_t b,
                                uint16_t *lo,uint16_t *hi)
{
    uint16_t u=Scope_VisualAt(trigger,a),v=Scope_VisualAt(trigger,b);
    *lo=u<v?u:v;*hi=u>v?u:v;
    for(uint32_t i=(a+65535u)>>16u;i<=(b>>16u);++i) {
        uint16_t z=snap[trigger+i];
        if(z<*lo)*lo=z;
        if(z>*hi)*hi=z;
    }
}

/* V22: rasterize real sample vertices at their nearest pixel. For an
 * unresolved steep adjacent-sample transition only, draw the connector at
 * the midpoint of its time interval (not an estimate of physical rise time).
 * All vertices survive in their own column extrema. A resolved ramp keeps
 * its intermediate sample vertices; no signal classification or data edits.
 * Used only for validated periodic traces with at most 2 pixels/sample. */
static void Scope_VisualPut(uint32_t x, int16_t y)
{
    if(!new_valid[x]) {new_lo[x]=new_hi[x]=y;new_valid[x]=1u;}
    else {if(y<new_lo[x])new_lo[x]=y;if(y>new_hi[x])new_hi[x]=y;}
}
static uint32_t Scope_VisualPixel(uint32_t q)
{
    uint32_t x=(q+32768u)>>16u;
    return x<SCOPE_W?x:SCOPE_W-1u;
}
static uint32_t Scope_VisualDelta(uint16_t a,uint16_t b)
{
    return a>b?(uint32_t)a-b:(uint32_t)b-a;
}
static bool Scope_VisualIsolatedEdge(uint32_t i,uint32_t n)
{
    if(i<2u || i+1u>=n)return false;
    uint32_t d=Scope_VisualDelta(snap[i-1u],snap[i]);
    /* Require locally flat endpoints, so a sampled ramp or ordinary sine
     * is not converted into a series of artificial square-wave steps. */
    return d>=32u && Scope_VisualDelta(snap[i-2u],snap[i-1u])*8u<=d &&
        Scope_VisualDelta(snap[i],snap[i+1u])*8u<=d;
}
static void Scope_VisualSegment(uint32_t aq, int16_t ay, uint32_t bq, int16_t by,
                                bool isolated)
{
    uint32_t a=Scope_VisualPixel(aq),b=Scope_VisualPixel(bq),dx=b-a;
    int32_t dy=(int32_t)by-ay;
    uint32_t mag=(uint32_t)(dy<0?-dy:dy);
    Scope_VisualPut(a,ay);Scope_VisualPut(b,by);
    if(!dx)return; /* both real vertices retained in a single column */
    if(isolated && mag>=VISUAL_EDGE_MIN_DY && mag>=VISUAL_EDGE_SLOPE*dx) {
        uint32_t m=Scope_VisualPixel(aq+(bq-aq)/2u);
        if(m<a)m=a;
        if(m>b)m=b;
        for(uint32_t x=a;x<=m;++x)Scope_VisualPut(x,ay);
        for(uint32_t x=m;x<=b;++x)Scope_VisualPut(x,by);
    } else {
        /* Nearest-pixel linear path for ordinary slopes. */
        for(uint32_t x=a+1u;x<b;++x) {
            int32_t num=dy*(int32_t)(x-a);
            num+=num>=0?(int32_t)(dx/2u):-(int32_t)(dx/2u);
            Scope_VisualPut(x,(int16_t)(ay+num/(int32_t)dx));
        }
    }
}
static void Scope_VisualRaster(uint32_t n,uint32_t trigger,uint32_t phase,uint32_t span,
                               uint32_t ref,uint32_t center,uint32_t div)
{
    /* Caller proves the endpoints exist. Exact at span=240/480; Q16
     * scale error otherwise <0.008 pixel over this restricted window. */
    uint32_t scale=(SCOPE_W<<16u)/span;
    uint32_t phase_px=(uint32_t)(((uint64_t)phase*scale+32768u)>>16u);
    uint32_t end=phase+(span<<16u), aq=0u;
    bool prev_raw=false;
    int16_t ay=Scope_Y(Scope_VisualAt(trigger,phase),ref,center,div);
    memset(new_valid,0,sizeof(new_valid));
    for(uint32_t i=(phase+65535u)>>16u;i<=(end>>16u);++i) {
        uint32_t px=i*scale-phase_px;
        int16_t y=Scope_Y(snap[trigger+i],ref,center,div);
        Scope_VisualSegment(aq,ay,px,y,prev_raw && Scope_VisualIsolatedEdge(trigger+i,n));
        aq=px;ay=y;prev_raw=true;
    }
    Scope_VisualSegment(aq,ay,SCOPE_W<<16u,
                        Scope_Y(Scope_VisualAt(trigger,end),ref,center,div),false);
}

/* V23: choose a rising edge for DISPLAY only. Require sustained low/high
 * states to reject short excursions; retain the actual midpoint bracket.
 * A narrow or ambiguous pulse falls back to the untouched V22 alignment.
 * Never synthesize samples, change measurement crossings, or wait for DMA. */
static bool Scope_VisualFindTrigger(uint32_t n, uint32_t span, uint32_t level,
                                    uint32_t h, uint32_t *origin, uint32_t *phase)
{
    if(span>=n || level<h || level+h>4095u) return false;
    uint32_t low=0u,high=0u,pos=0u,frac=0u;
    bool armed=false,pending=false;
    for(uint32_t i=0u;i<n;++i) {
        uint32_t b=snap[i];
        if(b<=level-h) {
            if(low<VISUAL_LOCK_CONFIRM) ++low;
            if(low==VISUAL_LOCK_CONFIRM) {armed=true;pending=false;}
        } else low=0u;
        if(b>=level+h) {if(high<VISUAL_LOCK_CONFIRM) ++high;}
        else high=0u;
        if(i && armed) {
            uint32_t a=snap[i-1u];
            if(a<level && b>=level && b>a) {
                pos=i-1u;
                /* Integer Q16 interpolation, rounded at the actual bracket. */
                frac=((level-a)*65536u+(b-a)/2u)/(b-a);
                if(frac==65536u) {++pos;frac=0u;}
                pending=true;
            }
            if(b<=level-h) pending=false;
            if(high==VISUAL_LOCK_CONFIRM && pending) {
                if(pos+span+(frac?1u:0u)>=n) return false;
                *origin=pos;*phase=frac;return true;
            }
        }
    }
    return false;
}

/* Stable midpoint for the drawing coordinate system, not the measurement.
 * Hold small reference changes (at most one vertical pixel or 1/64 Vpp).
 * Track intermediate changes by 1/8 per fresh capture; immediately reacquire
 * for large changes, invalid levels, new scales/mode or a new frequency.
 * The recorded voltage, noise, peaks and excursions remain drawn as acquired.
 * A V/DIV redraw of a stopped frame must not advance this tracking state. */
static void Scope_VisualReset(void)
{
    visual_lock_valid=false;
    scope_visual_lock_state=0u;
    scope_visual_level_code=0u;
}
static bool Scope_VisualLock(uint32_t n,uint32_t span,uint32_t mn,uint32_t mx,
                            uint32_t td,uint32_t ref,uint32_t div,bool fresh,
                            uint32_t *trigger,uint32_t *phase,uint32_t *center)
{
    uint32_t range=mx-mn,mid=(mn+mx)/2u,h=range/16u;
    if(h<4u)h=4u;
    if(fresh) {
        if(!scope_visual_lock_enable) {Scope_VisualReset();return false;}
        uint32_t delta=mid>visual_lock_level?mid-visual_lock_level:visual_lock_level-mid;
        uint32_t rd=range>visual_lock_range?range-visual_lock_range:visual_lock_range-range;
        uint64_t f=scope_frequency_millihz;
        uint64_t fd=f>visual_lock_freq?f-visual_lock_freq:visual_lock_freq-f;
        uint32_t jump=range/8u;if(jump<16u)jump=16u;
        if(!visual_lock_valid || visual_lock_td!=td || visual_lock_ref!=ref ||
           visual_lock_adc_mode!=scope_adc_mode || delta>=jump ||
           rd>visual_lock_range/4u || fd>visual_lock_freq/20u ||
           visual_lock_level<mn+h || visual_lock_level>mx-h) {
            visual_lock_level=mid;scope_visual_lock_state=1u;
            ++scope_visual_relocks;
        } else {
            uint32_t hold=range/64u;
            uint32_t pixel=(div*4095u)/(ref*GRID_DY);
            if(hold>pixel)hold=pixel;
            if(hold<2u)hold=2u;
            if(delta<=hold) scope_visual_lock_state=2u;
            else {
                uint32_t step=(delta+VISUAL_LOCK_TRACK_DIV-1u)/VISUAL_LOCK_TRACK_DIV;
                if(mid>visual_lock_level)visual_lock_level+=step;
                else visual_lock_level-=step;
                scope_visual_lock_state=3u;
            }
        }
        visual_lock_valid=true;visual_lock_td=td;visual_lock_ref=ref;
        visual_lock_adc_mode=scope_adc_mode;visual_lock_range=range;visual_lock_freq=f;
    }
    if(!visual_lock_valid) return false;
    uint32_t t,p;
    if(!Scope_VisualFindTrigger(n,span,visual_lock_level,h,&t,&p)) {
        if(fresh) {
            Scope_VisualReset();scope_visual_lock_state=4u;
            ++scope_visual_fallbacks;
        }
        return false;
    }
    *trigger=t;*phase=p;*center=Code_mV(visual_lock_level,ref);
    scope_visual_level_code=visual_lock_level;
    return true;
}

/* V24: independent display center. A brief peak or a horizontal relock
 * must not shift the vertical reference. Keep a fixed origin inside a
 * five-pixel deadband (capped at 150 mV), then recenter only after six
 * consecutive fresh eligible captures outside it in the same direction.
 * The trace is still rendered from all original sample vertices/extrema;
 * real offset/amplitude changes remain visible relative to the held center.
 * No waiting, sample filtering, gain adjustment, or measurement changes.
 * STOP/V-DIV redraws reuse the saved reference without advancing counters. */
static void Scope_VisualVerticalReset(void)
{
    visual_vertical_valid=false;
    visual_vertical_direction=0;
    scope_visual_vertical_pending=0u;
    scope_visual_vertical_hold_mv=0u;
    scope_visual_vertical_state=0u;
}
static uint32_t Scope_VisualVertical(bool eligible,bool fresh,uint32_t raw,
                                     uint32_t legacy,uint32_t td,uint32_t ref,
                                     uint32_t div)
{
    if(!fresh) return visual_vertical_valid?visual_vertical_center:legacy;
    if(!eligible || !scope_visual_lock_enable || !scope_visual_vertical_enable) {
        Scope_VisualVerticalReset();return legacy;
    }
    uint32_t hold=(div*VISUAL_VERTICAL_HOLD_PX+GRID_DY-1u)/GRID_DY;
    if(hold<2u)hold=2u;
    if(hold>VISUAL_VERTICAL_MAX_HOLD_MV)hold=VISUAL_VERTICAL_MAX_HOLD_MV;
    scope_visual_vertical_hold_mv=hold;
    if(!visual_vertical_valid || visual_vertical_td!=td || visual_vertical_ref!=ref ||
       visual_vertical_adc_mode!=scope_adc_mode) {
        visual_vertical_valid=true;
        visual_vertical_center=raw;
        visual_vertical_td=td;visual_vertical_ref=ref;
        visual_vertical_adc_mode=scope_adc_mode;
        visual_vertical_direction=0;
        scope_visual_vertical_pending=0u;
        scope_visual_vertical_state=1u;
        return visual_vertical_center;
    }
    int32_t delta=(int32_t)raw-(int32_t)visual_vertical_center;
    if(delta<=(int32_t)hold && delta>=-(int32_t)hold) {
        visual_vertical_direction=0;scope_visual_vertical_pending=0u;
        scope_visual_vertical_state=2u;
    } else {
        int8_t direction=delta>0?1:-1;
        if(direction!=visual_vertical_direction) {
            visual_vertical_direction=direction;scope_visual_vertical_pending=0u;
        }
        if(++scope_visual_vertical_pending>=VISUAL_VERTICAL_CONFIRM_FRAMES) {
            visual_vertical_center=raw;visual_vertical_direction=0;
            scope_visual_vertical_pending=0u;
            ++scope_visual_vertical_recenters;scope_visual_vertical_state=4u;
        } else scope_visual_vertical_state=3u;
    }
    return visual_vertical_center;
}

/* shot_span=0 keeps the V17 RUN/roll behavior. For a shot, voltage stats
 * and drawing use its first shot_span real samples (pre-edge + trigger).
 * FRQ/PER and crossing-based duty use the complete contiguous record. */
static void Scope_Analyze(uint32_t n, uint32_t rate, uint32_t shot_span, bool fresh)
{
    bool visual_compare=fresh && frame_valid && !shot_span && scope_running &&
        frame_tdiv_ns==scope_tdiv_applied_ns && frame_vdiv_mv==scope_vdiv_mv &&
        scope_auto_status!=1u && !redraw_wait && noise_test_status!=3u &&
        old_valid[0] && old_valid[SCOPE_W-1u];
    uint32_t ref=scope_vref_mv, center=0u, div=scope_vdiv_mv;
    if (ref < 1000u || ref > 3600u) ref=3300u;
    if (div < 10u) div=10u;
    if (div > 3000u) div=3000u;
    frame_vdiv_mv=div;
    uint32_t td=scope_tdiv_applied_ns;
    frame_tdiv_ns=td;
    /* 12 horizontal divisions. Preserve all raw samples for measurements. */
    uint64_t span_den=scope_adc_mode?(uint64_t)timer_ticks*1000000000ull:1000000000ull;
    uint64_t span_num=(uint64_t)(scope_adc_mode?TIM6_CLOCK_HZ:rate)*td*12u;
    uint32_t span=(uint32_t)((span_num+span_den/2u)/span_den);
    if (span < 2u) span=2u;
    uint32_t full_span=span;
    if (span > n) span=n;
    if(shot_span) {
        span=shot_span<n?shot_span:n;
        full_span=span;
    }
    uint32_t voltage_n=shot_span?span:n;
    uint16_t mn=4095u, mx=0u;
    uint32_t sum=0u; uint64_t sumsq=0u;
    for (uint32_t i=0; i<voltage_n; ++i) {
        uint32_t v=snap[i];
        if (v<mn) mn=(uint16_t)v;
        if (v>mx) mx=(uint16_t)v;
        sum+=v; sumsq+=(uint64_t)v*v;
    }
    scope_min_mv=Code_mV(mn,ref); scope_max_mv=Code_mV(mx,ref);
    scope_vpp_mv=Code_mV(mx-mn,ref);
    scope_avg_mv=(uint32_t)(((uint64_t)sum*ref + (uint64_t)voltage_n*4095u/2u)/((uint64_t)voltage_n*4095u));
    scope_rms_mv=(uint32_t)(sqrtf((float)sumsq/(float)voltage_n)*(float)ref/4095.0f+0.5f);
    scope_clipped=(mn<=1u || mx>=4094u);
    /* Crossing gate uses the full analysis window, without changing the
     * published voltage statistics of the visible part of the shot. */
    for(uint32_t i=voltage_n;i<n;++i) {
        if(snap[i]<mn) mn=snap[i];
        if(snap[i]>mx) mx=snap[i];
    }
    scope_frequency_valid=0u; scope_duty_valid=0u; scope_frequency_hz=0u; scope_frequency_millihz=0u; scope_duty_permille=0u;
    scope_frequency_method=0u;scope_cross_frequency_hz=0u;
    scope_cross_intervals=scope_cross_jitter_permille=scope_cross_consistent=0u;
    scope_cross_qualified=scope_cross_raw_hz=scope_cross_raw_jitter_permille=scope_cross_raw_intervals=0u;
    scope_fft_peak_hz=0u;scope_fft_quality_permille=0u;scope_fft_length=0u;
    scope_fft_second_hz=scope_fft_ratio_permille=scope_fft_reject_mask=0u;
    scope_nyquist_status=scope_nyquist_candidate_hz=0u;
    uint32_t trigger=0u; bool trigger_found=false;
    bool roll=scope_adc_mode && td>=ROLL_MIN_TDIV_NS;
    float trigger_frac=0.0f;
    /* Midpoint crossing with hysteresis. Fast mode permits experimental
     * frequency estimates down to 2.4 samples/cycle. Slow mode retains
     * 3 samples/cycle. Neither test can exclude aliasing. */
    if ((uint32_t)(mx-mn)>=32u) {
        uint32_t mid=((uint32_t)mn+mx)/2u, h=((uint32_t)mx-mn)/16u;
        if(h<4u) h=4u;
        bool rise_armed=snap[0]<=mid-h, fall_armed=snap[0]>=mid+h;
        float first=0.0f, last=0.0f, fall=0.0f, high_sum=0.0f, duty_period=0.0f;
        uint32_t edges=0u, duty_cycles=0u; bool have_fall=false;
        float shortest=1.0e30f,longest=0.0f;
        for(uint32_t i=1u;i<n;++i) {
            uint32_t a=snap[i-1u], b=snap[i];
            if(b<=mid-h) rise_armed=true;
            if(b>=mid+h) fall_armed=true;
            if(rise_armed && a<mid && b>=mid && b>a) {
                float t=(float)(i-1u)+(float)(mid-a)/(float)(b-a);
                if (!shot_span && !roll && !trigger_found && i-1u+span<n) { trigger=i-1u; trigger_frac=t-(float)(i-1u); trigger_found=true; }
                if(!edges) first=t;
                else {
                    float interval=t-last;
                    if(interval<shortest) shortest=interval;
                    if(interval>longest) longest=interval;
                    if(have_fall && fall>last && fall<t) {
                        high_sum+=fall-last; duty_period+=interval; ++duty_cycles;
                    }
                }
                last=t; ++edges; have_fall=false; rise_armed=false;
            }
            if(fall_armed && a>mid && b<=mid && a>b) {
                float t=(float)(i-1u)+(float)(a-mid)/(float)(a-b);
                if(edges && !have_fall) { fall=t; have_fall=true; }
                fall_armed=false;
            }
        }
        if(edges>=2u && last>first) {
            float period=(last-first)/(float)(edges-1u);
            double actual_rate = scope_adc_mode ? (double)TIM6_CLOCK_HZ/(double)timer_ticks : (double)rate;
            double cross_freq=actual_rate/(double)period;
            double freq=cross_freq;
            scope_cross_frequency_hz=(uint32_t)(cross_freq+0.5);
            bool consistent=Scope_CrossConsistency(edges-1u,period,shortest,longest);
            scope_cross_raw_hz=scope_cross_frequency_hz;
            scope_cross_raw_jitter_permille=scope_cross_jitter_permille;
            scope_cross_raw_intervals=scope_cross_intervals;
            /* Preserve the original FFT decision and all already-valid crossings.
             * Recovery is deliberately restricted to inconsistent, well-sampled
             * records. Narrow legitimate pulses can fail qualification; do not
             * force a result or relax the existing consistency threshold. */
            if(!consistent && period>=CROSS_QUAL_MIN_PERIOD &&
               cross_freq<(double)FFT_SWITCH_HZ) {
                scope_cross_qualified=2u;
                ScopeQualifiedCross q=Scope_QualifiedCross(n,mid,h,span);
                if(q.edges>=CROSS_MIN_INTERVALS+1u && q.last>q.first) {
                    float qp=(q.last-q.first)/(float)(q.edges-1u);
                    float qdev=fmaxf(fabsf(q.shortest-qp),fabsf(q.longest-qp));
                    if(qp>=CROSS_QUAL_MIN_PERIOD &&
                       qdev*1000.0f<=qp*(float)CROSS_MAX_JITTER_PERMILLE) {
                        period=qp;cross_freq=actual_rate/(double)period;freq=cross_freq;
                        scope_cross_frequency_hz=(uint32_t)(cross_freq+0.5);
                        consistent=Scope_CrossConsistency(q.edges-1u,period,q.shortest,q.longest);
                        scope_cross_qualified=1u;
                        duty_cycles=q.duty_cycles;high_sum=q.high_sum;duty_period=q.duty_period;
                        if(!shot_span && !roll) {
                            trigger=q.trigger;trigger_frac=q.trigger_frac;trigger_found=q.trigger_found;
                        }
                    }
                }
            }
            bool valid=period >= (scope_adc_mode ? FREQ_MIN_PERIOD_SLOW : FREQ_MIN_PERIOD_FAST);
            if(!consistent) valid=false; /* crossing only; FFT validates independently */
            if(!scope_adc_mode && cross_freq>=FFT_SWITCH_HZ) {
                /* Do not fall back to a misleading crossing estimate when the
                 * spectral result is ambiguous. FFT uses only the copied snap. */
                valid=Scope_FFTFrequency(n,rate,&freq);
                scope_frequency_method=valid?2u:3u;
            } else if(valid) scope_frequency_method=1u;
            if(valid) {
                scope_frequency_millihz=(uint64_t)(freq*1000.0+0.5);
                scope_frequency_hz=(uint32_t)(freq+0.5);
                scope_frequency_valid=1u;
                /* Duty remains a crossing measurement; reject if FFT and
                 * crossing disagree or if either estimate has <3 samples/cycle. */
                if(period>=3.0f && actual_rate/freq>=3.0 &&
                   fabs(freq-cross_freq)<=0.01*freq && duty_cycles && duty_period>0.0f) {
                    scope_duty_permille=(uint32_t)(1000.0f*high_sum/duty_period+0.5f);
                    scope_duty_valid=1u;
                }
            }
        }
    }
    if(roll && !shot_span) trigger=n-span;
    /* Only align validated, sufficiently sampled periodic RUN/STOP frames.
     * No phase synthesis near Nyquist and no changes to Single Shot or roll.
     * Redraws use the same snapshot and produce the same plot. */
    uint32_t phase_q16=(uint32_t)(trigger_frac*65536.0f);
    bool visual_periodic=SCOPE_VISUAL_SUBSAMPLE && !shot_span && !roll &&
        trigger_found && scope_frequency_valid && scope_frequency_method==1u &&
        scope_cross_consistent && scope_frequency_millihz &&
        (double)rate*1000.0/(double)scope_frequency_millihz>=VISUAL_MIN_PERIOD;
    /* V23 changes only display origin and center, AFTER measurements.
     * For ordinary V22 fallback all existing mapping remains intact. */
    uint32_t locked_center=0u;
    bool locked=false;
    scope_visual_raw_center_mv=Code_mV(((uint32_t)mn+mx)/2u,ref);
    if(visual_periodic && scope_auto_status!=1u && noise_test_status!=3u) {
        locked=Scope_VisualLock(n,span,mn,mx,td,ref,div,fresh,
                               &trigger,&phase_q16,&locked_center);
        if(locked)trigger_frac=(float)phase_q16/65536.0f;
    } else if(fresh) Scope_VisualReset();
    scope_visual_phase_q16=trigger_found?phase_q16:0u;
    /* Last fractional endpoint requires a real following sample. */
    bool visual_bins=visual_periodic && span>=SCOPE_W &&
        trigger+span+(phase_q16?1u:0u)<n;
    bool visual_raster=SCOPE_VISUAL_EDGE_RASTER && visual_periodic &&
        span>=SCOPE_W/2u &&
        trigger+span+(phase_q16?1u:0u)<n;
    scope_visual_mode=visual_raster?3u:(visual_bins?2u:((visual_periodic && span<SCOPE_W)?1u:0u));
    scope_visual_trigger_q16=trigger_found?(trigger<<16u)+phase_q16:0u;
    /* Fixed-point bin boundary accumulator: exact total span, no per-pixel
     * 64-bit division on the new path. */
    uint32_t visual_q=phase_q16, visual_rem=0u;
    uint32_t visual_step=(span<<16u)/SCOPE_W;
    uint32_t visual_extra=(span<<16u)%SCOPE_W;
    /* Auto-center the displayed window as in the old firmware. */
    uint16_t win_min=4095u,win_max=0u;
    for(uint32_t i=trigger;i<trigger+span;++i) {
        if(snap[i]<win_min) win_min=snap[i];
        if(snap[i]>win_max) win_max=snap[i];
    }
    /* A periodic trace should not jump vertically when a partial cycle
     * enters/leaves the visible window. Use the same full-record midpoint
     * as its validated trigger. This is display centering only. */
    center=visual_periodic?Code_mV(((uint32_t)mn+mx)/2u,ref):
        Code_mV(((uint32_t)win_min+win_max)/2u,ref);
    if(locked)center=locked_center;
    /* The independent center survives horizontal relocks/fallbacks, but
     * only for validated periodic non-roll ordinary frames. Disabled = V23. */
    center=Scope_VisualVertical(visual_periodic && scope_auto_status!=1u &&
                                noise_test_status!=3u,fresh,
                                scope_visual_raw_center_mv,center,td,ref,div);
    scope_center_mv=center;
    /* Keep internal saturation diagnostic, without status text or suppressing
       normal rail-to-rail waveform measurements. */
    /* Min/max per screen column, interpolation only when more pixels than
     * samples. No averaging that could erase a narrow peak. */
    if(visual_raster) Scope_VisualRaster(n,trigger,phase_q16,span,ref,center,div);
    else for(uint32_t x=0;x<SCOPE_W;++x) {
        new_valid[x]=1u;
        if(roll && span<full_span) {
            /* Preserve the same time per pixel while filling from the right.
             * Roll mode has ~1440 samples for 480 columns. */
            uint32_t missing=full_span-span;
            uint32_t a=(uint32_t)((uint64_t)x*full_span/SCOPE_W);
            uint32_t b=(uint32_t)((uint64_t)(x+1u)*full_span/SCOPE_W);
            if(b<=missing) {new_valid[x]=0u;continue;}
            if(a<missing) a=missing;
            int16_t lo=PLOT_BOTTOM,hi=PLOT_TOP;
            for(uint32_t i=a-missing;i<b-missing;++i) {
                int16_t y=Scope_Y(snap[trigger+i],ref,center,div);
                if(y<lo) lo=y;
                if(y>hi) hi=y;
            }
            new_lo[x]=lo;new_hi[x]=hi;
            continue;
        }
        if(visual_bins) {
            uint32_t next=visual_q+visual_step;
            visual_rem+=visual_extra;
            if(visual_rem>=SCOPE_W) {++next;visual_rem-=SCOPE_W;}
            uint16_t lo,hi;
            Scope_VisualExtrema(trigger,visual_q,next,&lo,&hi);
            new_lo[x]=Scope_Y(hi,ref,center,div);
            new_hi[x]=Scope_Y(lo,ref,center,div);
            visual_q=next;
            continue;
        }
        uint32_t a=(uint32_t)((uint64_t)x*span/SCOPE_W);
        uint32_t b=(uint32_t)((uint64_t)(x+1u)*span/SCOPE_W);
        if(b<=a) b=a+1u;
        if(b>span) b=span;
        int16_t lo=PLOT_BOTTOM, hi=PLOT_TOP;
        if(span<SCOPE_W) {
            uint32_t q=(uint32_t)(((uint64_t)x*(span-1u)*65536u)/(SCOPE_W-1u));
            if(trigger_found) q+=(uint32_t)(trigger_frac*65536.0f);
            uint32_t j=q>>16u, frac=q&65535u;
            uint32_t v=snap[trigger+j];
            if(trigger+j+1u<n && (j+1u<span || trigger_found)) v=(v*(65536u-frac)+(uint32_t)snap[trigger+j+1u]*frac+32768u)>>16u;
            lo=hi=Scope_Y((uint16_t)v,ref,center,div);
        } else {
            for(uint32_t i=a;i<b;++i) {
                int16_t y=Scope_Y(snap[trigger+i],ref,center,div);
                if(y<lo) lo=y;
                if(y>hi) hi=y;
            }
        }
        new_lo[x]=lo; new_hi[x]=hi;
    }
    /* Connect disjoint column envelopes with a one-column segment. */
    for(uint32_t x=SCOPE_W-1u;x>0u;--x) {
        if(!new_valid[x] || !new_valid[x-1u]) continue;
        if(new_lo[x]>new_hi[x-1u]) new_lo[x]=new_hi[x-1u];
        else if(new_hi[x]<new_lo[x-1u]) new_hi[x]=new_lo[x-1u];
    }
    /* Compare the finished new model to the committed old TFT model.
     * This is a display-change metric, NOT a raw-signal jitter estimate.
     * Scale changes and uncommitted/noise-test frames are excluded. */
    if(fresh) {
        uint32_t cols=0u,pixels=0u;
        if(visual_compare) for(uint32_t x=0;x<SCOPE_W;++x) {
            bool a=old_valid[x]!=0u,b=new_valid[x]!=0u;
            uint32_t diff=0u;
            if(a)diff+=(uint32_t)(old_hi[x]-old_lo[x]+1);
            if(b)diff+=(uint32_t)(new_hi[x]-new_lo[x]+1);
            if(a && b) {
                int lo=old_lo[x]>new_lo[x]?old_lo[x]:new_lo[x];
                int hi=old_hi[x]<new_hi[x]?old_hi[x]:new_hi[x];
                if(hi>=lo)diff-=2u*(uint32_t)(hi-lo+1);
            }
            if(diff){++cols;pixels+=diff;}
        }
        scope_visual_changed_cols=cols;scope_visual_changed_pixels=pixels;
        scope_visual_compare_valid=visual_compare?1u:0u;
    }
    scope_capture_samples=n; scope_frame_rate_sps=rate;
    if(fresh)++scope_visual_frame_seq;
}
/* Individual text fields: avoid transferring two full-width 32px strips. */
static bool Scope_TextTask(void)
{
    static const uint16_t xs[12]={10,10,180,180,350,350,10,10,205,196,330,330};
    static const uint16_t ys[12]={4,22,4,22,4,22,289,304,289,304,289,304};
    static const uint16_t widths[12]={160,160,160,160,130,130,180,180,110,120,150,150};
    static const uint16_t colors[12]={TFT_YELLOW,TFT_CYAN,TFT_WHITE,TFT_WHITE,TFT_YELLOW,TFT_CYAN,
        TFT_WHITE,TFT_WHITE,TFT_GREEN,TFT_CYAN,TFT_WHITE,TFT_WHITE};
    while(text_index<12u) {
        uint8_t i=text_index;
        const char *str=i<6u?header[i]:footer[i-6u];
        char *last=i<6u?last_header[i]:last_footer[i-6u];
        uint8_t sel=(i==7u && scope_selected==1u)||(i==11u && scope_selected==0u)||
                    (i==8u && !scope_running);
        if(text_valid[i] && text_color_sel[i]==sel && !strcmp(str,last)) {++text_index;continue;}
        uint16_t c=sel?(i==8u?TFT_RED:TFT_YELLOW):colors[i];
        ui_canvas.w=ui_canvas.stride=widths[i];ui_canvas.h=UI_FONT_H;
        GFX_Clear(&ui_canvas,TFT_BLACK);
        UI_Text(0,0,0,str,c);
        TFT_Result r=GFX_Flush(&ui_canvas,xs[i],ys[i]);
        ui_canvas.w=ui_canvas.stride=SCOPE_W;
        if(r!=TFT_OK) return false;
        strcpy(last,str);text_valid[i]=1u;text_color_sel[i]=sel;++text_index;
        return false; /* source is borrowed until TFT_Idle() */
    }
    return true;
}
static void Scope_StartText(void)
{
    Scope_Labels();text_index=0;frame_stage=2u;control_dirty=false;
}
/* Mark only pixels whose final color actually changes. Old and new wave
 * segments are vertical spans; their XOR leaves shared green pixels intact. */
static void Scope_PlanTile(uint16_t x0, uint16_t w)
{
    memset(dirty_rows, 0, sizeof(dirty_rows));
    patch_count=patch_next=0u;
    for(uint32_t x=0;x<w;++x) {
        uint32_t i=x0+x, bit=UINT32_C(1)<<x;
        bool nv=frame_valid && new_valid[i];
        if(old_valid[i]==nv && (!nv ||
           (old_lo[i]==new_lo[i] && old_hi[i]==new_hi[i]))) continue;
        if(old_valid[i])
            for(int y=old_lo[i];y<=old_hi[i];++y) dirty_rows[y-PLOT_TOP]^=bit;
        if(nv)
            for(int y=new_lo[i];y<=new_hi[i];++y) dirty_rows[y-PLOT_TOP]^=bit;
    }
    /* Coalesce nearby rows when sending the extra unchanged pixels is cheaper
     * than launching another SPI window. Split distant old/new traces. */
    for(uint16_t y=0;y<PLOT_H;++y) {
        uint32_t mask=dirty_rows[y];
        if(!mask) continue;
        uint16_t l=(uint16_t)__builtin_ctz(mask);
        uint16_t r=(uint16_t)(31u-__builtin_clz(mask));
        uint16_t rw=(uint16_t)(r-l+1u);
        if(patch_count) {
            ScopePatch *p=&wave_patches[patch_count-1u];
            uint16_t nl=l<p->x?l:p->x;
            uint16_t pr=(uint16_t)(p->x+p->w-1u);
            uint16_t nr=r>pr?r:pr;
            uint16_t nw=(uint16_t)(nr-nl+1u), nh=(uint16_t)(y-p->y+1u);
            if((uint32_t)nw*nh <= (uint32_t)p->w*p->h+rw+PATCH_OVERHEAD_PX) {
                p->x=nl;p->w=nw;p->h=nh;continue;
            }
        }
        wave_patches[patch_count++]=(ScopePatch){l,y,rw,1u};
    }
    /* Never choose a higher estimated transfer cost than the old 12-column
     * strategy. Its bounding rectangles remain useful for dense changes. */
    ScopePatch fallback[2];
    uint16_t fallback_count=0u;
    uint32_t patch_cost=0u, fallback_cost=0u;
    for(uint16_t k=0;k<patch_count;++k)
        patch_cost+=(uint32_t)wave_patches[k].w*wave_patches[k].h+PATCH_OVERHEAD_PX;
    for(uint16_t start=0;start<w;start+=12u) {
        uint16_t width=(uint16_t)(w-start);
        if(width>12u) width=12u;
        int top=PLOT_BOTTOM,bottom=PLOT_TOP;
        bool dirty=false;
        for(uint16_t x=start;x<start+width;++x) {
            uint32_t i=x0+x;
            bool nv=frame_valid && new_valid[i];
            if(old_valid[i]==nv && (!nv ||
               (old_lo[i]==new_lo[i] && old_hi[i]==new_hi[i]))) continue;
            dirty=true;
            if(old_valid[i]) {
                if(old_lo[i]<top) top=old_lo[i];
                if(old_hi[i]>bottom) bottom=old_hi[i];
            }
            if(nv) {
                if(new_lo[i]<top) top=new_lo[i];
                if(new_hi[i]>bottom) bottom=new_hi[i];
            }
        }
        if(dirty) {
            uint16_t height=(uint16_t)(bottom-top+1);
            fallback[fallback_count++]=(ScopePatch){start,(uint16_t)(top-PLOT_TOP),width,height};
            fallback_cost+=(uint32_t)width*height+PATCH_OVERHEAD_PX;
        }
    }
    if(fallback_cost<patch_cost) {
        /* Preserve right-to-left order within the fallback tile. */
        patch_count=fallback_count;
        for(uint16_t k=0;k<fallback_count;++k)
            wave_patches[k]=fallback[fallback_count-1u-k];
    }
}

/* Submit a bounded batch. Every queued rectangle gets its own immutable
 * slice of ui_pixels. The caller runs only when TFT_Idle() is true. */
static void Scope_RenderTile(void)
{
    uint16_t w=(uint16_t)(SCOPE_W-frame_x);
    if(w>WAVE_STEP) w=WAVE_STEP;
    uint16_t x0=(uint16_t)(SCOPE_W-frame_x-w);
    if(!patch_count) Scope_PlanTile(x0,w);
    uint32_t used=0u;
    for(uint32_t jobs=0;patch_next<patch_count && jobs<TFT_QUEUE_CAPACITY;++jobs) {
        const ScopePatch *p=&wave_patches[patch_next];
        uint32_t area=(uint32_t)p->w*p->h;
        if(used+area>SCOPE_W*STRIP_H) break;
        uint16_t *pixels=&ui_pixels[used];
        for(uint32_t y=0;y<p->h;++y) {
            uint32_t yy=p->y+y;
            memcpy(pixels+y*p->w,&grid_rows[grid_row_id[yy]][x0+p->x],
                   p->w*sizeof(uint16_t));
        }
        if(frame_valid) for(uint32_t x=0;x<p->w;++x) {
            uint32_t i=x0+p->x+x;
            if(!new_valid[i]) continue;
            int top=PLOT_TOP+p->y, bottom=top+p->h-1;
            int lo=new_lo[i]>top?new_lo[i]:top;
            int hi=new_hi[i]<bottom?new_hi[i]:bottom;
            for(int y=lo;y<=hi;++y) pixels[(uint32_t)(y-top)*p->w+x]=TFT_GREEN;
        }
        wave_result=TFT_Blit((int16_t)(x0+p->x),(int16_t)(PLOT_TOP+p->y),
                             p->w,p->h,pixels,p->w);
        if(wave_result!=TFT_OK) return;
        used+=area;++patch_next;++wave_tiles;
    }
    if(patch_next<patch_count) return;
    /* All changed pixels are queued. The next tile cannot reuse the buffer
     * until the queue drains, due to Scope_Wave_Task's TFT_Idle() gate. */
    for(uint32_t i=x0;i<x0+w;++i) {
        old_valid[i]=frame_valid && new_valid[i];
        if(old_valid[i]) {old_lo[i]=new_lo[i];old_hi[i]=new_hi[i];}
    }
    patch_count=patch_next=0u;
    frame_x+=w;
}

/* Auto Setup uses only the existing timebase, ADC and validated snapshots.
 * No delays, extra peripherals, or changes to the renderer. */
static uint32_t Scope_SelectTimebase(uint32_t ns);

static uint32_t Scope_AutoVdiv(uint32_t vpp)
{
    /* Aim for <= 4 vertical divisions peak-to-peak. Leave DC/noise alone. */
    if(vpp<26u) return scope_vdiv_mv;
    for(uint32_t i=0;i<sizeof(vdiv_table_mv)/sizeof(vdiv_table_mv[0]);++i)
        if(vpp<=4u*vdiv_table_mv[i]) return vdiv_table_mv[i];
    return vdiv_table_mv[sizeof(vdiv_table_mv)/sizeof(vdiv_table_mv[0])-1u];
}


static uint32_t Scope_AutoTdiv(uint64_t mhz)
{
    if(!mhz) return auto_old_tdiv;

    uint64_t ns = (250000000000ull + mhz/2u) / mhz;

    if(ns > 500000000ull) ns = 500000000ull;
    if(ns < 2000ull) ns = 2000ull;

    uint32_t td = Scope_SelectTimebase((uint32_t)ns);

    /* Avoid insufficient periods in roll mode. */
    if(td >= ROLL_MIN_TDIV_NS && td < ns)
    {
        for(uint32_t i = 0;
            i < sizeof(tdiv_table_ns)/sizeof(tdiv_table_ns[0]);
            ++i)
        {
            if(tdiv_table_ns[i] >= ns)
                return tdiv_table_ns[i];
        }
    }

    return td;
}


static void Scope_AutoCancel(void)
{
    if(scope_auto_status!=1u) return;
    scope_tdiv_ns=auto_old_tdiv;
    scope_auto_status=4u;
    control_dirty=true;
}

static void Scope_AutoRequest(uint32_t now)
{
    scope_tdiv_ns=auto_scan_ns[scope_auto_step];
    auto_stage_ms=now;
    auto_candidate_mhz=0u;
    auto_capture_count=0u;
    control_dirty=true;
}

static void Scope_AutoStart(uint32_t now)
{
    if(auto_manual_override || scope_auto_status==1u ||
       !scope_running || !ui_complete || adc_test_status!=1u) return;
    auto_retry_armed=false;auto_signal_frames=0u;
    auto_old_tdiv=Scope_SelectTimebase(scope_tdiv_ns);
    scope_auto_step=0u;
    scope_auto_detected_millihz=0u;
    auto_have_vpp=false;auto_last_vpp=0u;
    scope_auto_status=1u;
    Scope_AutoRequest(now);
}

static void Scope_AutoNext(uint32_t now)
{
    if(scope_auto_step+1u<sizeof(auto_scan_ns)/sizeof(auto_scan_ns[0])) {
        ++scope_auto_step;
        Scope_AutoRequest(now);
    } else {
        /* A DC/aperiodic signal or an unmeasurably slow signal is not
         * assigned a guessed frequency. Keep the original horizontal scale. */
        scope_tdiv_ns=auto_old_tdiv;
        if(auto_have_vpp) scope_vdiv_mv=Scope_AutoVdiv(auto_last_vpp);
        auto_retry_armed=auto_have_vpp && auto_last_vpp<26u;
        auto_signal_frames=0u;
        scope_auto_status=3u;
        control_dirty=true;
    }
}

static void Scope_AutoTask(uint32_t now)
{
    if(auto_manual_override) return;
    if(scope_auto_status==0u) {
        if(frame_stage==0u && TFT_Idle()) Scope_AutoStart(now);
        return;
    }
    if(scope_auto_status!=1u) return;
    if(adc_test_status!=1u) {
        scope_tdiv_ns=auto_old_tdiv;scope_auto_status=5u;control_dirty=true;return;
    }
    if(!scope_running) {Scope_AutoCancel();return;}
    /* V17: up to three fresh roll windows plus one screen margin. The
     * normal roll display is not slowed by this Auto Setup-only timeout. */
    uint32_t td=auto_scan_ns[scope_auto_step];
    uint32_t timeout=2500u+(uint32_t)((uint64_t)td*48u/1000000ull);
    if((uint32_t)(now-auto_stage_ms)>=timeout) Scope_AutoNext(now);
}

static void Scope_AutoOnCapture(uint32_t n,uint32_t now)
{
    if(auto_manual_override || !scope_running || adc_test_status!=1u) return;
    if(scope_auto_status==3u) {
        /* A disconnected or flat input can become active after startup.
         * Hysteresis + two captures prevents immediate retrigger loops. */
        if(scope_tdiv_ns!=scope_tdiv_applied_ns || frame_tdiv_ns!=scope_tdiv_applied_ns) return;
        if(scope_adc_mode && frame_tdiv_ns>=ROLL_MIN_TDIV_NS) {
            if(!timer_ticks) return;
            uint64_t den=(uint64_t)timer_ticks*1000000000ull;
            uint32_t expected=(uint32_t)(((uint64_t)TIM6_CLOCK_HZ*frame_tdiv_ns*12u+den/2u)/den);
            if(n<expected) return;
        }
        if(scope_vpp_mv<26u) {auto_retry_armed=true;auto_signal_frames=0u;}
        else if(auto_retry_armed && scope_vpp_mv>=50u) {
            if(++auto_signal_frames>=2u) Scope_AutoStart(now);
        } else auto_signal_frames=0u;
        return;
    }
    if(scope_auto_status!=1u) return;
    uint32_t td=auto_scan_ns[scope_auto_step];
    if(scope_tdiv_applied_ns!=td || scope_tdiv_ns!=td || frame_tdiv_ns!=td) return;
    /* Do not make Auto Setup decisions from the partially filled roll plot. */
    if(scope_adc_mode && td>=ROLL_MIN_TDIV_NS) {
        if(!timer_ticks) return;
        uint64_t den=(uint64_t)timer_ticks*1000000000ull;
        uint32_t expected=(uint32_t)(((uint64_t)TIM6_CLOCK_HZ*td*12u+den/2u)/den);
        if(n<expected) return;
    }
    auto_have_vpp=true;auto_last_vpp=scope_vpp_mv;
    ++auto_capture_count;
    uint64_t f=scope_frequency_valid?scope_frequency_millihz:0u;
    /* Auto Setup never trusts an inconsistent crossing estimate, even in
     * dual mode. The FFT validation thresholds are unchanged. */
    if(scope_frequency_method==1u && !scope_cross_consistent) f=0u;
    /* Require more samples per period in the slower mode. This is only
     * a sanity check; software cannot rule out aliasing above Nyquist. */
    if(scope_adc_mode && f && (uint64_t)f*8u>(uint64_t)scope_timer_rate_sps*1000u) f=0u;
    if(f) {
        uint64_t prev=auto_candidate_mhz;
        uint64_t diff=prev>f?prev-f:f-prev;
        uint64_t tolerance=prev/20u+1u;
        if(prev && diff<=tolerance) {
            scope_auto_detected_millihz=(prev+f+1u)/2u;
            scope_tdiv_ns=Scope_AutoTdiv(scope_auto_detected_millihz);
            scope_vdiv_mv=Scope_AutoVdiv(scope_vpp_mv);
            scope_auto_status=2u;
            control_dirty=true;
            return;
        }
        auto_candidate_mhz=f;
    } else auto_candidate_mhz=0u;
    if(auto_capture_count>=3u) Scope_AutoNext(now);
}

/* A coherent DMA write position, expressed as a wrapping word counter.
 * The half-generation parity must agree with the hardware position: never
 * trust a position sampled across a pending half/full IRQ. */
static bool Scope_SingleHead(uint32_t *head)
{
    uint32_t e=adc_event, rem=ADC_Remaining();
    __DMB();
    if(e!=adc_event || !rem || rem>adc_block_bytes || (rem&3u) ||
       adc_block_bytes!=sizeof(adc_probe_buffer)) return false;
    uint32_t w=(adc_block_bytes-rem)/4u, generation=e>>1u;
    if((generation&1u)!=(uint32_t)(w>=SNAP_WORDS)) return false;
    *head=generation*SNAP_WORDS+(w%SNAP_WORDS);
    return true;
}
static bool Scope_SingleActive(void)
{
    return scope_single_status==1u || scope_single_status==2u || single_ready;
}
static void Scope_SingleStop(uint32_t status)
{
    scope_single_status=status;single_ready=false;single_cursor_valid=false;
    if(status!=3u) scope_single_analysis_samples=0u;
    scope_running=0u;control_dirty=true;
}
static void Scope_SingleArm(void)
{
    if(adc_test_status!=1u) {Scope_SingleStop(4u);return;}
    /* A shot uses the currently applied timebase, not a pending Auto Setup
     * request. Auto Setup cannot change the scales during a capture. */
    Scope_AutoCancel();auto_manual_override=true;
    Scope_FreqReset();
    if(scope_auto_status==0u || scope_auto_status==3u) scope_auto_status=4u;
    scope_tdiv_ns=scope_tdiv_applied_ns;last_requested_tdiv=scope_tdiv_applied_ns;
    single_ready=false;single_count=0u;single_target=0u;single_rate=0u;
    scope_single_view_samples=0u;scope_single_analysis_samples=0u;
    single_have_prev=false;single_low_seen=false;single_fixed_level=false;
    single_floor=4095u;single_level=0u;single_hyst=4u;
    scope_single_trigger_code=0u;
    /* Use the previous real waveform midpoint if it has meaningful range.
     * Otherwise detect a rise of at least 32 ADC codes from the armed baseline.
     * Do not count an edge from samples acquired before arming. */
    if(frame_valid && saved_n && frame_tdiv_ns==scope_tdiv_applied_ns) {
        uint16_t lo=4095u,hi=0u;
        uint32_t trigger_n=saved_shot_span?saved_shot_span:saved_n;
        for(uint32_t i=0;i<trigger_n;++i) {
            if(snap[i]<lo)lo=snap[i];
            if(snap[i]>hi)hi=snap[i];
        }
        if((uint32_t)(hi-lo)>=SINGLE_MIN_CODES) {
            single_fixed_level=true;single_level=(uint16_t)((lo+hi)/2u);
            single_hyst=(uint16_t)((hi-lo)/16u);
            if(single_hyst<4u)single_hyst=4u;
            scope_single_trigger_code=single_level;
        }
    }
    /* If the fast rate estimate is still warming up, begin at a fresh
     * DMA head only once the acquisition rate is usable. */
    bool rate_ready=scope_adc_mode?(scope_timer_rate_sps!=0u && timer_ticks!=0u &&
        scope_slow_rate_state==2u):
        (adc_rate_sps>=9000000u && adc_rate_sps<=10500000u);
    single_cursor_valid=rate_ready && Scope_SingleHead(&single_cursor);
    scope_running=1u;scope_single_status=1u;control_dirty=true;
}
static void Scope_SingleSample(uint16_t v)
{
    if(scope_single_status==1u) {
        bool fire=false;
        if(single_fixed_level) {
            if(v<=single_level-single_hyst)single_low_seen=true;
            fire=single_have_prev && single_low_seen && single_prev<single_level && v>=single_level;
        } else {
            if(v<single_floor)single_floor=v;
            fire=single_have_prev && (uint32_t)v>=(uint32_t)single_floor+SINGLE_MIN_CODES;
            if(fire) scope_single_trigger_code=(uint32_t)single_floor+SINGLE_MIN_CODES;
        }
        if(fire) {
            /* One real pre-edge sample, then the trigger and post-edge data. */
            single_samples[0]=single_prev;single_count=1u;scope_single_status=2u;
        }
        single_prev=v;single_have_prev=true;
    }
    if(scope_single_status==2u) {
        single_samples[single_count++]=v;
        if(single_count>=single_target) {
            scope_single_analysis_samples=single_count;
            scope_single_status=3u;single_ready=true;
            scope_running=0u;control_dirty=true;
        }
    }
}
/* Service the live DMA ring independently of the 30 ms display cadence.
 * A shot is never assembled across overwritten, missing or invalid samples. */
static void Scope_SingleTask(void)
{
    if(scope_single_status!=1u && scope_single_status!=2u)return;
    if(adc_test_status!=1u) {Scope_SingleStop(4u);return;}
    if(scope_adc_mode && scope_slow_rate_state!=2u) {
        if(scope_slow_rate_state==3u) Scope_SingleStop(4u);
        else single_cursor_valid=false; /* warm-up; acquire only after validation */
        return;
    }
    if(!single_target) {
        uint32_t rate=scope_adc_mode?scope_timer_rate_sps:adc_rate_sps;
        if(scope_adc_mode?(!rate || !timer_ticks):(rate<9000000u || rate>10500000u))return;
        uint64_t den=scope_adc_mode?(uint64_t)timer_ticks*1000000000ull:1000000000ull;
        uint64_t num=(uint64_t)(scope_adc_mode?TIM6_CLOCK_HZ:rate)*scope_tdiv_applied_ns*12u;
        uint64_t span=(num+den/2u)/den;
        if(span<2u || span>SNAP_SAMPLES) {Scope_SingleStop(4u);return;}
        scope_single_view_samples=(uint32_t)span;
        single_target=(uint32_t)span;
        if(!scope_adc_mode && single_target<SINGLE_FAST_MIN_SAMPLES)
            single_target=SINGLE_FAST_MIN_SAMPLES;
        single_rate=rate;
    }
    uint32_t head;
    if(!Scope_SingleHead(&head))return;
    if(!single_cursor_valid) {single_cursor=head;single_cursor_valid=true;return;}
    uint32_t pending=head-single_cursor;
    if(pending>=ADC_PROBE_WORDS) {Scope_SingleStop(4u);return;}
    if(pending<=SINGLE_GUARD_WORDS)return;
    uint32_t count=pending-SINGLE_GUARD_WORDS;
    if(count>SINGLE_CHUNK_WORDS)count=SINGLE_CHUNK_WORDS;
    __DMB();
    for(uint32_t i=0;i<count;++i) snap_words[i]=adc_probe_buffer[(single_cursor+i)%ADC_PROBE_WORDS];
    __DMB();
    uint32_t after;
    if(!Scope_SingleHead(&after))return; /* retry, no cursor advance */
    if(after-single_cursor>=ADC_PROBE_WORDS || adc_test_status!=1u) {Scope_SingleStop(4u);return;}
    uint32_t mask=scope_adc_mode?0xfffff000u:0xf000f000u;
    for(uint32_t i=0;i<count;++i) if(snap_words[i]&mask) {Scope_SingleStop(4u);return;}
    single_cursor+=count;
    for(uint32_t i=0;i<count && !single_ready;++i) {
        uint32_t word=snap_words[i];
        Scope_SingleSample((uint16_t)(word&0xfffu));
        if(!scope_adc_mode && !single_ready)Scope_SingleSample((uint16_t)((word>>16u)&0xfffu));
    }
}
/* Repaint one complete narrow plot strip from the committed display model.
 * Only at a frame boundary, after all borrowed buffers have drained.
 * No separate erase pass, no change to capture or measurement data. */
static bool Scope_SelfClean(uint32_t now)
{
    if(!ui_complete || frame_stage!=0u || !TFT_Idle() || control_dirty ||
       Scope_SingleActive() || (uint32_t)(now-clean_last_ms)<SELF_CLEAN_MS)
        return false;
    clean_last_ms=now; /* throttle even if submission fails */
    uint16_t w=clean_right<SELF_CLEAN_COLS?clean_right:SELF_CLEAN_COLS;
    uint16_t x0=(uint16_t)(clean_right-w);
    for(uint32_t y=0;y<PLOT_H;++y)
        memcpy(&ui_pixels[y*w],&grid_rows[grid_row_id[y]][x0],w*sizeof(uint16_t));
    for(uint32_t x=0;x<w;++x) {
        uint32_t i=x0+x;
        if(!old_valid[i]) continue;
        for(int y=old_lo[i];y<=old_hi[i];++y)
            ui_pixels[(uint32_t)(y-PLOT_TOP)*w+x]=TFT_GREEN;
    }
    if(TFT_Blit((int16_t)x0,PLOT_TOP,w,PLOT_H,ui_pixels,w)!=TFT_OK)
        return false;
    /* The main renderer must wait for TFT_Idle before reusing ui_pixels. */
    ++scope_clean_strips;
    clean_right=x0;
    if(!clean_right) {clean_right=SCOPE_W;++scope_clean_sweeps;}
    return true;
}

/* The DMA is never stopped. After the entire TFT queue drains, wait
 * for settling, then anchor to the current half-event generation.
 * Wait three subsequent half completions: two for a wholly fresh half,
 * plus one guard for an IRQ pending at the anchor.
 * The existing Scope_Snapshot() still checks DMA ownership before/after.
 * No SPI submissions are permitted while waiting in this state. */
static void Quiet_Reset(void)
{
    quiet_state=0u;
}
static bool Quiet_Ready(uint32_t now)
{
    if(!TFT_Idle()) {Quiet_Reset();return false;}
    if(quiet_state==0u) {
        quiet_start_ms=now;quiet_state=1u;return false;
    }
    if(quiet_state==1u) {
        if((uint32_t)(now-quiet_start_ms)<QUIET_SETTLE_TICKS)return false;
        quiet_anchor_event=adc_event & ~1u;
        quiet_state=2u;return false;
    }
    uint32_t generation=adc_event & ~1u;
    return (uint32_t)(generation-quiet_anchor_event)>=6u;
}
/* V17: Auto Setup roll scans wait for a complete fresh screen behind the
 * DMA guard, rather than three entire slow DMA halves. No pause of ADC or
 * busy wait. Normal manual roll keeps its previous continuous display. */
static bool Quiet_RollReady(uint32_t now)
{
    if(!TFT_Idle() || !timer_ticks) {Quiet_Reset();return false;}
    if(quiet_state==0u) {
        quiet_start_ms=now;quiet_state=1u;return false;
    }
    if(quiet_state==1u) {
        if((uint32_t)(now-quiet_start_ms)<QUIET_SETTLE_TICKS)return false;
        if(!Scope_SingleHead(&quiet_anchor_word))return false;
        quiet_state=2u;return false;
    }
    uint32_t head;
    if(!Scope_SingleHead(&head))return false;
    uint64_t den=(uint64_t)timer_ticks*1000000000ull;
    uint32_t n=(uint32_t)(((uint64_t)TIM6_CLOCK_HZ*scope_tdiv_applied_ns*12u+den/2u)/den);
    if(n<2u || n>SNAP_WORDS)return false;
    return (uint32_t)(head-quiet_anchor_word)>=n+ROLL_GUARD_WORDS;
}
static void Quiet_Record(uint32_t n);

static void Scope_Wave_Task(void)
{
    if(!ui_complete || !TFT_Idle()) {Quiet_Reset();return;}
    uint32_t now=HAL_GetTick();
    if(frame_stage==0u) {
        uint32_t rate=scope_adc_mode?scope_timer_rate_sps:adc_rate_sps,n=0u;
        bool due=(uint32_t)(now-frame_last_ms)>=FRAME_INTERVAL_MS;
        bool single_capture=single_ready;
        bool fast_due=!scope_adc_mode && scope_running && due &&
            adc_test_status==1u && rate>=9000000u && rate<=10500000u &&
            !Scope_SingleActive();
        bool slow_roll=scope_adc_mode && scope_tdiv_applied_ns>=ROLL_MIN_TDIV_NS;
        bool slow_due=scope_adc_mode && scope_running && due &&
            adc_test_status==1u && rate!=0u && scope_slow_rate_state==2u &&
            !Scope_SingleActive() && (!slow_roll || scope_auto_status==1u);
        if(!fast_due && !slow_due) {Quiet_Reset();quiet_clean_done=false;}
        if(single_ready) {
            if(adc_test_status!=1u || (scope_adc_mode && scope_slow_rate_state!=2u))
                Scope_SingleStop(4u);
            else {
                n=single_count;rate=single_rate;
                memcpy(snap,single_samples,n*sizeof(snap[0]));
                single_ready=false;control_dirty=true;
            }
        } else if(Scope_SingleActive()) {
            if(control_dirty) Scope_StartText();
            return;
        } else if(fast_due) {
            /* Keep periodic self-clean, but never interrupt a quiet window
             * and never allow repeated cleaning to starve the next capture. */
            if(quiet_state==0u && !quiet_clean_done && Scope_SelfClean(now)) {
                quiet_clean_done=true;return;
            }
            /* Prioritize this capture over further self-clean/text transfers.
             * No new TFT job may be submitted until the fresh half is copied. */
            if(!Quiet_Ready(now))return;
            uint32_t rejected_before=scope_snapshot_rejected;
            n=Scope_Snapshot();
            uint32_t rejected=scope_snapshot_rejected-rejected_before;
            quiet_rejected+=rejected;
            if(noise_test_status==1u)noise_quiet.rejected_count+=rejected;
            if(!n)return; /* retry a later complete half, no blocking wait */
            Quiet_Reset();quiet_clean_done=false;
            ++quiet_frames;
            Quiet_Record(n); /* same raw snapshot used by Scope_Analyze */
        } else if(slow_due) {
            if(quiet_state==0u && !quiet_clean_done && Scope_SelfClean(now)) {
                quiet_clean_done=true;return;
            }
            if(!(slow_roll?Quiet_RollReady(now):Quiet_Ready(now)))return;
            uint32_t rejected_before=scope_snapshot_rejected;
            n=slow_roll?Scope_RollSnapshot():Scope_Snapshot();
            slow_quiet_rejected+=scope_snapshot_rejected-rejected_before;
            if(!n)return;
            Quiet_Reset();quiet_clean_done=false;
            ++slow_quiet_frames;
        } else if(Scope_SelfClean(now)) {
            return; /* queued one strip; resume normal acquisition/render next idle */
        } else if(scope_adc_mode && scope_running && due && adc_test_status==1u &&
                  rate!=0u && scope_slow_rate_state==2u) {
            n=(scope_adc_mode && scope_tdiv_applied_ns>=ROLL_MIN_TDIV_NS)?Scope_RollSnapshot():Scope_Snapshot();
        }
        if(n) {
            if(!frame_valid) control_dirty=true;
            saved_n=n;saved_rate=rate;frame_valid=1u;redraw_wait=false;
            saved_shot_span=single_capture?scope_single_view_samples:0u;
            Scope_Analyze(n,rate,saved_shot_span,true);frame_x=0;frame_stage=1u;frame_last_ms=now;
            Scope_FreqUpdate(single_capture);
            if(!single_capture) Scope_DualDiag(n,rate,now);
            Scope_AutoOnCapture(n,now);
        } else if((redraw_wait || adc_test_status!=1u) && (frame_valid || redraw_wait)) {
            saved_n=0;saved_shot_span=0u;frame_valid=0;redraw_wait=false;
            scope_visual_mode=scope_visual_trigger_q16=0u;
            Scope_VisualReset();Scope_VisualVerticalReset();
            scope_visual_phase_q16=scope_visual_raw_center_mv=0u;
            scope_visual_changed_cols=scope_visual_changed_pixels=0u;
            scope_visual_compare_valid=0u;
            scope_frequency_valid=scope_duty_valid=0;scope_capture_samples=0;
            scope_frequency_hz=0u;scope_frequency_millihz=0u;scope_duty_permille=0u;
            scope_frequency_method=scope_cross_frequency_hz=0u;
            scope_cross_intervals=scope_cross_jitter_permille=scope_cross_consistent=0u;
            scope_cross_qualified=scope_cross_raw_hz=scope_cross_raw_jitter_permille=scope_cross_raw_intervals=0u;
            scope_fft_peak_hz=scope_fft_quality_permille=scope_fft_length=0u;
            scope_fft_second_hz=scope_fft_ratio_permille=scope_fft_reject_mask=0u;
            scope_nyquist_status=scope_nyquist_candidate_hz=0u;
            Scope_FreqReset();scope_display_frequency_millihz=0u;
            scope_adc_diag_status=0u;
            frame_tdiv_ns=scope_tdiv_applied_ns;frame_vdiv_mv=scope_vdiv_mv;
            frame_x=0;frame_stage=1u;control_dirty=true;frame_last_ms=now;
        } else if(frame_valid && saved_n && frame_vdiv_mv!=scope_vdiv_mv &&
                  frame_tdiv_ns==scope_tdiv_applied_ns) {
            Scope_Analyze(saved_n,saved_rate,saved_shot_span,false);frame_x=0;frame_stage=1u;control_dirty=true;
            if(!scope_frequency_valid) {Scope_FreqReset();scope_display_frequency_millihz=0u;}
        } else {
            if(control_dirty) Scope_StartText();
            return;
        }
    }
    if(frame_stage==2u) {
        if(Scope_TextTask()) frame_stage=0u;
        return;
    }
    if(frame_x>=SCOPE_W) {
        ++wave_sweeps;
        if(control_dirty || (++text_frames%TEXT_EVERY_FRAMES)==0u || !text_valid[0]) Scope_StartText();
        else frame_stage=0u;
        return;
    }
    Scope_RenderTile();
}
/* Enable the Cortex-M cycle counter when available, without resetting its
 * value (the debugger may also use it). No extra timer or IRQ required. */
static void ADC_RateClockInit(void)
{
    adc_rate_ref_hz=SystemCoreClock;
    adc_rate_dwt_enabled=0u;
#if defined(DWT) && defined(DWT_CTRL_CYCCNTENA_Msk) && defined(DWT_CTRL_NOCYCCNT_Msk) && defined(CoreDebug) && defined(CoreDebug_DEMCR_TRCENA_Msk)
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    __DSB(); __ISB();
    if(!(DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk)) {
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
        __DSB(); __ISB();
        uint32_t a=DWT->CYCCNT;
        __NOP(); __NOP(); __NOP(); __NOP();
        if(DWT->CYCCNT!=a) adc_rate_dwt_enabled=1u;
    }
#endif
}
static inline uint32_t ADC_RateCycles(void)
{
#if defined(DWT) && defined(DWT_CTRL_CYCCNTENA_Msk)
    return adc_rate_dwt_enabled ? DWT->CYCCNT : 0u;
#else
    return 0u;
#endif
}
/* IRQ callbacks publish completion only; timestamp is a register read.
 * No division, FFT, rendering, or waiting in IRQ. */
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1) { ++adc_half_count; __DMB(); adc_event = (adc_event + 2u) & ~1u; }
}
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1) {
        if(!scope_adc_mode) {
            adc_rate_irq_cycle=ADC_RateCycles();
            adc_rate_irq_ms=HAL_GetTick();
            adc_rate_irq_half=adc_half_count;
            __DMB();
        }
        ++adc_full_count; __DMB(); adc_event = ((adc_event + 2u) & ~1u) | 1u;
    }
}
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1 || hadc->Instance == ADC2) {
        ++adc_error_count;
        adc_hal_error = HAL_ADC_GetError(hadc);
        adc_test_status = 6u;
        adc_rate_sps = 0u;
    }
}
/* Nearest supported 1-2-5 timebase; no unbounded input arithmetic. */
static uint32_t Scope_SelectTimebase(uint32_t ns)
{
    uint32_t best=tdiv_table_ns[0];
    for (uint32_t i=1; i<sizeof(tdiv_table_ns)/sizeof(tdiv_table_ns[0]); ++i) {
        uint32_t x=tdiv_table_ns[i];
        uint32_t d=ns>x?ns-x:x-ns, old=ns>best?ns-best:best-ns;
        if (d<old) best=x;
    }
    return best;
}
/* TIM6 trigger period: target ~1440 samples over 12 horizontal divisions.
 * Both PSC and ARR are 16-bit. No timer interrupt is needed. */
static void Scope_TimerDivisors(uint32_t td, uint32_t *psc, uint32_t *arr)
{
    uint64_t den=(uint64_t)TIMER_SPAN_SAMPLES*1000000000ull;
    uint32_t ticks=(uint32_t)(((uint64_t)TIM6_CLOCK_HZ*td*12u+den/2u)/den);
    if(ticks<SLOW_MIN_TIMER_TICKS) ticks=SLOW_MIN_TIMER_TICKS;
    uint32_t p=(ticks+65535u)/65536u;
    uint32_t a=(ticks+p/2u)/p;
    if(a<1u) a=1u;
    if(a>65536u) a=65536u;
    *psc=p-1u; *arr=a-1u;
}
static void Scope_TimerPrepare(uint32_t td)
{
    uint32_t p,a; Scope_TimerDivisors(td,&p,&a);
    scope_timer_psc=p; scope_timer_arr=a;
    timer_ticks=(p+1u)*(a+1u);
    scope_timer_rate_sps=(TIM6_CLOCK_HZ+timer_ticks/2u)/timer_ticks;
    /* Timer is stopped and ADC not armed: UG cannot produce a stray sample. */
    TIM6->PSC=p; TIM6->ARR=a; TIM6->EGR=TIM_EGR_UG;
    TIM6->SR=0u; TIM6->CNT=0u;
}
static HAL_StatusTypeDef Scope_ADCConfigure(bool slow)
{
    ADC_ChannelConfTypeDef c={0}; ADC_MultiModeTypeDef mm={0};
    hadc1.Init.ContinuousConvMode=slow?DISABLE:ENABLE;
    hadc1.Init.ExternalTrigConv=slow?ADC_EXTERNALTRIG_T6_TRGO:ADC_SOFTWARE_START;
    hadc1.Init.ExternalTrigConvEdge=slow?ADC_EXTERNALTRIGCONVEDGE_RISING:ADC_EXTERNALTRIGCONVEDGE_NONE;
    if(HAL_ADC_Init(&hadc1)!=HAL_OK) return HAL_ERROR;
    c.Channel=ADC_CHANNEL_1; c.Rank=ADC_REGULAR_RANK_1;
    c.SamplingTime=slow?ADC_SAMPLETIME_12CYCLES_5:ADC_SAMPLETIME_2CYCLES_5;
    c.SingleDiff=ADC_SINGLE_ENDED; c.OffsetNumber=ADC_OFFSET_NONE; c.Offset=0;
    if(HAL_ADC_ConfigChannel(&hadc1,&c)!=HAL_OK) return HAL_ERROR;
    mm.Mode=slow?ADC_MODE_INDEPENDENT:ADC_DUALMODE_INTERL;
    mm.DMAAccessMode=ADC_DMAACCESSMODE_12_10_BITS;
    mm.TwoSamplingDelay=ADC_TWOSAMPLINGDELAY_5CYCLES;
    return HAL_ADCEx_MultiModeConfigChannel(&hadc1,&mm);
}
static bool Scope_ArmADC(bool slow)
{
    Quiet_Reset();quiet_clean_done=false;
    adc_event=0u; last_event=0u; last_roll_w=UINT32_MAX; adc_activity_event=0u;
    adc_rate_sps=0u; adc_block_bytes=0u; adc_samples_per_block=0u;
    adc_bad_word=0u; adc1_raw=0u; adc2_raw=slow?UINT32_MAX:0u;
    for(uint32_t i=0;i<ADC_PROBE_WORDS;++i) adc_probe_buffer[i]=UINT32_MAX;
    __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_OVR);
    __HAL_ADC_CLEAR_FLAG(&hadc2, ADC_FLAG_OVR);
    adc_rate_last_count=adc_full_count;
    adc_rate_have_anchor=false;
    adc_rate_status=1u;adc_rate_window_us=0u;adc_rate_window_blocks=0u;
    slow_rate_have_anchor=false;
    slow_rate_anchor_ms=adc_activity_ms=HAL_GetTick();
    slow_rate_anchor_head=0u;
    scope_slow_rate_state=slow?1u:0u;
    scope_slow_rate_error_permille=scope_slow_rate_window_samples=0u;
    HAL_StatusTypeDef st=slow ? HAL_ADC_Start_DMA(&hadc1,(uint32_t*)adc_probe_buffer,ADC_PROBE_WORDS) :
        HAL_ADCEx_MultiModeStart_DMA(&hadc1,(uint32_t*)adc_probe_buffer,ADC_PROBE_WORDS);
    if(st!=HAL_OK) {adc_test_status=4u; return false;}
    adc_block_bytes=Node_GPDMA1_Channel1.LinkRegisters[NODE_CBR1_DEFAULT_OFFSET]&DMA_CBR1_BNDT;
    if(adc_block_bytes!=sizeof(adc_probe_buffer)) {
        adc_test_status=5u;
        if(slow) (void)HAL_ADC_Stop_DMA(&hadc1);
        else (void)HAL_ADCEx_MultiModeStop_DMA(&hadc1);
        return false;
    }
    adc_samples_per_block=adc_block_bytes/(slow?4u:2u);
    if(adc_error_count) {adc_test_status=6u;return false;}
    adc_test_status=1u;
    if(slow && HAL_TIM_Base_Start(&htim6)!=HAL_OK) {
        adc_test_status=4u; scope_mode_error=5u;
        (void)HAL_ADC_Stop_DMA(&hadc1); return false;
    }
    return true;
}
static void ADC_Probe_Start(void)
{
    if(HAL_ADCEx_Calibration_Start(&hadc1,ADC_SINGLE_ENDED)!=HAL_OK) {adc_test_status=2u;return;}
    if(HAL_ADCEx_Calibration_Start(&hadc2,ADC_SINGLE_ENDED)!=HAL_OK) {adc_test_status=3u;return;}
    (void)Scope_ArmADC(false);
}
/* HAL stop/init/calibration are bounded synchronous calls ONLY on a user
 * timebase change crossing acquisition modes (or a timer rate change).
 * Acquisition/rendering stay non-blocking in steady state. No IRQ masking. */
static void Scope_Timebase_Task(void)
{
    uint32_t req=scope_tdiv_ns;
    if(Scope_SingleActive() || !scope_running || req==last_requested_tdiv || frame_stage!=0u || !TFT_Idle() || adc_test_status!=1u) return;
    last_requested_tdiv=req;
    uint32_t td=Scope_SelectTimebase(req);
    if(td==scope_tdiv_applied_ns) return;
    Scope_FreqReset();
    Quiet_Reset();
    bool slow=td>FAST_MAX_TDIV_NS, was_slow=scope_adc_mode!=0u;
    if(!slow && !was_slow) {scope_tdiv_applied_ns=td;redraw_wait=true;control_dirty=true;return;}
    adc_test_status=0u; redraw_wait=true; scope_mode_error=0u;
    if(was_slow && HAL_TIM_Base_Stop(&htim6)!=HAL_OK) {scope_mode_error=1u;goto fault;}
    if((was_slow?HAL_ADC_Stop_DMA(&hadc1):HAL_ADCEx_MultiModeStop_DMA(&hadc1))!=HAL_OK) {
        scope_mode_error=1u;goto fault;
    }
    if(slow!=was_slow) {
        if(Scope_ADCConfigure(slow)!=HAL_OK) {scope_mode_error=2u;goto fault;}
        if(HAL_ADCEx_Calibration_Start(&hadc1,ADC_SINGLE_ENDED)!=HAL_OK) {scope_mode_error=3u;goto fault;}
        if(!slow && HAL_ADCEx_Calibration_Start(&hadc2,ADC_SINGLE_ENDED)!=HAL_OK) {scope_mode_error=3u;goto fault;}
    }
    if(slow) Scope_TimerPrepare(td);
    else {scope_timer_rate_sps=0u;timer_ticks=0u;}
    scope_adc_mode=slow?1u:0u; scope_tdiv_applied_ns=td;
    if(!Scope_ArmADC(slow)) {if(!scope_mode_error) scope_mode_error=4u;goto fault;}
    ++scope_mode_changes;
    return;
fault:
    (void)HAL_TIM_Base_Stop(&htim6);
    if(adc_test_status==0u || adc_test_status==1u) adc_test_status=6u;
    adc_rate_sps=0u;
}
/* Full quadrature decoder. Illegal two-bit transitions reset the partial step. */
static void Scope_EncoderStep(int direction)
{
    ++scope_encoder_steps;
    if(Scope_SingleActive()) return; /* lock scales until shot completes/cancels */
    auto_manual_override=true;
    Scope_AutoCancel(); /* manual adjustment overrides a running search */
    if(scope_auto_status==0u || scope_auto_status==3u) scope_auto_status=4u;
    uint32_t sel=scope_selected;
    if(!scope_running && sel==0u) return; /* frozen timebase remains truthful */
    const uint32_t *table=sel==0u?tdiv_table_ns:vdiv_table_mv;
    uint32_t count=sel==0u?sizeof(tdiv_table_ns)/sizeof(tdiv_table_ns[0]):sizeof(vdiv_table_mv)/sizeof(vdiv_table_mv[0]);
    uint32_t val=sel==0u?scope_tdiv_ns:scope_vdiv_mv,best=0u;
    for(uint32_t i=1;i<count;++i) {
        uint32_t a=val>table[i]?val-table[i]:table[i]-val;
        uint32_t b=val>table[best]?val-table[best]:table[best]-val;
        if(a<b)best=i;
    }
    int idx=(int)best+direction;
    if(idx<0)idx=0;
    if(idx>=(int)count)idx=(int)count-1;
    if(sel==0u)scope_tdiv_ns=table[idx];else scope_vdiv_mv=table[idx];
    control_dirty=true;
}
static void Scope_EncoderAB(uint8_t ab)
{
    static const int8_t q[16]={0,-1,1,0,1,0,0,-1,-1,0,0,1,0,1,-1,0};
    uint8_t old=enc_prev; enc_prev=ab;
    if(old==ab) return;
    if((old^ab)==3u) {enc_acc=0;++scope_encoder_invalid;return;}
    enc_acc+=q[(old<<2)|ab];
    if(enc_acc>=ENC_EDGES_PER_STEP) {enc_acc=0;Scope_EncoderStep(ENC_DIRECTION);}
    else if(enc_acc<=-ENC_EDGES_PER_STEP) {enc_acc=0;Scope_EncoderStep(-ENC_DIRECTION);}
}
/* Return 1 on debounced press, 2 on release. Active-low inputs. */
static uint8_t Scope_Button(ScopeButton *b,uint8_t pressed,uint32_t now)
{
    if(pressed!=b->raw) {b->raw=pressed;b->changed=now;}
    if(b->stable==b->raw || (uint32_t)(now-b->changed)<BUTTON_DEBOUNCE_MS) return 0u;
    b->stable=b->raw;
    if(b->stable) return 1u;
    return 2u;
}
static void Scope_ControlsInit(void)
{
    uint32_t pins=GPIOB->IDR, now=HAL_GetTick();
    enc_prev=(uint8_t)((pins>>3)&3u);enc_acc=0;
    enc_button.raw=enc_button.stable=(pins&GPIO_PIN_5)==0u;
    run_button.raw=run_button.stable=(pins&GPIO_PIN_7)==0u;
    enc_button.changed=now;run_button.changed=now;
}
static void Scope_ControlsTask(void)
{
    uint32_t pins=GPIOB->IDR,now=HAL_GetTick();
    Scope_EncoderAB((uint8_t)((pins>>3)&3u));
    if(Scope_Button(&enc_button,(pins&GPIO_PIN_5)==0u,now)==1u) {
        scope_selected^=1u;control_dirty=true;
    }
    uint8_t pb=Scope_Button(&run_button,(pins&GPIO_PIN_7)==0u,now);
    if(pb==1u) {single_press_active=true;single_long_handled=false;single_press_ms=now;}
    if(single_press_active && run_button.stable && run_button.raw && !single_long_handled &&
       (uint32_t)(now-single_press_ms)>=SINGLE_HOLD_MS) {
        single_long_handled=true;Scope_SingleArm();
    }
    if(pb==2u && single_press_active) {
        single_press_active=false;
        if(!single_long_handled) {
            if(Scope_SingleActive()) Scope_SingleStop(0u);
            else {
                Scope_AutoCancel();scope_single_status=0u;
                scope_running=!scope_running;control_dirty=true;
                if(scope_running) {last_event=adc_event;last_roll_w=UINT32_MAX;Scope_FreqReset();Scope_VisualReset();}
            }
        }
    }
}
/* Work on a coherent pair of IRQ stamps. If an interrupt publishes another
 * block during the read, retry on the next poll rather than mask interrupts.
 * Only differences between completed blocks enter the estimator. */
static void ADC_FastRateTask(void)
{
    uint32_t count=adc_full_count;
    __DMB();
    uint32_t cycle=adc_rate_irq_cycle, tick=adc_rate_irq_ms, half=adc_rate_irq_half;
    __DMB();
    if(count!=adc_full_count || count==adc_rate_last_count) return;
    if(!adc_rate_have_anchor) {
        adc_rate_have_anchor=true;
        goto reanchor;
    }
    uint32_t elapsed=tick-adc_rate_anchor_ms;
    uint32_t min_ms=adc_rate_dwt_enabled?1000u:4000u;
    uint32_t max_ms=adc_rate_dwt_enabled?4000u:8000u;
    if(elapsed<min_ms) return;
    uint32_t blocks=count-adc_rate_last_count;
    uint32_t cycles=cycle-adc_rate_anchor_cycle; /* unsigned wrap safe */
    uint64_t samples=(uint64_t)blocks*adc_samples_per_block;
    uint64_t estimate=0u;
    uint32_t us=0u;
    bool valid=elapsed<=max_ms && blocks!=0u &&
        half-adc_rate_anchor_half==blocks && adc_rate_ref_hz!=0u;
    if(valid && adc_rate_dwt_enabled) {
        /* Coarse independent-of-DWT sanity check for stopped/reset counters.
         * HAL tick is only a guard; it is not used in the rate calculation. */
        uint64_t expected=((uint64_t)adc_rate_ref_hz*elapsed)/1000u;
        uint64_t diff=cycles>expected?(uint64_t)cycles-expected:expected-cycles;
        uint64_t tolerance=(uint64_t)adc_rate_ref_hz/100u; /* 10 ms */
        valid=cycles!=0u && diff<=tolerance;
        if(valid) {
            estimate=(samples*adc_rate_ref_hz+cycles/2u)/cycles;
            us=(uint32_t)(((uint64_t)cycles*1000000u+adc_rate_ref_hz/2u)/adc_rate_ref_hz);
        }
    } else if(valid) {
        /* Explicitly marked fallback: 4 s window reduces tick quantization.
         * Still timestamped at the same DMA event, not in the main loop. */
        estimate=(samples*1000u+elapsed/2u)/elapsed;
        us=elapsed*1000u;
    }
    if(valid && estimate>=9000000u && estimate<=10500000u) {
        adc_rate_sps=(uint32_t)estimate;
        adc_rate_window_us=us;adc_rate_window_blocks=blocks;
        adc_rate_status=adc_rate_dwt_enabled?2u:3u;
    } else {
        /* Do not substitute a guessed 10 MSPS or publish a bad estimate. */
        adc_rate_sps=0u;adc_rate_status=4u;++adc_rate_rejected;
        adc_rate_window_us=0u;adc_rate_window_blocks=0u;
    }
reanchor:
    adc_rate_last_count=count;adc_rate_anchor_cycle=cycle;
    adc_rate_anchor_ms=tick;adc_rate_anchor_half=half;
}
/* Report a failed throughput window without stopping ADC or locking timebase.
 * In RUN clear the untrustworthy frame; a later good window can recover.
 * STOP retains the previously acquired historical frame. */
static void ADC_SlowRateReject(void)
{
    if(scope_slow_rate_state!=3u && (scope_running || Scope_SingleActive())) {
        redraw_wait=true; control_dirty=true; Quiet_Reset();
    }
    scope_slow_rate_state=3u;
    ++scope_slow_rate_rejected;
}

/* Compare against the exact timer ratio, not rounded samples/second.
 * A mean throughput check cannot prove every individual trigger was accepted. */
static bool ADC_SlowRateMatches(uint32_t samples, uint32_t elapsed,
                                uint32_t ticks, uint32_t *error_permille)
{
    if(!elapsed || !ticks) { *error_permille=UINT32_MAX; return false; }
    uint64_t expected=(uint64_t)TIM6_CLOCK_HZ*elapsed;
    uint64_t observed=(uint64_t)samples*ticks*1000u;
    uint64_t diff=observed>expected?observed-expected:expected-observed;
    /* Divide before multiplying in pathological counter-wrap cases. */
    if(diff>expected*4u) { *error_permille=UINT32_MAX; return false; }
    *error_permille=(uint32_t)((diff*1000u+expected/2u)/expected);
    return diff*1000u<=expected*SLOW_RATE_TOL_PERMILLE;
}

/* Poll every 100 ms in the existing foreground task. A DMA head window works
 * even at 240 SPS; unlike block counts it does not wait 17 seconds for a block.
 * HAL tick measures the window (not the waveform sample timebase). */
static void ADC_SlowRateTask(void)
{
    uint32_t tick=HAL_GetTick(), head;
    if(!Scope_SingleHead(&head) || tick!=HAL_GetTick()) {
        if((uint32_t)(tick-slow_rate_anchor_ms)>SLOW_RATE_MAX_WINDOW_MS) {
            adc_rate_sps=0u; adc_rate_status=4u;
            adc_rate_window_us=adc_rate_window_blocks=0u;
            scope_slow_rate_error_permille=UINT32_MAX;
            scope_slow_rate_window_samples=0u;
            ADC_SlowRateReject(); slow_rate_have_anchor=false; slow_rate_anchor_ms=tick;
        }
        return;
    }
    if(!slow_rate_have_anchor) {
        slow_rate_have_anchor=true;
        slow_rate_anchor_head=head;slow_rate_anchor_ms=tick;
        return;
    }
    uint32_t elapsed=tick-slow_rate_anchor_ms;
    if(elapsed<SLOW_RATE_WINDOW_MS)return;
    uint32_t samples=head-slow_rate_anchor_head;
    slow_rate_anchor_head=head;slow_rate_anchor_ms=tick;
    uint32_t error=UINT32_MAX;
    bool usable=elapsed<=SLOW_RATE_MAX_WINDOW_MS && timer_ticks &&
        samples<=(uint64_t)SLOW_MAX_RATE_SPS*elapsed/1000u+SLOW_MAX_RATE_SPS/10u;
    bool matches=usable && ADC_SlowRateMatches(samples,elapsed,timer_ticks,&error);
    scope_slow_rate_error_permille=error;
    scope_slow_rate_window_samples=usable?samples:0u;
    adc_rate_sps=usable?(uint32_t)(((uint64_t)samples*1000u+elapsed/2u)/elapsed):0u;
    adc_rate_window_us=usable?elapsed*1000u:0u;
    adc_rate_window_blocks=0u; /* head-based, not complete-block measurement */
    adc_rate_status=usable?5u:4u;
    if(matches) scope_slow_rate_state=2u;
    else ADC_SlowRateReject();
}

static void ADC_Probe_Task(void)
{
    static uint32_t poll_tick;
    uint32_t now=HAL_GetTick();
    if((uint32_t)(now-poll_tick)<100u) return;
    poll_tick=now;
    adc1_isr=ADC1->ISR; adc2_isr=ADC2->ISR;
    adc_dma_remaining=ADC_Remaining();
    adc_dma_error=HAL_DMA_GetError(&handle_GPDMA1_Channel1);
    if(adc_error_count || adc_dma_error || (adc1_isr&ADC_FLAG_OVR) ||
       (!scope_adc_mode && (adc2_isr&ADC_FLAG_OVR))) {
        if(adc_test_status!=6u) redraw_wait=true;
        adc_test_status=6u;adc_rate_sps=0u;
        if(scope_adc_mode) TIM6->CR1 &= ~TIM_CR1_CEN;
        return;
    }
    if(adc_test_status!=1u) return;
    uint32_t e=adc_event;
    if(e!=adc_activity_event) {adc_activity_event=e;adc_activity_ms=now;}
    /* Slow acquisition needs seconds per half at 500 ms/div. */
    uint32_t timeout=scope_adc_mode? (uint32_t)(((uint64_t)SNAP_WORDS*timer_ticks*3000u)/TIM6_CLOCK_HZ)+500u : 1500u;
    if((uint32_t)(now-adc_activity_ms)>timeout) {
        adc_test_status=6u;adc_rate_sps=0u;redraw_wait=true;
        if(scope_adc_mode) TIM6->CR1 &= ~TIM_CR1_CEN;
        return;
    }
    if(!scope_adc_mode) ADC_FastRateTask();
    else ADC_SlowRateTask();
    if(e) {
        uint32_t word=adc_probe_buffer[(e&1u)?SNAP_WORDS:0u];
        adc_raw_word=word;
        adc_bad_word=(word&(scope_adc_mode?0xfffff000u:0xf000f000u))!=0u;
        adc1_raw=word&0xfffu;adc2_raw=scope_adc_mode?UINT32_MAX:(word>>16u)&0xfffu;
    }
}
/* V14: copy the same completed half in both A/B phases, WITHOUT a TFT_Idle
 * gate. This avoids systematically excluding SPI-active acquisition windows.
 * snap_words is foreground scratch; normal rendering borrows ui_pixels only.
 * Do not change snap[] in phase A, or disturb last_event of the normal scope. */
static bool Noise_Copy(void)
{
    uint32_t event=adc_event;
    if(!event || event==noise_last_event || scope_adc_mode ||
       adc_test_status!=1u || adc_block_bytes!=sizeof(adc_probe_buffer)) return false;
    noise_last_event=event;
    uint32_t half=event&1u, before=ADC_Remaining();
    if(!ADC_HalfSafe(half,before)) return false;
    __DMB();
    for(uint32_t i=0;i<SNAP_WORDS;++i)
        snap_words[i]=adc_probe_buffer[half*SNAP_WORDS+i];
    __DMB();
    uint32_t after=ADC_Remaining();
    if(event!=adc_event || !ADC_HalfSafe(half,after) || after>before ||
       adc_test_status!=1u) return false;
    for(uint32_t i=0;i<SNAP_WORDS;++i)
        if(snap_words[i]&0xf000f000u) return false;
    return true;
}

static bool Noise_Active(void)
{
    return noise_test_status>=1u && noise_test_status<=3u;
}

static bool Noise_ADCReady(void)
{
    return adc_test_status==1u && scope_adc_mode==0u && adc_rate_status==2u &&
        adc_rate_sps>=9900000u && adc_rate_sps<=10100000u &&
        scope_tdiv_ns==2000u && scope_tdiv_applied_ns==2000u &&
        scope_vdiv_mv==500u && scope_running && !Scope_SingleActive() &&
        scope_vref_mv>=1000u && scope_vref_mv<=3600u;
}

static void Noise_BeginPhase(uint32_t now, bool on)
{
    volatile NoiseResult *r=on?&noise_on:&noise_off;
    *r=(NoiseResult){0};
    noise_totals=(NoiseTotals){0};
    Quiet_Reset();quiet_clean_done=false;
    if(on) {noise_quiet=(NoiseResult){0};quiet_totals=(NoiseTotals){0};}
    noise_phase_ms=now;noise_next_slot=NOISE_INTERVAL_MS;
    noise_pending_slot=0u;noise_last_event=adc_event;
    TFT_Stats st=TFT_GetStats();
    noise_jobs_start=st.jobs_done;noise_bytes_start=st.pixel_bytes;
    noise_elapsed_ms=0u;scope_render_enable=on?1u:0u;
    noise_test_status=on?1u:3u;
}

/* One integer-exact variance numerator per unmodified 4096-sample window.
 * RMS is the pooled within-window AC RMS, not DC+AC RMS and not ENOB.
 * Offset/gain are not corrected. Use nominal/configured VREF consistently. */
static void Noise_Accumulate(volatile NoiseResult *r, NoiseTotals *tot, bool busy)
{
    uint32_t lo=4095u,hi=0u,sum1=0u,sum2=0u;
    uint64_t sumsq=0u;
    for(uint32_t i=0;i<SNAP_WORDS;++i) {
        uint32_t a=snap_words[i]&0xfffu,b=(snap_words[i]>>16u)&0xfffu;
        if(a<lo)lo=a;
        if(b<lo)lo=b;
        if(a>hi)hi=a;
        if(b>hi)hi=b;
        sum1+=a;sum2+=b;
        sumsq+=(uint64_t)a*a+(uint64_t)b*b;
    }
    uint64_t sum=(uint64_t)sum1+sum2;
    uint64_t var_num=(uint64_t)SNAP_SAMPLES*sumsq-sum*sum;
    uint32_t uv=(uint32_t)(((uint64_t)(hi-lo)*noise_ref*1000u+2047u)/4095u);
    uint32_t n=r->frame_count+1u;
    tot->vpp+=uv;tot->var+=var_num;
    tot->sum1+=sum1;tot->sum2+=sum2;
    if(uv>r->max_vpp_uv)r->max_vpp_uv=uv;
    if(uv>NOISE_SPIKE_UV)++r->spike_count;
    if(uv>NOISE_BIG_SPIKE_UV)++r->big_spike_count;
    if(busy)++r->busy_frames;
    r->avg_vpp_uv=(uint32_t)((tot->vpp+n/2u)/n);
    uint64_t pairs=(uint64_t)n*SNAP_WORDS;
    r->avg_adc1_mcode=(uint32_t)((tot->sum1*1000u+pairs/2u)/pairs);
    r->avg_adc2_mcode=(uint32_t)((tot->sum2*1000u+pairs/2u)/pairs);
    double sigma=sqrt((double)tot->var/(double)n)/SNAP_SAMPLES;
    r->rms_noise_uv=(uint32_t)(sigma*noise_ref*1000.0/4095.0+0.5);
    r->frame_count=n;
}

static void Noise_UpdateTraffic(volatile NoiseResult *r)
{
    TFT_Stats st=TFT_GetStats();
    r->tft_jobs=st.jobs_done-noise_jobs_start;
    r->tft_pixel_bytes=st.pixel_bytes-noise_bytes_start;
}

/* During A, collect actual quiet RUN captures in a separate result.
 * This result uses render-driven cadence, not the raw 31 ms schedule.
 * busy_frames is zero by construction; missed_slots is not applicable. */
static void Quiet_Record(uint32_t n)
{
    if(noise_test_status!=1u || n!=SNAP_SAMPLES || scope_adc_mode)return;
    Noise_Accumulate(&noise_quiet,&quiet_totals,false);
    Noise_UpdateTraffic(&noise_quiet);
}

static void Noise_FinishPhase(volatile NoiseResult *r)
{
    uint32_t expected=NOISE_TEST_MS/NOISE_INTERVAL_MS;
    if(noise_pending_slot<expected)r->missed_slots+=expected-noise_pending_slot;
    Noise_UpdateTraffic(r);
    if(r==&noise_on)Noise_UpdateTraffic(&noise_quiet);
    ++noise_result_seq;
}

static void Noise_End(uint32_t error)
{
    /* A drains to a frame boundary before B. The renderer is therefore safe
     * to resume without invalidating its borrowed pixels or old plot model. */
    Quiet_Reset();quiet_clean_done=false;
    noise_test_error=error;
    scope_render_enable=1u;
    noise_test_status=error?5u:4u;
    Scope_ControlsInit();
    single_press_active=single_long_handled=false;
    control_dirty=true;
    ++noise_result_seq;
}

static void Noise_TestTask(void)
{
    uint32_t now=HAL_GetTick(),cmd=noise_test_start;
    if(cmd)noise_test_start=0u;
    if(!Noise_Active()) {
        if(cmd!=1u)return;
        if(!Noise_ADCReady() || !ui_complete || !TFT_Ready()) {
            noise_test_error=1u;noise_test_status=5u;return;
        }
        noise_off=(NoiseResult){0};
        noise_test_error=0u;noise_ref=scope_vref_mv;
        Noise_BeginPhase(now,true);
        return;
    }
    if(cmd==2u) {Noise_End(4u);return;}
    if(!Noise_ADCReady() || scope_vref_mv!=noise_ref) {Noise_End(2u);return;}
    if(!TFT_Ready()) {Noise_End(3u);return;}
    if(noise_test_status==2u) {
        /* Main loop finishes the current render frame and drains the queue;
         * no new frame or self-clean is started while in this state. */
        if(frame_stage==0u && TFT_Idle()) Noise_BeginPhase(now,false);
        else if((uint32_t)(now-noise_phase_ms)>=NOISE_DRAIN_MS)Noise_End(3u);
        return;
    }
    bool on=noise_test_status==1u;
    volatile NoiseResult *r=on?&noise_on:&noise_off;
    uint32_t elapsed=now-noise_phase_ms;
    noise_elapsed_ms=elapsed<NOISE_TEST_MS?elapsed:NOISE_TEST_MS;
    if(elapsed>=NOISE_TEST_MS) {
        Noise_FinishPhase(r);
        if(on) {Quiet_Reset();noise_phase_ms=now;noise_test_status=2u;}
        else Noise_End(0u);
        return;
    }
    if(elapsed<noise_next_slot)return;
    /* At most one attempt per slot; do not catch up with burst sampling. */
    uint32_t slot=elapsed/NOISE_INTERVAL_MS;
    r->missed_slots+=slot-noise_pending_slot-1u;
    noise_pending_slot=slot;noise_next_slot=(slot+1u)*NOISE_INTERVAL_MS;
    bool busy=!TFT_Idle(); /* queue/driver busy proxy, not proof of SCK edges */
    if(!Noise_Copy()) {++r->rejected_count;++noise_result_seq;return;}
    Noise_Accumulate(r,&noise_totals,busy);
    Noise_UpdateTraffic(r);
    if(!on) {
        /* TFT is frozen but all original voltage/FRQ/Nyquist calculations
         * remain live. No queue submission and no extra IRQ. */
        for(uint32_t i=0;i<SNAP_WORDS;++i) {
            snap[2u*i]=(uint16_t)(snap_words[i]&0xfffu);
            snap[2u*i+1u]=(uint16_t)((snap_words[i]>>16u)&0xfffu);
        }
        saved_n=SNAP_SAMPLES;saved_rate=adc_rate_sps;frame_valid=1u;saved_shot_span=0u;
        Scope_Analyze(saved_n,saved_rate,0u,true);
        Scope_FreqUpdate(false);Scope_DualDiag(saved_n,saved_rate,now);
        frame_last_ms=now;redraw_wait=false;
    }
    ++noise_result_seq;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_GPDMA1_Init();
  MX_ICACHE_Init();
  MX_SPI1_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_TIM6_Init();
  MX_TIM7_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  ADC_RateClockInit();
  Scope_ControlsInit();
  UI_BuildGrid();
#if SCOPE_TEST_PWM_ENABLE
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
#endif
  // HAL_TIM_Base_Start_IT(&htim7);
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
  TFT_Config tft = {
      .spi = &hspi1,
      .cs = {TFT_CS_GPIO_Port, TFT_CS_Pin},
      .dc = {GPIOB, TFT_DC_Pin},
      .rst = {GPIOB, TFT_RST_Pin},
      .rotation = SCOPE_ROTATION,
      .invert = false
  };
  tft_begin_result = TFT_Begin(&tft);
    ADC_Probe_Start();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    ADC_Probe_Task();
    /* Service all already-queued transfers before the silent B phase. */
    if(noise_test_status!=3u) TFT_Task();
    Noise_TestTask();
    if(!Noise_Active()) {
        Scope_ControlsTask();
        Scope_UI_Task();
        Scope_Timebase_Task();
        Scope_AutoTask(HAL_GetTick()); /* V17: re-enable validated Auto Setup */
        Scope_SingleTask();
        Scope_Wave_Task();
    } else if(noise_test_status==1u ||
              (noise_test_status==2u && frame_stage!=0u)) {
        /* A = normal renderer. Drain = finish only the already-started frame. */
        Scope_Wave_Task();
    }
    /* B: no TFT_Task, UI, self-clean, or waveform/text submission.
     * ADC_Probe_Task and Noise_TestTask continue in the foreground. */
    /* Future application tasks can run here, independent of TFT DMA. */
    ++loop_count;
    tft_stats = TFT_GetStats();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLL1_SOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 62;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1_VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1_VCORANGE_WIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 4096;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_PCLK3;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the programming delay
  */
  __HAL_FLASH_SET_PROGRAM_DELAY(FLASH_PROGRAMMING_DELAY_2);
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_ADCDAC;
  PeriphClkInitStruct.PLL2.PLL2Source = RCC_PLL2_SOURCE_HSE;
  PeriphClkInitStruct.PLL2.PLL2M = 2;
  PeriphClkInitStruct.PLL2.PLL2N = 75;
  PeriphClkInitStruct.PLL2.PLL2P = 2;
  PeriphClkInitStruct.PLL2.PLL2Q = 2;
  PeriphClkInitStruct.PLL2.PLL2R = 4;
  PeriphClkInitStruct.PLL2.PLL2RGE = RCC_PLL2_VCIRANGE_2;
  PeriphClkInitStruct.PLL2.PLL2VCOSEL = RCC_PLL2_VCORANGE_WIDE;
  PeriphClkInitStruct.PLL2.PLL2FRACN = 0;
  PeriphClkInitStruct.PLL2.PLL2ClockOut = RCC_PLL2_DIVR;
  PeriphClkInitStruct.AdcDacClockSelection = RCC_ADCDACCLKSOURCE_PLL2R;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */
  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */
  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.SamplingMode = ADC_SAMPLING_MODE_NORMAL;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_DUALMODE_INTERL;
  multimode.DMAAccessMode = ADC_DMAACCESSMODE_12_10_BITS;
  multimode.TwoSamplingDelay = ADC_TWOSAMPLINGDELAY_5CYCLES;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */
  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief ADC2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC2_Init(void)
{

  /* USER CODE BEGIN ADC2_Init 0 */
  /* USER CODE END ADC2_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC2_Init 1 */
  /* USER CODE END ADC2_Init 1 */

  /** Common config
  */
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc2.Init.Resolution = ADC_RESOLUTION_12B;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc2.Init.LowPowerAutoWait = DISABLE;
  hadc2.Init.ContinuousConvMode = ENABLE;
  hadc2.Init.NbrOfConversion = 1;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.DMAContinuousRequests = DISABLE;
  hadc2.Init.SamplingMode = ADC_SAMPLING_MODE_NORMAL;
  hadc2.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc2.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */
  /* USER CODE END ADC2_Init 2 */

}

/**
  * @brief GPDMA1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPDMA1_Init(void)
{

  /* USER CODE BEGIN GPDMA1_Init 0 */
  /* USER CODE END GPDMA1_Init 0 */

  /* Peripheral clock enable */
  __HAL_RCC_GPDMA1_CLK_ENABLE();

  /* GPDMA1 interrupt Init */
    HAL_NVIC_SetPriority(GPDMA1_Channel0_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(GPDMA1_Channel0_IRQn);
    HAL_NVIC_SetPriority(GPDMA1_Channel1_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(GPDMA1_Channel1_IRQn);

  /* USER CODE BEGIN GPDMA1_Init 1 */
  /* USER CODE END GPDMA1_Init 1 */
  /* USER CODE BEGIN GPDMA1_Init 2 */
  /* USER CODE END GPDMA1_Init 2 */

}

/**
  * @brief ICACHE Initialization Function
  * @param None
  * @retval None
  */
static void MX_ICACHE_Init(void)
{

  /* USER CODE BEGIN ICACHE_Init 0 */
  /* USER CODE END ICACHE_Init 0 */

  /* USER CODE BEGIN ICACHE_Init 1 */
  /* USER CODE END ICACHE_Init 1 */

  /** Enable instruction cache (default 2-ways set associative cache)
  */
  if (HAL_ICACHE_Enable() != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ICACHE_Init 2 */
  /* USER CODE END ICACHE_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */
  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */
  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES_TXONLY;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8; /* same as last V14 test */
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 0x7;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  hspi1.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi1.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi1.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi1.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi1.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi1.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
  hspi1.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  hspi1.Init.ReadyMasterManagement = SPI_RDY_MASTER_MANAGEMENT_INTERNALLY;
  hspi1.Init.ReadyPolarity = SPI_RDY_POLARITY_HIGH;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */
  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 2499;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1250;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */
  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */
  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 24;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 999;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */
  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief TIM7 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM7_Init(void)
{

  /* USER CODE BEGIN TIM7_Init 0 */
  /* USER CODE END TIM7_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM7_Init 1 */
  /* USER CODE END TIM7_Init 1 */
  htim7.Instance = TIM7;
  htim7.Init.Prescaler = 24999;
  htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim7.Init.Period = 9999;
  htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim7) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim7, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM7_Init 2 */
  /* USER CODE END TIM7_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */
  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(TFT_CS_GPIO_Port, TFT_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, TFT_DC_Pin|TFT_RST_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : TFT_CS_Pin */
  GPIO_InitStruct.Pin = TFT_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(TFT_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : TFT_DC_Pin TFT_RST_Pin */
  GPIO_InitStruct.Pin = TFT_DC_Pin|TFT_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PB3 PB4 PB5 PB7 */
  GPIO_InitStruct.Pin = GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){
	if(htim -> Instance == TIM7){
		//GPIOC->ODR ^= (1U << 13);
	}
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
