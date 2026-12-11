/*********************************************************************************
Copyright(c) 2021-2022 Analog Devices, Inc. All Rights Reserved.
This software is proprietary. By using this software you agree
to the terms of the associated Analog Devices License Agreement.
*********************************************************************************/

/*****************************************************************************
 * Audio_Talkthrough_I2S.c
 *****************************************************************************/

#include <sys/platform.h>
#include "adi_initialize.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/adi_core.h>
#include "adi_initialize.h"
#include <services/int/adi_int.h>
#include <drivers/sport/adi_sport.h>
#include <services/spu/adi_spu.h>
#include <drivers/twi/adi_twi.h>
#include <adi_osal.h>
#include "ADAU_1962Common.h"
#include "ADAU_1979Common.h"
#include "math.h"
#include <SRU.h>
#include "Audio_Talkthrough_I2S.h"
#include "anc_fxnlms.h"
#if ANC_TACH
#include "anc_tach.h"
#endif
#define DO_CYCLE_COUNTS  /* enable START/STOP_CYCLE_COUNT macros (only used when ENABLE_CYCLE_METER = 1) */
#include <cycle_count.h>

/*
 * Application Mode (single switch):
 *   APP_MODE_ANC          : FxNLMS ANC, 48 kHz core between 192 kHz codec samples (anc_rate.h).
 *                           J18 Right = anti-noise y(n), J4/J17 = Error / Ref Mic monitor.
 *   APP_MODE_PATH_MEASURE : Bridge for tools/pathmeas.py (secondary / feedback path), routed through the same
 *                           192 <-> 48 kHz boundary as the ANC core, so it measures the core-domain path.
 *                           J16 Left = timing reference sweeps, J16 Right = sweep.
 *                           J18 Right = sweep to speaker (Left muted).
 *                           J17 Left  = Error Mic + reference (secondary path), J17 Right = Ref Mic + reference (feedback path).
 *   APP_MODE_DIAG_MIC     : Mic passthrough, no ANC. J18 Right = Ref Mic, J4/J17 = Error / Ref Mic.
 *   APP_MODE_DIAG_LINE_IN : J16 Left/Right -> J18 and J4/J17 Left/Right (check PC line-in, use with slot peak meter).
 *   APP_MODE_DIAG_DAC_ID  : DAC slot s beeps (s+1) times every 2 s, no input (check slot -> jack/ear wiring).
 *   APP_MODE_SPEAKER_TEST : Speaker linearity test (speaker_test.h): 3614 / 602 Hz sines as y, in ANC units, stepped up
 *                           to full scale while the Err mic is measured, to choose ANC_SAFE_OUTPUT_LIMIT. Fan off.
 */
#define APP_MODE_ANC            0
#define APP_MODE_PATH_MEASURE   1
#define APP_MODE_DIAG_MIC       2
#define APP_MODE_DIAG_LINE_IN   3
#define APP_MODE_DIAG_DAC_ID    4
#define APP_MODE_SPEAKER_TEST   5

#ifndef APP_MODE   /* a CCES build configuration can set it, e.g. APP_MODE=APP_MODE_PATH_MEASURE for the demo script */
#define APP_MODE                APP_MODE_ANC  /* Select application mode here */
#endif

/*
 * Gain staging (measured, Windows volume 100%): REW -12 dBFS -> J16 slot peak -6 dBFS (tracks 1:1).
 * Idle broadband floor on every slot is about -60 dBFS peak.
 */
/* Digital gain for electrical timing chirp mixed into mic return: -6 dBFS * 0.05 (-26 dB) = -32 dBFS, ~28 dB above floor */
#define CALIBRATION_CHIRP_GAIN  0.05f
#define CALIBRATION_SWEEP_GAIN  1      /* Integer gain; J16 already peaks near -6 dBFS, 2x would hit 0 dBFS */

/*
 * Hardware Slot Mapping on EV-SOMCRR-EZKIT:
 * ADC (ADAU1979), Config_array_ADC registers:
 *   SAI_CTRL1 = 0x00 (LRCLK 50% duty, same as DAC): the ADC frame starts half a TDM4 frame (2 slots)
 *   after SPORT 4B, so ADC slot k lands in SPORT slot (k+2)%4. CMAP compensates for it:
 *   CMAP12 = 0x23: AIN1 -> ADC Slot 3 (SPORT 1), AIN2 -> ADC Slot 2 (SPORT 0)
 *   CMAP34 = 0x01: AIN3 -> ADC Slot 1 (SPORT 3), AIN4 -> ADC Slot 0 (SPORT 2)
 *   Verified with APP_MODE_DIAG_LINE_IN + slot peak meter (SPORT slots):
 *     Slot 0 = Error Mic (enclosure outlet), Slot 1 = Ref Mic (next to fan)
 *     Slot 2 = J16 Right (PC R), Slot 3 = J16 Left (PC L)
 * DAC (ADAU1962), verified with APP_MODE_DIAG_DAC_ID:
 *   Slot 0/1 = J18 Left/Right (speaker)
 *   Slot 2/3 = J17 Left/Right (monitor to PC Mic In; J4 = J17 with headphone amp)
 *   NOTE: Silkscreen says J17 = DAC1/2, J18 = DAC3/4. The DAC frame start is offset by half a
 *         TDM4 frame (2 slots) from SPORT 4A, so DAC1/2 picks up SPORT slots 2/3.
 *         Cause: DAC_CTRL1 defaults (LRCLK_MODE=0 50% duty, LRCLK_POL=0 Left/Odd = LRCLK Low) make the
 *         DAC start its frame on the falling edge, while SPORT starts on the rising edge.
 *         Kept as-is on purpose (DAC_CTRL1 = 0x01); LRCLK_POL=1 (0x21) should align it but is untested.
 *         The ADC shows the same 2-slot offset in 50% duty mode (handled by CMAP above).
 *
 * PC channel configuration (tools/pathmeas.py; REW used the same channels):
 *   - Output:             R (PC Right -> J16 Ring -> Slot 2 -> Sweep to Speaker)
 *   - Timing ref output:  L (PC Left  -> J16 Tip  -> Slot 3 -> Reference to J17)
 */
#define J12_ERR_MIC_SLOT        0   /* Error Mic (enclosure outlet) */
#define J12_REF_MIC_SLOT        1   /* Ref Mic (next to fan) */
#define J16_SWEEP_SLOT          2   /* J16 AIN4 (PC Right = Sweep) */
#define J16_CHIRP_SLOT          3   /* J16 AIN3 (PC Left  = Timing Reference) */

#if (COUNT % (4 * ANC_DECIM)) != 0
#error "COUNT must hold whole 48 kHz core samples (4 * ANC_DECIM ints)"
#endif
#define BLOCK_FRAMES            (COUNT / 4)                /* TDM4 frames per DMA block */
#define CALLBACKS_PER_S         (192000u / BLOCK_FRAMES)   /* 48000 with 4-frame blocks */

/* Per-slot ADC peak meter, printed from main loop (not from the SPORT callback) */
#define ENABLE_SLOT_PEAK_METER  0  /* JTAG printf halts the core -> clicks; set 0 during sweeps */
#define PEAK_METER_CALLBACKS    (2u * CALLBACKS_PER_S)  /* print every ~2 s */

/* Raw ADC capture: ~1 s after start-up, records ADC_CAPTURE_LEN consecutive samples of one slot into
 * g_AdcCapture[] and main() writes them to ADC_CAPTURE_FILE over JTAG (decimal + hex per line, for checking
 * bit patterns). Audio glitches while the file is written. g_AdcCapture can also be viewed in the CCES Plot view. */
#define ENABLE_ADC_CAPTURE      0
#define ADC_CAPTURE_SLOT        J16_SWEEP_SLOT  /* J16 Right (PC R) */
#define ADC_CAPTURE_LEN         4096u           /* 21.3 ms @ 192kHz = 6.4 periods of 300 Hz */
#define ADC_CAPTURE_FILE        "measurements/adc_capture/adc_capture.txt"  /* in this repo (Host_Path); folder must exist */

/* Diagnostic: run the codecs at 96 kHz (BCLK 12.288 MHz instead of 24.576 MHz) to check whether the
 * stair-step ADC samples at 192 kHz are a serial-port timing problem. Only the codec FS registers change;
 * ANC tuning, cycle budget and timing comments still assume 192 kHz, so use with DIAG modes only. */
#define TEST_FS_96K             0

/* SPORT 4B (ADC) sampling edge. At 192 kHz TDM4 (BCLK 24.576 MHz) the ADC SDATA line is too slow to fall
 * within half a BCLK: capture showed runs of 1s spilling into later bits (even bit 7, below the 24-bit word),
 * clean at 96 kHz. The ADC launches data on the BCLK falling edge; sampling on the next falling edge gives each
 * bit a full BCLK period to settle. FS is sampled on the same edge, so frame alignment stays consistent. */
#define SPORT_RX_SAMPLE_FALLING 1

#if TEST_FS_96K
#define DAC_CTRL0_FS            0x12  /* TDM4 (bits 5:3=010), FS 64-96kHz (bits 2:1=01) */
#define DAC_CTRL2_OSR           0x04  /* 256x fs OSR (bit 1=0), TDM 32-BCLK slot (bit 4=0), Auto Mute EN (bit 2=1) */
#define ADC_SAI_CTRL0_FS        0x13  /* TDM4 (bits 5:3=010), FS 64-96kHz (bits 2:0=011) */
#else
#define DAC_CTRL0_FS            0x16  /* 192kHz Low Delay Mode (bits 2:1=11), TDM4 mode (bits 5:3=010) */
#define DAC_CTRL2_OSR           0x06  /* 128x fs OSR (bit 1=1 for 192kHz), TDM 32-BCLK slot (bit 4=0), Auto Mute EN (bit 2=1) */
#define ADC_SAI_CTRL0_FS        0x14  /* TDM4 (bits 5:3=010), FS 192kHz (bits 2:0=100) */
#endif

/* Process_Block() cycle meter, printed from main loop every PEAK_METER_CALLBACKS (Release build only;
 * Debug -O0 starves the main loop and nothing prints). Log fields are explained at the printf in main().
 * Counts via <cycle_count.h>: EMUCLK increments once per core clock; 32-bit, wraps ~4.29 s, unsigned diff is safe.
 * "period" = EMUCLK cycles between prints / blocks = real block interval (independent of CORE_CLOCK_HZ):
 *   period ~= budget       -> real time
 *   period ~= avg + ~1.4k  -> CPU saturated, DMA blocks dropped (avg excludes callback overhead)
 * Ignore the first print: blocks count from boot, the elapsed stamp starts in main loop.
 * The hard limit is below the budget: the TX DMA fetches block k+2 16.2k cycles (78% of the block) after the callback
 * entry for RX block k (DMA probe, 2026-11-06), so Process_Block must be done by then; keep max under about 75%.
 * On in APP_MODE_ANC only (the 48 kHz core's load is still a cc21k estimate); never during PATH_MEASURE sweeps.
 */
#define ENABLE_CYCLE_METER      (APP_MODE == APP_MODE_ANC)
#define CORE_CLOCK_HZ           1000000000.0f  /* SHARC+ core clock, check against the CGU setting */
#define BLOCK_BUDGET_CYCLES     (CORE_CLOCK_HZ * (float)BLOCK_FRAMES / 192000.0f)  /* 4 frames @ 192kHz = 20.8 us */

/* ANC status line (APP_MODE_ANC), printed from main loop with the meters above every PEAK_METER_CALLBACKS:
 *   wait/run = ANC off for ANC_START_DELAY_S after boot (y = 0, anc_fxnlms.h), then on
 *   trip     = the divergence guard muted the speaker until the automatic restart, SW3 or a reboot (ANC_TRIP_*,
 *              ANC_AUTO_RESTART_*, anc_fxnlms.h; see [ANC TRIP] and [ANC AUTO])
 *   t        = seconds since ANC started (negative while waiting: seconds to go)
 *   ref, err = rms of the raw Ref / Err core samples, dB re ADC full scale (20 log10 rms). Fan on, ANC off: compare
 *              with the 8/4 NI-9234 recordings converted to board units (100% duty about -44 / -63 dB)
 *   Px'      = ANC_W_TAPS * x' power, the NLMS denominator without ANC_EPSILON. With the fan off it is the level
 *              ANC_EPSILON should have
 *   y_pk     = max |y| before the clamp; clip = samples clamped at ANC_SAFE_OUTPUT_LIMIT / samples
 *   W2       = sum of w^2; growing without bound = diverging
 *   [TACH]   = tach build only (ANC_TACH, anc_tach.h), printed in the same call as [ANC] (each JTAG printf call
 *              halts the core, and anc_labtest finds the ANC start from those halts): lock state, f0 from the
 *              tach (Hz, rpm), the tach square's half peak-to-peak (dBFS), rising edges since boot, lock losses,
 *              edges rejected as noise, fan orders on now. In the tach build Px' is 0 and W2 is sum |w_k|^2
 * JTAG printf halts the core, and the SPORT DMA replays its last buffers meanwhile. So once ANC runs, every print
 * freezes the output (a DC level or a buzz: 0.5 s for the two [ANC TRIP] lines, J18 R recording 2026-11-17), stops W
 * adapting and clicks when the core resumes. After ANC starts, all periodic prints (meters included) stop after
 * ANC_PRINTS_AFTER_START lines (0: right at the start). They come back after a divergence trip, since the speaker is
 * muted then. -1 keeps printing. */
#define ENABLE_ANC_STATUS       1
#define ANC_PRINTS_AFTER_START  0     /* 2026-11-17: no prints while ANC runs (5 gave ~10 s of status, a click each) */
#define ANC_STATUS_ON           (ENABLE_ANC_STATUS && (APP_MODE == APP_MODE_ANC))
/* ANC_DIAG (anc_fxnlms.h): after a divergence trip, Diag_Report prints the status history and writes the snapshot */
#define ANC_DIAG_REPORT         (ANC_DIAG && (APP_MODE == APP_MODE_ANC))

/* Carrier pushbuttons and LEDs (EV-SOMCRR-EZKIT), ANC mode. No printf on a press, since ANC is running.
 *   - SW4 (silkscreen PB2): speaker output off / on (ANC_Set_Output: 50 ms fade; W frozen while off, so the converged
 *     W cancels again at once). Ignored after a divergence trip.
 *   - SW3 (PB1): restart ANC (ANC_Restart: W = 0, guard re-armed, output fades in), also after a trip. It also takes
 *     the place of a pending automatic restart and clears their count (ANC_AUTO_RESTART_*, anc_fxnlms.h).
 *   - LED9 (LED1_KIT): output on, blinking during the ANC_START_DELAY_S wait. LED10 (LED2_KIT): divergence trip,
 *     blinking while an automatic restart is pending. LED7 (LED3_KIT): blinks while the main loop runs.
 * Wiring (carrier schematic p. 10 and 17, SOM schematic p. 12; checked 2026-11-18): SW3 -> RC + 74LVC14A inverter ->
 * bus switch U19 -> PUSHBUTTON_1 -> SoM interface B (J3) pin 50 "GPIO1" -> PD_00. SW4 -> U20 -> PUSHBUTTON_2 -> pin 52
 * "GPIO2" -> PH_00. (The carrier manual says SW4 = GPIO1; the schematic has SW3.) LED1/2/3_KIT -> pins 88/90/92
 * (LINKPORT1_D4/D3/D2) -> PC_03/PC_02/PC_01, active high (manual Table 3-7). The carrier schematic numbers J3 from its
 * own side (49, 51, 87, ...): the self-mating connector turns odd into even. None of these pins has another user on
 * the SOM or the carrier; the project pinmux only takes PA_14/PA_15. The bus switches are on: SoftConfig U6 port A
 * bit 1, ~PUSHBUTTON_EN = 0.
 * The pressed level is not certain from the schematic (pull direction around the inverter), so Buttons_Init takes the
 * level at start-up as idle and prints it; pressed = the other level. Do not hold a button during the start. */
#define ANC_BUTTONS             1
#define ANC_BUTTONS_ON          (ANC_BUTTONS && ANC_STATUS_ON)   /* polled in the status loop of main() */

/* Automatic restart after a divergence trip (ANC_AUTO_RESTART_*, anc_fxnlms.h), done by the status loop of main():
 * ANC_AUTO_RESTART_S s after the [ANC TRIP] and [DIAG] report it prints [ANC AUTO] (y is still 0) and calls
 * ANC_Restart, as SW3 does */
#define ANC_AUTO_RESTART_ON     ((ANC_AUTO_RESTART_S > 0u) && (APP_MODE == APP_MODE_ANC))
#if ANC_BUTTONS_ON
#define ANC_RESTART_HOW         "press SW3 to restart ANC (W = 0), or reboot"
#else
#define ANC_RESTART_HOW         "reboot to run ANC again"
#endif

/* Transient gate (ANC_GATE_*, anc_fxnlms.h): banner text; the trip and timed switch-off reports print its count */
#if ANC_GATE_W
#define ANC_GATE_W_TEXT         " and W stops learning"
#else
#define ANC_GATE_W_TEXT         ""
#endif

/* S-hat / F-hat measured on site (2026-11-19, for the demo script). At start-up, before the SPORTs run, ANC mode reads
 * ANC_PATH_FILE_S / _F from the host PC over JTAG (Host_Path) and uses them instead of the compiled-in second_path.h /
 * feedback_path.h; tools/export_paths.py --runtime writes them (measurements/ is gitignored, the headers stay the
 * committed defaults). No file, or a file that fails the checks: the compiled-in one is used. The banner says which.
 * File: 128-byte header (bytes "ANCP", then little-endian uint32 version 1, path 0 = S / 1 = F, fs, taps, and 108
 * bytes of ASCII note), then taps little-endian float32 in natural order (tap k = response k core samples later).
 * Set 0 for a build that boots without the debugger (flash): fopen goes to the JTAG host. */
#define ANC_PATHS_FROM_HOST     1
#define ANC_PATHS_FROM_HOST_ON  (ANC_PATHS_FROM_HOST && (APP_MODE == APP_MODE_ANC))
#define ANC_PATH_FILE_S         "measurements/anc_paths/second_path.bin"
#define ANC_PATH_FILE_F         "measurements/anc_paths/feedback_path.bin"
/* Tach build (ANC_TACH in anc_fxnlms.h, CCES configuration Tach): the step table that tools/tach_table.py made for
 * the S-hat in use (format in anc_tach.h), read over JTAG right after the paths. Without a table that matches the
 * S-hat the tach build keeps the speaker output at 0, and the banner says why. Needs ANC_PATHS_FROM_HOST. */
#define ANC_TACH_ON             (ANC_TACH && (APP_MODE == APP_MODE_ANC))
#define ANC_TACH_TABLE_FILE     "measurements/anc_paths/tach_table.bin"
#define BTN_OUTPUT_PORT         H      /* SW4 (PB2): PH_00 */
#define BTN_OUTPUT_PIN          0
#define BTN_RESTART_PORT        D      /* SW3 (PB1): PD_00 */
#define BTN_RESTART_PIN         0
#define LED_OUTPUT_PORT         C      /* LED9, LED1_KIT: PC_03 */
#define LED_OUTPUT_PIN          3
#define LED_TRIP_PORT           C      /* LED10, LED2_KIT: PC_02 */
#define LED_TRIP_PIN            2
#define LED_ALIVE_PORT          C      /* LED7, LED3_KIT: PC_01 */
#define LED_ALIVE_PIN           1

/* DMA timing probe (diagnostic, any APP_MODE). Records the TX (SPORT 4A = DMA10) and RX (SPORT 4B = DMA11) DMA positions:
 *   - start-up trace, logged on every change: from the TX DMA submit (SPORTs still off) until the first RX blocks are in.
 *     Shows how many words the TX DMA prefetches and when each SPORT starts.
 *   - DMA_PROBE_LEN consecutive RX callbacks ~0.5 s after start-up, at entry and after Process_Block, plus how long
 *     until the TX DMA fetches its next block (the write deadline; the probe busy-waits for it, up to 17 us).
 *     Shows how far ahead the TX DMA reads and whether the buffer pair matches the RX DMA position.
 * main() then appends both to DMA_PROBE_FILE over JTAG (one audio glitch) and prints a summary line. */
#define ENABLE_DMA_PROBE        0
#define DMA_PROBE_LEN           64u
#define DMA_PROBE_TRACE_LEN     256u
#define DMA_PROBE_FILE          "measurements/dma_probe/dma_probe.txt"      /* in this repo (Host_Path); folder must exist */

/* Boot pop (2026-11-23/24, tools/boot_pop.py, measurements/README.md 開機爆音). J18 L/R are the single-ended
 * DAC3P/DAC4P outputs through a 10 uF series capacitor (no buffer, no mute). After a board power-up the capacitor is
 * empty and the outputs sit at 0 V; the first time DAC1-12 drive them, they step to the 1.5 V common mode: the big boot
 * pop. After a reload the capacitor still holds 1.5 V, and only a small blip is left.
 * DAC_POWER_ORDER sets when DAC1-12 are powered (PDN_CTRL_2/3):
 *   0  ADI's table: on from PUP, off right after the PLL lock (0.14 s after PUP, before the codec has settled) and on
 *      again before the unmute: two more steps, 16 dB below the PUP one
 *   1  on from PUP, never switched. The outputs follow the common mode's own rise: the smallest power-up pop of the
 *      four (11/24)
 *   2  off before PUP, on DAC_SETTLE_MS after the set-up, then the unmute. Writes before PUP do not hold (11/24): the
 *      same as 1
 *   3  off right after PUP (TWI time, BITRATE), on DAC_SETTLE_MS after the set-up, then the unmute. Cuts the PUP spike
 *      to about 0.08 ms, but while DAC1-12 are off the outputs float, so after a power-up DAC1-12 on steps them from
 *      0 V to 1.5 V instead (11/24: as large after 2 s as after 0.44 s). Only a slow ramp of the DAC data from -full
 *      scale to 0 after DAC1-12 on would avoid that step (not done; right after a power-up only). */
#define DAC_POWER_ORDER         1
#define DAC_SETTLE_MS           2000u  /* orders 2, 3: from the set-up to DAC1-12 on */

/* Boot pop tests (tools/boot_pop.py), keep 0 otherwise:
 *   1  timing probe: the set-up busy-waits a different time after each codec action (POP_WAIT: P0 2.0 s, then
 *      0.6-1.9 s in 0.1 s steps), so the steps recorded on J18 R map to the actions by their spacing. Waits only, no
 *      prints; the boot takes about 15 s longer.
 *   2  fix test: the codec reset is held POP_RESET_MS, and the DAC power order and settling wait come from
 *      POP_ORDER_FILE ("order [ms]", boot_pop.py load --order --settle writes it; DAC_POWER_ORDER and DAC_SETTLE_MS for
 *      what it does not give). The long reset makes the PUP spike of a reload as large as after a power-up, but the
 *      output capacitor still holds 1.5 V, so orders 2 and 3 need a real power-up to be judged. */
#define POP_PROBE               0
#define POP_RESET_MS            3000u
#define POP_ORDER_FILE          "measurements/boot_check/pop_order.txt"   /* in this repo (Host_Path) */

/* Busy-waits ms milliseconds on EMUCLK (32 bits, so in 1 ms pieces) */
static void Wait_Ms(uint32_t ms)
{
	uint32_t i;
	for (i = 0u; i < ms; i++)
	{
		cycle_t start, now;
		START_CYCLE_COUNT(start);
		do
		{
			START_CYCLE_COUNT(now);
		} while ((uint32_t)now - (uint32_t)start < (uint32_t)(CORE_CLOCK_HZ / 1000.0f));
	}
}

#if (POP_PROBE == 1)
#define POP_WAIT(ms)            Wait_Ms(ms)
#else
#define POP_WAIT(ms)            ((void)0)
#endif

struct Config_Table
{
	short Reg_Add;
	char  Value;
};

char Config_read_ADC[16];
int count;
/* ADAU1962A set-up after PUP: row 1 mutes, the last row unmutes. ADAU_1962_init powers DAC1-12 down and up around
 * them (PDN_CTRL_2/3, DAC_POWER_ORDER). */
struct Config_Table Config_array_DAC[] = {
		   	    {     ADAU1962_PDN_CTRL_1,		0x00},
		   	    {     ADAU1962_DAC_CTRL0,		0x01}, /* MMUTE until the last row */
		   	    {     ADAU1962_DAC_CTRL1,		0x01}, /* Master, LRCLK 50% duty + normal polarity: DAC slot 0 = SPORT slot 2 (see slot mapping NOTE) */
		   	    {     ADAU1962_DAC_CTRL2,		DAC_CTRL2_OSR},
		   	    {     ADAU1962_DAC_MUTE1,	    0x0},
		   	    {     ADAU1962_DAC_MUTE2,	    0x00},
		   	    {     ADAU1962_MSTR_VOL,		0x00},
			    {     ADAU1962_DAC1_VOL,	    0x00},
			    {     ADAU1962_DAC2_VOL,		0x00},
				{     ADAU1962_DAC3_VOL,		0x00},
				{     ADAU1962_DAC4_VOL,		0x00},
				{     ADAU1962_DAC5_VOL,		0x00},
				{     ADAU1962_DAC6_VOL,		0x00},
				{     ADAU1962_DAC7_VOL,		0x00},
				{     ADAU1962_DAC8_VOL,	    0x00},
				{     ADAU1962_DAC9_VOL,		0x00},
				{     ADAU1962_DAC10_VOL,		0x00},
				{     ADAU1962_DAC11_VOL,		0x00},
				{     ADAU1962_DAC12_VOL,		0x00},
				{     ADAU1962_PAD_STRGTH,		0x00},
				{     ADAU1962_DAC_PWR1,		0xaa},
				{     ADAU1962_DAC_PWR2,		0xaa},
				{     ADAU1962_DAC_PWR3,		0xaa},
				{     ADAU1962_DAC_CTRL0,		DAC_CTRL0_FS}  /* unmute + TDM4 192 kHz: keep it last */

};
#define DAC_ROWS                ((int)(sizeof(Config_array_DAC) / sizeof(Config_array_DAC[0])))
char Config_read_DAC[DAC_ROWS];

struct Config_Table Config_array_ADC[16] = {
		 {ADAU1979_REG_BOOST			,	0x00},
		 {ADAU1979_REG_MICBIAS			,	0x00},
		 {ADAU1979_REG_BLOCK_POWER_SAI	,	0x30},
		 {ADAU1979_REG_SAI_CTRL0		,	ADC_SAI_CTRL0_FS},
		 {ADAU1979_REG_SAI_CTRL1		,	0x00}, /* SDATAOUT1 (bit 7=0), LRCLK 50% duty (bit 3=0, matches DAC master DAC_CTRL1), Slave to DAC clock (bit 0=0) */
		 {ADAU1979_REG_CMAP12			,	0x23}, /* AIN1 -> ADC slot 3, AIN2 -> ADC slot 2 (+2 slot offset -> SPORT 1 / 0) */
		 {ADAU1979_REG_CMAP34			,	0x01}, /* AIN3 -> ADC slot 1, AIN4 -> ADC slot 0 (+2 slot offset -> SPORT 3 / 2) */
		 {ADAU1979_REG_SAI_OVERTEMP		,	0xf0}, /* SDATAOUT drive enable CH1~4 (bits 7:4); on/off only, no drive strength setting */
		 {ADAU1979_REG_POST_ADC_GAIN1 	,	0xA0},
		 {ADAU1979_REG_POST_ADC_GAIN2 	,	0xA0},
		 {ADAU1979_REG_POST_ADC_GAIN3 	,	0xA0},
		 {ADAU1979_REG_POST_ADC_GAIN4 	,	0xA0},
		 {ADAU1979_REG_ADC_CLIP			,	0x00},
		 {ADAU1979_REG_DC_HPF_CAL		,	0x0F}, /* Enable DC HPF on channels 1~4 to eliminate DC bias for adaptive filter stability */
		 {ADAU1979_REG_BLOCK_POWER_SAI	,	0x3f},
		 {ADAU1979_REG_MISC_CONTROL		,	0x00}
};

/*=============  L O C A L    F U N C T I O N    P R O T O T Y P E S =============*/
static int ADAU_1962_Pllinit(int order);
static int ADAU_1979_Pllinit(void);
void Switch_Configurator(void);
static int ADAU_1962_init(int order, uint32_t settleMs);
static int ADAU_1979_init(void);
void SRU_Init(void);
static int Sport_Init(void);
#if (ADI_CONFIG_CONTINUOUS_AUDIO == 0)
static int Sport_Stop(void);
#endif
static int SPU_init(void);
static int Init_TWI(void);
static int Stop_TWI(void);
extern void ConfigSoftSwitches_ADC_DAC(void);
extern void ConfigSoftSwitches_ADAU_Reset(void);

/*==============  D E F I N E S  ===============*/

/*=============  D A T A  =============*/

/* Buffers */
#if defined(__ADSPCORTEXA55__)
__attribute__((section(".l2_uncached")))
#endif
ADI_CACHE_ALIGN static int   int_SP0ABuffer1[COUNT*2];
#if defined(__ADSPCORTEXA55__)
__attribute__((section(".l2_uncached")))
#endif
ADI_CACHE_ALIGN static int   int_SP0ABuffer2[COUNT*2];

#if defined(__ADSPCORTEXA55__)
__attribute__((section(".l2_uncached")))
#endif
ADI_CACHE_ALIGN static int   int_SP0ABuffer4[COUNT];
#if defined(__ADSPCORTEXA55__)
__attribute__((section(".l2_uncached")))
#endif
ADI_CACHE_ALIGN static int   int_SP0ABuffer5[COUNT];

/* Destination Sport PDMA ring (TX): int_SP0ABuffer1, int_SP0ABuffer2, int_SP0ABuffer1, ... */
ADI_PDMA_DESC_LIST iDESC_LIST_SP4A[DMA_NUM_DESC];

/* Source Sport PDMA ring (RX): int_SP0ABuffer4, int_SP0ABuffer5, int_SP0ABuffer4, ... */
ADI_PDMA_DESC_LIST iSRC_LIST_SP4B[DMA_NUM_DESC];


/* Count of RX callbacks (start-up timing in main) */
volatile uint32_t TestCallbackCount = 0;

/* System byte addresses of int_SP0ABuffer4 / int_SP0ABuffer5 as the RX DMA uses them (set in Sport_Init) */
static uint32_t g_RxBuf4Sys, g_RxBuf5Sys;

/* Memory required for SPORT */
static uint8_t SPORTMemory4A[ADI_SPORT_MEMORY_SIZE];
static uint8_t SPORTMemory4B[ADI_SPORT_MEMORY_SIZE];

/* SPORT Handle */
static ADI_SPORT_HANDLE hSPORTDev4ATx;//TX
static ADI_SPORT_HANDLE hSPORTDev4BRx;//RX

/* Memory required for TWI */
uint8_t TwideviceMemory[ADI_TWI_MEMORY_SIZE];

/* TWI driver handle */
static ADI_TWI_HANDLE hTwiDevice;

/* SPU handle */
static ADI_SPU_HANDLE      ghSpu;

/* Memory required for the SPU operation */
uint8_t             SpuMemory[ADI_SPU_MEMORY_SIZE];


/* Dev buffer for configuring ADC-DAC through TWI*/
static uint8_t devBuffer[BUFFER_SIZE];

#if ENABLE_SLOT_PEAK_METER
/* Max |sample| per ADC slot since last print, updated in SPORT callback */
static volatile int g_SlotPeak[4];

static void Update_Slot_Peak(const int *pIn)
{
	int i, s, v;
	for(i=0; i<COUNT; i+=4)
	{
		for(s=0; s<4; s++)
		{
			v = pIn[i+s];
			v = (v < 0) ? -(v + 1) : v; /* avoid overflow on INT_MIN */
			if (v > g_SlotPeak[s]) g_SlotPeak[s] = v;
		}
	}
}
#endif

#if ENABLE_ADC_CAPTURE
int g_AdcCapture[ADC_CAPTURE_LEN];          /* non-static so the Plot / Expressions views can find it */
volatile uint32_t g_AdcCaptureIdx = 0;
volatile uint32_t g_AdcCaptureDone = 0;

static void Update_Adc_Capture(const int *pIn)
{
	int i;
	if (g_AdcCaptureDone)
	{
		return;
	}
	for(i=0; i<COUNT; i+=4)
	{
		g_AdcCapture[g_AdcCaptureIdx++] = pIn[i + ADC_CAPTURE_SLOT];
		if (g_AdcCaptureIdx >= ADC_CAPTURE_LEN)
		{
			g_AdcCaptureIdx = 0;
			g_AdcCaptureDone = 1;
			return;
		}
	}
}
#endif

#if ENABLE_ADC_CAPTURE || ENABLE_DMA_PROBE || ANC_DIAG_REPORT || ANC_PATHS_FROM_HOST_ON || (POP_PROBE == 2)
/* Host PC path of a repo-relative file read or written over JTAG: this source file's folder + rel. CCES compiles linked
 * sources by absolute path, so __FILE__ holds the repo folder of whichever PC built it. */
static const char *Host_Path(const char *rel)
{
	static char path[512];
	const char *src = __FILE__;
	size_t n = strlen(src);
	while (n > 0u && src[n - 1u] != '/' && src[n - 1u] != '\\')
	{
		n--;
	}
	snprintf(path, sizeof(path), "%.*s%s", (int)n, src, rel);
	return path;
}
#endif

#if (POP_PROBE == 2)
static int s_DacOrder = DAC_POWER_ORDER;
static uint32_t s_DacSettleMs = DAC_SETTLE_MS;
#define DAC_ORDER               s_DacOrder
#define DAC_SETTLE              s_DacSettleMs

/* This boot's DAC power order and settling wait from POP_ORDER_FILE ("order [ms]", order 0-3, ms 0-10000);
 * DAC_POWER_ORDER and DAC_SETTLE_MS for what it does not give */
static void Pop_Order(void)
{
	FILE *fp = fopen(Host_Path(POP_ORDER_FILE), "r");
	int v = -1, ms = -1;
	if (fp != NULL)
	{
		if (fscanf(fp, "%d %d", &v, &ms) < 1)
		{
			v = -1;
		}
		fclose(fp);
	}
	if ((v >= 0) && (v <= 3))
	{
		s_DacOrder = v;
	}
	if ((ms >= 0) && (ms <= 10000))
	{
		s_DacSettleMs = (uint32_t)ms;
	}
	printf("[POP] Fix test: codec reset held %u ms, DAC power order %d%s, DAC1-12 settle %u ms%s\n", POP_RESET_MS,
		   s_DacOrder, (s_DacOrder == v) ? "" : " (DAC_POWER_ORDER)", (unsigned)s_DacSettleMs,
		   ((uint32_t)ms == s_DacSettleMs) ? "" : " (DAC_SETTLE_MS)");
	fflush(stdout);
}
#else
#define DAC_ORDER               DAC_POWER_ORDER
#define DAC_SETTLE              DAC_SETTLE_MS
#endif

#if ANC_PATHS_FROM_HOST_ON
/* S-hat / F-hat read from the host at start-up (ANC_PATHS_FROM_HOST), in L2 like the ANC_DIAG buffers */
#pragma section("seg_l2_bsz_data", ZERO_INIT)
static float g_PathS[ANC_S_TAPS];
#pragma section("seg_l2_bsz_data", ZERO_INIT)
static float g_PathF[ANC_F_TAPS];
static int   g_PathLoadedS, g_PathLoadedF;          /* 1 = from the host file, 0 = compiled-in */
static char  g_PathNoteS[112], g_PathNoteF[112];    /* the file's note, for the banner */

static uint32_t Le32(const unsigned char *b)
{
	return (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}

/* One path file (format at ANC_PATHS_FROM_HOST) into dst; 1 if it was there and passed the checks */
static int Load_Path_File(const char *rel, uint32_t which, float *dst, uint32_t taps, char *note)
{
	unsigned char head[128];
	FILE *fp = fopen(Host_Path(rel), "rb");
	uint32_t k;
	int ok;
	note[0] = '\0';
	if (fp == NULL)
	{
		return 0;   /* no file: the compiled-in path */
	}
	ok = (fread(head, 1u, sizeof(head), fp) == sizeof(head)) && (memcmp(head, "ANCP", 4u) == 0)
		 && (Le32(&head[4]) == 1u) && (Le32(&head[8]) == which) && (Le32(&head[12]) == ANC_CORE_FS)
		 && (Le32(&head[16]) == taps) && (fread(dst, sizeof(float), taps, fp) == taps);
	fclose(fp);
	for (k = 0u; ok && (k < taps); k++)
	{
		ok = (dst[k] == dst[k]) && (fabsf(dst[k]) < 1.0f);   /* no NaN, far below any real path tap */
	}
	if (!ok)
	{
		printf("[PATH] %s failed the checks; the compiled-in one is used\n", rel);
		return 0;
	}
	memcpy(note, &head[20], 108u);
	note[108] = '\0';
	return 1;
}

/* Before the SPORTs start: the ISR uses S-hat / F-hat from the first block on */
static void Load_Paths(void)
{
	g_PathLoadedS = Load_Path_File(ANC_PATH_FILE_S, 0u, g_PathS, ANC_S_TAPS, g_PathNoteS);
	g_PathLoadedF = Load_Path_File(ANC_PATH_FILE_F, 1u, g_PathF, ANC_F_TAPS, g_PathNoteF);
	ANC_Set_Paths(g_PathLoadedS ? g_PathS : NULL, g_PathLoadedF ? g_PathF : NULL);
}

#if ANC_TACH_ON
static ANC_Tach_Table_Result g_TachTable = ANC_TACH_TABLE_NONE;

static uint32_t Tach_Read(void *dst, uint32_t bytes, void *ctx)
{
	return (uint32_t)fread(dst, 1u, bytes, (FILE *)ctx);
}

/* The tach step table (ANC_TACH_TABLE_FILE). After Load_Paths: it must be made for the S-hat in use */
static void Load_Tach_Table(void)
{
	FILE *fp = fopen(Host_Path(ANC_TACH_TABLE_FILE), "rb");
	if (fp == NULL)
	{
		g_TachTable = ANC_TACH_TABLE_NONE;
		return;
	}
	g_TachTable = ANC_Tach_Load_Table(Tach_Read, fp);
	fclose(fp);
}
#endif
#endif

#if ANC_TACH_ON
/* Banner line of the tach step table: what it holds, or why the tach build keeps the output at 0 */
static void Tach_Banner(void)
{
#if ANC_PATHS_FROM_HOST_ON
	ANC_Tach_Table_Info ti;
	if ((g_TachTable == ANC_TACH_TABLE_OK) && ANC_Tach_Get_Table(&ti))
	{
		char ord[64];
		size_t n = 0u;
		uint32_t j;
		ord[0] = '\0';
		for (j = 0u; (j < ti.n_orders) && (n + 8u < sizeof(ord)); j++)
		{
			n += (size_t)snprintf(ord + n, sizeof(ord) - n, "%s%u", (j > 0u) ? ", " : "", (unsigned)ti.orders[j]);
		}
		printf(">>> Tach step table %s (%s): orders %s, f0 %.0f-%.0f Hz, an order on while k f0 is in %.0f-%.0f Hz, "
			   "tau %.0f ms, at most %.1f dB amplification\n", ANC_TACH_TABLE_FILE, ti.note, ord, ti.f0_first,
			   ti.f0_last, ti.band_lo, ti.band_hi, 1e3f * ti.tau, ti.max_db);
		return;
	}
	printf(">>> Tach step table %s: %s. THE SPEAKER OUTPUT STAYS 0: run python tools/tach_table.py, then reload\n",
		   ANC_TACH_TABLE_FILE, (g_TachTable == ANC_TACH_TABLE_NONE) ? "not found" : ANC_Tach_Table_Text(g_TachTable));
#else
	printf(">>> Tach step table: none (ANC_PATHS_FROM_HOST is 0). THE SPEAKER OUTPUT STAYS 0\n");
#endif
}
#endif

#if ANC_DIAG_REPORT && ANC_TACH_ON
#define DIAG_F0_FMT             " f0=%.2f"   /* tach build: the tach f0 ends each [DIAG] line */
#define DIAG_F0_ARG             , r->f0
#else
#define DIAG_F0_FMT             ""
#define DIAG_F0_ARG
#endif
#if ANC_DIAG_REPORT
/* Divergence diagnostics (ANC_DIAG, anc_fxnlms.h), once after a trip or the timed switch-off (ANC_AUTO_OFF_S). The
 * output is 0 by then, so the JTAG halts of printf and the file write are silent. The status history goes to the
 * console; the last ANC_DIAG_SNAP core samples before the trip or switch-off go to ANC_DIAG_FILE, one line per
 * sample: x, F^y, u, y before the clamp, e (full scale = 1). */
static void Diag_Report(void)
{
	const ANC_Diag_Rec *ring;
	const float *sig;
	const char *path;
	FILE *fp;
	uint32_t n = ANC_Diag_History(&ring);
	uint32_t i, oldest, ns;
	/* Every JTAG console or file call halts the core for about 0.3-0.4 s (test 0, 2026-11-18: the 128 history lines
	 * took 54 s, and the snapshot file wrote 1.9 KB/s through the default stdio buffer, about 5 min in all). So the
	 * history goes out as one block and the file gets a large buffer. Both fall back to the slow path without heap. */
	size_t hcap = (size_t)ANC_DIAG_HIST * 160u, hlen = 0u, iosize = 32768u;
	char *hist = (char *)malloc(hcap);
	char *iobuf = (char *)malloc(iosize);
	char line[200];

	if (iobuf == NULL)
	{
		iosize = 8192u;
		iobuf = (char *)malloc(iosize);
	}
#if ANC_TACH_ON
	printf("[DIAG] status every %u ms up to the trip or switch-off, dB re full scale: x = Ref (not used), Fy = tach "
		   "input, u = 0 (not used), y = after the clamp, e = Err; f0 = tach (Hz)\n", ANC_DIAG_TICK_MS);
#else
	printf("[DIAG] status every %u ms up to the trip or switch-off, dB re full scale: x = Ref, Fy = feedback estimate, "
		   "u = into W, y = after the clamp, e = Err\n", ANC_DIAG_TICK_MS);
#endif
	for (i = (n > ANC_DIAG_HIST) ? (n - ANC_DIAG_HIST) : 0u; i < n; i++)
	{
		const ANC_Diag_Rec *r = &ring[i % ANC_DIAG_HIST];
		int k = snprintf(line, sizeof(line),
						 "[DIAG] t=%6.2f y_pk=%6.3f clip=%4.2f x=%6.1f Fy=%6.1f u=%6.1f y=%6.1f e=%6.1f W2=%.3e"
						 DIAG_F0_FMT "\n",
						 r->t, r->y_pk, r->clip, 10.0f * log10f(r->x_ms + 1e-30f), 10.0f * log10f(r->fy_ms + 1e-30f),
						 10.0f * log10f(r->u_ms + 1e-30f), 10.0f * log10f(r->y_ms + 1e-30f),
						 10.0f * log10f(r->e_ms + 1e-30f), r->w2 DIAG_F0_ARG);
		if ((hist != NULL) && (k > 0) && (hlen + (size_t)k < hcap))
		{
			memcpy(hist + hlen, line, (size_t)k);
			hlen += (size_t)k;
		}
		else
		{
			fputs(line, stdout);
		}
	}
	if (hist != NULL)
	{
		fwrite(hist, 1u, hlen, stdout);
		free(hist);
	}
	ns = ANC_Diag_Snapshot(&sig, &oldest);
	path = Host_Path(ANC_DIAG_FILE);
	printf("[DIAG] writing the last %u samples before the trip or switch-off to %s (buffer %u bytes)\n", ns, path,
		   (iobuf != NULL) ? (unsigned)iosize : 0u);
	fflush(stdout);
	fp = fopen(path, "w");
	if (fp == NULL)
	{
		printf("[DIAG] fopen failed: does the folder exist?\n");
		fflush(stdout);
		free(iobuf);
		return;
	}
	if (iobuf != NULL)
	{
		setvbuf(fp, iobuf, _IOFBF, iosize);
	}
	fprintf(fp, "# ANC_DIAG snapshot: the last %u ANC core samples (48 kHz) before the divergence trip or the "
			"timed switch-off\n", ns);
#if ANC_TACH_ON
	fprintf(fp, "# columns: x (Ref), tach input (slot 3), rotor angle (revolutions), y (before the clamp), e (Err); "
			"full scale = 1\n");
#else
	fprintf(fp, "# columns: x (Ref), Fy (feedback estimate), u (into W), y (before the clamp), e (Err); full scale = 1\n");
#endif
	for (i = 0u; i < ns; i++)
	{
		uint32_t j = (oldest + i) % ANC_DIAG_SNAP;
		fprintf(fp, "%.6e %.6e %.6e %.6e %.6e\n", sig[j], sig[ANC_DIAG_SNAP + j], sig[2u * ANC_DIAG_SNAP + j],
				sig[3u * ANC_DIAG_SNAP + j], sig[4u * ANC_DIAG_SNAP + j]);
	}
	fclose(fp);
	free(iobuf);   /* only after fclose: the stream used it */
	printf("[DIAG] snapshot written\n");
	fflush(stdout);
}
#endif

#if ANC_AUTO_RESTART_ON
/* 1 while an automatic restart is pending after a trip (main loop only: the trip report sets it, the restart or SW3
 * clears it); Buttons_Poll blinks LED10 meanwhile */
static int g_AutoPending = 0;
#endif

#if ANC_BUTTONS_ON
/* Pushbuttons and LEDs (ANC_BUTTONS): GPIO registers written directly, only the bits of our pins (SET/CLR registers) */
#define PORT_REG_(p, r)         pREG_PORT##p##_##r
#define PORT_REG(p, r)          PORT_REG_(p, r)
#define BTN_POLL_CALLBACKS      (CALLBACKS_PER_S / 100u)   /* poll every 10 ms */
#define BTN_STABLE_POLLS        3u                         /* a new level must hold 30 ms (debounce) */
#define LED_BLINK_POLLS         25u                        /* 250 ms on, 250 ms off */
#define LED_SET(P, n, on)       do { if (on) { *PORT_REG(P, DATA_SET) = 1u << (n); } \
                                     else    { *PORT_REG(P, DATA_CLR) = 1u << (n); } } while (0)
#define LED_SETUP(P, n)         do { *PORT_REG(P, FER_CLR) = 1u << (n); *PORT_REG(P, DATA_CLR) = 1u << (n); \
                                     *PORT_REG(P, DIR_SET) = 1u << (n); } while (0)

typedef struct
{
	volatile uint32_t *data;   /* PORTx_DATA */
	uint32_t bit;
	uint32_t pressed;          /* level while pressed: the opposite of the level at start-up */
	uint32_t stable;           /* debounced level */
	uint32_t count;            /* polls the other level has held */
} Button;

static Button g_BtnOutput, g_BtnRestart;
static uint32_t g_BtnPolls;

static void Button_Setup(Button *b, volatile uint32_t *fer_clr, volatile uint32_t *dir_clr, volatile uint32_t *inen_set,
						 volatile uint32_t *data, uint32_t pin)
{
	b->bit = 1u << pin;
	*fer_clr  = b->bit;   /* GPIO, not a peripheral function */
	*dir_clr  = b->bit;   /* input */
	*inen_set = b->bit;   /* input buffer on */
	b->data    = data;
	b->count   = 0u;
}

/* Idle level, read once the input buffers have settled: a press is the other level */
static void Button_Idle(Button *b)
{
	b->stable  = ((*b->data & b->bit) != 0u) ? 1u : 0u;
	b->pressed = 1u - b->stable;
}

/* 1 on the debounced change to the pressed level */
static int Button_Pressed(Button *b)
{
	uint32_t level = ((*b->data & b->bit) != 0u) ? 1u : 0u;
	if (level == b->stable)
	{
		b->count = 0u;
		return 0;
	}
	if (++b->count < BTN_STABLE_POLLS)
	{
		return 0;
	}
	b->stable = level;
	b->count  = 0u;
	return level == b->pressed;
}

static void Buttons_Init(void)
{
	Button_Setup(&g_BtnOutput, PORT_REG(BTN_OUTPUT_PORT, FER_CLR), PORT_REG(BTN_OUTPUT_PORT, DIR_CLR),
				 PORT_REG(BTN_OUTPUT_PORT, INEN_SET), PORT_REG(BTN_OUTPUT_PORT, DATA), BTN_OUTPUT_PIN);
	Button_Setup(&g_BtnRestart, PORT_REG(BTN_RESTART_PORT, FER_CLR), PORT_REG(BTN_RESTART_PORT, DIR_CLR),
				 PORT_REG(BTN_RESTART_PORT, INEN_SET), PORT_REG(BTN_RESTART_PORT, DATA), BTN_RESTART_PIN);
	LED_SETUP(LED_OUTPUT_PORT, LED_OUTPUT_PIN);
	LED_SETUP(LED_TRIP_PORT, LED_TRIP_PIN);
	LED_SETUP(LED_ALIVE_PORT, LED_ALIVE_PIN);
	{
		volatile uint32_t settle;
		uint32_t i;
		for (i = 0u; i < 200u; i++)   /* a few us of register reads: the input synchronizers settle */
		{
			settle = *g_BtnOutput.data;
		}
		(void)settle;
	}
	Button_Idle(&g_BtnOutput);
	Button_Idle(&g_BtnRestart);
	g_BtnPolls = 0u;
	/* Still in the ANC_START_DELAY_S wait (y = 0), so this print is silent */
	printf(">>> Buttons idle level: SW4 (PH_00) = %u, SW3 (PD_00) = %u; a press is the other level\n",
		   g_BtnOutput.stable, g_BtnRestart.stable);
	fflush(stdout);
}

/* Every BTN_POLL_CALLBACKS from the status loop: act on presses, update the LEDs. Returns 1 after a restart, so the
 * caller can let the trip and switch-off logs come again. */
static int Buttons_Poll(void)
{
	int restarted = 0;
	ANC_State st;

	if (Button_Pressed(&g_BtnRestart))
	{
		restarted = ANC_Restart() ? 1 : 0;
	}
	else if (Button_Pressed(&g_BtnOutput) && (ANC_Get_State() != ANC_STATE_TRIPPED))
	{
		ANC_Set_Output(!ANC_Output_Requested());
	}
	g_BtnPolls++;
	st = ANC_Get_State();
	LED_SET(LED_OUTPUT_PORT, LED_OUTPUT_PIN,
			(st == ANC_STATE_ON) || ((st == ANC_STATE_WAIT) && (((g_BtnPolls / LED_BLINK_POLLS) & 1u) != 0u)));
#if ANC_AUTO_RESTART_ON
	/* Blinking: an automatic restart is pending. Steady: it is up to SW3 */
	LED_SET(LED_TRIP_PORT, LED_TRIP_PIN,
			(st == ANC_STATE_TRIPPED) && (!g_AutoPending || (((g_BtnPolls / LED_BLINK_POLLS) & 1u) != 0u)));
#else
	LED_SET(LED_TRIP_PORT, LED_TRIP_PIN, st == ANC_STATE_TRIPPED);
#endif
	LED_SET(LED_ALIVE_PORT, LED_ALIVE_PIN, ((g_BtnPolls / LED_BLINK_POLLS) & 1u) != 0u);
	return restarted;
}
#endif

#if ENABLE_CYCLE_METER
/* Process_Block() cycles since last print, updated in SPORT callback */
static volatile uint32_t g_CycleMax = 0;
static volatile uint32_t g_CycleSum = 0;  /* ~2 s of blocks, each under its budget: < 2e9 cycles, fits in 32 bits */
static volatile uint32_t g_CycleBlocks = 0;
#endif

#if (APP_MODE == APP_MODE_DIAG_DAC_ID)
#define ID_TONE_TABLE_LEN   192u     /* 1 kHz at 192 kHz */
#define ID_BEEP_ON          19200u   /* 100 ms tone per beep */
#define ID_BEEP_PERIOD      48000u   /* 250 ms per beep */
#define ID_CYCLE            384000u  /* 2 s cycle (multiple of ID_TONE_TABLE_LEN) */

static int g_IdTone[ID_TONE_TABLE_LEN];
static uint32_t g_IdSample = 0;

static void Id_Tone_Init(void)
{
	uint32_t n;
	for(n=0; n<ID_TONE_TABLE_LEN; n++)
	{
		g_IdTone[n] = (int)(0.1f * 2147483647.0f * sinf(6.2831853f * (float)n / (float)ID_TONE_TABLE_LEN)); /* -20 dBFS */
	}
}

/* DAC Slot ID: slot s beeps (s+1) times per cycle */
static void Id_Tone_Process_Block(int *pOut)
{
	int i, s;
	uint32_t beep, on;
	for(i=0; i<COUNT; i+=4)
	{
		int tone = g_IdTone[g_IdSample % ID_TONE_TABLE_LEN];
		beep = g_IdSample / ID_BEEP_PERIOD;
		on   = ((g_IdSample % ID_BEEP_PERIOD) < ID_BEEP_ON) ? 1u : 0u;
		for(s=0; s<4; s++)
		{
			pOut[i+s] = (on && (beep <= (uint32_t)s)) ? tone : 0;
		}
		g_IdSample = (g_IdSample + 1u) % ID_CYCLE;
	}
}
#endif

#if (APP_MODE == APP_MODE_PATH_MEASURE)
/* Float to int32 with saturation (2147483520.0f is the largest float below 2^31) */
static inline int Saturate_To_Int(float x)
{
	if (x >  2147483520.0f) return  2147483647;
	if (x < -2147483648.0f) return (-2147483647 - 1);
	return (int)x;
}

/* Path measurement bridge for tools/pathmeas.py, through the ANC core's 192 <-> 48 kHz boundary (anc_rate.h):
 * every input is decimated and every output interpolated exactly as in ANC_Process_Block, and the 48 kHz samples
 * are taken at the same frame of each block. The reference passes the same boundary, so the measured path runs from
 * a core output sample to a core Err (or Ref) sample, rate filters and DMA timing included, and
 * tools/export_paths.py writes it to second_path.h / feedback_path.h without conversion. */
static ANC_Rate_State g_PmDec[4];   /* Err, Ref, sweep (J16 R), timing reference (J16 L) */
static ANC_Rate_State g_PmInt[3];   /* J18 R, J17 L, J17 R */

static void Path_Measure_Process_Block(const int *pIn, int *pOut)
{
	int i, k;
	for(i=0; i<COUNT; i+=4*ANC_DECIM)
	{
		float err = 0.0f, ref = 0.0f, sweep = 0.0f, chirp = 0.0f;
		for(k=0; k<ANC_DECIM; k++)
		{
			const int *pf = &pIn[i + 4*k];
			err   = anc_rate_filter(&g_PmDec[0], (float)pf[J12_ERR_MIC_SLOT]);
			ref   = anc_rate_filter(&g_PmDec[1], (float)pf[J12_REF_MIC_SLOT]);
			sweep = anc_rate_filter(&g_PmDec[2], (float)pf[J16_SWEEP_SLOT]);
			chirp = anc_rate_filter(&g_PmDec[3], (float)pf[J16_CHIRP_SLOT]);
		}
		sweep *= (float)CALIBRATION_SWEEP_GAIN;
		chirp *= CALIBRATION_CHIRP_GAIN;
		for(k=0; k<ANC_DECIM; k++)
		{
			float z = (k == 0) ? (float)ANC_DECIM : 0.0f;   /* zero-stuffing; x ANC_DECIM restores the level */
			int *pt = &pOut[i + 4*k];
			pt[0] = 0;                                                                 /* J18 Left  (Tip):  Mute */
			pt[1] = Saturate_To_Int(anc_rate_filter(&g_PmInt[0], z * sweep));          /* J18 Right (Ring): Sweep to Speaker */
			pt[2] = Saturate_To_Int(anc_rate_filter(&g_PmInt[1], z * (err + chirp)));  /* J17 Left  (Tip):  Sec Path (Err + Ref) */
			pt[3] = Saturate_To_Int(anc_rate_filter(&g_PmInt[2], z * (ref + chirp)));  /* J17 Right (Ring): FB Path (Ref + Ref) */
		}
	}
}
#endif

#if (APP_MODE == APP_MODE_SPEAKER_TEST)
#include "speaker_test.h"   /* Spk_Init, Spk_Print_Plan, Spk_Process_Block, Spk_Run */
#endif

/* Route one DMA block (COUNT samples = BLOCK_FRAMES TDM4 frames) according to APP_MODE; shared by both ping-pong buffers */
static void Process_Block_Body(const int *pIn, int *pOut);

static void Process_Block(const int *pIn, int *pOut)
{
#if ENABLE_CYCLE_METER
	cycle_t t0, dt;
	START_CYCLE_COUNT(t0);
	Process_Block_Body(pIn, pOut);
	STOP_CYCLE_COUNT(dt, t0);
	if ((uint32_t)dt > g_CycleMax) g_CycleMax = (uint32_t)dt;
	g_CycleSum += (uint32_t)dt;
	g_CycleBlocks++;
#else
	Process_Block_Body(pIn, pOut);
#endif
}

static void Process_Block_Body(const int *pIn, int *pOut)
{
#if ENABLE_SLOT_PEAK_METER
	Update_Slot_Peak(pIn);
#endif
#if ENABLE_ADC_CAPTURE
	Update_Adc_Capture(pIn);
#endif
#if (APP_MODE == APP_MODE_ANC)
	ANC_Process_Block(pIn, pOut, COUNT);
#elif (APP_MODE == APP_MODE_PATH_MEASURE)
	Path_Measure_Process_Block(pIn, pOut);
#elif (APP_MODE == APP_MODE_DIAG_DAC_ID)
	Id_Tone_Process_Block(pOut);
#elif (APP_MODE == APP_MODE_SPEAKER_TEST)
	Spk_Process_Block(pIn, pOut, COUNT);
#elif (APP_MODE == APP_MODE_DIAG_MIC) || (APP_MODE == APP_MODE_DIAG_LINE_IN)
	{
		int i;
		for(i=0; i<COUNT; i+=4)
		{
#if (APP_MODE == APP_MODE_DIAG_MIC)
			pOut[i+0] = 0;                          /* J18 Left  (Tip):  Mute */
			pOut[i+1] = pIn[i + J12_REF_MIC_SLOT];  /* J18 Right (Ring): Ref Mic */
			pOut[i+2] = pIn[i + J12_ERR_MIC_SLOT];  /* J17 Left  (Tip):  Error Mic */
			pOut[i+3] = pIn[i + J12_REF_MIC_SLOT];  /* J17 Right (Ring): Ref Mic */
#else
			pOut[i+0] = pIn[i + J16_CHIRP_SLOT];    /* J18 Left  <- J16 Left  */
			pOut[i+1] = pIn[i + J16_SWEEP_SLOT];    /* J18 Right <- J16 Right */
			pOut[i+2] = pIn[i + J16_CHIRP_SLOT];    /* J17 Left  <- J16 Left  */
			pOut[i+3] = pIn[i + J16_SWEEP_SLOT];    /* J17 Right <- J16 Right */
#endif
		}
	}
#else
#error "Unknown APP_MODE"
#endif
}

#if ENABLE_DMA_PROBE
#define PROBE_RD(reg)   ((uint32_t)(uintptr_t)*(reg))   /* DMA MMR as a 32-bit value (system byte address for ADDR/DSCPTR) */

/* Start-up trace entry, logged whenever a DMA position changes */
typedef struct
{
	uint32_t t;          /* EMUCLK cycles since the trace started */
	uint32_t stage;      /* 1: TX DMA submitted, SPORTs off; 2: both SPORTs enabled */
	uint32_t txa, txn;   /* TX DMA ADDR_CUR, DSCPTR_NXT */
	uint32_t rxa, rxn;   /* RX DMA ADDR_CUR, DSCPTR_NXT */
} DMA_Probe_Trace_Rec;

/* One RX callback: DMA positions at entry and after Process_Block */
typedef struct
{
	uint32_t t0, t1;            /* EMUCLK at entry / after Process_Block */
	uint32_t rxa0, rxn0;        /* RX DMA ADDR_CUR, DSCPTR_NXT at entry */
	uint32_t txa0, txn0, txs0;  /* TX DMA ADDR_CUR, DSCPTR_NXT, STAT (FIFOFILL = bits 18:16) at entry */
	uint32_t txa1, txn1;        /* TX DMA ADDR_CUR, DSCPTR_NXT after Process_Block */
	uint32_t count;             /* buffer pair processed: 1 = Buffer4 -> Buffer1, 2 = Buffer5 -> Buffer2 */
	uint32_t tsw;               /* EMUCLK from entry until the TX DMA moves to its next block (write deadline), max 17 us */
} DMA_Probe_Rec;

static DMA_Probe_Trace_Rec g_ProbeTrace[DMA_PROBE_TRACE_LEN];
static uint32_t g_ProbeTraceN = 0;
static uint32_t g_ProbeTraceT0;
static DMA_Probe_Rec g_Probe[DMA_PROBE_LEN];
static volatile uint32_t g_ProbeIdx = 0;
static volatile uint32_t g_ProbeArmed = 0;   /* set by main() once start-up printing is over */

/* Poll both DMAs for `cycles` core cycles and log every change of position */
static void Dma_Probe_Trace(uint32_t stage, uint32_t cycles)
{
	cycle_t start, now;
	DMA_Probe_Trace_Rec r, last;
	START_CYCLE_COUNT(start);
	if (stage == 1u)
	{
		g_ProbeTraceT0 = (uint32_t)start;
	}
	last.txa = last.txn = last.rxa = last.rxn = 0xFFFFFFFFu;  /* log the first reading */
	do
	{
		r.txa = PROBE_RD(pREG_DMA10_ADDR_CUR);
		r.txn = PROBE_RD(pREG_DMA10_DSCPTR_NXT);
		r.rxa = PROBE_RD(pREG_DMA11_ADDR_CUR);
		r.rxn = PROBE_RD(pREG_DMA11_DSCPTR_NXT);
		START_CYCLE_COUNT(now);
		if ((r.txa != last.txa || r.txn != last.txn || r.rxa != last.rxa || r.rxn != last.rxn)
			&& g_ProbeTraceN < DMA_PROBE_TRACE_LEN)
		{
			r.t = (uint32_t)now - g_ProbeTraceT0;
			r.stage = stage;
			g_ProbeTrace[g_ProbeTraceN++] = r;
			last = r;
		}
	} while ((uint32_t)now - (uint32_t)start < cycles);
}

/* Word position (0 .. 4*COUNT-1) of a DMA in its 4-descriptor ring, from DSCPTR_NXT (= the next descriptor, so the
 * current one is the one before it) and ADDR_CUR; -1 if the pointers match no descriptor */
static int Dma_Ring_Pos(const ADI_PDMA_DESC_LIST *ring, uint32_t nxt, uint32_t addr)
{
	uint32_t i;
	for (i = 0u; i < DMA_NUM_DESC; i++)
	{
		if ((uint32_t)(uintptr_t)ring[i].pNxtDscp == nxt)
		{
			return (int)(i * COUNT + (addr - (uint32_t)(uintptr_t)ring[i].pStartAddr) / 4u);
		}
	}
	return -1;
}

/* Append the trace and the callback records to DMA_PROBE_FILE and print the TX lead (TX DMA read position minus
 * RX DMA write position, in words, mod one ring = 4 blocks) at callback entry and after Process_Block */
static void Dma_Probe_Write(void)
{
	FILE *fp;
	const char *path = Host_Path(DMA_PROBE_FILE);
	uint32_t i;
	int lead0Min = 1 << 30, lead0Max = -(1 << 30), lead1Min = 1 << 30, lead1Max = -(1 << 30), mismatch = 0;
	uint32_t tswMin = 0xFFFFFFFFu, tswMax = 0u;
	const int ring = (int)(DMA_NUM_DESC * COUNT);

	for (i = 0u; i < DMA_PROBE_LEN; i++)
	{
		const DMA_Probe_Rec *p = &g_Probe[i];
		int rx = Dma_Ring_Pos(iSRC_LIST_SP4B, p->rxn0, p->rxa0);
		int tx0 = Dma_Ring_Pos(iDESC_LIST_SP4A, p->txn0, p->txa0);
		int tx1 = Dma_Ring_Pos(iDESC_LIST_SP4A, p->txn1, p->txa1);
		int l0, l1;
		if (rx < 0 || tx0 < 0 || tx1 < 0)
		{
			continue;
		}
		l0 = ((tx0 - rx) % ring + ring) % ring;
		l1 = ((tx1 - rx) % ring + ring) % ring;
		if (l0 < lead0Min) lead0Min = l0;
		if (l0 > lead0Max) lead0Max = l0;
		if (l1 < lead1Min) lead1Min = l1;
		if (l1 > lead1Max) lead1Max = l1;
		/* the RX DMA is in block rx / COUNT, so the block just finished is the other buffer */
		if ((uint32_t)((rx / COUNT + 1) % 2) != p->count - 1u)
		{
			mismatch++;
		}
		if (p->tsw < tswMin) tswMin = p->tsw;
		if (p->tsw > tswMax) tswMax = p->tsw;
	}

	fp = fopen(path, "a");
	if (fp != NULL)
	{
		fprintf(fp, "# run: APP_MODE %d, COUNT %d, DMA_NUM_DESC %u, EMUCLK cycles\n", APP_MODE, COUNT, (unsigned)DMA_NUM_DESC);
		for (i = 0u; i < DMA_NUM_DESC; i++)
		{
			fprintf(fp, "D tx %u 0x%08X 0x%08X 0x%08X\n", (unsigned)i, (unsigned)(uintptr_t)iDESC_LIST_SP4A[i].pStartAddr,
					(unsigned)(uintptr_t)iDESC_LIST_SP4A[i].pNxtDscp, (unsigned)iDESC_LIST_SP4A[i].Config);
			fprintf(fp, "D rx %u 0x%08X 0x%08X 0x%08X\n", (unsigned)i, (unsigned)(uintptr_t)iSRC_LIST_SP4B[i].pStartAddr,
					(unsigned)(uintptr_t)iSRC_LIST_SP4B[i].pNxtDscp, (unsigned)iSRC_LIST_SP4B[i].Config);
		}
		for (i = 0u; i < g_ProbeTraceN; i++)
		{
			const DMA_Probe_Trace_Rec *r = &g_ProbeTrace[i];
			fprintf(fp, "T %u %u 0x%08X 0x%08X 0x%08X 0x%08X\n", (unsigned)r->stage, (unsigned)r->t,
					(unsigned)r->txa, (unsigned)r->txn, (unsigned)r->rxa, (unsigned)r->rxn);
		}
		for (i = 0u; i < DMA_PROBE_LEN; i++)
		{
			const DMA_Probe_Rec *p = &g_Probe[i];
			fprintf(fp, "C %u %u %u 0x%08X 0x%08X 0x%08X 0x%08X 0x%08X 0x%08X 0x%08X %u %u\n", (unsigned)i,
					(unsigned)p->t0, (unsigned)(p->t1 - p->t0), (unsigned)p->rxa0, (unsigned)p->rxn0,
					(unsigned)p->txa0, (unsigned)p->txn0, (unsigned)p->txs0, (unsigned)p->txa1, (unsigned)p->txn1,
					(unsigned)p->count, (unsigned)p->tsw);
		}
		fclose(fp);
	}
	printf("[DMA PROBE] %s %s: %u trace entries, %u callbacks; TX lead at entry %d..%d words, after Process_Block %d..%d "
		   "(mod %d); buffer mismatches %d; TX DMA next block %u..%u cycles after entry\n",
		   (fp != NULL) ? "appended to" : "FAILED to open", path, (unsigned)g_ProbeTraceN,
		   (unsigned)DMA_PROBE_LEN, lead0Min, lead0Max, lead1Min, lead1Max, ring, mismatch, (unsigned)tswMin,
		   (unsigned)tswMax);
	fflush(stdout);
}
#endif


static void SPORTCallback(
    void        *pAppHandle,
    uint32_t     nEvent,
    void        *pArg
)
{
    /* CASEOF (event type) */
    switch (nEvent)
    {
        /* CASE (buffer processed) */
        case ADI_SPORT_EVENT_RX_BUFFER_PROCESSED:
        	{
        		/* The finished RX buffer is read off the RX DMA's current address, not counted. Counting callbacks broke
        		 * whenever the core was halted (every JTAG printf or file write): a halt spanning an even number of blocks
        		 * swapped the pair for the rest of the run, so the block still being filled was processed and the output
        		 * went to the buffer the TX DMA had already fetched, 2 blocks (8 frames, 42 us) late (DMA probe, 2026-11-06).
        		 * Here the RX DMA is at most a word into the next buffer, or parked at the end of the finished one
        		 * (Buffer4 + 4*COUNT bytes is also where Buffer5 starts when the two are adjacent). Buffer k's output goes
        		 * to the TX buffer of the same parity, which the TX DMA fetches for block k+2 about 16.7 us from now. */
        		uint32_t rxCur = (uint32_t)(uintptr_t)*pREG_DMA11_ADDR_CUR;
        		int done4 = ((rxCur - g_RxBuf5Sys) < 4u * COUNT) || (rxCur == g_RxBuf4Sys + 4u * COUNT);

        		TestCallbackCount +=1;
#if ENABLE_DMA_PROBE
        		uint32_t probeIdx = g_ProbeIdx;
        		DMA_Probe_Rec *pr = (g_ProbeArmed && probeIdx < DMA_PROBE_LEN) ? &g_Probe[probeIdx] : NULL;
        		if (pr != NULL)
        		{
        			cycle_t t;
        			START_CYCLE_COUNT(t);
        			pr->t0   = (uint32_t)t;
        			pr->rxa0 = rxCur;
        			pr->rxn0 = PROBE_RD(pREG_DMA11_DSCPTR_NXT);
        			pr->txa0 = PROBE_RD(pREG_DMA10_ADDR_CUR);
        			pr->txn0 = PROBE_RD(pREG_DMA10_DSCPTR_NXT);
        			pr->txs0 = *pREG_DMA10_STAT;
        			pr->count = done4 ? 1u : 2u;
        		}
#endif

        		if (done4)
        		{
        		   Process_Block(int_SP0ABuffer4, int_SP0ABuffer1);
        		}
        		else
				{
				   Process_Block(int_SP0ABuffer5, int_SP0ABuffer2);
				}
#if ENABLE_DMA_PROBE
        		if (pr != NULL)
        		{
        			cycle_t t;
        			pr->txa1 = PROBE_RD(pREG_DMA10_ADDR_CUR);
        			pr->txn1 = PROBE_RD(pREG_DMA10_DSCPTR_NXT);
        			START_CYCLE_COUNT(t);
        			pr->t1 = (uint32_t)t;
        			do
        			{
        				START_CYCLE_COUNT(t);
        			} while (PROBE_RD(pREG_DMA10_DSCPTR_NXT) == pr->txn1 && (uint32_t)t - pr->t0 < 17000u);
        			pr->tsw = (uint32_t)t - pr->t0;
        			g_ProbeIdx = probeIdx + 1u;
        		}
#endif
        	}

        		break;
        default:
        	 break;
    }



    /* return */
}

/*
 * Prepares SPU configuration.
 *
 * Parameters
 *  None
 *
 * Returns
 *  None
 *
 */
static int SPU_init(void)
{
    if(adi_spu_Init(0, SpuMemory, NULL, NULL, &ghSpu) != ADI_SPU_SUCCESS)
    {
    	REPORT_ERROR("Failed to initialize SPU service\n");
		return FAILED;
    }

    /* Make SPORT 0A to generate secure transactions */
    if(adi_spu_EnableMasterSecure(ghSpu, SPORT_4A_SPU, true) != ADI_SPU_SUCCESS)
    {
    	REPORT_ERROR("Failed to enable Master secure for SPORT0A\n");
		return FAILED;
    }

    /* Make SPORT 0B to generate secure transactions */
    if(adi_spu_EnableMasterSecure(ghSpu, SPORT_4B_SPU, true) != ADI_SPU_SUCCESS)
    {
    	REPORT_ERROR("Failed to enable Master secure for SPORT0B\n");
		return FAILED;
    }

    return SUCCESS;
}


void Switch_Configurator()
{
	int delay11=0xffff;


	/* Software Switch Configuration for Enabling ADC-DAC */
	ConfigSoftSwitches_ADC_DAC();
	POP_WAIT(600u);        /* P1: codec reset asserted (~ADAU_RESET low), codec bus switches on */
#if (POP_PROBE == 2)
	Wait_Ms(POP_RESET_MS); /* reset held: the outputs drop as after a power-up */
#endif

	while(delay11--)
	{
		asm("nop;");
	}

	/* Software Switch Configuration for Re-Setting ADC-DAC  */
	ConfigSoftSwitches_ADAU_Reset();
	POP_WAIT(700u);        /* P2: codec reset released */


	/* wait for Codec to up */
	delay11=0xffff;
	while(delay11--)
	{
		asm("nop;");
	}
}


/*
 * Prepares SRU configuration.
 *
 * Parameters
 *  None
 *
 * Returns
 *  None
 *
 */
void SRU_Init(void)
{
	*pREG_PADS0_DAI0_IE=0xfffff;
	*pREG_PADS0_DAI1_IE=0xfffff;

    SRU2(LOW,DAI1_PBEN05_I);

    SRU2(DAI1_PB05_O,SPT4_ACLK_I); /*DAC clock to SPORT 4A*/
    SRU2(DAI1_PB05_O,SPT4_BCLK_I); /*DAC clock to SPORT 4B*/

    SRU2(DAI1_PB04_O,SPT4_AFS_I);  /*DAC FS to SPORT 4A*/
    SRU2(DAI1_PB04_O,SPT4_BFS_I);  /*DAC FS to SPORT 4B*/
    SRU2(LOW,DAI1_PBEN04_I);

    SRU2(SPT4_AD0_O,DAI1_PB01_I); /* SPORT 4A to DAC*/
    SRU2(HIGH,DAI1_PBEN01_I);

    SRU2(DAI1_PB05_O,DAI1_PB12_I);  /*DAC clock to ADC */
    SRU2(HIGH,DAI1_PBEN12_I);

    SRU2(DAI1_PB04_O,DAI1_PB20_I);  /*DAC FS to ADC */
    SRU2(HIGH,DAI1_PBEN20_I);

    SRU2(DAI1_PB06_O,SPT4_BD0_I);
    SRU2(LOW,DAI1_PBEN06_I);

}

/* Circular rings of DMA_NUM_DESC descriptors; consecutive descriptors alternate between the two buffers, so the
 * ping-pong order is the same as with a 2-descriptor ring */
static void PrepareDescriptors (void)
{
	int *pTx[2] = {int_SP0ABuffer1, int_SP0ABuffer2};
	int *pRx[2] = {int_SP0ABuffer4, int_SP0ABuffer5};
	uint32_t i;

	for (i = 0u; i < DMA_NUM_DESC; i++)
	{
		uint32_t next = (i + 1u) % DMA_NUM_DESC;
#if defined(__ADSPCORTEXA55__)
		iDESC_LIST_SP4A[i].pStartAddr	= (uint32_t)(uintptr_t)pTx[i % 2u];
		iDESC_LIST_SP4A[i].pNxtDscp		= (uint32_t)(uintptr_t)&iDESC_LIST_SP4A[next];
		iSRC_LIST_SP4B[i].pStartAddr	= (uint32_t)(uintptr_t)pRx[i % 2u];
		iSRC_LIST_SP4B[i].pNxtDscp		= (uint32_t)(uintptr_t)&iSRC_LIST_SP4B[next];
#else
		iDESC_LIST_SP4A[i].pStartAddr	= pTx[i % 2u];
		iDESC_LIST_SP4A[i].pNxtDscp		= &iDESC_LIST_SP4A[next];
		iSRC_LIST_SP4B[i].pStartAddr	= pRx[i % 2u];
		iSRC_LIST_SP4B[i].pNxtDscp		= &iSRC_LIST_SP4B[next];
#endif
		iDESC_LIST_SP4A[i].Config		= ENUM_DMA_CFG_XCNT_INT;
		iDESC_LIST_SP4A[i].XCount		= COUNT;
		iDESC_LIST_SP4A[i].XModify		= 4;
		iDESC_LIST_SP4A[i].YCount		= 0;
		iDESC_LIST_SP4A[i].YModify		= 0;

		iSRC_LIST_SP4B[i].Config		= ENUM_DMA_CFG_XCNT_INT;
		iSRC_LIST_SP4B[i].XCount		= COUNT;
		iSRC_LIST_SP4B[i].XModify		= 4;
		iSRC_LIST_SP4B[i].YCount		= 0;
		iSRC_LIST_SP4B[i].YModify		= 0;
	}
}

/* Busy-waits until the TX DMA has fetched its first block (it then waits for the SPORT to drain it); 0 after 10 us */
static int Wait_Tx_Dma_Ready(void)
{
	cycle_t start, now;
	START_CYCLE_COUNT(start);
	do
	{
		if ((*pREG_DMA10_STAT & BITM_DMA_STAT_RUN) == ENUM_DMA_STAT_ACKWAIT)
		{
			return 1;
		}
		START_CYCLE_COUNT(now);
	} while ((uint32_t)now - (uint32_t)start < 10000u);
	return 0;
}

/* Busy-waits for a rising edge of LRCLK (DAI1_PB04, routed to both SPORT FS inputs); 0 after 100 us without one */
static int Wait_Lrclk_Rise(void)
{
	cycle_t start, now;
	uint32_t prev = *pREG_DAI1_PIN_STAT & BITM_DAI_PIN_STAT_PB04;
	START_CYCLE_COUNT(start);
	do
	{
		uint32_t cur = *pREG_DAI1_PIN_STAT & BITM_DAI_PIN_STAT_PB04;
		if (cur != 0u && prev == 0u)
		{
			return 1;
		}
		prev = cur;
		START_CYCLE_COUNT(now);
	} while ((uint32_t)now - (uint32_t)start < 100000u);
	return 0;
}

/*
 * Stop SPORT4 and its DMAs if a previous program left them running. Call first in main(), before adi_initComponents().
 *
 * A core-only reset (CCES_runner, a debugger reload) leaves the peripherals running: SPORT4 A/B and DMA10/11 go on
 * through buffers and descriptors that the new program's memory has replaced, and a DMA can latch an error.
 * adi_sport_Open(4A) resets only its own DMA, then enables the SPORT DMA error interrupt that all half SPORTs share
 * (SEC source 254). An error latched by DMA11 then arrives as IID 0x132 before 4B has a handler: a fatal "no handler
 * registered" in Sport_Init (2026-11-13 18:03). The SEC itself is reset by adi_sec_Init() in adi_initComponents().
 */
typedef struct
{
	uint32_t ctlA, ctlB;       /* SPORT4_CTL_A/B as found */
	uint32_t stat10, stat11;   /* DMA10/11_STAT as found */
	int      found;            /* a half SPORT or a DMA was enabled, or a DMA had latched an interrupt */
} Leftover_Sport;

static Leftover_Sport Stop_Leftover_Sport(void)
{
	const uint32_t dmaW1c = BITM_DMA_STAT_IRQDONE | BITM_DMA_STAT_IRQERR | BITM_DMA_STAT_PIRQ;
	const uint32_t spen   = BITM_SPORT_CTL_A_SPENPRI | BITM_SPORT_CTL_A_SPENSEC;   /* same bits in CTL_B */
	Leftover_Sport s;

	s.ctlA   = *pREG_SPORT4_CTL_A;
	s.ctlB   = *pREG_SPORT4_CTL_B;
	s.stat10 = *pREG_DMA10_STAT;
	s.stat11 = *pREG_DMA11_STAT;
	s.found  = (((s.ctlA | s.ctlB) & spen) != 0u)
	        || (((*pREG_DMA10_CFG | *pREG_DMA11_CFG) & BITM_DMA_CFG_EN) != 0u)
	        || (((s.stat10 | s.stat11) & dmaW1c) != 0u);

	*pREG_SPORT4_CTL_A = 0u;          /* the half SPORTs first, so they stop requesting data */
	*pREG_SPORT4_CTL_B = 0u;
	*pREG_DMA10_CFG    = 0u;          /* EN = 0 stops a channel at once */
	*pREG_DMA11_CFG    = 0u;
	*pREG_DMA10_STAT   = dmaW1c;      /* then clear what they latched (write 1 to clear) */
	*pREG_DMA11_STAT   = dmaW1c;
	/* sticky SPORT errors; the interrupt masks go to 0 until adi_sport_Open() sets them again */
	*pREG_SPORT4_ERR_A = BITM_SPORT_ERR_A_FSERRSTAT | BITM_SPORT_ERR_A_DERRSSTAT | BITM_SPORT_ERR_A_DERRPSTAT;
	*pREG_SPORT4_ERR_B = BITM_SPORT_ERR_B_FSERRSTAT | BITM_SPORT_ERR_B_DERRSSTAT | BITM_SPORT_ERR_B_DERRPSTAT;
	return s;
}

#define CHECK_SPORT_STEP(stepName, result) \
	do { \
		if ((result) != ADI_SPORT_SUCCESS) { \
			printf("  [ERROR] Sport_Init failed at %s, error code = 0x%08X\n", (stepName), (result)); \
			fflush(stdout); \
			return 1; \
		} \
	} while(0)

static int Sport_Init(void)
{
    /* SPORT return code */
    ADI_SPORT_RESULT    eResult;

	/* Open the SPORT Device 4A in Multichannel (TDM8) mode */
	eResult = adi_sport_Open(SPORT_DEVICE_4A,ADI_HALF_SPORT_A,ADI_SPORT_DIR_TX, ADI_SPORT_MC_MODE, SPORTMemory4A,ADI_SPORT_MEMORY_SIZE,&hSPORTDev4ATx);
	CHECK_SPORT_STEP("adi_sport_Open(4A TX)", eResult);

	/* Open the SPORT Device 4B in Multichannel (TDM8) mode */
	eResult = adi_sport_Open(SPORT_DEVICE_4B,ADI_HALF_SPORT_B,ADI_SPORT_DIR_RX, ADI_SPORT_MC_MODE, SPORTMemory4B,ADI_SPORT_MEMORY_SIZE,&hSPORTDev4BRx);
	CHECK_SPORT_STEP("adi_sport_Open(4B RX)", eResult);

	/* Configure the data, clock, frame sync and MCTL of SPORT Device 4A (TX: 4 channels, Slot 0~3 -> DAC 1~4) */
	eResult = adi_sport_ConfigData(hSPORTDev4ATx,ADI_SPORT_DTYPE_SIGN_FILL,31,false,false,false);
	CHECK_SPORT_STEP("adi_sport_ConfigData(4A)", eResult);
	eResult = adi_sport_ConfigClock(hSPORTDev4ATx,32,false,false,false);
	CHECK_SPORT_STEP("adi_sport_ConfigClock(4A)", eResult);
	eResult = adi_sport_ConfigFrameSync(hSPORTDev4ATx,31,false,false,false,true,false,false);
	CHECK_SPORT_STEP("adi_sport_ConfigFrameSync(4A)", eResult);
	eResult = adi_sport_ConfigMC(hSPORTDev4ATx,1u,3u,0u,true);
	CHECK_SPORT_STEP("adi_sport_ConfigMC(4A)", eResult);
	eResult = adi_sport_SelectChannel(hSPORTDev4ATx,0u,3u);
	CHECK_SPORT_STEP("adi_sport_SelectChannel(4A)", eResult);

	/* Configure the data, clock, frame sync and MCTL of SPORT Device 4B (RX: 4 channels on wire, capture 4 channels Slot 0~3) */
	eResult = adi_sport_ConfigData(hSPORTDev4BRx,ADI_SPORT_DTYPE_SIGN_FILL,31,false,false,false);
	CHECK_SPORT_STEP("adi_sport_ConfigData(4B)", eResult);
	eResult = adi_sport_ConfigClock(hSPORTDev4BRx,32,false,(SPORT_RX_SAMPLE_FALLING != 0),false);
	CHECK_SPORT_STEP("adi_sport_ConfigClock(4B)", eResult);
	eResult = adi_sport_ConfigFrameSync(hSPORTDev4BRx,31,false,false,false,true,false,false);
	CHECK_SPORT_STEP("adi_sport_ConfigFrameSync(4B)", eResult);
	eResult = adi_sport_ConfigMC(hSPORTDev4BRx,1u,3u,0u,true);
	CHECK_SPORT_STEP("adi_sport_ConfigMC(4B)", eResult);
	eResult = adi_sport_SelectChannel(hSPORTDev4BRx,0u,3u);
	CHECK_SPORT_STEP("adi_sport_SelectChannel(4B)", eResult);

	/* Register SPORT Callback function */
	eResult = adi_sport_RegisterCallback(hSPORTDev4BRx,SPORTCallback,NULL);
	CHECK_SPORT_STEP("adi_sport_RegisterCallback(4B)", eResult);

	/* Prepare descriptors */
	PrepareDescriptors();

	/* Submit the first buffer for Rx.  */
	eResult = adi_sport_DMATransfer(hSPORTDev4BRx,&iSRC_LIST_SP4B[0],(DMA_NUM_DESC),ADI_PDMA_DESCRIPTOR_LIST, ADI_SPORT_CHANNEL_PRIM);
	CHECK_SPORT_STEP("adi_sport_DMATransfer(4B Rx)", eResult);
	/* The driver has translated the descriptors to system addresses; SPORTCallback compares the RX DMA address with these */
	g_RxBuf4Sys = (uint32_t)(uintptr_t)iSRC_LIST_SP4B[0].pStartAddr;
	g_RxBuf5Sys = (uint32_t)(uintptr_t)iSRC_LIST_SP4B[1].pStartAddr;
	/* Submit the first buffer for Tx.  */
	eResult = adi_sport_DMATransfer(hSPORTDev4ATx,&iDESC_LIST_SP4A[0],(DMA_NUM_DESC),ADI_PDMA_DESCRIPTOR_LIST, ADI_SPORT_CHANNEL_PRIM);
	CHECK_SPORT_STEP("adi_sport_DMATransfer(4A Tx)", eResult);
#if ENABLE_DMA_PROBE
	Dma_Probe_Trace(1u, 5000u);    /* 5 us: TX DMA prefetch with both SPORTs still off */
#endif

	/* Start both SPORTs on the same frame, so S and F keep the same delay from boot to boot. Enabled back to back at a
	 * random moment, the TX could start one frame (5.2 us) after the RX: an FS edge between the two enables, or a TX
	 * enabled before its DMA had the first block (F moved by 1 frame between boots, 2026-11-06). So wait until the TX
	 * DMA holds block 0 (it then waits for the SPORT to drain it), then enable both right after an LRCLK rising edge
	 * (DAI1_PB04, the DAC's frame sync), a full frame before the next frame start. */
	{
		ADI_SPORT_RESULT eResultTx;
		int txReady = Wait_Tx_Dma_Ready();
		int synced;

		adi_osal_EnterCriticalRegion();
		synced = Wait_Lrclk_Rise();
		eResult   = adi_sport_Enable(hSPORTDev4BRx,true);
		eResultTx = adi_sport_Enable(hSPORTDev4ATx,true);
		adi_osal_ExitCriticalRegion();
		CHECK_SPORT_STEP("adi_sport_Enable(4B Rx)", eResult);
		CHECK_SPORT_STEP("adi_sport_Enable(4A Tx)", eResultTx);
		if (!txReady || !synced)
		{
			printf("  [WARN] SPORT start not synchronized (TX DMA ready %d, LRCLK edge %d): TX may start a frame late\n",
				   txReady, synced);
		}
	}
#if ENABLE_DMA_PROBE
	Dma_Probe_Trace(2u, 60000u);   /* 60 us: first frames of both SPORTs (RX callbacks may interrupt the polling) */
#endif

	printf("  [OK] SPORT 4A TX & 4B RX configured and enabled on the same frame\n");
	fflush(stdout);

	return eResult;

}

#if (ADI_CONFIG_CONTINUOUS_AUDIO == 0)
static int Sport_Stop(void)
{
    /* SPORT return code */
    ADI_SPORT_RESULT    eResult;

    /*Stop the DMA transfer of  Sport Device 4B */
	eResult = adi_sport_StopDMATransfer(hSPORTDev4BRx);
	CHECK_RESULT(eResult);
	/*Stop the DMA transfer of  Sport Device 4A */
	eResult = adi_sport_StopDMATransfer(hSPORTDev4ATx);
	CHECK_RESULT(eResult);
	/*Close Sport Device 4B */
	eResult = adi_sport_Close(hSPORTDev4BRx);
	CHECK_RESULT(eResult);
	/*Close Sport Device 4A */
	eResult = adi_sport_Close(hSPORTDev4ATx);
	CHECK_RESULT(eResult);

	return eResult;
}
#endif

void Write_TWI_8bit_Reg(unsigned char Reg_ID, unsigned char Tx_Data)
{
	devBuffer[0] = Reg_ID;
	devBuffer[1] = Tx_Data;
	adi_twi_Write(hTwiDevice, devBuffer, 2u, false);
}

unsigned char Read_TWI_8bit_Reg(unsigned char Reg_ID)
{
	ADI_TWI_RESULT eResult;
	unsigned char Rx_Data;

	/* write register address */
	devBuffer[0] = Reg_ID;
	eResult = adi_twi_Write(hTwiDevice, devBuffer, 1u, true);
	if(eResult!=ADI_TWI_SUCCESS)
	{
		REPORT_ERROR("TWI write failed 0x%08X\n", eResult);
	}

	/* read register value */
	eResult = adi_twi_Read(hTwiDevice, &Rx_Data, 1u, false);
	if(eResult!=ADI_TWI_SUCCESS)
	{
		REPORT_ERROR("TWI Read failed 0x%08X\n", eResult);
	}

	return Rx_Data;
}

static int Init_TWI(void)
{

	ADI_TWI_RESULT eResult;

	eResult = adi_twi_Open(TWIDEVNUM, ADI_TWI_MASTER, &TwideviceMemory[0],
			   	ADI_TWI_MEMORY_SIZE, &hTwiDevice);
	if(eResult!=ADI_TWI_SUCCESS)
	{
		REPORT_ERROR("TWI Open failed 0x%08X\n", eResult);
	}

	eResult = adi_twi_SetPrescale(hTwiDevice, PRESCALEVALUE);
	if(eResult!=ADI_TWI_SUCCESS)
	{
		REPORT_ERROR("TWI Set Prescale failed 0x%08X\n", eResult);
	}

	eResult = adi_twi_SetBitRate(hTwiDevice, BITRATE);
	if(eResult!=ADI_TWI_SUCCESS)
	{
		REPORT_ERROR("TWI Set Bitrate failed 0x%08X\n", eResult);
	}


	eResult = adi_twi_SetDutyCycle(hTwiDevice, DUTYCYCLE);
	if(eResult!=ADI_TWI_SUCCESS)
	{
		REPORT_ERROR("TWI Set Duty cycle failed 0x%08X\n", eResult);
	}

	eResult = adi_twi_SetHardwareAddress(hTwiDevice, TARGETADDR);
	if(eResult!=ADI_TWI_SUCCESS)
	{
		REPORT_ERROR("TWI Set Hw address failed 0x%08X\n", eResult);
	}

	return eResult;
}

static int Stop_TWI(void)
{
	ADI_TWI_RESULT eResult;

	eResult = adi_twi_Close(hTwiDevice);
	CHECK_RESULT(eResult);

	return eResult;
}

/*****************************************************************************************************************************/

/* Config_array_DAC rows first..last written and read back; 0 at the first one that does not hold (printed) */
static int Dac_Rows(int first, int last)
{
	int i;
	for (i = first; i <= last; i++)
	{
		Write_TWI_8bit_Reg(Config_array_DAC[i].Reg_Add, Config_array_DAC[i].Value);
		Config_read_DAC[i] = Read_TWI_8bit_Reg(Config_array_DAC[i].Reg_Add);
		if (Config_array_DAC[i].Value != Config_read_DAC[i])
		{
			printf("  [ERROR] ADAU_1962 failed at idx %d (reg 0x%02X): wrote 0x%02X, read back 0x%02X\n",
				   i, Config_array_DAC[i].Reg_Add, (unsigned char)Config_array_DAC[i].Value, (unsigned char)Config_read_DAC[i]);
			fflush(stdout);
			return 0;
		}
	}
	return 1;
}

/* DAC1-12 powered down (off 1) or up (off 0) in PDN_CTRL_2/3; 1 when both read back as written, else printed with tag */
static int Dac_Channels(int off, const char *tag)
{
	const unsigned char v2 = off ? 0xffu : 0x00u;
	const unsigned char v3 = off ? 0x0fu : 0x00u;
	unsigned char r2, r3;
	Write_TWI_8bit_Reg(ADAU1962_PDN_CTRL_2, v2);
	Write_TWI_8bit_Reg(ADAU1962_PDN_CTRL_3, v3);
	r2 = Read_TWI_8bit_Reg(ADAU1962_PDN_CTRL_2);
	r3 = Read_TWI_8bit_Reg(ADAU1962_PDN_CTRL_3);
	if ((r2 != v2) || (r3 != v3))
	{
		printf("  [%s] ADAU_1962 DAC1-12 power-%s: PDN_CTRL_2/3 wrote 0x%02X/0x%02X, read back 0x%02X/0x%02X\n",
			   tag, off ? "down" : "up", v2, v3, r2, r3);
		fflush(stdout);
		return 0;
	}
	return 1;
}

/* PLL and PUP (ADAU_1962_Pllinit), then the table muted, DAC1-12 powered as DAC_POWER_ORDER says (orders 2 and 3: on
 * settleMs after the set-up), the unmute last */
static int ADAU_1962_init(int order, uint32_t settleMs)
{
	char note[48] = "";
	ADAU_1962_Pllinit(order);
	if (!Dac_Rows(0, 0))
	{
		return FAILED;
	}
	POP_WAIT(1200u);       /* P7: PDN_THRMSENS_CTRL_1 (its reset value) */
	if (order == 0)
	{
		if (!Dac_Channels(1, "ERROR"))
		{
			return FAILED;
		}
		POP_WAIT(1300u);   /* P8: DAC1-12 down */
	}
	if (!Dac_Rows(1, 1))
	{
		return FAILED;
	}
	POP_WAIT(1500u);       /* P10: MMUTE */
	if (!Dac_Rows(2, DAC_ROWS - 2))
	{
		return FAILED;
	}
	POP_WAIT(1600u);       /* P11: serial port, volumes, DAC power modes */
	if (order != 1)
	{
		if (order >= 2)
		{
			Wait_Ms(settleMs);
			snprintf(note, sizeof(note), ", DAC1-12 on %u ms after the set-up", (unsigned)settleMs);
		}
		if (!Dac_Channels(0, "ERROR"))
		{
			return FAILED;
		}
		POP_WAIT(1700u);   /* P12: DAC1-12 up */
	}
	if (!Dac_Rows(DAC_ROWS - 1, DAC_ROWS - 1))
	{
		return FAILED;
	}
	POP_WAIT(1900u);       /* P14: unmute, TDM4 192 kHz */
	printf("  [OK] ADAU_1962 configured successfully (%d table rows verified, DAC power order %d%s)\n", DAC_ROWS, order,
		   note);
	fflush(stdout);

	return SUCCESS;
}

static int ADAU_1962_Pllinit(int order)
{
	int status,delay1=0xffff;
	int timeout = 500000;

	ADI_TWI_RESULT eResult;

   	eResult = adi_twi_SetHardwareAddress(hTwiDevice, TARGETADDR_1962);
	if(eResult!=ADI_TWI_SUCCESS)
	{
		REPORT_ERROR("TWI Set Hw address failed 0x%08X\n", eResult);
	}

	if (order == 2)
	{
		/* The data sheet wants PUP as the first write: the read-back shows whether these hold before it */
		if (Dac_Channels(1, "POP"))
		{
			printf("  [POP] DAC1-12 powered down before PUP (read back as written)\n");
			fflush(stdout);
		}
		POP_WAIT(1300u);   /* P8: DAC1-12 down */
	}
	Write_TWI_8bit_Reg(ADAU1962_PLL_CTL_CTRL0,0x01);
	if (order == 3)
	{
		(void)Dac_Channels(1, "POP");
	}
	POP_WAIT(800u);        /* P3: PUP = 1, master power-up (order 3: DAC1-12 down right after it) */
	while(delay1--)
	{
		asm("nop;");
	}

	Write_TWI_8bit_Reg(ADAU1962_PLL_CTL_CTRL0,0x05);
	POP_WAIT(900u);        /* P4: MCS = 512 x fS */

	delay1=0xffff;
	while(delay1--)
	{
		asm("nop;");
	}

	Write_TWI_8bit_Reg(ADAU1962_PLL_CTL_CTRL1,0x2A); /* Bit 3=1: Enable DAC Automute on PLL Unlock; Bit 1=1: VREF ON */
	POP_WAIT(1000u);       /* P5: VREF_EN, PLL automute (the reset value) */
	delay1=0xffff;
	while(delay1--)
	{
		asm("nop;");
	}
	status=Read_TWI_8bit_Reg(ADAU1962_PLL_CTL_CTRL1);
	while(!((status & 0x4)>>2) && --timeout)
	{
		status=Read_TWI_8bit_Reg(ADAU1962_PLL_CTL_CTRL1);
	}
	POP_WAIT(1100u);       /* P6: PLL locked */

	if (timeout == 0) {
		printf("  [WARN] ADAU_1962 PLL lock TIMEOUT! status=0x%02X\n", status);
	} else {
		printf("  ADAU_1962 PLL locked OK (status=0x%02X)\n", status);
	}
	fflush(stdout);

	return eResult;
}




static int ADAU_1979_init(void)
{	int i;

	ADAU_1979_Pllinit();

	for(i=0;i<16;i++)
	{
		Write_TWI_8bit_Reg(Config_array_ADC[i].Reg_Add,Config_array_ADC[i].Value);
		Config_read_ADC[i]=Read_TWI_8bit_Reg(Config_array_ADC[i].Reg_Add);
		if(Config_array_ADC[i].Value!= Config_read_ADC[i])
		{
			printf("  [ERROR] ADAU_1979 failed at idx %d (reg 0x%02X): wrote 0x%02X, read back 0x%02X\n",
				   i, Config_array_ADC[i].Reg_Add, (unsigned char)Config_array_ADC[i].Value, (unsigned char)Config_read_ADC[i]);
			fflush(stdout);
			return FAILED;
		}
	}
	printf("  [OK] ADAU_1979 configured successfully (all 16 registers verified)\n");
	fflush(stdout);

	return SUCCESS;
}

static int ADAU_1979_Pllinit(void)
{

	int status,delay1=0xffff;
	int timeout = 500000;

	ADI_TWI_RESULT eResult;

   	eResult = adi_twi_SetHardwareAddress(hTwiDevice, TARGETADDR_1979);
	if(eResult!=ADI_TWI_SUCCESS)
	{
		REPORT_ERROR("TWI Set Hw address failed 0x%08X\n", eResult);
	}

   	Write_TWI_8bit_Reg(ADAU1979_REG_POWER,0x01);
	Write_TWI_8bit_Reg(ADAU1979_REG_PLL,0x43); /* 0x40 (PLL_MUTE enabled) + 0x03 (MCS=011 for 192kHz) */
	status=Read_TWI_8bit_Reg(ADAU1979_REG_PLL);
	while(delay1--)
	{
		asm("nop;");
	}
	while(!((status & 0x80)>>7) && --timeout)
	{
		status=Read_TWI_8bit_Reg(ADAU1979_REG_PLL);
		asm("nop;");
	}

	if (timeout == 0) {
		printf("  [WARN] ADAU_1979 PLL lock TIMEOUT! status=0x%02X\n", status);
	} else {
		printf("  ADAU_1979 PLL locked OK (status=0x%02X)\n", status);
	}
	fflush(stdout);

	return eResult;

}

/*
 * Main function
 */
int main(int argc, char *argv[])
{
	/**
	 * Initialize managed drivers and/or services that have been added to
	 * the project.
	 * @return zero on success
	 */

	uint32_t Result=0;
	Leftover_Sport leftover;

	/* Before anything else: a reload after a core-only reset finds the previous program's SPORT4 and DMAs running */
	leftover = Stop_Leftover_Sport();
	POP_WAIT(2000u);       /* P0: main() has started; steps before this are not the codec set-up */

	adi_initComponents();
#if defined(__ADSPARM__)
	adi_core_enable(ADI_CORE_SHARC0);
	#if (__NUM_SHARC_CORES__ == 2)
	adi_core_enable(ADI_CORE_SHARC1);
	#endif
#elif (__NUM_ARM_CORES__ == 0)
	adi_core_enable(ADI_CORE_SHARC1);
#endif

	printf("\n========================================\n");
	printf("=== SC598 ANC Talkthrough Diagnostic ===\n");
	printf("========================================\n");
	if (leftover.found)
	{
		printf("[Step 0] SPORT4/DMA10-11 left by the previous program, stopped and cleared: SPORT4 CTL A/B 0x%08X/0x%08X,"
			   " DMA10/11 STAT 0x%08X/0x%08X%s\n", (unsigned)leftover.ctlA, (unsigned)leftover.ctlB,
			   (unsigned)leftover.stat10, (unsigned)leftover.stat11,
			   (((leftover.stat10 | leftover.stat11) & BITM_DMA_STAT_IRQERR) != 0u) ? " (DMA error latched)" : "");
	}
	else
	{
		printf("[Step 0] SPORT4/DMA10-11 idle at boot\n");
	}
	fflush(stdout);

    /* SPU initialization */
	if (Result==0u)
	{
		Result=SPU_init();
		printf("[Step 1] SPU_init Result = %u\n", Result);
		fflush(stdout);
	}

#if (POP_PROBE == 2)
	Pop_Order();
#endif

    /* Switch Configuration */
	Switch_Configurator();
	printf("[Step 2] Switch_Configurator Done\n");
	fflush(stdout);

	/* SRU Configuration */
	SRU_Init();
	printf("[Step 3] SRU_Init Done\n");
	fflush(stdout);

	/* TWI Initialization */
	if (Result==0u)
	{
		Result=Init_TWI();
		printf("[Step 4] Init_TWI Result = %u\n", Result);
		fflush(stdout);
	}

	/* ADAU1962 Initialization */
	if (Result==0u)
	{
		printf("[Step 5] Configuring ADAU1962 DAC...\n");
		fflush(stdout);
		Result=ADAU_1962_init(DAC_ORDER, DAC_SETTLE);
	}

	/* ADAU1979 Initialization */
	if (Result==0u)
	{
		printf("[Step 6] Configuring ADAU1979 ADC...\n");
		fflush(stdout);
		Result=ADAU_1979_init();
	}

#if (APP_MODE == APP_MODE_ANC)
	/* ANC Algorithm Initialization */
	ANC_Init();
#if ANC_PATHS_FROM_HOST_ON
	Load_Paths();   /* on-site S-hat / F-hat if tools/export_paths.py --runtime wrote them */
#if ANC_TACH_ON
	Load_Tach_Table();   /* after the paths: the table must match the S-hat in use */
#endif
#endif
	printf("[Step 7] ANC Algorithm Initialized\n");
	fflush(stdout);
#elif (APP_MODE == APP_MODE_DIAG_DAC_ID)
	Id_Tone_Init();
#elif (APP_MODE == APP_MODE_SPEAKER_TEST)
	Spk_Init();
#endif

	/* SPORT Initialization */
	if (Result==0u)
	{
		printf("[Step 8] Configuring SPORT 4A/4B (TDM4 mode)...\n");
		fflush(stdout);
		Result=Sport_Init();
	}

	/* Close TWI */
	if (Result==0u)
	{
		Result=Stop_TWI();
		printf("[Step 9] TWI Stopped OK\n");
		fflush(stdout);
	}

	if (Result == 0u)
	{
		printf("\n=======================================================\n");
		printf(">>> SYSTEM READY: Running audio streaming talkthrough <<<\n");
#if (APP_MODE == APP_MODE_ANC)
#if ANC_TACH_ON
		printf(">>> MODE: ANC (fan tach reference: narrowband FxLMS per fan order, 48 kHz core, codec 192 kHz)\n");
		printf(">>> Clamp %g; ANC starts %u s after boot; tach on J16 Tip (slot %d), %d pulses per revolution, f0 from "
			   "the last %d revolutions; Err guard band %s\n", ANC_SAFE_OUTPUT_LIMIT, ANC_START_DELAY_S, ANC_TACH_SLOT,
			   ANC_TACH_PPR, ANC_TACH_REVS, ANC_REF_BAND_NAME);
#else
		printf(">>> MODE: ANC (FxNLMS, 48 kHz core, codec 192 kHz)\n");
		printf(">>> Ref band %s, mu %g, eps %g, clamp %g; ANC starts %u s after boot\n",
			   ANC_REF_BAND_NAME, ANC_MU, ANC_EPSILON, ANC_SAFE_OUTPUT_LIMIT, ANC_START_DELAY_S);
#if ANC_UPDATE_BAND_ON
		printf(">>> W update sees only that band: Err and x' go through the same band-pass first\n");
#endif
#endif
#if ANC_PATHS_FROM_HOST_ON
		printf(">>> S-hat: %s%s%s\n", g_PathLoadedS ? ANC_PATH_FILE_S : "compiled-in second_path.h",
			   g_PathLoadedS ? ": " : "", g_PathNoteS);
		printf(">>> F-hat: %s%s%s\n", g_PathLoadedF ? ANC_PATH_FILE_F : "compiled-in feedback_path.h",
			   g_PathLoadedF ? ": " : "", g_PathNoteF);
#endif
#if ANC_TACH_ON
		Tach_Banner();
#endif
#if ANC_RESCALE
		printf(">>> Output limit %g kept by scaling W down (anti-windup: no clipping, W does not grow past it)\n",
			   ANC_SAFE_OUTPUT_LIMIT);
#endif
		printf(">>> Divergence guard: speaker muted if over %.0f%% of samples clip (%.2f s average), the Err in the"
			   " ref band gets %.1f dB louder than with the speaker off (%.1f s average), or y below %.0f Hz gets over"
			   " %.0f dBFS (%.2f s average)\n",
			   100.0f * ANC_TRIP_CLIP_FRACTION, ANC_TRIP_TAU_S, ANC_TRIP_ERR_DB, ANC_TRIP_ERR_TAU_S,
			   ANC_TRIP_LOW_HZ, ANC_TRIP_LOW_DBFS, ANC_TRIP_TAU_S);
#if ANC_TRIP_ERR_F0
		printf(">>> Guard 2 follows the fan: its baseline is raised by (f0 / f0 when it was taken)^%d while the fan runs"
			   " faster (tach f0), never lowered (ANC_TRIP_ERR_F0)\n", ANC_TRIP_ERR_F0_EXP);
#endif
#if !ANC_TACH_ON
		printf(">>> Divergence guard 4: speaker muted if the W energy (sum w^2) passes %g, checked every %.2f ms\n",
			   ANC_TRIP_W2, 1000.0f * (float)ANC_W_TAPS / (float)ANC_TRIP_W2_CHUNK / (float)ANC_CORE_FS);
#endif
#if ANC_GATE
		printf(">>> Transient gate: while the Err in the ref band (%.0f ms average) is %.0f dB over guard 2's average, and"
			   " %u ms after, guard 2 skips it" ANC_GATE_W_TEXT "; at most %u ms in a row (ANC_GATE_*)\n",
			   1000.0f * ANC_GATE_FAST_TAU_S, ANC_GATE_DB, ANC_GATE_HOLD_MS, ANC_GATE_MAX_MS);
#endif
#if (ANC_PRINTS_AFTER_START == 0)
		printf(">>> No status prints while ANC runs (JTAG printf would freeze the output), back after a trip\n");
#endif
#if (ANC_AUTO_OFF_S > 0u)
		printf(">>> Output switched off %u s after the ANC start (ANC_AUTO_OFF_S), W frozen; it stays off\n",
			   ANC_AUTO_OFF_S);
#endif
#if ANC_AUTO_RESTART_ON
		printf(">>> After a divergence trip: automatic restart (W = 0) after %u s muted; a trip within %u s of the last"
			   " start counts as in a row, and after %u restarts in a row it stays muted (ANC_AUTO_RESTART_*)\n",
			   ANC_AUTO_RESTART_S, ANC_AUTO_RESTART_GOOD_S, ANC_AUTO_RESTART_MAX);
#endif
#if ANC_BUTTONS_ON
		printf(">>> Buttons: SW4 = speaker output off/on (W kept), SW3 = restart ANC (W = 0); "
			   "LED9 = output on, LED10 = divergence trip, LED7 = alive\n");
#endif
#if ANC_DIAG_REPORT
		printf(">>> Diagnostics: after a trip or the timed switch-off, status every %u ms and the last %u samples (%s)\n",
			   ANC_DIAG_TICK_MS, ANC_DIAG_SNAP, ANC_DIAG_FILE);
#endif
		printf(">>> Output Jack J18:    Left = Mute, Right = Anti-noise y(n)\n");
		printf(">>> Output Jack J4/J17: Left = Err Mic, Right = Ref Mic\n");
#elif (APP_MODE == APP_MODE_PATH_MEASURE)
		printf(">>> MODE: Path Measurement Bridge for tools/pathmeas.py (through the 48 kHz core boundary)\n");
		printf(">>> Input Jack J12:  Slot %d = Ref Mic, Slot %d = Error Mic\n", J12_REF_MIC_SLOT, J12_ERR_MIC_SLOT);
		printf(">>> Input Jack J16:  Slot %d = Sweep (R), Slot %d = Timing Ref (L)\n", J16_SWEEP_SLOT, J16_CHIRP_SLOT);
		printf(">>> Output Jack J18: Left = Mute, Right = Sweep to Speaker Amp (Gain = %dx)\n", CALIBRATION_SWEEP_GAIN);
		printf(">>> Output Jack J17: Left (Tip) = Err + Ref, Right (Ring) = Ref Mic + Ref (Ref Gain = %.4fx)\n", CALIBRATION_CHIRP_GAIN);
		printf(">>> PC: pathmeas.py measure --path S with J17 Left in the US205 mic input, --path F with J17 Right\n");
#elif (APP_MODE == APP_MODE_DIAG_MIC)
		printf(">>> MODE: DIAG Mic Passthrough\n");
		printf(">>> Output Jack J18:    Left = Mute, Right = Ref Mic\n");
		printf(">>> Output Jack J4/J17: Left = Err Mic, Right = Ref Mic\n");
#elif (APP_MODE == APP_MODE_DIAG_LINE_IN)
		printf(">>> MODE: DIAG J16 Line-In Check\n");
		printf(">>> J18 & J4/J17 Left  <- J16 Left  (Slot %d)\n", J16_CHIRP_SLOT);
		printf(">>> J18 & J4/J17 Right <- J16 Right (Slot %d)\n", J16_SWEEP_SLOT);
#elif (APP_MODE == APP_MODE_DIAG_DAC_ID)
		printf(">>> MODE: DIAG DAC Slot ID Beeps (1 kHz, -20 dBFS, every 2 s)\n");
		printf(">>> Slot 0 = 1 beep, Slot 1 = 2 beeps, Slot 2 = 3 beeps, Slot 3 = 4 beeps\n");
		printf(">>> Expected: J18 L/R = 1/2 beeps, J4/J17 L/R = 3/4 beeps\n");
#elif (APP_MODE == APP_MODE_SPEAKER_TEST)
		Spk_Print_Plan();
#endif
		printf("=======================================================\n\n");
		fflush(stdout);
	}
	else
	{
		printf("\n>>> INITIALIZATION FAILED: Error code %u <<<\n\n", Result);
		fflush(stdout);
	}

#if (ADI_CONFIG_CONTINUOUS_AUDIO==0)

	while(1)
	{
		if(TestCallbackCount == 8000)
		{
			int delay=0xffffff;
			while(delay--)
			{
				asm("nop;");
			}

			if (Result==0u)
			{
				Result=Sport_Stop();
			}

			if(Result==0u)
			{
				DEBUG_INFORMATION("All done\n");
			}
			else
			{
				DEBUG_INFORMATION("Example failed.\n");
			}

			break;
		}
	}
#elif (ADI_CONFIG_CONTINUOUS_AUDIO==1)
#if ENABLE_DMA_PROBE
	/* Let ~0.5 s pass after the last start-up printf (JTAG I/O halts the core), record DMA_PROBE_LEN callbacks, then
	 * write them to the host PC over JTAG */
	{
		uint32_t t0 = TestCallbackCount;
		while ((uint32_t)(TestCallbackCount - t0) < CALLBACKS_PER_S / 2u) {}
		g_ProbeArmed = 1u;
		while (g_ProbeIdx < DMA_PROBE_LEN) {}
		g_ProbeArmed = 0u;
		Dma_Probe_Write();
	}
#endif
#if ENABLE_ADC_CAPTURE
	/* Skip ~1 s of start-up, take a fresh capture, then write it to the host PC over JTAG
	 * (one sample per line: decimal and hex). Audio glitches while writing; capture is already done. */
	{
		uint32_t t0 = TestCallbackCount;
		uint32_t n;
		FILE *fp;
		const char *path = Host_Path(ADC_CAPTURE_FILE);
		while ((uint32_t)(TestCallbackCount - t0) < CALLBACKS_PER_S) {}
		g_AdcCaptureIdx = 0;
		g_AdcCaptureDone = 0;
		while (!g_AdcCaptureDone) {}
		fp = fopen(path, "w");
		if (fp != NULL)
		{
			for(n=0; n<ADC_CAPTURE_LEN; n++)
			{
				fprintf(fp, "%d\t0x%08X\n", g_AdcCapture[n], (unsigned int)g_AdcCapture[n]);
			}
			fclose(fp);
			printf("[CAPTURE] wrote %u samples of slot %d to %s\n", ADC_CAPTURE_LEN, ADC_CAPTURE_SLOT, path);
		}
		else
		{
			printf("[CAPTURE] fopen failed: %s\n", path);
		}
		fflush(stdout);
	}
#endif
#if (APP_MODE == APP_MODE_SPEAKER_TEST)
	if (Result == 0u)
	{
		Spk_Run();   /* prints each step once it has faded out, then a summary; the output stays muted afterwards */
	}
#endif
#if ENABLE_SLOT_PEAK_METER || ENABLE_CYCLE_METER || ANC_STATUS_ON
	{
		uint32_t lastCount = TestCallbackCount;
#if ENABLE_SLOT_PEAK_METER
		int s, peak[4];
#endif
#if (APP_MODE == APP_MODE_ANC)
		int runPrints = 0;   /* prints since ANC started */
		int tripPrinted = 0; /* [ANC TRIP] is out; the periodic prints come back (the speaker is muted) */
		int offPrinted = 0;  /* [ANC OFF] (ANC_AUTO_OFF_S) is out; the periodic prints come back (the output stays off) */
#if ANC_AUTO_RESTART_ON
		unsigned autoTries = 0u;  /* automatic restarts in a row (ANC_AUTO_RESTART_MAX); SW3 sets it back to 0 */
		uint32_t autoFrom = 0u;   /* TestCallbackCount when the trip report was out: the restart wait counts from here */
#endif
#endif
#if ENABLE_CYCLE_METER
		cycle_t lastStamp;
		START_CYCLE_COUNT(lastStamp);
#endif
#if ANC_BUTTONS_ON
		uint32_t btnCount = TestCallbackCount;
		Buttons_Init();
#endif
		while(1)
		{
#if ANC_BUTTONS_ON
			if ((uint32_t)(TestCallbackCount - btnCount) >= BTN_POLL_CALLBACKS)
			{
				btnCount = TestCallbackCount;
				if (Buttons_Poll())   /* SW3 restarted ANC: a new trip or switch-off is logged again, prints stop */
				{
					tripPrinted = 0;
					offPrinted  = 0;
					runPrints   = 0;
#if ANC_AUTO_RESTART_ON
					autoTries     = 0u;   /* a person restarted it: the automatic restarts count from 0 again */
					g_AutoPending = 0;
#endif
				}
			}
#endif
#if (APP_MODE == APP_MODE_ANC)
			/* Divergence guard (ANC_TRIP_*, anc_fxnlms.h): ANC_Get_Trip waits until the ISR has muted the speaker;
			 * log when and why */
			if (!tripPrinted)
			{
				ANC_Trip trip;
				if (ANC_Get_Trip(&trip))
				{
					if (trip.reason == ANC_TRIP_NAN)
					{
						printf("\n[ANC TRIP] W turned NaN %.1f s after ANC started.\n", trip.seconds);
					}
					else if (trip.reason == ANC_TRIP_ERR)
					{
						printf("\n[ANC TRIP] Diverged %.1f s after ANC started: Err in the ref band %.1f dB louder than with"
							   " the speaker off (%.1f s average), y before the limit up to %.2f, about %.0f Hz.\n",
							   trip.seconds, trip.err_db, ANC_TRIP_ERR_TAU_S, trip.y_peak, trip.freq_hz);
#if ANC_TRIP_ERR_F0
						printf("[ANC TRIP] Guard 2's baseline raised %.1f dB for the fan: f0 %.0f Hz in its average, %.0f Hz"
							   " when the baseline was taken (ANC_TRIP_ERR_F0).\n",
							   trip.err_base_db, trip.f0_hz, trip.f0_base_hz);
#endif
					}
					else if (trip.reason == ANC_TRIP_LOW)
					{
						printf("\n[ANC TRIP] Diverged %.1f s after ANC started: y below %.0f Hz at %.1f dBFS (limit %.0f,"
							   " %.2f s average), y before the limit up to %.2f, about %.0f Hz.\n",
							   trip.seconds, ANC_TRIP_LOW_HZ, trip.low_dbfs, ANC_TRIP_LOW_DBFS, ANC_TRIP_TAU_S,
							   trip.y_peak, trip.freq_hz);
					}
					else if (trip.reason == ANC_TRIP_W)
					{
						printf("\n[ANC TRIP] Diverged %.1f s after ANC started: W energy (sum w^2) %.4g over the limit %.4g,"
							   " y before the limit up to %.2f, about %.0f Hz.\n",
							   trip.seconds, trip.w2, ANC_TRIP_W2, trip.y_peak, trip.freq_hz);
					}
					else
					{
						printf("\n[ANC TRIP] Diverged %.1f s after ANC started: %.0f%% of samples clipped at %g (%.2f s average),"
							   " y before the clamp up to %.2f, about %.0f Hz.\n",
							   trip.seconds, 100.0f * trip.clip_frac, ANC_SAFE_OUTPUT_LIMIT, ANC_TRIP_TAU_S,
							   trip.y_peak, trip.freq_hz);
					}
#if ANC_GATE
					{
						uint32_t gateN;
						float gateMs;
						ANC_Get_Gate(&gateN, &gateMs);
						printf("[ANC TRIP] Transient gate (ANC_GATE): closed %u times, %.0f ms in all, since ANC started.\n",
							   gateN, gateMs);
					}
#endif
#if ANC_AUTO_RESTART_ON
					if (trip.seconds >= (float)ANC_AUTO_RESTART_GOOD_S)
					{
						autoTries = 0u;   /* ANC ran long enough since the last (re)start: not in a row */
					}
					g_AutoPending = (autoTries < ANC_AUTO_RESTART_MAX) ? 1 : 0;
					if (g_AutoPending)
					{
						printf("[ANC TRIP] Speaker muted (y = 0), W frozen. Automatic restart %u/%u in %u s"
							   " (ANC_AUTO_RESTART_S).\n\n", autoTries + 1u, ANC_AUTO_RESTART_MAX, ANC_AUTO_RESTART_S);
					}
					else
					{
						printf("[ANC TRIP] Speaker muted (y = 0), W frozen. Tripped again within %u s after each of %u automatic"
							   " restarts (ANC_AUTO_RESTART_MAX), so it stays muted: " ANC_RESTART_HOW ".\n\n",
							   ANC_AUTO_RESTART_GOOD_S, ANC_AUTO_RESTART_MAX);
					}
#elif ANC_BUTTONS_ON
					printf("[ANC TRIP] Speaker muted (y = 0), W frozen. Press SW3 to restart ANC (W = 0), or reboot.\n\n");
#else
					printf("[ANC TRIP] Speaker muted (y = 0), W frozen. Reboot to run ANC again.\n\n");
#endif
					fflush(stdout);
#if ANC_DIAG_REPORT
					Diag_Report();
#endif
					tripPrinted = 1;
#if ANC_AUTO_RESTART_ON
					autoFrom = TestCallbackCount;
#endif
				}
			}
#if ANC_AUTO_RESTART_ON
			/* Automatic restart (ANC_AUTO_RESTART_*, anc_fxnlms.h): ANC_AUTO_RESTART_S s of callbacks after the trip
			 * report, do what SW3 does. A JTAG halt stops the callbacks too, so the wait is time the core ran with the
			 * speaker muted (the guard 2 baseline is updated meanwhile). The print comes first, while y is still 0 */
			if (g_AutoPending && tripPrinted
				&& ((uint32_t)(TestCallbackCount - autoFrom) >= ANC_AUTO_RESTART_S * CALLBACKS_PER_S))
			{
				g_AutoPending = 0;
				autoTries++;
				/* #n = TestCallbackCount, the same counter as the [ANC #n] status lines */
				printf("[ANC AUTO] Restart %u/%u (#%u): W = 0, guards re-armed, output fades in.\n", autoTries,
					   ANC_AUTO_RESTART_MAX, TestCallbackCount);
				fflush(stdout);
				if (ANC_Restart())
				{
					tripPrinted = 0;
					offPrinted  = 0;
					runPrints   = 0;
				}
				else
				{
					printf("[ANC AUTO] Restart failed: the audio interrupt did not take it. Still muted.\n");
					fflush(stdout);
				}
			}
#endif
			/* Timed switch-off (ANC_AUTO_OFF_S): ANC_Get_Auto_Off waits until the output has faded out and stayed 0 */
			if (!offPrinted && !tripPrinted)
			{
				float offSeconds;
				if (ANC_Get_Auto_Off(&offSeconds))
				{
					printf("\n[ANC OFF] Output switched off %.1f s after ANC started (ANC_AUTO_OFF_S), W frozen.\n",
						   offSeconds);
#if ANC_GATE
					{
						uint32_t gateN;
						float gateMs;
						ANC_Get_Gate(&gateN, &gateMs);
						printf("[ANC OFF] Transient gate (ANC_GATE): closed %u times, %.0f ms in all, since ANC started.\n",
							   gateN, gateMs);
					}
#endif
					printf("\n");
					fflush(stdout);
#if ANC_DIAG_REPORT
					Diag_Report();
#endif
					offPrinted = 1;
				}
			}
#endif
			if ((uint32_t)(TestCallbackCount - lastCount) >= PEAK_METER_CALLBACKS)
			{
				lastCount = TestCallbackCount;
#if (APP_MODE == APP_MODE_ANC)
				/* Tripped and still fading out: a JTAG halt now would freeze y (the DMA replays its last buffers) */
				if (ANC_Trip_Pending())
				{
					continue;
				}
				/* Quiet once ANC has run for ANC_PRINTS_AFTER_START prints: JTAG printf halts the core -> clicks.
				 * After a divergence trip or the timed switch-off the speaker gets 0, so printing resumes */
				if (ANC_Is_Running() && !tripPrinted && !offPrinted)
				{
					if ((ANC_PRINTS_AFTER_START >= 0) && (runPrints >= ANC_PRINTS_AFTER_START))
					{
						continue;
					}
					runPrints++;
				}
#endif
#if ENABLE_CYCLE_METER
				{
					uint32_t cmax = g_CycleMax, csum = g_CycleSum, cn = g_CycleBlocks;
					float cavg, period;
					cycle_t elapsed;
					STOP_CYCLE_COUNT(elapsed, lastStamp);  /* core cycles since last print */
					START_CYCLE_COUNT(lastStamp);
					/* Measured block period in core cycles; should equal BLOCK_BUDGET_CYCLES if CORE_CLOCK_HZ is right */
					period = (cn > 0u) ? ((float)elapsed / (float)cn) : 0.0f;
					g_CycleMax = 0;
					g_CycleSum = 0;
					g_CycleBlocks = 0;
					cavg = (cn > 0u) ? ((float)csum / (float)cn) : 0.0f;
					/* Line 1: #n      = TestCallbackCount at print time
					 *         blocks  = blocks timed since last print
					 *         avg/max = mean / slowest Process_Block_Body() cycles, shown as us and % of budget
					 *         budget  = BLOCK_FRAMES frames @ 192 kHz in core cycles
					 * Line 2: period  = measured cycles per block over the interval
					 *         load    = avg / period, the true load without assuming CORE_CLOCK_HZ */
					printf("[CYCLES #%u] blocks=%u avg=%.0f (%.1f us, %.1f%%) max=%u (%.1f us, %.1f%%) budget=%.0f\n",
						   lastCount, cn,
						   cavg, cavg / CORE_CLOCK_HZ * 1e6f, 100.0f * cavg / BLOCK_BUDGET_CYCLES,
						   cmax, (float)cmax / CORE_CLOCK_HZ * 1e6f, 100.0f * (float)cmax / BLOCK_BUDGET_CYCLES,
						   BLOCK_BUDGET_CYCLES);
					printf("[CYCLES #%u] measured block period=%.0f cycles (load avg %.1f%%)\n",
						   lastCount, period, (period > 0.0f) ? (100.0f * cavg / period) : 0.0f);
					fflush(stdout);
				}
#endif
#if ANC_STATUS_ON
				{
					ANC_Status st;
					char tachLine[160] = "";
					ANC_Get_Status(&st);
#if ANC_TACH_ON
					{
						ANC_Tach_Status ts;
						ANC_Tach_Get_Status(&ts);
						snprintf(tachLine, sizeof(tachLine), "[TACH #%u] %s f0=%.2f Hz (%.0f rpm) level=%.1f dBFS edges=%u "
								"lost=%u rejected=%u orders on=%u%s\n", lastCount, ts.locked ? "locked " : "no lock", ts.f0,
								60.0f * ts.f0, ts.level_db, (unsigned)ts.edges, (unsigned)ts.lost, (unsigned)ts.rejected,
								(unsigned)ts.active, ts.table_ok ? "" : " (no step table)");
					}
#endif
					/* Fields are explained at ENABLE_ANC_STATUS; tachLine is the tach build's [TACH] line, in the same call */
					printf("[ANC #%u] %s t=%+.1f s  ref=%.1f err=%.1f dB  Px'=%.2e  y_pk=%.3f clip=%u/%u  W2=%.3e\n%s",
						   lastCount, st.tripped ? "trip" : (!st.running ? "wait" : (st.output_on ? "run " : "off ")), st.seconds,
						   10.0f * log10f(st.ref_ms + 1e-30f), 10.0f * log10f(st.err_ms + 1e-30f),
						   st.p_x, st.y_peak, st.clipped, st.samples, st.w_energy, tachLine);
					fflush(stdout);
				}
#endif
#if ENABLE_SLOT_PEAK_METER
				for(s=0; s<4; s++)
				{
					peak[s] = g_SlotPeak[s];
					g_SlotPeak[s] = 0;
				}
				printf("[PEAK dBFS #%u] S0=%6.1f  S1=%6.1f  S2=%6.1f  S3=%6.1f\n",
					   lastCount,
					   20.0f*log10f(((float)peak[0] + 1.0f) / 2147483648.0f),
					   20.0f*log10f(((float)peak[1] + 1.0f) / 2147483648.0f),
					   20.0f*log10f(((float)peak[2] + 1.0f) / 2147483648.0f),
					   20.0f*log10f(((float)peak[3] + 1.0f) / 2147483648.0f));
				fflush(stdout);
#endif
			}
		}
	}
#else
	while(1);
#endif
#endif
}

