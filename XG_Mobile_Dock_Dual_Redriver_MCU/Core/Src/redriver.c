#include "main.h"
#include <stdio.h>
#include <string.h>
#include <stm32f0xx_hal_i2c.h>

extern I2C_HandleTypeDef hi2c2;

#define CPU_GPU_0_3_ADDR_I2C 0x18
#define CPU_GPU_4_7_ADDR_I2C 0x19
#define GPU_CPU_0_3_ADDR_I2C 0x22
#define GPU_CPU_4_7_ADDR_I2C 0x23
#define REGISTER_READ_MASK 0b00000001

#define CHANNEL_0_REGISTER 0x00
#define CHANNEL_1_REGISTER 0x20
#define CHANNEL_2_REGISTER 0x40
#define CHANNEL_3_REGISTER 0x60
#define CHANNEL_4_REGISTER 0x00
#define CHANNEL_5_REGISTER 0x20
#define CHANNEL_6_REGISTER 0x40
#define CHANNEL_7_REGISTER 0x60

#define RX_DET_COMP_P 0b10000000
#define RX_DET_COMP_N 0b01000000

#define EQ_CONTROL_REGISTER_OFFSET 0x01
#define EQ_GAIN_FLAT_GAIN_REGISTER_OFFSET 0x03


#define RX_DETECT_CONTROL_REGISTER_OFFSET 0x04
#define MR_RX_DET_MAN 0b00000100 //force always detect
#define EN_RX_DET_COUNT 0b00000010 //enable additional rx detect polling
#define SEL_RX_DET_COUNT 0b00000001 //enable additional rx detect 0 = 2 valid detections, 1 = 3 additional valid detections
#define RX_DETECT_WRITE_MASK 0b11111000


#define BIAS_REGISTER_OFFSET 0x06
#define BIAS_CURRENT_3 0b00000000
#define BIAS_CURRENT_2 0b00100000
#define BIAS_CURRENT_1 0b00010000
#define BIAS_CURRENT_0 0b00001000
#define BIAS_WRITE_MASK 0b11000111
// BIAS_CTRL eye-scan bits (TI SigCon Architect DS320PR8xx register map): [6] eyescan_enable, [1] eyescan_hit_count_en,
// [0] eyescan_fsm_en.
#define EYESCAN_ENABLE        0x40
#define EYESCAN_HIT_COUNT_EN  0x02
#define EYESCAN_FSM_EN        0x01
#define EYESCAN_CTRL_BITS     (EYESCAN_ENABLE | EYESCAN_HIT_COUNT_EN | EYESCAN_FSM_EN)
// Bias-current field value for reg 0x06[5:3] (the ramp shifts it << 3). 1 = 001b
// (datasheet "best performance") .. 7 = 111b (max drive).
#define BIAS_LEVEL_0 0
#define BIAS_LEVEL_1 1
#define BIAS_LEVEL_2 2
#define BIAS_LEVEL_3 3
#define BIAS_LEVEL_4 4
#define BIAS_LEVEL_5 5
#define BIAS_LEVEL_6 6
#define BIAS_LEVEL_7 7


#define POWER_DOWN_REGISTER_OFFSET 0x05
#define POWER_UP_CHANNEL 0b01111111
#define POWER_DOWN_CHANNEL 0b10000000


// Flat-gain field, reg 0x03[2:0] (higher = more gain). 5 = 0 dB, 0 = -6 dB.
#define FLAT_GAIN_LEVEL_0  0
#define FLAT_GAIN_LEVEL_1  1
#define FLAT_GAIN_LEVEL_2  2
#define FLAT_GAIN_LEVEL_3  3
#define FLAT_GAIN_LEVEL_4  4
#define FLAT_GAIN_LEVEL_5  5
#define FLAT_GAIN_LEVEL_6  6
#define FLAT_GAIN_LEVEL_7  7


// reg 0x01 stage-1 bypass, bit [7]. Use as the stage-1 "off" value on its own, or OR it onto a
// stage-1 boost value. The ramp masks this bit separately from the boost field [6:3].
#define EQ_STAGE1_BYPASS  (1 << 7)

// EQ levels (DS320PR810 Table 7-1). One EQ<n> per level; levels 3 & 4 do not exist. Each level
// defines a stage-1 (0x01[6:3]), stage-2 (0x01[2:0]) and profile (0x03[6:3]) value, grouped by
// field below. Values are pre-positioned so they OR into the register byte; levels 0/1/2 include
// the stage-1 bypass bit. Pick a level per channel, e.g. .eq_stage1 = EQ7_STAGE1, .eq_stage2 =
// EQ7_STAGE2, .eq_profile = EQ7_PROFILE.

// Stage-1 boost, reg 0x01[6:3] (levels 0/1/2 add EQ_STAGE1_BYPASS).
#define EQ0_STAGE1   ((0  << 3) | EQ_STAGE1_BYPASS)
#define EQ1_STAGE1   ((1  << 3) | EQ_STAGE1_BYPASS)
#define EQ2_STAGE1   ((3  << 3) | EQ_STAGE1_BYPASS)
#define EQ5_STAGE1   (0  << 3)
#define EQ6_STAGE1   (1  << 3)
#define EQ7_STAGE1   (2  << 3)
#define EQ8_STAGE1   (3  << 3)
#define EQ9_STAGE1   (4  << 3)
#define EQ10_STAGE1  (5  << 3)
#define EQ11_STAGE1  (6  << 3)
#define EQ12_STAGE1  (8  << 3)
#define EQ13_STAGE1  (10 << 3)
#define EQ14_STAGE1  (10 << 3)
#define EQ15_STAGE1  (11 << 3)
#define EQ16_STAGE1  (12 << 3)
#define EQ17_STAGE1  (13 << 3)
#define EQ18_STAGE1  (14 << 3)
#define EQ19_STAGE1  (15 << 3)

// Stage-2 boost, reg 0x01[2:0].
#define EQ0_STAGE2   0
#define EQ1_STAGE2   0
#define EQ2_STAGE2   0
#define EQ5_STAGE2   0
#define EQ6_STAGE2   0
#define EQ7_STAGE2   0
#define EQ8_STAGE2   0
#define EQ9_STAGE2   0
#define EQ10_STAGE2  1
#define EQ11_STAGE2  1
#define EQ12_STAGE2  1
#define EQ13_STAGE2  1
#define EQ14_STAGE2  2
#define EQ15_STAGE2  3
#define EQ16_STAGE2  4
#define EQ17_STAGE2  5
#define EQ18_STAGE2  6
#define EQ19_STAGE2  7

// EQ profile, reg 0x03[6:3].
#define EQ0_PROFILE   (0  << 3)
#define EQ1_PROFILE   (0  << 3)
#define EQ2_PROFILE   (0  << 3)
#define EQ5_PROFILE   (1  << 3)
#define EQ6_PROFILE   (1  << 3)
#define EQ7_PROFILE   (1  << 3)
#define EQ8_PROFILE   (3  << 3)
#define EQ9_PROFILE   (3  << 3)
#define EQ10_PROFILE  (7  << 3)
#define EQ11_PROFILE  (7  << 3)
#define EQ12_PROFILE  (7  << 3)
#define EQ13_PROFILE  (7  << 3)
#define EQ14_PROFILE  (15 << 3)
#define EQ15_PROFILE  (15 << 3)
#define EQ16_PROFILE  (15 << 3)
#define EQ17_PROFILE  (15 << 3)
#define EQ18_PROFILE  (15 << 3)
#define EQ19_PROFILE  (15 << 3)

// Logical 0..15 magnitude of a value positioned in reg bits [6:3] (eq_stage1 / eq_profile);
// used by the ramp to walk the field. Ignores the stage-1 bypass bit [7].
#define EQ_MAG_6_3(x)  (((x) >> 3) & 0x0F)


// One redriver operating point: the per-channel register fields as pre-positioned byte
// values (each constant occupies only its own register bits, so the fields OR together).
// The ramp walks each field's magnitude independently from the boot set to the run set;
// the stage-1 bypass bit (EQ_STAGE1_BYPASS, bit [7] of eq_stage1) is discrete - disabled
// while ramping (unless both endpoints bypass), snapped to the run value at the end.
typedef struct {
    uint8_t eq_stage1;   // 0x01[6:3] EQ<n>_STAGE1 (bit 7 = EQ_STAGE1_BYPASS)
    uint8_t eq_stage2;   // 0x01[2:0] EQ<n>_STAGE2
    uint8_t eq_profile;  // 0x03[6:3] EQ<n>_PROFILE
    uint8_t flat_gain;   // 0x03[2:0] FLAT_GAIN_LEVEL_* (5 = 0 dB, 0 = -6 dB)
    uint8_t bias;        // 0x06[5:3] BIAS_LEVEL_* (1..7, written << 3)
} redriver_setting_t;

// ---- Per-channel ramp configuration (data). The ramp engine that consumes this
// ---- table (state, helpers, redriver_ramp_start / _pump) lives further down. ----
typedef struct {
    uint16_t addr;
    uint16_t chan;
    uint8_t  enabled;          // CHANNEL_ENABLED / CHANNEL_DISABLED
    redriver_setting_t boot;   // held through the training window (ramp start point)
    redriver_setting_t run;    // ramped to, field by field, after the boot hold
    uint16_t rampup_step_ms;   // ms between steps (one field value per step)
    uint16_t rampup_delay_ms;  // extra per-lane hold before ramping (stagger lanes)
} ramp_channel_t;

// Every channel holds its boot (training) config this long before the ramp to the
// running state begins. This is the PCIe link-training window.
#define REDRIVER_BOOT_HOLD_MS 5000

// Per-lane ramp stagger: channels begin their boot->running ramp one after another
// (not all at once) after the boot hold. Start order is 0,1,2,3,4,5,7,6 - channel 6
// goes LAST - set by each row's delay = rank * RAMP_STAGGER_MS in the table below.
#define RAMP_STAGGER_MS 500

// ms per ramp step (one sequence entry / one field value applied per tick).
#define RAMP_STEP_MS 25

// ramp_channels[].enabled values.
#define CHANNEL_ENABLED  1
#define CHANNEL_DISABLED 0

// Per-channel setup + ramp endpoints (the single source of truth for redriver config).
// Each channel = a boot set + a run set of redriver_setting_t fields; the ramp walks
// every field independently boot -> run. enabled = CHANNEL_ENABLED / CHANNEL_DISABLED.
// step = RAMP_STEP_MS per walked value; delay = per-lane stagger on top of REDRIVER_BOOT_HOLD_MS
// (rank * RAMP_STAGGER_MS): start order 0,1,2,3,4,5,7,6 so channel 6 ramps LAST.
static ramp_channel_t ramp_channels[] = {
    { GPU_CPU_0_3_ADDR_I2C, CHANNEL_0_REGISTER, CHANNEL_ENABLED,
      { .eq_stage1 = EQ19_STAGE1, .eq_stage2 = EQ19_STAGE2, .eq_profile = EQ19_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_0, .bias = BIAS_LEVEL_1 },
      { .eq_stage1 = EQ5_STAGE1,  .eq_stage2 = EQ5_STAGE2,  .eq_profile = EQ5_PROFILE,  .flat_gain = FLAT_GAIN_LEVEL_0, .bias = BIAS_LEVEL_1 },
      RAMP_STEP_MS, 0 * RAMP_STAGGER_MS },
    { GPU_CPU_0_3_ADDR_I2C, CHANNEL_1_REGISTER, CHANNEL_ENABLED,
      { .eq_stage1 = EQ19_STAGE1, .eq_stage2 = EQ19_STAGE2, .eq_profile = EQ19_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_0, .bias = BIAS_LEVEL_1 },
      { .eq_stage1 = EQ5_STAGE1,  .eq_stage2 = EQ5_STAGE2,  .eq_profile = EQ5_PROFILE,  .flat_gain = FLAT_GAIN_LEVEL_0, .bias = BIAS_LEVEL_1 },  // run -4 dB: pcilmr EW 27% UI at -6 dB (2026-11-03)
      RAMP_STEP_MS, 1 * RAMP_STAGGER_MS },
    { GPU_CPU_0_3_ADDR_I2C, CHANNEL_2_REGISTER, CHANNEL_ENABLED,
      { .eq_stage1 = EQ19_STAGE1, .eq_stage2 = EQ19_STAGE2, .eq_profile = EQ19_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_0, .bias = BIAS_LEVEL_1 },
      { .eq_stage1 = EQ5_STAGE1,  .eq_stage2 = EQ5_STAGE2,  .eq_profile = EQ5_PROFILE,  .flat_gain = FLAT_GAIN_LEVEL_0, .bias = BIAS_LEVEL_1 },  // run -4 dB: pcilmr EW 27% UI at -6 dB (2026-11-03)
      RAMP_STEP_MS, 2 * RAMP_STAGGER_MS },
    { GPU_CPU_0_3_ADDR_I2C, CHANNEL_3_REGISTER, CHANNEL_ENABLED,
      { .eq_stage1 = EQ19_STAGE1, .eq_stage2 = EQ19_STAGE2, .eq_profile = EQ19_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_0, .bias = BIAS_LEVEL_1 },
      { .eq_stage1 = EQ5_STAGE1,  .eq_stage2 = EQ5_STAGE2,  .eq_profile = EQ5_PROFILE,  .flat_gain = FLAT_GAIN_LEVEL_0, .bias = BIAS_LEVEL_1 },
      RAMP_STEP_MS, 3 * RAMP_STAGGER_MS },
    { GPU_CPU_4_7_ADDR_I2C, CHANNEL_4_REGISTER, CHANNEL_DISABLED,
      { .eq_stage1 = EQ19_STAGE1, .eq_stage2 = EQ19_STAGE2, .eq_profile = EQ19_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_0, .bias = BIAS_LEVEL_1 },
      { .eq_stage1 = EQ5_STAGE1,  .eq_stage2 = EQ5_STAGE2,  .eq_profile = EQ5_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_0, .bias = BIAS_LEVEL_1 },
      RAMP_STEP_MS, 4 * RAMP_STAGGER_MS },
    { GPU_CPU_4_7_ADDR_I2C, CHANNEL_5_REGISTER, CHANNEL_DISABLED,
      { .eq_stage1 = EQ19_STAGE1, .eq_stage2 = EQ19_STAGE2, .eq_profile = EQ19_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_0, .bias = BIAS_LEVEL_1 },
      { .eq_stage1 = EQ5_STAGE1,  .eq_stage2 = EQ5_STAGE2,  .eq_profile = EQ5_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_0, .bias = BIAS_LEVEL_1 },
      RAMP_STEP_MS, 5 * RAMP_STAGGER_MS },
    { GPU_CPU_4_7_ADDR_I2C, CHANNEL_6_REGISTER, CHANNEL_DISABLED,
      { .eq_stage1 = EQ19_STAGE1, .eq_stage2 = EQ19_STAGE2, .eq_profile = EQ19_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_0, .bias = BIAS_LEVEL_1 },
      { .eq_stage1 = EQ5_STAGE1,  .eq_stage2 = EQ5_STAGE2,  .eq_profile = EQ5_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_0, .bias = BIAS_LEVEL_1 },
      RAMP_STEP_MS, 7 * RAMP_STAGGER_MS },
    { GPU_CPU_4_7_ADDR_I2C, CHANNEL_7_REGISTER, CHANNEL_DISABLED,
      { .eq_stage1 = EQ19_STAGE1, .eq_stage2 = EQ19_STAGE2, .eq_profile = EQ19_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_0, .bias = BIAS_LEVEL_1 },
      { .eq_stage1 = EQ5_STAGE1,  .eq_stage2 = EQ5_STAGE2,  .eq_profile = EQ5_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_0, .bias = BIAS_LEVEL_1 },
      RAMP_STEP_MS, 6 * RAMP_STAGGER_MS },
    { CPU_GPU_0_3_ADDR_I2C, CHANNEL_0_REGISTER, CHANNEL_ENABLED,
      { .eq_stage1 = EQ14_STAGE1, .eq_stage2 = EQ7_STAGE2, .eq_profile = EQ7_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_7, .bias = BIAS_LEVEL_1 },
      { .eq_stage1 = EQ14_STAGE1, .eq_stage2 = EQ7_STAGE2, .eq_profile = EQ7_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_7, .bias = BIAS_LEVEL_1 },
      RAMP_STEP_MS, 0 * RAMP_STAGGER_MS },
    { CPU_GPU_0_3_ADDR_I2C, CHANNEL_1_REGISTER, CHANNEL_ENABLED,
      { .eq_stage1 = EQ14_STAGE1, .eq_stage2 = EQ7_STAGE2, .eq_profile = EQ7_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_7, .bias = BIAS_LEVEL_1 },
      { .eq_stage1 = EQ14_STAGE1, .eq_stage2 = EQ7_STAGE2, .eq_profile = EQ7_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_7, .bias = BIAS_LEVEL_1 },
      RAMP_STEP_MS, 1 * RAMP_STAGGER_MS },
    { CPU_GPU_0_3_ADDR_I2C, CHANNEL_2_REGISTER, CHANNEL_ENABLED,
      { .eq_stage1 = EQ14_STAGE1, .eq_stage2 = EQ7_STAGE2, .eq_profile = EQ7_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_7, .bias = BIAS_LEVEL_1 },
      { .eq_stage1 = EQ14_STAGE1, .eq_stage2 = EQ7_STAGE2, .eq_profile = EQ7_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_7, .bias = BIAS_LEVEL_1 },
      RAMP_STEP_MS, 2 * RAMP_STAGGER_MS },
    { CPU_GPU_0_3_ADDR_I2C, CHANNEL_3_REGISTER, CHANNEL_ENABLED,
      { .eq_stage1 = EQ14_STAGE1, .eq_stage2 = EQ7_STAGE2, .eq_profile = EQ7_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_7, .bias = BIAS_LEVEL_1 },
      { .eq_stage1 = EQ14_STAGE1, .eq_stage2 = EQ7_STAGE2, .eq_profile = EQ7_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_7, .bias = BIAS_LEVEL_1 },
      RAMP_STEP_MS, 3 * RAMP_STAGGER_MS },
    { CPU_GPU_4_7_ADDR_I2C, CHANNEL_4_REGISTER, CHANNEL_DISABLED,
      { .eq_stage1 = EQ14_STAGE1, .eq_stage2 = EQ8_STAGE2, .eq_profile = EQ8_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_7, .bias = BIAS_LEVEL_1 },
      { .eq_stage1 = EQ14_STAGE1, .eq_stage2 = EQ8_STAGE2, .eq_profile = EQ8_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_7, .bias = BIAS_LEVEL_1 },
      RAMP_STEP_MS, 4 * RAMP_STAGGER_MS },
    { CPU_GPU_4_7_ADDR_I2C, CHANNEL_5_REGISTER, CHANNEL_DISABLED,
      { .eq_stage1 = EQ14_STAGE1, .eq_stage2 = EQ8_STAGE2, .eq_profile = EQ8_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_7, .bias = BIAS_LEVEL_1 },
      { .eq_stage1 = EQ14_STAGE1, .eq_stage2 = EQ8_STAGE2, .eq_profile = EQ8_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_7, .bias = BIAS_LEVEL_1 },
      RAMP_STEP_MS, 5 * RAMP_STAGGER_MS },
    { CPU_GPU_4_7_ADDR_I2C, CHANNEL_6_REGISTER, CHANNEL_DISABLED,
      { .eq_stage1 = EQ16_STAGE1, .eq_stage2 = EQ8_STAGE2, .eq_profile = EQ8_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_7, .bias = BIAS_LEVEL_1 },
      { .eq_stage1 = EQ16_STAGE1, .eq_stage2 = EQ8_STAGE2, .eq_profile = EQ8_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_7, .bias = BIAS_LEVEL_1 },
      RAMP_STEP_MS, 7 * RAMP_STAGGER_MS },
    { CPU_GPU_4_7_ADDR_I2C, CHANNEL_7_REGISTER, CHANNEL_DISABLED,
      { .eq_stage1 = EQ14_STAGE1, .eq_stage2 = EQ8_STAGE2, .eq_profile = EQ8_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_7, .bias = BIAS_LEVEL_1 },
      { .eq_stage1 = EQ14_STAGE1, .eq_stage2 = EQ8_STAGE2, .eq_profile = EQ8_PROFILE, .flat_gain = FLAT_GAIN_LEVEL_7, .bias = BIAS_LEVEL_1 },
      RAMP_STEP_MS, 6 * RAMP_STAGGER_MS },
};
#define NUM_RAMP_CHANNELS (sizeof(ramp_channels) / sizeof(ramp_channels[0]))

// ============================================================================
// Detailed logging (private build)
//  - I2C ERR: every failed redriver read/write, with bank, register, HAL code and the bank's running count.
//  - BOOT / RAMP / RUN: every operating point written per lane (boot config, each ramp step, the final running
//    snap) with the register values and the write result.
//  - REG: after the boot config and after the ramp, every lane's registers 00-06 and every bank's shared
//    registers are read back; lane lines say whether 0x01, 0x03 and the bias field hold what was written.
//  - LINK: each lane's RX-detect status (reg 00 [7:6], P/N) polled every LINKSTATE_POLL_MS while out of reset;
//    a baseline first, then every change with the time since the boot config.
//  - SUMMARY: once per session (at the reset or at a new boot config): duration, ramp, eye cycles, register
//    mismatches, I2C errors per bank, and per lane eye min / mean of cycle averages / max and link changes.
// The summary is built from stored data only: no I2C at reset, when the redrivers are already powered down.
// ============================================================================
#define LINKSTATE_POLL_MS 1000U
#define RX_DET_STATUS_OFFSET 0x00

typedef struct {
    uint32_t min_uv, max_uv, sum_avg_uv;   // eye: min / max over the session, sum of per-cycle averages
    uint16_t cycles, timeouts, link_changes;
    uint8_t  rxdet;                         // last RX-detect P/N (bits 1:0); 0xFF = not read yet
} dlog_lane_t;

static struct {
    uint8_t  active, ramp_done, link_baseline;
    uint16_t session, eye_cycles, reg_mismatches;
    uint32_t start, ramp_done_ms, link_next;
    uint16_t i2c_errors[4];                 // per bank since MCU start
    uint16_t i2c_at_start[4];
    dlog_lane_t lane[NUM_RAMP_CHANNELS];
} dlog;

static const uint16_t dlog_banks[4] = { CPU_GPU_0_3_ADDR_I2C, CPU_GPU_4_7_ADDR_I2C, GPU_CPU_0_3_ADDR_I2C, GPU_CPU_4_7_ADDR_I2C };

static int dlog_bank(uint16_t addr) {
    for (int b = 0; b < 4; b++) {
        if (dlog_banks[b] == addr) {
            return b;
        }
    }
    return -1;
}

static int dlog_cpu_to_gpu(uint16_t addr) {
    return addr == CPU_GPU_0_3_ADDR_I2C || addr == CPU_GPU_4_7_ADDR_I2C;
}

static const char *dlog_dir(uint16_t addr) {
    return dlog_cpu_to_gpu(addr) ? "CPU->GPU" : "GPU->CPU";
}

static unsigned dlog_lane_no(const ramp_channel_t *c) {
    return ((c->addr & 1U) ? 4U : 0U) + c->chan / 0x20U;
}

// ramp_channels[] index of a direction's lane, -1 if not in the table.
static int dlog_find(int cpu_to_gpu, unsigned lane) {
    for (unsigned int i = 0; i < NUM_RAMP_CHANNELS; i++) {
        if (dlog_cpu_to_gpu(ramp_channels[i].addr) == cpu_to_gpu && dlog_lane_no(&ramp_channels[i]) == lane) {
            return (int)i;
        }
    }
    return -1;
}

static void dlog_i2c_fail(uint16_t addr, const char *op, uint16_t reg, HAL_StatusTypeDef s) {
    int b = dlog_bank(addr);
    unsigned n = 0;
    if (b >= 0) {
        n = ++dlog.i2c_errors[b];
    }
    printf("I2C ERR %s bank 0x%02X %s reg 0x%02X HAL=%d (bank errors %u)\n", dlog_dir(addr), (unsigned)addr, op,
           (unsigned)reg, (int)s, n);
}

static HAL_StatusTypeDef rd_read(uint16_t addr, uint16_t reg, uint8_t *value) {
    HAL_StatusTypeDef s = HAL_I2C_Mem_Read(&hi2c2, (addr << 1) | REGISTER_READ_MASK, reg, I2C_MEMADD_SIZE_8BIT, value, 1, 500);
    if (s != HAL_OK) {
        dlog_i2c_fail(addr, "read", reg, s);
    }
    return s;
}

static HAL_StatusTypeDef rd_write(uint16_t addr, uint16_t reg, uint8_t value) {
    HAL_StatusTypeDef s = HAL_I2C_Mem_Write(&hi2c2, addr << 1, reg, I2C_MEMADD_SIZE_8BIT, &value, 1, 500);
    if (s != HAL_OK) {
        dlog_i2c_fail(addr, "write", reg, s);
    }
    return s;
}

static void dlog_print_mv(uint32_t uv) {
    printf("%lu.%lu", (unsigned long)(uv / 1000UL), (unsigned long)((uv % 1000UL) / 100UL));
}

static void dlog_print_rxdet(uint8_t v) {
    if (v == 0xFFU) printf("??");
    else printf("%u%u", (unsigned)((v >> 1) & 1U), (unsigned)(v & 1U));
}

// Read back every lane (00-06) and bank (E1-E3, F1, F8, F9); compare with the boot or running operating point.
static void dlog_regdump(const char *when, int run) {
    static const uint8_t shared_regs[6] = { 0xE1, 0xE2, 0xE3, 0xF1, 0xF8, 0xF9 };

    for (int b = 0; b < 4; b++) {
        uint8_t v[6] = { 0, 0, 0, 0, 0, 0 };
        for (int r = 0; r < 6; r++) {
            (void)rd_read(dlog_banks[b], shared_regs[r], &v[r]);
        }
        printf("REG %s bank 0x%02X (%s L%u-L%u): E1=%02X E2=%02X E3=%02X F1=%02X F8=%02X F9=%02X\n", when,
               (unsigned)dlog_banks[b], dlog_dir(dlog_banks[b]), (dlog_banks[b] & 1U) ? 4U : 0U,
               (dlog_banks[b] & 1U) ? 7U : 3U, v[0], v[1], v[2], v[3], v[4], v[5]);
    }
    for (unsigned int i = 0; i < NUM_RAMP_CHANNELS; i++) {
        const ramp_channel_t *c = &ramp_channels[i];
        if (!c->enabled) {
            continue;
        }
        const redriver_setting_t *s = run ? &c->run : &c->boot;
        uint8_t v[7] = { 0, 0, 0, 0, 0, 0, 0 };
        int ok = 1;
        for (int r = 0; r < 7; r++) {
            if (rd_read(c->addr, c->chan + (uint16_t)r, &v[r]) != HAL_OK) {
                ok = 0;
            }
        }
        uint8_t e01 = (uint8_t)(s->eq_stage1 | s->eq_stage2), e03 = (uint8_t)(s->eq_profile | s->flat_gain);
        if (v[1] != e01 || v[3] != e03 || ((v[6] >> 3) & 7U) != s->bias) {
            ok = 0;
        }
        if (!ok) {
            dlog.reg_mismatches++;
        }
        printf("REG %s %s L%u (0x%02X+0x%02X): 00=%02X 01=%02X 02=%02X 03=%02X 04=%02X 05=%02X 06=%02X | "
               "expect 01=%02X 03=%02X bias %u: %s\n", when, dlog_dir(c->addr), dlog_lane_no(c), (unsigned)c->addr,
               (unsigned)c->chan, v[0], v[1], v[2], v[3], v[4], v[5], v[6], e01, e03, (unsigned)s->bias,
               ok ? "OK" : "MISMATCH");
    }
}

static void dlog_session_end(const char *reason) {
    if (!dlog.active) {
        return;
    }
    dlog.active = 0;
    uint32_t now = HAL_GetTick();
    unsigned errs[4], total = 0;
    for (int b = 0; b < 4; b++) {
        errs[b] = (unsigned)(uint16_t)(dlog.i2c_errors[b] - dlog.i2c_at_start[b]);
        total += errs[b];
    }
    printf("SUMMARY session %u: %lu s since boot config, ", (unsigned)dlog.session,
           (unsigned long)((uint32_t)(now - dlog.start) / 1000UL));
    if (dlog.ramp_done) printf("ramp done after %lu ms", (unsigned long)dlog.ramp_done_ms);
    else printf("ramp not finished");
    printf(", eye cycles %u, reg mismatches %u, I2C errors %u (0x18 %u, 0x19 %u, 0x22 %u, 0x23 %u), end: %s\n",
           (unsigned)dlog.eye_cycles, (unsigned)dlog.reg_mismatches, total, errs[0], errs[1], errs[2], errs[3], reason);
    for (int dir = 1; dir >= 0; dir--) {
        for (unsigned lane = 0; lane < 8U; lane++) {
            int i = dlog_find(dir, lane);
            if (i < 0 || !ramp_channels[i].enabled) {
                continue;
            }
            const dlog_lane_t *l = &dlog.lane[i];
            printf("SUMMARY %s L%u: ", dir ? "CPU->GPU" : "GPU->CPU", lane);
            if (l->cycles != 0U) {
                printf("eye min ");
                dlog_print_mv(l->min_uv);
                printf(" avg ");
                dlog_print_mv(l->sum_avg_uv / l->cycles);
                printf(" max ");
                dlog_print_mv(l->max_uv);
                printf(" mV over %u cycles (timeouts %u), ", (unsigned)l->cycles, (unsigned)l->timeouts);
            } else {
                printf("eye -- (no scans), ");
            }
            printf("rx-det changes %u, last ", (unsigned)l->link_changes);
            dlog_print_rxdet(l->rxdet);
            printf("\n");
        }
    }
}

static void dlog_session_begin(void) {
    dlog_session_end("new boot");
    uint32_t now = HAL_GetTick();
    dlog.active = 1;
    dlog.session++;
    dlog.start = now;
    dlog.ramp_done = 0;
    dlog.ramp_done_ms = 0;
    dlog.link_baseline = 0;
    dlog.link_next = now;
    dlog.eye_cycles = 0;
    dlog.reg_mismatches = 0;
    for (int b = 0; b < 4; b++) {
        dlog.i2c_at_start[b] = dlog.i2c_errors[b];
    }
    for (unsigned int i = 0; i < NUM_RAMP_CHANNELS; i++) {
        dlog.lane[i].min_uv = 0xFFFFFFFFUL;
        dlog.lane[i].max_uv = dlog.lane[i].sum_avg_uv = 0;
        dlog.lane[i].cycles = dlog.lane[i].timeouts = dlog.lane[i].link_changes = 0;
        dlog.lane[i].rxdet = 0xFFU;
    }
}

// Main-loop context while RST is deasserted (also during the ramp). One poll of all lanes per LINKSTATE_POLL_MS.
void redriver_linkstate_pump(void) {
    if (!dlog.active) {
        return;
    }
    uint32_t now = HAL_GetTick();
    if ((int32_t)(now - dlog.link_next) < 0) {
        return;
    }
    dlog.link_next = now + LINKSTATE_POLL_MS;
    uint8_t cur[NUM_RAMP_CHANNELS];
    for (unsigned int i = 0; i < NUM_RAMP_CHANNELS; i++) {
        uint8_t v = 0;
        cur[i] = 0xFFU;
        if (ramp_channels[i].enabled &&
            rd_read(ramp_channels[i].addr, ramp_channels[i].chan + RX_DET_STATUS_OFFSET, &v) == HAL_OK) {
            cur[i] = (uint8_t)((v >> 6) & 3U);
        }
    }
    if (!dlog.link_baseline) {
        dlog.link_baseline = 1;
        printf("LINK baseline (rx-det P/N):");
        for (int dir = 1; dir >= 0; dir--) {
            printf("%s %s", dir ? "" : " |", dir ? "CPU->GPU" : "GPU->CPU");
            for (unsigned lane = 0; lane < 8U; lane++) {
                int i = dlog_find(dir, lane);
                printf(" ");
                if (i < 0) {
                    printf("--");
                    continue;
                }
                dlog.lane[i].rxdet = cur[i];
                dlog_print_rxdet(cur[i]);
            }
        }
        printf("\n");
        return;
    }
    for (unsigned int i = 0; i < NUM_RAMP_CHANNELS; i++) {
        if (cur[i] == 0xFFU || cur[i] == dlog.lane[i].rxdet) {
            continue;
        }
        printf("LINK %s L%u rx-det ", dlog_dir(ramp_channels[i].addr), dlog_lane_no(&ramp_channels[i]));
        dlog_print_rxdet(dlog.lane[i].rxdet);
        printf(" -> ");
        dlog_print_rxdet(cur[i]);
        printf(" (+%lu ms since boot config)\n", (unsigned long)(uint32_t)(now - dlog.start));
        dlog.lane[i].rxdet = cur[i];
        dlog.lane[i].link_changes++;
    }
}

static uint8_t register_data;
static uint32_t status_poll_ticks_delay = 0;

// Per-register trace ("Init channel ..."). Muted while the boot config is written before the GPU leaves reset, so the
// GPU is not held back by a blocking UART; the per-lane BOOT lines are printed right after the release instead.
static uint8_t rd_quiet;
#define RD_TRACE(...) do { if (!rd_quiet) printf(__VA_ARGS__); } while (0)

static HAL_StatusTypeDef initialize_channel_eq(uint16_t redriver_address, uint16_t channel_register_address, uint8_t eq_index) {
    register_data = eq_index;
    RD_TRACE("Init channel eq\n");
    HAL_StatusTypeDef result = rd_write(redriver_address, channel_register_address + EQ_CONTROL_REGISTER_OFFSET, register_data);
    RD_TRACE("Init channel eq done %d\n", result);
    return result;
}

static HAL_StatusTypeDef initialize_channel_rx_detect(uint16_t redriver_address, uint16_t channel_register_address, uint8_t rx_detect) {
    RD_TRACE("Init channel rx\n");
    HAL_StatusTypeDef read = rd_read(redriver_address, channel_register_address + RX_DETECT_CONTROL_REGISTER_OFFSET, &register_data);
    register_data = RX_DETECT_WRITE_MASK & register_data;
    register_data = register_data | rx_detect;
    HAL_StatusTypeDef result = rd_write(redriver_address, channel_register_address + RX_DETECT_CONTROL_REGISTER_OFFSET, register_data);
    RD_TRACE("Init channel rx done %d\n", result);
    return read != HAL_OK ? read : result;
}

static HAL_StatusTypeDef initialize_channel_bias(uint16_t redriver_address, uint16_t channel_register_address, uint8_t bias) {
    RD_TRACE("Init channel bias\n");
    HAL_StatusTypeDef read = rd_read(redriver_address, channel_register_address + BIAS_REGISTER_OFFSET, &register_data);
    // BIAS_CTRL also holds the eye-scan enable/start bits; every operating-point write turns the eye monitor off.
    register_data = BIAS_WRITE_MASK & (uint8_t)~EYESCAN_CTRL_BITS & register_data;
    register_data = register_data | bias;
    HAL_StatusTypeDef result = rd_write(redriver_address, channel_register_address + BIAS_REGISTER_OFFSET, register_data);
    RD_TRACE("Init channel bias done %d\n", result);
    return read != HAL_OK ? read : result;
}

static HAL_StatusTypeDef initialize_channel_eq_profile(uint16_t redriver_address, uint16_t channel_register_address, uint8_t eq_profile) {
    register_data = eq_profile;
    RD_TRACE("Init channel eq profile\n");
    HAL_StatusTypeDef result = rd_write(redriver_address, channel_register_address + EQ_GAIN_FLAT_GAIN_REGISTER_OFFSET, register_data);
    RD_TRACE("Init channel eq profile done %d\n", result);
    return result;
}

static HAL_StatusTypeDef initialize_channel_pd(uint16_t redriver_address, uint16_t channel_register_address, uint8_t pd) {
    register_data = pd;
    RD_TRACE("Init channel power down\n");
    HAL_StatusTypeDef result = rd_write(redriver_address, channel_register_address + POWER_DOWN_REGISTER_OFFSET, register_data);
    RD_TRACE("Init channel power down done %d\n", result);
    return result;
}

// Per-channel boot/running register setup is data-driven from the ramp_channels[]
// table below (redriver_apply_boot / redriver_apply_running in the ramp module);
// there are no hand-written per-direction init functions.

void power_up_down_redrivers(GPIO_PinState reset) {
    printf("Enabling redrivers %d if 1, disabling if 0\n", reset == GPIO_PIN_SET);
    reset = (reset == GPIO_PIN_SET) ? GPIO_PIN_RESET : GPIO_PIN_SET;
    HAL_GPIO_WritePin(GPU_CPU_PD_0_3_GPIO_Port, GPU_CPU_PD_0_3_Pin, reset);
    HAL_GPIO_WritePin(GPU_CPU_PD_4_7_GPIO_Port, GPU_CPU_PD_4_7_Pin, reset);
    HAL_GPIO_WritePin(CPU_GPU_PD_0_3_GPIO_Port, CPU_GPU_PD_0_3_Pin, reset);
    HAL_GPIO_WritePin(CPU_GPU_PD_4_7_GPIO_Port, CPU_GPU_PD_4_7_Pin, reset);
}

void print_redriver_channel_status(uint16_t redriver_address, uint16_t channel_register_address) {
    uint8_t status = 0;
    (void)rd_read(redriver_address, channel_register_address, &status);
    printf("Redriver 0x%02X channel 0x%02X status: 0x%02X\n", redriver_address, channel_register_address, status);
}

void print_redriver_status(uint16_t redriver_address) {
    print_redriver_channel_status(redriver_address, CHANNEL_0_REGISTER);
    print_redriver_channel_status(redriver_address, CHANNEL_1_REGISTER);
    print_redriver_channel_status(redriver_address, CHANNEL_2_REGISTER);
    print_redriver_channel_status(redriver_address, CHANNEL_3_REGISTER);
    print_redriver_channel_status(redriver_address, CHANNEL_4_REGISTER);
    print_redriver_channel_status(redriver_address, CHANNEL_5_REGISTER);
    print_redriver_channel_status(redriver_address, CHANNEL_6_REGISTER);
    print_redriver_channel_status(redriver_address, CHANNEL_7_REGISTER);
}

void print_redrivers_status() {
    status_poll_ticks_delay++;
    if (status_poll_ticks_delay < 10000) {
        return;
    }
    status_poll_ticks_delay = 0;
    printf("Redriver status:\n");
    print_redriver_status(CPU_GPU_0_3_ADDR_I2C);
    print_redriver_status(CPU_GPU_4_7_ADDR_I2C);
    print_redriver_status(GPU_CPU_0_3_ADDR_I2C);
    print_redriver_status(GPU_CPU_4_7_ADDR_I2C);
}


// ============================================================================
// Boot -> running RAMP  (per-channel, per-field)
//
// Each channel has a boot operating point and a run operating point (redriver_
// setting_t). Every walked field - eq_stage1 / eq_stage2 (reg 0x01), eq_profile
// (0x03[6:3]), flat gain (0x03[2:0]) and bias (0x06[5:3]) - moves independently,
// one value per tick, from its boot value toward its run value. The stage-1 bypass
// bit (eq_stage1[7]) is discrete: disabled while ramping (unless both endpoints
// bypass), then set to the run value by the final snap. A channel is done once its
// furthest-apart field has arrived; then
// redriver_apply_running() re-asserts the exact run point so it matches exactly.
// ============================================================================

// Per-channel ramp progress. step[i]: -1 = idle/done; 1.. = active (number of
// steps taken; a channel finishes when every property has reached its running
// value). next[i] = tick at which channel i applies its next step. Thread only.
static int      redriver_ramp_step[NUM_RAMP_CHANNELS];
static uint32_t redriver_ramp_next[NUM_RAMP_CHANNELS];
static int      redriver_ramp_active = 0;

static void redriver_eyescan_arm(uint32_t delay_ms);
static void redriver_eyescan_stop(void);
// Eye scan on/off (build with -DREDRIVER_EYESCAN=0 to rule the monitor out when chasing link drops).
#ifndef REDRIVER_EYESCAN
#define REDRIVER_EYESCAN 1
#endif
#define EYESCAN_FIRST_DELAY_MS     3000U   // eye scan: first cycle after the ramp completes
#define EYESCAN_INTERVAL_MS        10000U  // then every 10 s
#define EYESCAN_TIMEOUT_MS         1000U   // per scan; a timeout ends that channel
#define EYESCAN_SCANS_PER_CHANNEL  8U      // statistics per channel and cycle
#define EYESCAN_HC_DURATION        0x3F    // 0xF8[5:0] hit-count dwell: longest (TI default 0x0F)

// Move from 'from' toward 'to' by 'step' units, clamped so it never overshoots.
static int redriver_ramp_walk(int from, int to, int step) {
    if (to >= from) {
        int v = from + step;
        return (v > to) ? to : v;
    }
    int v = from - step;
    return (v < to) ? to : v;
}

// |a - b| for small ints.
static int redriver_ramp_dist(int a, int b) {
    int d = a - b;
    return (d < 0) ? -d : d;
}

// Compose and write one operating point to a channel: 0x01 = eq_stage1 (incl bypass) |
// eq_stage2, 0x03 = eq_profile | flat_gain, 0x06[5:3] = bias. Fields are pre-positioned so
// only the required bits of each register are set.
static HAL_StatusTypeDef redriver_write_setting(uint16_t addr, uint16_t chan, const redriver_setting_t *s) {
    HAL_StatusTypeDef a = initialize_channel_eq(addr, chan, (uint8_t)(s->eq_stage1 | s->eq_stage2));
    HAL_StatusTypeDef b = initialize_channel_eq_profile(addr, chan, (uint8_t)(s->eq_profile | s->flat_gain));
    HAL_StatusTypeDef c = initialize_channel_bias(addr, chan, (uint8_t)(s->bias << 3));
    return a != HAL_OK ? a : b != HAL_OK ? b : c;
}

static void dlog_setting(const char *tag, const ramp_channel_t *c, const char *mid, const redriver_setting_t *s) {
    printf("%s %s L%u%s: 01=%02X 03=%02X bias %u", tag, dlog_dir(c->addr), dlog_lane_no(c), mid,
           (unsigned)(uint8_t)(s->eq_stage1 | s->eq_stage2), (unsigned)(uint8_t)(s->eq_profile | s->flat_gain),
           (unsigned)s->bias);
}

// Largest per-field distance between two operating points = number of ramp steps.
// The stage-1 bypass bit is excluded (discrete: handled separately, not walked).
static int redriver_setting_dist(const redriver_setting_t *a, const redriver_setting_t *b) {
    int d = redriver_ramp_dist(EQ_MAG_6_3(a->eq_stage1), EQ_MAG_6_3(b->eq_stage1));
    int e = redriver_ramp_dist(a->eq_stage2, b->eq_stage2);                       if (e > d) d = e;
    e = redriver_ramp_dist(EQ_MAG_6_3(a->eq_profile), EQ_MAG_6_3(b->eq_profile)); if (e > d) d = e;
    e = redriver_ramp_dist(a->flat_gain, b->flat_gain);                           if (e > d) d = e;
    e = redriver_ramp_dist(a->bias,      b->bias);                                if (e > d) d = e;
    return d;
}

// Dock (xg_mobile_dock.c): releases the GPU's PERST# once the boot config is written, if the host is out of reset.
extern void redriver_config_done_release_gpu(void);
static uint8_t boot_rx_ctrl[NUM_RAMP_CHANNELS], boot_ok[NUM_RAMP_CHANNELS];

// Power every channel up or down per its .enabled flag, then load each enabled
// channel's BOOT (training) registers: RX detect + the boot operating point.
// This is the starting point the ramp walks from (ramp step 0).
static void redriver_apply_boot(void) {
    for (unsigned int i = 0; i < NUM_RAMP_CHANNELS; i++) {
        ramp_channel_t *c = &ramp_channels[i];
        initialize_channel_pd(c->addr, c->chan, c->enabled ? POWER_UP_CHANNEL : POWER_DOWN_CHANNEL);
    }
    for (unsigned int i = 0; i < NUM_RAMP_CHANNELS; i++) {
        ramp_channel_t *c = &ramp_channels[i];
        if (!c->enabled) {
            continue;
        }
        // mr_rx_det_man forces "RX termination always detected" so the redriver keeps
        // driving even if the far-end detect is marginal; en_rx_det_count left set too.
        HAL_StatusTypeDef rx = initialize_channel_rx_detect(c->addr, c->chan, MR_RX_DET_MAN | EN_RX_DET_COUNT);
        boot_rx_ctrl[i] = register_data;
        HAL_StatusTypeDef st = redriver_write_setting(c->addr, c->chan, &c->boot);
        boot_ok[i] = (uint8_t)(rx == HAL_OK && st == HAL_OK);
    }
}

// The per-lane BOOT lines of the last boot config (printed after the GPU has been released).
static void redriver_report_boot(void) {
    for (unsigned int i = 0; i < NUM_RAMP_CHANNELS; i++) {
        const ramp_channel_t *c = &ramp_channels[i];
        if (!c->enabled) {
            continue;
        }
        dlog_setting("BOOT", c, "", &c->boot);
        printf(" rx-det ctrl %02X HAL %s\n", boot_rx_ctrl[i], boot_ok[i] ? "OK" : "ERR");
    }
}

// Re-assert every enabled channel's exact RUNNING operating point (the ramp endpoint).
static void redriver_apply_running(void) {
    for (unsigned int i = 0; i < NUM_RAMP_CHANNELS; i++) {
        ramp_channel_t *c = &ramp_channels[i];
        if (!c->enabled) {
            continue;
        }
        HAL_StatusTypeDef st = redriver_write_setting(c->addr, c->chan, &c->run);
        dlog_setting("RUN", c, "", &c->run);
        printf(" HAL %s\n", st == HAL_OK ? "OK" : "ERR");
    }
}

// Set the redrivers up and arm the boot->running ramp. Waits for the four banks on
// I2C, applies every channel's boot config (power + training EQ = ramp step 0), then
// schedules each enabled channel to hold boot for REDRIVER_BOOT_HOLD_MS (+ its lane
// stagger) before walking to running. Disabled channels are powered down and skipped.
// Redriver / GPU reset sequencing (training-timing fix). Previously the GPU left PERST# together with the host and
// its first link training ran through just-powered redrivers at their defaults; the boot config came ~1 s later.
// The DS320PR810 datasheet (SNLS668) suggests PD0/1 = inverted PERST#; a PD toggle starts the Rx-detect state machine.
//  - Preferred (user's design): while the host holds reset the lanes stay powered down (PD high) and the main loop
//    calls redriver_preconfigure() to write the boot config; on the host's reset release the dock ISR powers the
//    lanes up and releases the GPU together, then redriver_ramp_start_preconfigured() logs and arms the ramp.
//  - Fallback (reset window too short, MCU restart): redriver_ramp_start() with the lanes powered up and the GPU
//    held; it writes the config, then redriver_config_done_release_gpu() (dock) releases the GPU.
// The REG boot readback after the release shows whether the chips kept what was written while powered down.
static HAL_StatusTypeDef boot_ready[4];
static uint32_t preconfig_tick;
#define PRECONFIG_READY_TRIALS 3U    // short check: the host may still be powering the dock up; retried by the caller

static void redriver_check_banks(uint32_t trials, uint32_t timeout_ms) {
    for (int b = 0; b < 4; b++) {
        boot_ready[b] = HAL_I2C_IsDeviceReady(&hi2c2, dlog_banks[b] << 1, trials, timeout_ms);
    }
}

static void redriver_print_banks(void) {
    printf("I2C banks ready:");
    for (int b = 0; b < 4; b++) {
        printf("%s 0x%02X %s", b ? "," : "", (unsigned)dlog_banks[b], boot_ready[b] == HAL_OK ? "OK" : "NOT READY");
    }
    printf("\n");
}

// After the GPU release: per-lane boot report, register readback, ramp armed.
static void redriver_arm_after_release(void) {
    redriver_print_banks();
    redriver_report_boot();
    dlog_regdump("boot", 0);

    uint32_t now = HAL_GetTick();
    for (unsigned int i = 0; i < NUM_RAMP_CHANNELS; i++) {
        if (!ramp_channels[i].enabled) {
            redriver_ramp_step[i] = -1;   // powered down: nothing to ramp
            continue;
        }
        redriver_ramp_step[i] = 1;        // step 0 = boot (just applied); start moving
        redriver_ramp_next[i] = now + REDRIVER_BOOT_HOLD_MS
                                    + ramp_channels[i].rampup_delay_ms
                                    + ramp_channels[i].rampup_step_ms;
    }
    redriver_ramp_active = 1;
    printf("Redriver boot config applied; boot->running ramp armed\n");
}

// Main-loop context while the host holds reset and the dock is powered. Quiet: no prints except I2C errors. Returns 1
// when every bank answered and the boot config was written, 0 when a bank did not answer (nothing written; retry).
int redriver_preconfigure(void) {
    redriver_check_banks(PRECONFIG_READY_TRIALS, 2);
    for (int b = 0; b < 4; b++) {
        if (boot_ready[b] != HAL_OK) {
            return 0;
        }
    }
    rd_quiet = 1;
    redriver_apply_boot();
    rd_quiet = 0;
    preconfig_tick = HAL_GetTick();
    return 1;
}

// Main-loop context right after the dock ISR released the GPU and powered the preconfigured lanes up. No register
// writes here: the link is already training.
void redriver_ramp_start_preconfigured(void) {
    redriver_eyescan_stop();
    dlog_session_begin();
    printf("Redriver boot config written during host reset, %lu ms before the release; lanes powered up together with "
           "the GPU PERST# release\n", (unsigned long)(uint32_t)(HAL_GetTick() - preconfig_tick));
    redriver_arm_after_release();
}

// Fallback: lanes powered up, GPU held in PERST# by the dock until the config is written.
void redriver_ramp_start(void) {
    redriver_eyescan_stop();
    dlog_session_begin();
    uint32_t t0 = HAL_GetTick();

    rd_quiet = 1;
    redriver_check_banks(1024, 1000);
    for (int b = 0; b < 4; b++) {
        if (boot_ready[b] != HAL_OK) {
            dlog.i2c_errors[b]++;
        }
    }
    redriver_apply_boot();
    rd_quiet = 0;
    uint32_t t1 = HAL_GetTick();
    redriver_config_done_release_gpu();

    printf("Redriver boot config written in %lu ms, before the GPU PERST# release\n", (unsigned long)(uint32_t)(t1 - t0));
    redriver_arm_after_release();
}

void redriver_ramp_cancel(void) {
    redriver_eyescan_stop();
    dlog_session_end("reset");
    redriver_ramp_active = 0;
    for (unsigned int i = 0; i < NUM_RAMP_CHANNELS; i++) {
        redriver_ramp_step[i] = -1;
    }
}

// 1 while a boot->running ramp is in progress (keep calling redriver_ramp_pump),
// 0 once it is idle or has finished.
int redriver_ramp_is_active(void) {
    return redriver_ramp_active;
}

// Advance every channel that's due for a step. Returns 1 when the ramp is not in
// progress (already finished this call, or was idle), 0 while it is still ramping.
int redriver_ramp_pump(void) {
    if (!redriver_ramp_active) {
        return 1;                       // nothing in progress
    }

    uint32_t now = HAL_GetTick();
    int any_active = 0;

    for (unsigned int i = 0; i < NUM_RAMP_CHANNELS; i++) {
        int step = redriver_ramp_step[i];
        if (step < 0) {
            continue;                       // channel already finished
        }
        any_active = 1;
        if ((int32_t)(now - redriver_ramp_next[i]) < 0) {
            continue;                       // not time for this channel's next step
        }

        ramp_channel_t *c = &ramp_channels[i];
        const redriver_setting_t *b = &c->boot, *r = &c->run;

        // Each field's magnitude walks boot -> run independently; the channel is done once
        // the furthest-apart field has arrived. Stage-1 bypass is disabled while ramping unless
        // BOTH endpoints are bypassed (so an up-ramp from a bypassed level actually boosts); the
        // final snap applies the exact run bypass.
        int max_dist = redriver_setting_dist(b, r);
        redriver_setting_t cur = {
            .eq_stage1  = (uint8_t)((redriver_ramp_walk(EQ_MAG_6_3(b->eq_stage1), EQ_MAG_6_3(r->eq_stage1), step) << 3)
                                    | (b->eq_stage1 & r->eq_stage1 & EQ_STAGE1_BYPASS)),
            .eq_stage2  = (uint8_t)redriver_ramp_walk(b->eq_stage2, r->eq_stage2, step),
            .eq_profile = (uint8_t)(redriver_ramp_walk(EQ_MAG_6_3(b->eq_profile), EQ_MAG_6_3(r->eq_profile), step) << 3),
            .flat_gain  = (uint8_t)redriver_ramp_walk(b->flat_gain, r->flat_gain, step),
            .bias       = (uint8_t)redriver_ramp_walk(b->bias, r->bias, step),
        };
        HAL_StatusTypeDef st = redriver_write_setting(c->addr, c->chan, &cur);
        char mid[24];
        snprintf(mid, sizeof(mid), " step %d/%d", step, max_dist < 1 ? 1 : max_dist);
        dlog_setting("RAMP", c, mid, &cur);
        printf(" HAL %s\n", st == HAL_OK ? "OK" : "ERR");

        if (step >= max_dist) {
            redriver_ramp_step[i] = -1;     // every property has reached running
        } else {
            redriver_ramp_step[i] = step + 1;
            redriver_ramp_next[i] = redriver_ramp_next[i] + c->rampup_step_ms;
        }
    }

    if (!any_active) {
        // Every channel has landed on its running endpoint; re-assert the exact
        // running config once and stop.
        redriver_apply_running();
        redriver_ramp_active = 0;
        printf("Redriver ramp complete\n");
        dlog.ramp_done = 1;
        dlog.ramp_done_ms = (uint32_t)(HAL_GetTick() - dlog.start);
        dlog_regdump("run", 1);
        redriver_eyescan_arm(EYESCAN_FIRST_DELAY_MS);
        return 1;                       // ramp just finished
    }

    return 0;                           // still ramping
}


// ============================================================================
// Eye scan (DS320PR810 on-chip eye monitor; registers from TI's SigCon Architect DS320PR8xx profile)
//
// After the ramp has finished and every EYESCAN_INTERVAL_MS after that, each enabled channel's eye monitor is run
// EYESCAN_SCANS_PER_CHANNEL times, one I2C step per main-loop pass so the loop never blocks: BIAS_CTRL[6] enable,
// [0] 0 -> 1 starts the FSM, EYESCAN_RESULT[5] done, [7:6] voltage range the FSM picked (shared 0xF8[7] lets it
// pick; 0xF8[5:0] = longest hit-count dwell), [4:0] eye edge in DAC steps from 0. Eye height = 2 x step x step size
// of that range. HIT_COUNT2[7:6]: 00 open, 01 closed, 10 over-equalized, 11 error. Each channel reports min / avg /
// max height and how often each status came back; a scan that does not finish ends that channel. The enable bits
// are cleared after each channel. Only runs while RST is deasserted and no ramp is active; a reset
// (redriver_ramp_cancel) or a new boot (redriver_ramp_start) stops it.
// ============================================================================
#define EYESCAN_SHARED_HC_TIME     0xF8
#define EYESCAN_AUTO_RANGE         0x80    // 0xF8[7] eyescan_vod_en: FSM picks the range (off here)
#define EYESCAN_SHARED_RANGE       0xF9    // [7:6] eyescan_sel_v_range when auto range is off
#define EYESCAN_RANGE_MASK         0xC0
#define EYESCAN_RANGE_100MV        0x00    // +-100 mV, 3.125 mV per step: finest; edges up to 97 mV
#define EYESCAN_HC_DURATION_MASK   0x3F
#define EYESCAN_RESULT_OFFSET      0x0E
#define EYESCAN_HIT_COUNT2_OFFSET  0x10
#define EYESCAN_FSM_DONE           0x20

static const uint16_t eyescan_banks[] = { CPU_GPU_0_3_ADDR_I2C, CPU_GPU_4_7_ADDR_I2C, GPU_CPU_0_3_ADDR_I2C, GPU_CPU_4_7_ADDR_I2C };
static const uint16_t eyescan_step_uv[4] = { 3125, 6250, 9375, 12500 };   // +-100/200/300/400 mV ranges

static struct {
    uint8_t  armed;           // a cycle is scheduled or in progress
    int8_t   index;           // ramp_channels[] entry being scanned; -1 = between cycles
    uint8_t  running;         // FSM started on 'index'
    uint8_t  ok, total;       // channels with a result / scanned this cycle
    uint32_t due, started;
    // current channel
    uint8_t  scans, timeouts;
    uint8_t  status_count[4];
    uint32_t sum_uv, min_uv, max_uv;
    // weakest channel per direction this cycle ([0] GPU->CPU, [1] CPU->GPU)
    int8_t   weakest[2];
    uint32_t weakest_uv[2];
} eyescan = { 0, -1, 0, 0, 0, 0, 0, 0, 0, { 0, 0, 0, 0 }, 0, 0, 0, { -1, -1 }, { 0, 0 } };

static void redriver_eyescan_arm(uint32_t delay_ms) {
    if (!REDRIVER_EYESCAN) {
        return;
    }
    eyescan.armed = 1;
    eyescan.index = -1;
    eyescan.running = 0;
    eyescan.due = HAL_GetTick() + delay_ms;
}

// No I2C: the redrivers may already be powered down. A channel left enabled is cleared by the next boot write.
static void redriver_eyescan_stop(void) {
    if (eyescan.armed && eyescan.index >= 0) {
        printf("EYE scan cancelled (reset or new boot)\n");
    }
    eyescan.armed = 0;
    eyescan.index = -1;
    eyescan.running = 0;
}

static uint8_t eyescan_read(uint16_t addr, uint16_t reg) {
    uint8_t value = 0;
    (void)rd_read(addr, reg, &value);
    return value;
}

static void eyescan_write(uint16_t addr, uint16_t reg, uint8_t value) {
    (void)rd_write(addr, reg, value);
}

static void eyescan_set_ctrl(const ramp_channel_t *c, uint8_t bits) {
    uint8_t v = eyescan_read(c->addr, c->chan + BIAS_REGISTER_OFFSET);
    eyescan_write(c->addr, c->chan + BIAS_REGISTER_OFFSET, (uint8_t)((v & (uint8_t)~EYESCAN_CTRL_BITS) | bits));
}

static int eyescan_next_channel(int from) {
    for (int i = from; i < (int)NUM_RAMP_CHANNELS; i++) {
        if (ramp_channels[i].enabled) {
            return i;
        }
    }
    return -1;
}

static int eyescan_cpu_to_gpu(const ramp_channel_t *c) {
    return c->addr == CPU_GPU_0_3_ADDR_I2C || c->addr == CPU_GPU_4_7_ADDR_I2C;
}

static unsigned eyescan_lane(const ramp_channel_t *c) {
    return ((c->addr & 1U) ? 4U : 0U) + c->chan / 0x20U;
}

static void eyescan_print_mv(uint32_t uv) {
    printf("%lu.%lu", (unsigned long)(uv / 1000UL), (unsigned long)((uv % 1000UL) / 100UL));
}

static void eyescan_report(const ramp_channel_t *c) {
    unsigned scans = eyescan.scans;

    printf("EYE %s L%u (0x%02X+0x%02X): ", eyescan_cpu_to_gpu(c) ? "CPU->GPU" : "GPU->CPU", eyescan_lane(c),
           (unsigned)c->addr, (unsigned)c->chan);
    if (scans == 0U) {
        printf("no result (scan not done after %u ms)\n", (unsigned)EYESCAN_TIMEOUT_MS);
        return;
    }
    uint8_t eq = eyescan_read(c->addr, c->chan + EQ_CONTROL_REGISTER_OFFSET);
    uint8_t gain = eyescan_read(c->addr, c->chan + EQ_GAIN_FLAT_GAIN_REGISTER_OFFSET);
    uint8_t bias = eyescan_read(c->addr, c->chan + BIAS_REGISTER_OFFSET);
    printf("min ");
    eyescan_print_mv(eyescan.min_uv);
    printf(" avg ");
    eyescan_print_mv(eyescan.sum_uv / scans);
    printf(" max ");
    eyescan_print_mv(eyescan.max_uv);
    printf(" mV over %u scans (open %u, closed %u, over-EQ %u, error %u, timeout %u) | 01=%02X 03=%02X bias %u\n", scans,
           eyescan.status_count[0], eyescan.status_count[1], eyescan.status_count[2], eyescan.status_count[3],
           eyescan.timeouts, eq, gain, (unsigned)((bias >> 3) & 7U));
}

static void eyescan_finish_channel(uint32_t now) {
    const ramp_channel_t *c = &ramp_channels[eyescan.index];

    eyescan_report(c);
    eyescan_set_ctrl(c, 0);
    eyescan.total++;
    dlog.lane[eyescan.index].timeouts += eyescan.timeouts;
    if (eyescan.scans != 0U) {
        dlog_lane_t *dl = &dlog.lane[eyescan.index];
        if (eyescan.min_uv < dl->min_uv) dl->min_uv = eyescan.min_uv;
        if (eyescan.max_uv > dl->max_uv) dl->max_uv = eyescan.max_uv;
        dl->sum_avg_uv += eyescan.sum_uv / eyescan.scans;
        dl->cycles++;
    }
    if (eyescan.scans != 0U) {
        int dir = eyescan_cpu_to_gpu(c);
        uint32_t avg = eyescan.sum_uv / eyescan.scans;
        eyescan.ok++;
        if (eyescan.weakest[dir] < 0 || avg < eyescan.weakest_uv[dir]) {
            eyescan.weakest[dir] = eyescan.index;
            eyescan.weakest_uv[dir] = avg;
        }
    }
    eyescan.running = 0;
    eyescan.scans = 0;
    eyescan.index = (int8_t)eyescan_next_channel(eyescan.index + 1);
    if (eyescan.index >= 0) {
        return;
    }
    printf("EYE scan done: %u of %u channels", (unsigned)eyescan.ok, (unsigned)eyescan.total);
    for (int dir = 0, first = 1; dir < 2; dir++) {
        if (eyescan.weakest[dir] < 0) {
            continue;
        }
        printf("%s weakest %s L%u avg ", first ? ";" : ",", dir ? "CPU->GPU" : "GPU->CPU",
               eyescan_lane(&ramp_channels[eyescan.weakest[dir]]));
        eyescan_print_mv(eyescan.weakest_uv[dir]);
        printf(" mV");
        first = 0;
    }
    printf("; next in %u s\n", (unsigned)(EYESCAN_INTERVAL_MS / 1000U));
    dlog.eye_cycles++;
    eyescan.due = now + EYESCAN_INTERVAL_MS;
}

// Main-loop context, RST deasserted and no ramp active. One I2C step per call.
void redriver_eyescan_pump(void) {
    if (!eyescan.armed) {
        return;
    }
    uint32_t now = HAL_GetTick();

    if (eyescan.index < 0) {
        if ((int32_t)(now - eyescan.due) < 0) {
            return;
        }
        printf("EYE scan start (DS320PR810 eye monitor, %u scans per lane, longest dwell, fixed +-100 mV range)\n",
               (unsigned)EYESCAN_SCANS_PER_CHANNEL);
        for (unsigned int b = 0; b < sizeof(eyescan_banks) / sizeof(eyescan_banks[0]); b++) {
            uint8_t v = eyescan_read(eyescan_banks[b], EYESCAN_SHARED_HC_TIME);
            // Fixed finest range: auto range let the FSM jump between +-100/200 mV (12.5-25 mV height steps), too coarse
            // to tell lane 6's good and bad link-ups apart (capture 20261103_102208).
            v = (uint8_t)((v & (uint8_t)~(EYESCAN_HC_DURATION_MASK | EYESCAN_AUTO_RANGE)) | EYESCAN_HC_DURATION);
            eyescan_write(eyescan_banks[b], EYESCAN_SHARED_HC_TIME, v);
            v = eyescan_read(eyescan_banks[b], EYESCAN_SHARED_RANGE);
            eyescan_write(eyescan_banks[b], EYESCAN_SHARED_RANGE, (uint8_t)((v & (uint8_t)~EYESCAN_RANGE_MASK) | EYESCAN_RANGE_100MV));
        }
        eyescan.ok = eyescan.total = 0;
        eyescan.weakest[0] = eyescan.weakest[1] = -1;
        eyescan.running = 0;
        eyescan.scans = 0;
        eyescan.index = (int8_t)eyescan_next_channel(0);
        if (eyescan.index < 0) {
            eyescan.due = now + EYESCAN_INTERVAL_MS;
            return;
        }
    }

    const ramp_channel_t *c = &ramp_channels[eyescan.index];
    if (!eyescan.running) {
        if (eyescan.scans == 0U) {
            eyescan.timeouts = 0;
            memset(eyescan.status_count, 0, sizeof(eyescan.status_count));
            eyescan.sum_uv = eyescan.max_uv = 0;
            eyescan.min_uv = 0xFFFFFFFFUL;
        }
        eyescan_set_ctrl(c, EYESCAN_ENABLE);                    // FSM bit 0 first, so the next write is a 0 -> 1 start
        eyescan_set_ctrl(c, EYESCAN_ENABLE | EYESCAN_FSM_EN);
        eyescan.running = 1;
        eyescan.started = now;
        return;
    }

    uint8_t result = eyescan_read(c->addr, c->chan + EYESCAN_RESULT_OFFSET);
    if ((result & EYESCAN_FSM_DONE) == 0U) {
        if ((uint32_t)(now - eyescan.started) < EYESCAN_TIMEOUT_MS) {
            return;
        }
        eyescan.timeouts++;
        eyescan_finish_channel(now);
        return;
    }
    uint32_t uv = 2UL * (result & 0x1FU) * eyescan_step_uv[(result >> 6) & 3U];
    uint8_t status = (uint8_t)((eyescan_read(c->addr, c->chan + EYESCAN_HIT_COUNT2_OFFSET) >> 6) & 3U);
    eyescan.status_count[status]++;
    eyescan.sum_uv += uv;
    if (uv < eyescan.min_uv) eyescan.min_uv = uv;
    if (uv > eyescan.max_uv) eyescan.max_uv = uv;
    eyescan.scans++;
    eyescan.running = 0;
    if (eyescan.scans >= EYESCAN_SCANS_PER_CHANNEL) {
        eyescan_finish_channel(now);
    }
}
