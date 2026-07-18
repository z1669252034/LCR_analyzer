#ifndef __GPIO_CONTROL_H
#define __GPIO_CONTROL_H

#include "main.h"

/* ==================== AD8231 PGA Gain Control ==================== */
/* Gain lookup table: index = GAIN_A[2:0] */
static const uint8_t AD8231_GAIN_TABLE[] = {
    1, 2, 4, 8, 16, 32, 64, 128
};

/* Initialize GPIO pins for PGA and MUX control */
void GPIO_Control_Init(void);

/* Set AD8231 gain for both chips
 * gain_code: 0-7 (maps to 1x-128x)
 * cs_sel: 0 = both chips, 1 = CS1 only, 2 = CS2 only
 */
void PGA_SetGain(uint8_t gain_code, uint8_t cs_sel);

/* Get current gain value (1-128) */
uint8_t PGA_GetGain(uint8_t gain_code);

/* Select MUX channel */
void MUX_SetChannel(MuxChannel channel);

/* Auto-range: adjust PGA gain based on voltage magnitude
 * Returns: 0 if OK, 1 if signal too weak even at max gain
 */
uint8_t PGA_AutoRange(float v_mag_raw);

#endif /* __GPIO_CONTROL_H */
