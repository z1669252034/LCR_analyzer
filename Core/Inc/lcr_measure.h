#ifndef __LCR_MEASURE_H
#define __LCR_MEASURE_H

#include "main.h"

/* ==================== LCR Measurement Engine ==================== */
/*
 * State machine for LCR measurement:
 *   IDLE -> SETUP_FREQ -> SETUP_GAIN -> ACQUIRE -> PROCESS -> OUTPUT -> IDLE
 */

typedef enum {
    LCR_STATE_IDLE = 0,
    LCR_STATE_SETUP_FREQ,
    LCR_STATE_SETUP_GAIN,
    LCR_STATE_ACQUIRE,
    LCR_STATE_PROCESS,
    LCR_STATE_OUTPUT,
    LCR_STATE_ERROR
} LCR_State;

/* LCR measurement configuration */
typedef struct {
    uint32_t test_frequency;    /* Excitation frequency (Hz) */
    MeasureMode mode;           /* Measurement mode */
    uint8_t auto_range;         /* Enable auto-gain ranging */
    uint8_t averaging;          /* Number of averages (1-16) */
} LCR_Config;

/* Initialize LCR measurement engine */
void LCR_Init(void);

/* Configure measurement parameters */
void LCR_Configure(LCR_Config *config);

/* Run one complete measurement cycle
 * Returns pointer to static result buffer
 */
LCR_Result* LCR_Measure(void);

/* Run measurement with a specific frequency (blocking) */
LCR_Result* LCR_MeasureFrequency(uint32_t freq_hz);

/* Get current state */
LCR_State LCR_GetState(void);

/* Get string description of measurement */
const char* LCR_GetModeString(MeasureMode mode);

#endif /* __LCR_MEASURE_H */
