/**
 * @file Encoder.h
 * @brief Interface for the two encoder readers implemented in main.c.
 *
 * TIM1 uses PE9/PE11; TIM4 uses PD12/PD13. CubeMX configures the
 * peripherals before Encoder_Init() starts them. Position calculations
 * currently assume 600 counts per revolution after dividing the raw count
 * by two. See README.md for calibration and counter rollover limitations.
 */
#ifndef __ENCODER_H
#define __ENCODER_H

#include <stdint.h>

/** Direction of the sampled counter change; physical direction depends on wiring. */
typedef enum {
  Incremented = 1,
  Decremented = -1,
  Neutral = 0,
} Encoder_Status;

/** Start both encoder timers after their generated initialization functions. */
void Encoder_Init(void);

/** Read TIM1's unsigned counter divided by two. */
uint16_t EncoderTIM1_Read(void);
/** Update TIM1 position and return its change since the previous poll. */
Encoder_Status EncoderTIM1_Get_Status(void);

/** Read TIM4's unsigned counter divided by two. */
uint16_t EncoderTIM4_Read(void);
/** Update TIM4 position and return its change since the previous poll. */
Encoder_Status EncoderTIM4_Get_Status(void);

#endif /* __ENCODER_H */
