#ifndef TMC2209_DRIVER_H
#define TMC2209_DRIVER_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

HAL_StatusTypeDef TMC2209_Init(void);
uint8_t TMC2209_IsReady(void);
void TMC2209_InvalidateConfig(void);
uint8_t TMC2209_UsesAutoTune(void);
uint8_t TMC2209_MotionConfigMatches(uint32_t gconf, uint32_t chopconf, uint32_t pwmconf);
uint8_t TMC2209_DiagnosticRead(uint8_t address, uint32_t *value);
void TMC2209_DiagnosticSettings(uint32_t *sg, uint32_t *cool, uint32_t *pwm, uint32_t *current, uint32_t *microsteps);
void TMC2209_DiagnosticConfig(uint32_t *before, uint32_t *after, uint32_t *writes, uint8_t *valid);
// HAL_StatusTypeDef TMC2209_WriteRegister(uint8_t address, uint32_t value);
// HAL_StatusTypeDef TMC2209_ReadRegister(uint8_t address, uint32_t *value);
void TMC2209_SetTuningHoldCurrent(uint8_t tuning);
void TMC2209_Enable(void);
void TMC2209_Disable(void);
void TMC2209_SetDirectionInverted(uint8_t inverted);

#ifdef __cplusplus
}
#endif

#endif
