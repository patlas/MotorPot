#include "tmc2209.h"
#include "TMC2209.h"
#include "stm32f4xx_hal_def.h"
// --- Parametry silnika ---
#define HOLD_CURRENT_PERCENT    10       // prąd spoczynkowy (%)
#define STALL_GUARD_THRESHOLD   50      //15 próg SGTHRS (0-255); wyżej =czulej
#define TCOOLTHRS_VALUE         0xFFFFE  //0xFFFFF// musi być wysokie, być StallGuard aktywny
// #define TCOOLTHRS_VALUE         0x20  //0xFFFFF// musi być wysokie, być StallGuard aktywny

// --- Parametry Sprzętowe Sterownika TMC2209 ---
#define MYDRIVER_SERIAL_BAUD     115200
#define RUN_CURRENT_PERCENT      90
#define STEALTHCHOP_AUTOTUNE      0U    // 0: nastawy ręczne, 1: autotuning do prób

TMC2209 stepper_driver_;
static uint32_t diag_before, diag_after, diag_writes;
static uint8_t diag_valid;

HAL_StatusTypeDef TMC2209_Init(void)
{
    TMC2209_InvalidateConfig();
    diag_valid = 0U;
    stepper_driver_.setup(MYDRIVER_SERIAL_BAUD, TMC2209::SERIAL_ADDRESS_0);
    if (!stepper_driver_.isSetupAndCommunicating())
    {
        stepper_driver_.isReady_ = 0;
        return HAL_ERROR;
    }
    diag_valid = stepper_driver_.readDiagnostic(0x02, &diag_before);
    uint32_t write_start = stepper_driver_.diagnostic_write_count;
    stepper_driver_.setRunCurrent(RUN_CURRENT_PERCENT);
    stepper_driver_.setHoldCurrent(HOLD_CURRENT_PERCENT);
    stepper_driver_.setStallGuardThreshold(STALL_GUARD_THRESHOLD);
    stepper_driver_.setCoolStepDurationThreshold(TCOOLTHRS_VALUE);
    stepper_driver_.enableStealthChop();
    if (TMC2209_UsesAutoTune())
    {
        stepper_driver_.enableAutomaticCurrentScaling();
        stepper_driver_.enableAutomaticGradientAdaptation();
    }
    // stepper_driver_.disableStealthChop();
    stepper_driver_.setMicrostepsPerStep(16); //256
    stepper_driver_.moveUsingStepDirInterface(); 
    stepper_driver_.setHoldDelay(1); 
    stepper_driver_.disableCoolStep();
    stepper_driver_.setPowerDownDelay(20);
    stepper_driver_.setStealthChopDurationThreshold(0);
    stepper_driver_.setStandstillMode(TMC2209::FREEWHEELING);
    stepper_driver_.clearDriveError();
    stepper_driver_.clearReset();

    diag_writes = stepper_driver_.diagnostic_write_count - write_start;
    diag_valid &= stepper_driver_.readDiagnostic(0x02, &diag_after);
    uint32_t gstat;
    if (!diag_valid || static_cast<uint8_t>(diag_after - diag_before) != diag_writes ||
        !stepper_driver_.readDiagnostic(0x01, &gstat) || (gstat & 0x01U) != 0U)
        return HAL_ERROR;

    stepper_driver_.isReady_ = 1;
    return HAL_OK;
}

uint8_t TMC2209_IsReady(void) { return stepper_driver_.isReady_;}

void TMC2209_InvalidateConfig(void)
{
    stepper_driver_.isReady_ = 0U;
}

uint8_t TMC2209_UsesAutoTune(void)
{
    return STEALTHCHOP_AUTOTUNE;
}

uint8_t TMC2209_MotionConfigMatches(uint32_t gconf, uint32_t chopconf, uint32_t pwmconf)
{
    return stepper_driver_.motionConfigMatches(gconf, chopconf, pwmconf);
}

void TMC2209_SetTuningHoldCurrent(uint8_t tuning)
{
    stepper_driver_.setHoldCurrent(tuning ? RUN_CURRENT_PERCENT : HOLD_CURRENT_PERCENT);
}

void TMC2209_Enable(void)
{
    stepper_driver_.enable();
}

void TMC2209_Disable(void)
{
    stepper_driver_.disable();
}

void TMC2209_SetDirectionInverted(uint8_t inverted)
{
    if(inverted)
    {
        stepper_driver_.enableInverseMotorDirection();
    }
    else
    {
        stepper_driver_.disableInverseMotorDirection();
    }
}

uint8_t TMC2209_DiagnosticRead(uint8_t address, uint32_t *value)
{
    return stepper_driver_.readDiagnostic(address, value) ? 1U : 0U;
}
void TMC2209_DiagnosticConfig(uint32_t *before, uint32_t *after, uint32_t *writes, uint8_t *valid)
{
    *before = diag_before; *after = diag_after; *writes = diag_writes; *valid = diag_valid;
}

void TMC2209_DiagnosticSettings(uint32_t *sg, uint32_t *cool, uint32_t *pwm, uint32_t *current, uint32_t *microsteps)
{
    *sg = STALL_GUARD_THRESHOLD; *cool = TCOOLTHRS_VALUE; *pwm = 0U;
    *current = RUN_CURRENT_PERCENT; *microsteps = 16U;
}
