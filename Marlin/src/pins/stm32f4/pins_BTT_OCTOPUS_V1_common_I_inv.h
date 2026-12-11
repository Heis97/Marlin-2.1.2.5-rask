/**
 * Marlin 3D Printer Firmware
 * Copyright (c) 2021 MarlinFirmware [https://github.com/MarlinFirmware/Marlin]
 *
 * Based on Sprinter and grbl.
 * Copyright (c) 2011 Camiel Gubbels / Erik van der Zalm
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 *
 */
#pragma once

#include "env_validate.h"

#define HAS_OTG_USB_HOST_SUPPORT                  // USB Flash Drive support
#define USES_DIAG_JUMPERS

// Onboard I2C EEPROM
#if ANY(NO_EEPROM_SELECTED, I2C_EEPROM)
  #undef NO_EEPROM_SELECTED
  #define I2C_EEPROM
  #define MARLIN_EEPROM_SIZE              0x1000  // 4K (AT24C32)
  #define SOFT_I2C_EEPROM                         // Force the use of Software I2C
  #define I2C_SCL_PIN                       PB8
  #define I2C_SDA_PIN                       PB9
#endif

#define I2C_SCL_PIN                       -1
#define I2C_SDA_PIN                       -1

//----------------------------------------------------------------------------
// РАСК (одна плата, NUM_BOARD 1): 4 лифта (у каждого тормоз и 2 концевика),
// 4 аутригера (по 1 концевику), ось X (9-й мотор на внешнем драйвере, 1 концевик).
// -1 = не подключено: прошивка проверяет каждый пин и к -1 не обращается.
//
// Моторы (номер = индекс в M587 I<n>):
//   0 lift1  1 lift2  2 lift3  3 lift4      — MOTOR0..MOTOR3 Octopus
//   4 outrig1 5 outrig2 6 outrig3 7 outrig4 — MOTOR4..MOTOR7 Octopus
//   8 X                                     — внешний драйвер: STEP PA9, DIR PA10, без EN
//----------------------------------------------------------------------------
// Сервоприводы и концевики шприцов Fabion — на РАСК их нет (PA4..PA7, PB2 заняты концевиками лифтов)
#define SERVO_C1_PIN                       -1
#define SERVO_C2_PIN                       -1
#define SERVO_C3_PIN                       -1

#define SYR_END1_PIN                       -1
#define SYR_END2_PIN                       -1
#define SYR_END3_PIN                       -1

// Лазерная система подключена к контроллеру робота, не к Octopus
#define LASER_END1_PIN                     -1
#define LASER_END2_PIN                     -1
#define LASER_POWER_PIN                    -1

// 9-й мотор — ось X, внешний драйвер (EN нет)
#define M8_STEP_PIN                        PA9
#define M8_DIR_PIN                         PA10
#define M8_ENABLE_PIN                      -1

// Концевики (разъёмы 3 pin: 1 sign, 2 +5V, 3 GND). Концевики ОПТИЧЕСКИЕ, питание 5 В, на сигнале до 5 В.
// На STM32H723 (DS13313, табл. 7) PA4, PA5, PA7, PE7, PE8, PE9 — TT (только 3,3 В), поэтому концевики
// с этих пинов перенесены на 5-вольтовые (FT): PA6 на EXP2 и разъёмы STOP0..STOP3 (PG6, PG9, PG10, PG11).
// На STOP0..STOP3 снять перемычки DIAG (иначе туда подключён выход DIAG драйвера TMC).
// EXP2
#define END_X_PIN                          PC15  // EXP2 (FT)
#define END_LIFT_TOP1_PIN                  PA6   // EXP2 (FT)   было PA7 (TT)
#define END_LIFT_TOP2_PIN                  PB2   // EXP2 (FT)
#define END_LIFT_TOP3_PIN                  PG6   // STOP0 (FT)  было PA4 (TT)
#define END_LIFT_TOP4_PIN                  PB1   // EXP2 (FT)
// EXP1
#define END_LIFT_BOT1_PIN                  PE15  // EXP1 (FT)
#define END_LIFT_BOT2_PIN                  PE14  // EXP1 (FT)
#define END_LIFT_BOT3_PIN                  PE13  // EXP1 (FT)
#define END_LIFT_BOT4_PIN                  PE12  // EXP1 (FT)
#define END_OUTRIG1_PIN                    PE10  // EXP1 (FT)
#define END_OUTRIG2_PIN                    PG9   // STOP1 (FT)  было PE9 (TT)
#define END_OUTRIG3_PIN                    PG10  // STOP2 (FT)  было PE7 (TT)
#define END_OUTRIG4_PIN                    PG11  // STOP3 (FT)  было PE8 (TT)
// Внутренняя подтяжка входов концевиков. Оптические концевики сами выдают 0/5 В, а при напряжении на входе
// выше VDD+0,3 В подтяжки должны быть выключены (DS13313, сноска к табл. «I/O static characteristics»).
// 1 — включить подтяжку (только для концевиков с открытым коллектором / механических).
#define RASK_END_PULLUP                    0

// Концевики по моторам.
//  MIN — концевик на «минусовом» конце хода (координата уменьшается), MAX — на «плюсовом».
//  HOME — единственный концевик оси: он стоит со стороны базирования (K в M587).
//  У лифтов «+» должно быть ВВЕРХ (подбирается D в M587), тогда низ = MIN, верх = MAX.
//  Если у лифта «+» вниз — либо поменять D, либо M587 I<n> G1 (поменять MIN и MAX местами).
#define M0_END_MIN_PIN                     END_LIFT_BOT1_PIN
#define M0_END_MAX_PIN                     END_LIFT_TOP1_PIN
#define M1_END_MIN_PIN                     END_LIFT_BOT2_PIN
#define M1_END_MAX_PIN                     END_LIFT_TOP2_PIN
#define M2_END_MIN_PIN                     END_LIFT_BOT3_PIN
#define M2_END_MAX_PIN                     END_LIFT_TOP3_PIN
#define M3_END_MIN_PIN                     END_LIFT_BOT4_PIN
#define M3_END_MAX_PIN                     END_LIFT_TOP4_PIN

// Тормоза лифтов: выходы HE0..HE3 (Octopus Pro v1.1: HE0 = PA0, MOTOR3 EN = PA2)
#define BRAKE1_PIN                         PA0   // HE0 — тормоз лифта 1 (мотор 0)
#define BRAKE2_PIN                         PA3   // HE1 — тормоз лифта 2 (мотор 1)
#define BRAKE3_PIN                         PB10  // HE2 — тормоз лифта 3 (мотор 2)
#define BRAKE4_PIN                         PB11  // HE3 — тормоз лифта 4 (мотор 3)

// Датчики головок прежней машины — на Fabion не используются
#define TOOL0_RECOGNISE0_PIN               -1
#define TOOL0_RECOGNISE1_PIN               -1
#define TOOL0_RECOGNISE2_PIN               -1
#define TOOL1_RECOGNISE0_PIN               -1
#define TOOL1_RECOGNISE1_PIN               -1
#define TOOL1_RECOGNISE2_PIN               -1
#define TOOL2_RECOGNISE0_PIN               -1
#define TOOL3_RECOGNISE0_PIN               -1

//#define I2C_SCL_PIN                       PA9
//#define I2C_SDA_PIN                       PA10
// Avoid conflict with TIMER_TONE
#define STEP_TIMER 8

//
// Servos
//
#define SERVO0_PIN                          -1

//
// Trinamic Stallguard pins
//
// РАСК: «основной» концевик каждого мотора (у лифтов — нижний, у аутригеров и X — единственный).
// Эти имена нужны модулю endstops Marlin; сама прошивка РАСК берёт концевики из M*_END_* и END_*_PIN.
#define X_DIAG_PIN                         END_LIFT_BOT1_PIN   // мотор 0 — лифт 1 (низ)
#define Y_DIAG_PIN                         END_LIFT_BOT2_PIN   // мотор 1 — лифт 2 (низ)
#define Z_DIAG_PIN                         END_LIFT_BOT3_PIN   // мотор 2 — лифт 3 (низ)
#define I_DIAG_PIN                         END_LIFT_BOT4_PIN   // мотор 3 — лифт 4 (низ)
#define J_DIAG_PIN                         END_OUTRIG1_PIN     // мотор 4 — аутригер 1
#define K_DIAG_PIN                         END_OUTRIG2_PIN     // мотор 5 — аутригер 2
#define U_DIAG_PIN                         END_OUTRIG3_PIN     // мотор 6 — аутригер 3
#define E0_DIAG_PIN                        END_OUTRIG4_PIN     // мотор 7 — аутригер 4


/*#define X_DIAG_PIN                        PE8  // 
#define Y_DIAG_PIN                         PE7   // 
#define Z_DIAG_PIN                         PE9  // 
#define I_DIAG_PIN                         PA6  // 
#define J_DIAG_PIN                         PG12  // 
#define K_DIAG_PIN                         PG13  // 
#define U_DIAG_PIN                         PG14  // 
#define E0_DIAG_PIN                         PG15  // */


//
// Check for additional used endstop pins
//
#if HAS_EXTRA_ENDSTOPS
  #define _ENDSTOP_IS_ANY(ES) X2_USE_ENDSTOP == ES || Y2_USE_ENDSTOP == ES || Z2_USE_ENDSTOP == ES || Z3_USE_ENDSTOP == ES || Z4_USE_ENDSTOP == ES
  #if _ENDSTOP_IS_ANY(_XMIN_) || _ENDSTOP_IS_ANY(_XMAX_)
    #define NEEDS_X_MINMAX
  #endif
  #if _ENDSTOP_IS_ANY(_YMIN_) || _ENDSTOP_IS_ANY(_YMAX_)
    #define NEEDS_Y_MINMAX
  #endif
  #if _ENDSTOP_IS_ANY(_ZMIN_) || _ENDSTOP_IS_ANY(_ZMAX_)
    #define NEEDS_Z_MINMAX
  #endif
  #undef _ENDSTOP_IS_ANY
#endif

//
// Limit Switches
//
#ifdef X_STALL_SENSITIVITY
  #define X_STOP_PIN                  X_DIAG_PIN
  #if X_HOME_TO_MIN
    #define X_MAX_PIN                E0_DIAG_PIN  // E0DET
  #else
    #define X_MIN_PIN                E0_DIAG_PIN  // E0DET
  #endif
#elif ANY(DUAL_X_CARRIAGE, NEEDS_X_MINMAX)
  #ifndef X_MIN_PIN
    #define X_MIN_PIN                 X_DIAG_PIN  // X-STOP
  #endif
  #ifndef X_MAX_PIN
    #define X_MAX_PIN                E0_DIAG_PIN  // E0DET
  #endif
#else
  #define X_STOP_PIN                  X_DIAG_PIN  // X-STOP
#endif

#ifdef Y_STALL_SENSITIVITY
  #define Y_STOP_PIN                  Y_DIAG_PIN
  #if Y_HOME_TO_MIN
    #define Y_MAX_PIN                E1_DIAG_PIN  // E1DET
  #else
    #define Y_MIN_PIN                E1_DIAG_PIN  // E1DET
  #endif
#elif ENABLED(NEEDS_Y_MINMAX)
  #ifndef Y_MIN_PIN
    #define Y_MIN_PIN                 Y_DIAG_PIN  // Y-STOP
  #endif
  #ifndef Y_MAX_PIN
    #define Y_MAX_PIN                E1_DIAG_PIN  // E1DET
  #endif
#else
  #define Y_STOP_PIN                  Y_DIAG_PIN  // Y-STOP
#endif

#ifdef Z_STALL_SENSITIVITY
  #define Z_STOP_PIN                  Z_DIAG_PIN
  #if Z_HOME_TO_MIN
    #define Z_MAX_PIN                E2_DIAG_PIN  // PWRDET
  #else
    #define Z_MIN_PIN                E2_DIAG_PIN  // PWRDET
  #endif
#elif ENABLED(NEEDS_Z_MINMAX)
  #ifndef Z_MIN_PIN
    #define Z_MIN_PIN                 Z_DIAG_PIN  // Z-STOP
  #endif
  #ifndef Z_MAX_PIN
    #define Z_MAX_PIN                E2_DIAG_PIN  // PWRDET
  #endif
#else
  #define Z_STOP_PIN                  Z_DIAG_PIN  // Z-STOP
#endif

//
// Z Probe (when not Z_MIN_PIN)
//
#ifndef Z_MIN_PROBE_PIN
  #define Z_MIN_PROBE_PIN                   -1
#endif
/*#define I_STOP_PIN                  I_DIAG_PIN  
#define J_STOP_PIN                  J_DIAG_PIN
#define K_STOP_PIN                  K_DIAG_PIN
#define U_STOP_PIN                  U_DIAG_PIN
*/
#define I_MIN_PIN                  I_DIAG_PIN  
#define J_MIN_PIN                  J_DIAG_PIN
#define K_MIN_PIN                  K_DIAG_PIN
#define U_MIN_PIN                  U_DIAG_PIN


//
// Probe enable
//
#if ENABLED(PROBE_ENABLE_DISABLE) && !defined(PROBE_ENABLE_PIN)
  #define PROBE_ENABLE_PIN            SERVO0_PIN
#endif
//#define NEEDS_I_MINMAX
//define NEEDS_J_MINMAX
//#define NEEDS_K_MINMAX
//#define NEEDS_U_MINMAX



//
// Filament Runout Sensor
//
/*#define FIL_RUNOUT_PIN                      PG12  // E0DET
#define FIL_RUNOUT2_PIN                     PG13  // E1DET
#define FIL_RUNOUT3_PIN                     PG14  // E2DET
#define FIL_RUNOUT4_PIN                     PG15  // E3DET
*/
//
// Power Supply Control
//
#ifndef PS_ON_PIN
  #define PS_ON_PIN                         PE11  // PS-ON
#endif

//
// Power Loss Detection
//
#ifndef POWER_LOSS_PIN
  #define POWER_LOSS_PIN                    -1   // PWRDET
#endif

//
// Misc. Functions
//
#define LED_PIN                             PA13

//
// Steppers
//
#define X_STEP_PIN                          PF13  // MOTOR 0
#define X_DIR_PIN                           PF12
#define X_ENABLE_PIN                        PF14
#ifndef X_CS_PIN
  #define X_CS_PIN                          PC4
#endif

#define Y_STEP_PIN                          PG0   // MOTOR 1
#define Y_DIR_PIN                           PG1
#define Y_ENABLE_PIN                        PF15
#ifndef Y_CS_PIN
  #define Y_CS_PIN                          PD11
#endif

#define Z_STEP_PIN                          PF11  // MOTOR 2
#define Z_DIR_PIN                           PG3
#define Z_ENABLE_PIN                        PG5
#ifndef Z_CS_PIN
  #define Z_CS_PIN                          PC6
#endif

#define I_STEP_PIN                         PG4   // MOTOR 3
#define I_DIR_PIN                          PC1
#define I_ENABLE_PIN                       PA2
#ifndef I_CS_PIN
  #define I_CS_PIN                         PC7
#endif

#define J_STEP_PIN                         PF9   // MOTOR 4
#define J_DIR_PIN                          PF10
#define J_ENABLE_PIN                       PG2
#ifndef J_CS_PIN
  #define J_CS_PIN                         PF2
#endif

#define K_STEP_PIN                         PC13  // MOTOR 5
#define K_DIR_PIN                          PF0
#define K_ENABLE_PIN                       PF1
#ifndef K_CS_PIN
  #define K_CS_PIN                         PE4
#endif

#define U_STEP_PIN                         PE2   // MOTOR 6
#define U_DIR_PIN                          PE3
#define U_ENABLE_PIN                       PD4
#ifndef U_CS_PIN
  #define U_CS_PIN                         PE1
#endif

#define E0_STEP_PIN                         PE6   // MOTOR 7
#define E0_DIR_PIN                          PA14
#define E0_ENABLE_PIN                       PE0
#ifndef E0_CS_PIN
  #define E0_CS_PIN                         PD3
#endif

  #define X_SERIAL_TX_PIN                   PC4
  #define Y_SERIAL_TX_PIN                   PD11
  #define Z_SERIAL_TX_PIN                   PC6
  #define I_SERIAL_TX_PIN                  PC7
  #define J_SERIAL_TX_PIN                  PF2
  #define K_SERIAL_TX_PIN                  PE4
  #define U_SERIAL_TX_PIN                  PE1
  #define E0_SERIAL_TX_PIN                  PD3


//
// Temperature Sensors
//
#define TEMP_BED_PIN                        PF3   // TB
#define TEMP_1_PIN                          -1   // TH1
#define TEMP_2_PIN                          -1   // TH2
#define TEMP_3_PIN                          -1   // TH3

//
// Heaters / Fans
//
#define HEATER_BED_PIN                   PA1//   PA0 //PA10  // Hotbed
// РАСК: HE0 (PA0) занят тормозом лифта 1. Нагреватель hotend 0 Marlin постоянно пишет в свой пин
// (программный ШИМ), поэтому он перенесён на выход стола PA1: оба нагревателя выключены (уставка 0),
// выход BED на плате ничем не занимать.
#define HEATER_0_PIN                        PA1 //PA0  // Heater0
#define HEATER_1_PIN                        -1//PA3   // Heater1
#define HEATER_2_PIN                       -1  // Heater2 PB0   //PA8
#define HEATER_3_PIN                       -1// PB11  // Heater3

#define FAN0_PIN                            -1   // Fan0//PA8   //PB0
#define FAN1_PIN                            PE5   // Fan1
#define FAN2_PIN                            PD12  // Fan2
#define FAN3_PIN                            PD13  // Fan3
#define FAN4_PIN                            PD14  //PA3// PD14  // Fan4
#define FAN5_PIN                            PD15  // Fan5

//
// SD Support
//
#ifndef SDCARD_CONNECTION
  #if HAS_WIRED_LCD
    #define SDCARD_CONNECTION                LCD
  #else
    #define SDCARD_CONNECTION            ONBOARD
  #endif
#endif


#if HAS_TMC_UART


  // Reduce baud rate to improve software serial reliability
  #ifndef TMC_BAUD_RATE
    #define TMC_BAUD_RATE                  19200
  #endif

#endif // HAS_TMC_UART




//
// LCD / Controller
//



//
// NeoPixel LED
//
#ifndef BOARD_NEOPIXEL_PIN
  #define BOARD_NEOPIXEL_PIN                -1    // РАСК: PB10 (HE2) — тормоз лифта 3
#endif


