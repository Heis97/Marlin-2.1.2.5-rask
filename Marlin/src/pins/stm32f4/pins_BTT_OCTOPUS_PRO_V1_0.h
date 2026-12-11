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

#define BOARD_INFO_NAME "BTT OCTOPUS PRO V1.0"

//
// Temperature Sensors
//
#define TEMP_0_PIN                          PF4   // TH0

#define TEMP_B_MAX31865                          PF8   // TH0

// РАСК: PB1, PB2, PC15, PA4, PA7 на EXP2 заняты концевиками — MAX31865 не используется
#define TEMP_0_CS_PIN                     -1    // было PB1
#define TEMP_1_CS_PIN                     -1    // было PB2
#define TEMP_2_CS_PIN                     -1    // было PC15
#define TEMP_B_SCK_PIN                    -1    // было PA5
#define TEMP_B_MISO_PIN                   -1    // было PA6
#define TEMP_B_MOSI_PIN                   -1    // было PA7
//#define SOFTWARE_SPI                            // Max31865 and LCD SD share a set of SPIs, Set SD to softwareSPI for Max31865
//#define FORCE_SOFT_SPI

//#endif

#if !defined(Z_MIN_PROBE_PIN) && DISABLED(BLTOUCH)
  #define Z_MIN_PROBE_PIN                   PC5   // Probe (Proximity switch) port
#endif



#include "pins_BTT_OCTOPUS_V1_common_I_inv.h"



//#define RELAY_0_PIN  PA8  //PA0
// РАСК: PA3 (HE1) и PB11 (HE3) — тормоза лифтов 2 и 4, реле на них не назначать
#define RELAY_1_PIN  -1   // было PA3
#define RELAY_2_PIN  PB0
#define RELAY_3_PIN  -1   // было PB11

#if NUM_BOARD == 2
#define RELAY_0_PIN  PA9
#else
#define RELAY_0_PIN  PA8
#endif


#define RELAY_4_PIN  -1
#define RELAY_5_PIN  -1




