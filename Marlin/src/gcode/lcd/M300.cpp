/**
 * Marlin 3D Printer Firmware
 * Copyright (c) 2020 MarlinFirmware [https://github.com/MarlinFirmware/Marlin]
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

#include "../../inc/MarlinConfig.h"

#if HAS_SOUND

#include "../gcode.h"

#include "../../lcd/marlinui.h" // i2c-based BUZZ
#include "../../libs/buzzer.h"  // Buzzer, if possible
#if ENABLED(E3S1PRO_RTS)
  #include "../../lcd/rts/e3s1pro/lcd_rts.h"
#endif

/**
 * M300: Play a Tone / Add a tone to the queue
 *
 *  S<frequency> - (Hz) The frequency of the tone. 0 for silence.
 *  P<duration>  - (ms) The duration of the tone.
 *
 * With SOUND_MENU_ITEM:
 *  E<0|1>       - Mute or enable sound
 */
void GcodeSuite::M300() {

  #if ENABLED(SOUND_MENU_ITEM)
    if (parser.seen('E')) {
      ui.sound_on = parser.value_bool();
      return;
    }
  #endif

  #if ENABLED(E3S1PRO_RTS)
    if (rts_is_dacai) {
        // DACAI F28 XGUS: register 0x02 is the one-byte buzzer timer
        // in 10 ms units. This path does not use the DWIN audio player.
        if (!lcd_rts_settings.display_sound || parser.ushortval('S', 1000) == 0) return;
        const uint32_t duration_ms = parser.ushortval('P', 1000);
        if (!duration_ms) return;
        const uint32_t ticks = (duration_ms + 9) / 10;
        rtscheck.RTS_SndData((int)(ticks > 255 ? 255 : ticks), 0x02, RegAddr_W);
    }
    else {
      // DWIN T5L: original StartSoundSet command works correctly.
      rtscheck.RTS_SndData(StartSoundSet, SoundAddr);
    }
  #else
    const uint16_t frequency = parser.ushortval('S', 260);
    uint16_t duration = parser.ushortval('P', 1000);
    // Limits the tone duration to 0-5 seconds.
    NOMORE(duration, 5000U);
    BUZZ(duration, frequency);
  #endif

}

#endif // HAS_SOUND
