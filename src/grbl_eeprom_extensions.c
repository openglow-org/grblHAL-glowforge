/*
  grbl_eeprom_extensions.c -
  Grbl adds 2 functions to the original avr eeprom library.
  They need to be reproduced here because we need to completely override the
  original eeprom interface.

  Grbl is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  Grbl is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with Grbl.  If not, see <http://www.gnu.org/licenses/>.

  SPDX-License-Identifier: GPL-3.0-or-later
*/

// Extensions added as part of Grbl
// KEEP IN SYNC WITH eeprom.c
//
// grblHAL-glowforge: block writes store a physical checksum and reads
// verify it over the copied data. An EEPROM file whose blocks carry no
// valid checksum fails verification - regenerate it with $RST=$.

#include "eeprom.h"

#include "grbl/hal.h"
#include "grbl/crc.h"

bool memcpy_to_eeprom(uint32_t destination, uint8_t *source, uint32_t size, bool with_checksum)
{
    bool ok = eeprom_write_block(destination, source, size);

    if(with_checksum) {
        uint16_t checksum = calc_checksum(source, size);
        uint8_t crc[2] = { checksum & 0xFF, checksum >> 8 };
        ok = eeprom_write_block(destination + size, crc, NVS_CRC_BYTES) && ok;
    }

    /* One sync per block write: a power loss right after a settings
     * change must not leave a torn block on the flash. The result goes
     * to the core, which retries a failed block and warns after five
     * failed syncs. */
    return eeprom_sync() && ok;
}

bool memcpy_from_eeprom(uint8_t *destination, uint32_t source, uint32_t size, bool with_checksum)
{
    uint8_t *dest = destination; uint32_t sz = size;

    for(; size > 0; size--)
        *(destination++) = eeprom_get_char(source++);

#if NVS_CRC_BYTES == 1
    return !with_checksum || calc_checksum(dest, sz) == eeprom_get_char(source);
#else
    return !with_checksum || calc_checksum(dest, sz) == (eeprom_get_char(source) | (eeprom_get_char(source + 1) << 8));
#endif
}

// end of file
