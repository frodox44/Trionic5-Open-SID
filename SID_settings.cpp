#include "SID_settings.h"
#include <DueFlashStorage.h>

#define FLASH_SETTINGS_ADDR 2048
extern DueFlashStorage flash;
#define Serial SerialUSB

// =====================================================
// CRC32
// =====================================================

uint32_t SID_Settings::calculateCRC(const uint8_t* data, size_t len)
{
    uint32_t crc = 0xFFFFFFFF;

    for (size_t i = 0; i < len; i++)
    {
        crc ^= data[i];

        for (uint8_t j = 0; j < 8; j++)
        {
            if (crc & 1)
                crc = (crc >> 1) ^ 0xEDB88320;
            else
                crc >>= 1;
        }
    }

    return ~crc;
}

// =====================================================
// FLAG OPERATIONS
// =====================================================

bool SID_Settings::isEnabled(uint8_t id) const
{
    return (flags >> id) & 1UL;
}

void SID_Settings::toggle(uint8_t id)
{
    flags ^= (1UL << id);
    Serial.print("[SETTINGS] New flags: ");
    Serial.println(flags, BIN);

    //Serial.print("[SETTINGS] toggle(flags): ");
    //for (int i = 31; i >= 0; i--)
    //    Serial.print((flags >> i) & 1);
    //Serial.println();
}

// =====================================================
// DEFAULTS (ALL OFF)
// =====================================================

void SID_Settings::setDefaults()
{
    flags = 0;
        // domyślnie włącz MY03+ SID
    //flags |= (1UL << 0); turn ON 9-5 SID by default
}

// =====================================================
// LOAD
// =====================================================

void SID_Settings::load()
{
    Storage s;
    uint8_t* dst = (uint8_t*)&s;

    for (uint32_t i = 0; i < sizeof(Storage); i++)
        dst[i] = flash.read(FLASH_SETTINGS_ADDR + i);

    if (s.version != STORAGE_VERSION)
    {
        setDefaults();
        save();
        return;
    }

    uint32_t crcCalc = calculateCRC(
        (uint8_t*)&s,
        sizeof(Storage) - sizeof(uint32_t)
    );

    if (crcCalc != s.crc)
    {
        Serial.println("[SETTINGS] CRC FAIL — reset");
        setDefaults();
        save();
        return;
    }

    flags = s.flags;
    lastSavedFlags = flags;

}

// =====================================================
// SAVE
// =====================================================

void SID_Settings::save()
{
  if (flags == lastSavedFlags) {
      Serial.println("[SETTINGS] No changes — skip save");
      return;
  }
    Serial.print("[SETTINGS] Saving to flash. Flags = 0x");
    Serial.println(flags, BIN);

    Storage s;

    s.version = STORAGE_VERSION;
    s.flags   = flags;

    s.crc = calculateCRC(
        (uint8_t*)&s,
        sizeof(Storage) - sizeof(uint32_t)
    );

    flash.write(
        FLASH_SETTINGS_ADDR,
        (uint8_t*)&s,
        sizeof(Storage)
    );
    lastSavedFlags = flags;
}
