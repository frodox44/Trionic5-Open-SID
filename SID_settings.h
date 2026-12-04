#ifndef SID_SETTINGS_H
#define SID_SETTINGS_H

#include <Arduino.h>

class SID_Settings
{
public:

    void load();
    void save();
    void setDefaults();

    bool isEnabled(uint8_t id) const;
    void toggle(uint8_t id);

private:

    uint32_t flags = 0;
    uint32_t lastSavedFlags = 0;

    static constexpr uint8_t STORAGE_VERSION = 1;

    struct Storage
    {
        uint8_t  version;
        uint32_t flags;
        uint32_t crc;
    };

    uint32_t calculateCRC(const uint8_t* data, size_t len);
};

#endif
