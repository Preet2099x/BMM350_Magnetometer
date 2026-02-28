#include <Arduino.h>
#include <Wire.h>

#define BMM350_ADDR 0x14

/* I2C read with 2 dummy bytes */
bool readReg(uint8_t reg, uint8_t *data, uint8_t len)
{
    Wire.beginTransmission(BMM350_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0)
        return false;

    uint8_t total = len + 2;

    if (Wire.requestFrom(BMM350_ADDR, total) != total)
        return false;

    Wire.read(); // dummy
    Wire.read(); // dummy

    for (uint8_t i = 0; i < len; i++)
        data[i] = Wire.read();

    return true;
}

/* I2C write */
bool writeReg(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(BMM350_ADDR);
    Wire.write(reg);
    Wire.write(value);
    return (Wire.endTransmission() == 0);
}

/* ---- Timing control ---- */
unsigned long setupStartTime = 0;
unsigned long lastReadTime = 0;

const unsigned long SETUP_WAIT_TIME = 3000;
const unsigned long READ_INTERVAL = 500;

bool setupPhaseDone = false;

void setup()
{
    Serial.begin(115200);
    Wire.begin();

    setupStartTime = millis();
}

void loop()
{
    unsigned long currentMillis = millis();

    /* ----- Delayed setup phase (replaces delay(3000)) ----- */
    if (!setupPhaseDone)
    {
        if (currentMillis - setupStartTime >= SETUP_WAIT_TIME)
        {
            Serial.println("---- BMM350 LOW LEVEL TEST ----");

            uint8_t chip;
            if (readReg(0x00, &chip, 1))
            {
                Serial.print("CHIP_ID: 0x");
                Serial.println(chip, HEX);
            }
            else
            {
                Serial.println("CHIP_ID read failed");
                while (1);
            }

            Serial.println("Sending soft reset...");
            writeReg(0x7E, 0xB6);

            // wait 50ms using millis (non-blocking style)
            unsigned long resetStart = millis();
            while (millis() - resetStart < 50) {}

            uint8_t status;
            if (readReg(0x07, &status, 1))
            {
                Serial.print("PMU_STATUS_0: 0x");
                Serial.println(status, HEX);
            }

            Serial.println("Setting normal mode...");
            writeReg(0x06, 0x01);

            unsigned long nmStart = millis();
            while (millis() - nmStart < 50) {}

            if (readReg(0x07, &status, 1))
            {
                Serial.print("PMU_STATUS_0 after NM: 0x");
                Serial.println(status, HEX);
            }

            Serial.println("Test ready.");

            setupPhaseDone = true;
            lastReadTime = millis();
        }

        return; // do not proceed until setup phase is complete
    }

    /* ----- Periodic magnetic read (replaces delay(500)) ----- */
    if (currentMillis - lastReadTime >= READ_INTERVAL)
    {
        lastReadTime = currentMillis;

        uint8_t raw[9];

        if (readReg(0x31, raw, 9))
        {
            int32_t x = (int32_t)((raw[2] << 16) | (raw[1] << 8) | raw[0]);
            int32_t y = (int32_t)((raw[5] << 16) | (raw[4] << 8) | raw[3]);
            int32_t z = (int32_t)((raw[8] << 16) | (raw[7] << 8) | raw[6]);

            if (x & 0x800000) x |= 0xFF000000;
            if (y & 0x800000) y |= 0xFF000000;
            if (z & 0x800000) z |= 0xFF000000;

            Serial.print("X: "); Serial.print(x);
            Serial.print("  Y: "); Serial.print(y);
            Serial.print("  Z: "); Serial.println(z);
        }
        else
        {
            Serial.println("Mag read failed");
        }
    }
}