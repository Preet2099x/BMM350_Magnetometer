#include <Arduino.h>
#include <Wire.h>
#include <math.h>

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

/* ---- Magnetic Reset ---- */
void magneticReset()
{
    Serial.println("Performing Magnetic Reset...");
    writeReg(0x06, 0x07);   // PMU_CMD_BR
    delay(20);              // ~14ms required
    Serial.println("Magnetic Reset Done");
}

/* ---- Timing control ---- */
unsigned long lastReadTime = 0;
const unsigned long READ_INTERVAL = 500;

/* ---- Init state machine ---- */
enum InitState {
    INIT_WIRE_BEGIN,
    INIT_WAIT_WIRE,
    INIT_SOFT_RESET,
    INIT_WAIT_RESET,
    INIT_SET_NORMAL,
    INIT_WAIT_NORMAL,
    INIT_VERIFY_STATUS,
    INIT_DONE
};

InitState initState = INIT_WIRE_BEGIN;
unsigned long initTimer = 0;

void setup()
{
    Serial.begin(115200);
}

void loop()
{
    unsigned long currentMillis = millis();

    /* ---- Non-blocking init sequence ---- */
    if (initState != INIT_DONE)
    {
        switch (initState)
        {
        case INIT_WIRE_BEGIN:
            Wire.begin();
            initTimer = currentMillis;
            initState = INIT_WAIT_WIRE;
            break;

        case INIT_WAIT_WIRE:
            if (currentMillis - initTimer >= 100)
            {
                Serial.println("BMM350 Init...");
                initState = INIT_SOFT_RESET;
            }
            break;

        case INIT_SOFT_RESET:
            writeReg(0x7E, 0xB6);
            initTimer = currentMillis;
            initState = INIT_WAIT_RESET;
            break;

        case INIT_WAIT_RESET:
            if (currentMillis - initTimer >= 50)
            {
                initState = INIT_SET_NORMAL;
            }
            break;

        case INIT_SET_NORMAL:
            writeReg(0x06, 0x01);
            initTimer = currentMillis;
            initState = INIT_WAIT_NORMAL;
            break;

        case INIT_WAIT_NORMAL:
            if (currentMillis - initTimer >= 10)
            {
                initState = INIT_VERIFY_STATUS;
            }
            break;

        case INIT_VERIFY_STATUS:
        {
            uint8_t status;
            if (readReg(0x07, &status, 1))
            {
                Serial.print("PMU_STATUS_0: 0x");
                Serial.println(status, HEX);
            }

            Serial.println("Mode: NORMAL (continuous)");

            // ---- Magnetic Reset Added Here ----
            magneticReset();

            lastReadTime = currentMillis;
            initState = INIT_DONE;
            break;
        }

        case INIT_DONE:
            break;
        }

        return;
    }

    /* ---- Periodic sensor read ---- */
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

            const float SENSITIVITY = 300.0f;

            float x_uT = x / SENSITIVITY;
            float y_uT = y / SENSITIVITY;
            float z_uT = z / SENSITIVITY;

            float B_total = sqrt(x_uT * x_uT + y_uT * y_uT + z_uT * z_uT);

            Serial.print("RAW -> ");
            Serial.print("X: "); Serial.print(x);
            Serial.print("  Y: "); Serial.print(y);
            Serial.print("  Z: "); Serial.println(z);

            Serial.print("uT  -> ");
            Serial.print("X: "); Serial.print(x_uT, 2);
            Serial.print("  Y: "); Serial.print(y_uT, 2);
            Serial.print("  Z: "); Serial.println(z_uT, 2);

            Serial.print("  |B|: ");
            Serial.print(B_total, 2);
            Serial.println(" uT");

            Serial.println();
        }
        else
        {
            Serial.println("Mag read failed");
        }
    }
}