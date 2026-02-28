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
    static unsigned long lastReadTime = 0;
    const unsigned long READ_INTERVAL = 500;

    unsigned long currentMillis = millis();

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

            // ---- Conversion to microtesla ----
            const float SENSITIVITY = 300.0f;   // LSB per µT (typical)

            float x_uT = x / SENSITIVITY;
            float y_uT = y / SENSITIVITY;
            float z_uT = z / SENSITIVITY;

            // ---- Total magnetic field magnitude ----
            float B_total = sqrt(x_uT * x_uT +
                                y_uT * y_uT +
                                z_uT * z_uT);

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