#include <Arduino.h>
#include <Wire.h>
#include <math.h>

#define BMM350_ADDR 0x14

/* I2C read (2 dummy bytes) */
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
    delay(20);
    Serial.println("Magnetic Reset Done");
}

/* ---- Timing control ---- */
unsigned long lastReadTime = 0;
const unsigned long READ_INTERVAL = 10;  // 100 Hz

// Hard iron offsets (uT) — disabled, uncomment x_cal lines to enable
const float HARD_IRON_X = -5.21f;
const float HARD_IRON_Y =  19.97f;
const float HARD_IRON_Z =  37.03f;

// Soft iron scale factors — disabled, uncomment x_si lines to enable
const float SOFT_IRON_X = 0.882f;
const float SOFT_IRON_Y = 1.388f;
const float SOFT_IRON_Z = 0.873f;

// EMA smoothing (alpha=0.1 -> ~90ms at 100 Hz)
const float EMA_ALPHA = 0.1f;
float ema_x = 0.0f, ema_y = 0.0f, ema_z = 0.0f;
bool  ema_seeded = false;

// Declination: 0°13'W  (Lat 22°46'N, Lon 86°11'E, 2026-03-02)
const float DECLINATION_DEG = -0.2167f;

// Disturbance detection: rolling baseline, 2s warmup
const float BASELINE_ALPHA        = 0.005f;
const float DISTURBANCE_THRESHOLD = 3.0f;    // uT
float       baseline_B            = -1.0f;
const int   WARMUP_SAMPLES        = 200;
int         warmup_count          = 0;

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
            writeReg(0x06, 0x01);   // NORMAL mode
            writeReg(0x04, 0x04);   // ODR 100 Hz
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

            // Hard iron (disabled)
            // float x_cal = x_uT - HARD_IRON_X;
            // float y_cal = y_uT - HARD_IRON_Y;
            // float z_cal = z_uT - HARD_IRON_Z;
            float x_cal = x_uT;
            float y_cal = y_uT;
            float z_cal = z_uT;

            // Soft iron (disabled)
            // float x_si = SOFT_IRON_X * x_cal;
            // float y_si = SOFT_IRON_Y * y_cal;
            // float z_si = SOFT_IRON_Z * z_cal;
            float x_si = x_cal;
            float y_si = y_cal;
            float z_si = z_cal;

            // EMA
            if (!ema_seeded) { ema_x = x_si; ema_y = y_si; ema_z = z_si; ema_seeded = true; }
            else
            {
                ema_x = EMA_ALPHA * x_si + (1.0f - EMA_ALPHA) * ema_x;
                ema_y = EMA_ALPHA * y_si + (1.0f - EMA_ALPHA) * ema_y;
                ema_z = EMA_ALPHA * z_si + (1.0f - EMA_ALPHA) * ema_z;
            }

            // Magnitudes
            float B_raw = sqrt(x_uT  * x_uT  + y_uT  * y_uT  + z_uT  * z_uT);
            float B_si  = sqrt(x_si  * x_si  + y_si  * y_si  + z_si  * z_si);
            float B_ema = sqrt(ema_x * ema_x + ema_y * ema_y + ema_z * ema_z);

            // Heading
            float heading_mag  = atan2f(ema_y, ema_x) * 180.0f / M_PI;
            if (heading_mag  < 0.0f) heading_mag  += 360.0f;
            float heading_true = heading_mag + DECLINATION_DEG;
            if (heading_true <   0.0f) heading_true += 360.0f;
            if (heading_true >= 360.0f) heading_true -= 360.0f;

            // Disturbance detection
            if (baseline_B < 0.0f)
            {
                baseline_B = B_ema;
            }
            else if (warmup_count < WARMUP_SAMPLES)
            {
                baseline_B = 0.1f * B_ema + 0.9f * baseline_B;
                warmup_count++;
            }
            else
            {
                baseline_B = BASELINE_ALPHA * B_ema + (1.0f - BASELINE_ALPHA) * baseline_B;
            }

            bool disturbed = (warmup_count >= WARMUP_SAMPLES) &&
                             (fabsf(B_ema - baseline_B) > DISTURBANCE_THRESHOLD);

            // Output
            Serial.print("RAW -> ");
            Serial.print("X: "); Serial.print(x);
            Serial.print("  Y: "); Serial.print(y);
            Serial.print("  Z: "); Serial.println(z);

            Serial.print("uT  -> ");
            Serial.print("X: "); Serial.print(x_uT, 2);
            Serial.print("  Y: "); Serial.print(y_uT, 2);
            Serial.print("  Z: "); Serial.println(z_uT, 2);

            Serial.print("CAL -> ");
            Serial.print("X: "); Serial.print(x_si, 2);
            Serial.print("  Y: "); Serial.print(y_si, 2);
            Serial.print("  Z: "); Serial.println(z_si, 2);

            Serial.print("EMA -> ");
            Serial.print("X: "); Serial.print(ema_x, 2);
            Serial.print("  Y: "); Serial.print(ema_y, 2);
            Serial.print("  Z: "); Serial.println(ema_z, 2);

            Serial.print("  |B| raw: "); Serial.print(B_raw, 2); Serial.print(" uT");
            Serial.print("  |B| si:  "); Serial.print(B_si,  2); Serial.print(" uT");
            Serial.print("  |B| ema: "); Serial.print(B_ema, 2); Serial.println(" uT");

            Serial.print("  Heading mag:  "); Serial.print(heading_mag,  1); Serial.print(" deg");
            Serial.print("  Heading true: "); Serial.print(heading_true, 1); Serial.println(" deg");

            Serial.print("  Disturbance: ");
            if (warmup_count < WARMUP_SAMPLES)
                Serial.println("(warming up...)");
            else if (disturbed)
                Serial.println("YES  <-- magnetic anomaly detected");
            else
                Serial.println("no");

            Serial.println();
        }
        else
        {
            Serial.println("Mag read failed");
        }
    }
}