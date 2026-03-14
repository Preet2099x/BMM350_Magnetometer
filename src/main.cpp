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

    Wire.read();
    Wire.read();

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
    writeReg(0x06, 0x07);
    delay(20);
    Serial.println("Magnetic Reset Done");
}

/* ---- Timing control ---- */
unsigned long lastReadTime = 0;
const unsigned long READ_INTERVAL = 10;  // 100 Hz

// Magnetometer calibration (from calibration.cpp)
const float HARD_IRON_X = -16.02f;
const float HARD_IRON_Y = 8.85f;
const float HARD_IRON_Z = 33.41f;

const float SOFT_IRON_X = 0.809f;
const float SOFT_IRON_Y = 1.079f;
const float SOFT_IRON_Z = 1.195f;

// EMA smoothing
const float EMA_ALPHA = 0.1f;
float ema_x = 0.0f, ema_y = 0.0f, ema_z = 0.0f;
bool  ema_seeded = false;

float wrap360(float angle)
{
    while (angle < 0.0f) angle += 360.0f;
    while (angle >= 360.0f) angle -= 360.0f;
    return angle;
}

float shortestAngleDelta(float from_deg, float to_deg)
{
    float delta = wrap360(to_deg) - wrap360(from_deg);
    if (delta > 180.0f) delta -= 360.0f;
    if (delta < -180.0f) delta += 360.0f;
    return delta;
}

float stepTowardAngle(float current_deg, float target_deg, float max_step_deg)
{
    float delta = shortestAngleDelta(current_deg, target_deg);
    if (delta > max_step_deg) delta = max_step_deg;
    if (delta < -max_step_deg) delta = -max_step_deg;
    return wrap360(current_deg + delta);
}

const char* getCardinalDirection(float degrees_from_north)
{
    static const char* dirs[8] = {
        "North", "North-East", "East", "South-East",
        "South", "South-West", "West", "North-West"
    };

    int idx = (int)((degrees_from_north + 22.5f) / 45.0f) % 8;
    return dirs[idx];
}

// Declination
const float DECLINATION_DEG = -0.2167f;
const float HEADING_OFFSET = -157.9f;  // Calibrated so North = 0°

// Disturbance detection
const float BASELINE_ALPHA        = 0.005f;
const float DISTURBANCE_THRESHOLD = 3.0f;    // uT
float       baseline_B            = -1.0f;
const int   WARMUP_SAMPLES        = 200;
int         warmup_count          = 0;

// Strong-field runtime control
const float INSANE_B_THRESHOLD       = 65.0f;   // Enter overload mode
const float INSANE_B_RECOVER         = 58.0f;   // Exit overload mode (hysteresis)
const float SEVERE_B_THRESHOLD       = 350.0f;  // Enter severe saturation hold
const float SEVERE_B_RECOVER         = 250.0f;  // Exit severe saturation hold
const float OVERFLOW_KEEP_RATIO      = 0.20f;   // Keep only 20% of overflow above threshold
const float DISPLAY_OVERFLOW_KEEP_RATIO = 0.08f; // Stronger compression for displayed |B|
const float DISPLAY_B_MAX            = 80.0f;   // Hard cap for display only
const float B_DISPLAY_ALPHA          = 0.12f;   // Display smoothing
const float DISPLAY_VEC_ALPHA        = 0.12f;   // Smoothed displayed vector
const float MAX_HEADING_STEP_NORMAL  = 2.5f;    // deg/sample at 100 Hz
const float MAX_HEADING_STEP_OVERLOAD = 0.35f;  // deg/sample at 100 Hz
const int   SEVERE_RESET_SAMPLES     = 20;      // 200 ms at 100 Hz
const unsigned long MAG_RESET_COOLDOWN_MS = 2500;
const bool PRINT_RAW_DIAGNOSTICS     = false;
bool        field_overload_mode      = false;
bool        severe_overrange_mode    = false;
bool        heading_seeded           = false;
float       heading_controlled_deg   = 0.0f;
bool        b_display_seeded         = false;
float       b_display_uT             = 0.0f;
bool        display_vec_seeded       = false;
float       display_x_uT             = 0.0f;
float       display_y_uT             = 0.0f;
float       display_z_uT             = 0.0f;
int         severe_sample_count      = 0;
unsigned long lastMagResetTime       = 0;

// Sustained disturbance detection (10 seconds at 100 Hz = 1000 samples)
const int   SUSTAINED_THRESHOLD   = 1000;
int         disturbance_counter   = 0;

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
                initState = INIT_SET_NORMAL;
            break;

        case INIT_SET_NORMAL:
            writeReg(0x06, 0x01);
            writeReg(0x04, 0x04);
            initTimer = currentMillis;
            initState = INIT_WAIT_NORMAL;
            break;

        case INIT_WAIT_NORMAL:
            if (currentMillis - initTimer >= 10)
                initState = INIT_VERIFY_STATUS;
            break;

        case INIT_VERIFY_STATUS:
            magneticReset();
            lastReadTime = currentMillis;
            initState = INIT_DONE;
            break;

        default:
            break;
        }
        return;
    }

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

            // Apply calibration corrections
            float x_si = (x_uT - HARD_IRON_X) * SOFT_IRON_X;
            float y_si = (y_uT - HARD_IRON_Y) * SOFT_IRON_Y;
            float z_si = (z_uT - HARD_IRON_Z) * SOFT_IRON_Z;

            if (!ema_seeded)
            {
                ema_x = x_si;
                ema_y = y_si;
                ema_z = z_si;
                ema_seeded = true;
            }
            else
            {
                ema_x = EMA_ALPHA * x_si + (1.0f - EMA_ALPHA) * ema_x;
                ema_y = EMA_ALPHA * y_si + (1.0f - EMA_ALPHA) * ema_y;
                ema_z = EMA_ALPHA * z_si + (1.0f - EMA_ALPHA) * ema_z;
            }

            float B_raw = sqrt(x_uT*x_uT + y_uT*y_uT + z_uT*z_uT);
            float B_si  = sqrt(x_si*x_si + y_si*y_si + z_si*z_si);
            float B_ema = sqrt(ema_x*ema_x + ema_y*ema_y + ema_z*ema_z);

            float B_display_target = B_ema;
            float x_display_target = ema_x;
            float y_display_target = ema_y;
            float z_display_target = ema_z;

            // Compass convention: 0°=North, 90°=East, 180°=South, 270°=West
            float heading_mag = atan2f(ema_x, ema_y) * 180.0f / M_PI;
            if (heading_mag < 0.0f) heading_mag += 360.0f;

            float heading_true_raw = wrap360(heading_mag + DECLINATION_DEG + HEADING_OFFSET);

            if (B_ema > INSANE_B_THRESHOLD)
                field_overload_mode = true;
            else if (field_overload_mode && B_ema < INSANE_B_RECOVER)
                field_overload_mode = false;

            if (B_ema > SEVERE_B_THRESHOLD)
                severe_overrange_mode = true;
            else if (severe_overrange_mode && B_ema < SEVERE_B_RECOVER)
                severe_overrange_mode = false;

            float heading_target = heading_true_raw;

            if (field_overload_mode)
            {
                float overflow = B_ema - INSANE_B_THRESHOLD;
                float controlled_B = INSANE_B_THRESHOLD + overflow * OVERFLOW_KEEP_RATIO;
                float scale = (B_ema > 0.001f) ? (controlled_B / B_ema) : 1.0f;

                float display_B = INSANE_B_THRESHOLD + overflow * DISPLAY_OVERFLOW_KEEP_RATIO;
                if (display_B > DISPLAY_B_MAX)
                    display_B = DISPLAY_B_MAX;
                B_display_target = display_B;

                float display_scale = (B_ema > 0.001f) ? (display_B / B_ema) : 1.0f;
                x_display_target = ema_x * display_scale;
                y_display_target = ema_y * display_scale;
                z_display_target = ema_z * display_scale;

                float x_ctrl = ema_x * scale;
                float y_ctrl = ema_y * scale;

                float heading_mag_ctrl = atan2f(x_ctrl, y_ctrl) * 180.0f / M_PI;
                if (heading_mag_ctrl < 0.0f) heading_mag_ctrl += 360.0f;

                heading_target = wrap360(heading_mag_ctrl + DECLINATION_DEG + HEADING_OFFSET);
            }

            if (severe_overrange_mode)
            {
                if (severe_sample_count < SEVERE_RESET_SAMPLES)
                    severe_sample_count++;

                if (severe_sample_count >= SEVERE_RESET_SAMPLES &&
                    (currentMillis - lastMagResetTime >= MAG_RESET_COOLDOWN_MS))
                {
                    magneticReset();
                    lastMagResetTime = currentMillis;
                    severe_sample_count = 0;
                }

                if (display_vec_seeded)
                {
                    x_display_target = display_x_uT;
                    y_display_target = display_y_uT;
                    z_display_target = display_z_uT;
                }

                if (b_display_seeded)
                    B_display_target = b_display_uT;

                heading_target = heading_controlled_deg;
            }
            else
            {
                severe_sample_count = 0;
            }

            if (!display_vec_seeded)
            {
                display_x_uT = x_display_target;
                display_y_uT = y_display_target;
                display_z_uT = z_display_target;
                display_vec_seeded = true;
            }
            else
            {
                display_x_uT = DISPLAY_VEC_ALPHA * x_display_target + (1.0f - DISPLAY_VEC_ALPHA) * display_x_uT;
                display_y_uT = DISPLAY_VEC_ALPHA * y_display_target + (1.0f - DISPLAY_VEC_ALPHA) * display_y_uT;
                display_z_uT = DISPLAY_VEC_ALPHA * z_display_target + (1.0f - DISPLAY_VEC_ALPHA) * display_z_uT;
            }

            if (!b_display_seeded)
            {
                b_display_uT = B_display_target;
                b_display_seeded = true;
            }
            else
            {
                b_display_uT = B_DISPLAY_ALPHA * B_display_target + (1.0f - B_DISPLAY_ALPHA) * b_display_uT;
            }

            if (!heading_seeded)
            {
                heading_controlled_deg = heading_target;
                heading_seeded = true;
            }
            else
            {
                float max_step = field_overload_mode ? MAX_HEADING_STEP_OVERLOAD : MAX_HEADING_STEP_NORMAL;
                heading_controlled_deg = stepTowardAngle(heading_controlled_deg, heading_target, max_step);
            }

            float heading_true = heading_controlled_deg;

            float degrees_from_north = heading_true;

            if (baseline_B < 0.0f)
                baseline_B = B_ema;
            else if (warmup_count < WARMUP_SAMPLES)
            {
                baseline_B = 0.1f * B_ema + 0.9f * baseline_B;
                warmup_count++;
            }
            else if (!field_overload_mode)
                baseline_B = BASELINE_ALPHA * B_ema + (1.0f - BASELINE_ALPHA) * baseline_B;

            bool disturbed = (warmup_count >= WARMUP_SAMPLES) &&
                             (fabsf(B_ema - baseline_B) > DISTURBANCE_THRESHOLD);

            // Track sustained disturbances
            if (disturbed)
                disturbance_counter++;
            else
                disturbance_counter = 0;

            bool sustained_anomaly = (disturbance_counter >= SUSTAINED_THRESHOLD);

            Serial.println("------------------------------------------------");

            if (PRINT_RAW_DIAGNOSTICS)
            {
                Serial.print("RAW (counts) -> X: "); Serial.print(x);
                Serial.print("  Y: "); Serial.print(y);
                Serial.print("  Z: "); Serial.println(z);

                Serial.print("Field RAW (uT) -> X: "); Serial.print(x_uT,2); Serial.print(" uT");
                Serial.print("  Y: "); Serial.print(y_uT,2); Serial.print(" uT");
                Serial.print("  Z: "); Serial.print(z_uT,2); Serial.println(" uT");

                Serial.print("Filtered RAW (uT) -> X: "); Serial.print(ema_x,2); Serial.print(" uT");
                Serial.print("  Y: "); Serial.print(ema_y,2); Serial.print(" uT");
                Serial.print("  Z: "); Serial.print(ema_z,2); Serial.println(" uT");

                Serial.print("|B| Raw: "); Serial.print(B_raw,2); Serial.print(" uT");
                Serial.print("  |B| Corrected: "); Serial.print(B_si,2); Serial.print(" uT");
                Serial.print("  |B| Filtered RAW: "); Serial.print(B_ema,2); Serial.print(" uT");
            }

            Serial.print("Field Display (uT) -> X: "); Serial.print(display_x_uT,2); Serial.print(" uT");
            Serial.print("  Y: "); Serial.print(display_y_uT,2); Serial.print(" uT");
            Serial.print("  Z: "); Serial.print(display_z_uT,2); Serial.println(" uT");

            Serial.print("|B| Display: "); Serial.print(b_display_uT,2); Serial.println(" uT");

            Serial.print("Heading (Magnetic): "); Serial.print(heading_mag,1); Serial.println(" deg");
            Serial.print("Heading (True/Controlled): "); Serial.print(heading_true,1); Serial.println(" deg");
            Serial.print("Degrees from North: "); Serial.print(degrees_from_north,1); Serial.println(" deg");
            Serial.print("Direction: "); Serial.println(getCardinalDirection(degrees_from_north));
            Serial.print("Field Mode: ");
            if (severe_overrange_mode)
                Serial.println("SEVERE SATURATION HOLD");
            else if (field_overload_mode)
                Serial.println("OVERLOAD CONTROL");
            else
                Serial.println("NORMAL");

            Serial.print("Disturbance: ");
            if (warmup_count < WARMUP_SAMPLES)
                Serial.println("Warming up...");
            else if (sustained_anomaly)
                Serial.println("YES (Magnetic anomaly)");
            else
                Serial.println("No");

            Serial.println();
        }
        else
        {
            Serial.println("Mag read failed");
        }
    }
}