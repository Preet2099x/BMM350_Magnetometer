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

/* ---- Enhanced Magnetic Reset ---- */
void magneticReset()
{
    Serial.println("Performing Enhanced Magnetic Reset...");
    Serial.println("This will perform multiple FGR cycles to remove residual magnetization");
    
    // Perform 5 magnetic reset cycles
    for (int i = 0; i < 5; i++)
    {
        Serial.print("  FGR Cycle ");
        Serial.print(i + 1);
        Serial.println("/5");
        
        writeReg(0x06, 0x07);  // Trigger FGR
        delay(50);             // Wait for FGR to complete
        
        writeReg(0x06, 0x01);  // Return to normal mode
        delay(50);
    }
    
    Serial.println("Enhanced Magnetic Reset Complete!");
    Serial.println("Note: If readings are still incorrect, you need to RECALIBRATE.");
    Serial.println("Type 'R' in Serial Monitor to trigger recalibration mode.");
}

/* ---- Recalibration mode ---- */
void enterCalibrationMode()
{
    Serial.println("\n========================================");
    Serial.println("ENTERING CALIBRATION MODE");
    Serial.println("========================================");
    Serial.println("The device will now reset to perform calibration.");
    Serial.println("After reset, upload the calibration.cpp program,");
    Serial.println("then follow the calibration instructions.");
    Serial.println("========================================\n");
    delay(2000);
    
    // Perform thorough magnetic reset before calibration
    Serial.println("Performing thorough demagnetization...");
    for (int i = 0; i < 10; i++)
    {
        writeReg(0x06, 0x07);
        delay(100);
        writeReg(0x06, 0x01);
        delay(100);
        Serial.print(".");
    }
    Serial.println("\nDemagnetization complete!");
    Serial.println("\nNow UPLOAD calibration.cpp and follow instructions.");
    
    while(1) { delay(1000); }  // Halt execution
}

/* ---- Timing control ---- */
unsigned long lastReadTime = 0;
const unsigned long READ_INTERVAL = 10;  // 100 Hz

// Magnetometer calibration (from calibration.cpp)
const float HARD_IRON_X = 208.07f;
const float HARD_IRON_Y = 371.72f;
const float HARD_IRON_Z = 33.33f;

const float SOFT_IRON_X = 0.827f;
const float SOFT_IRON_Y = 1.044f;
const float SOFT_IRON_Z = 1.201f;

// EMA smoothing
const float EMA_ALPHA = 0.1f;
float ema_x = 0.0f, ema_y = 0.0f, ema_z = 0.0f;
bool  ema_seeded = false;

// Declination
const float DECLINATION_DEG = -0.2167f;
const float HEADING_OFFSET = -315.9f;  // Calibrated so North = 0°

// Disturbance detection
const float BASELINE_ALPHA        = 0.005f;
const float DISTURBANCE_THRESHOLD = 3.0f;    // uT
float       baseline_B            = -1.0f;
const int   WARMUP_SAMPLES        = 200;
int         warmup_count          = 0;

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
    INIT_COUNTDOWN,
    INIT_DONE
};

InitState initState = INIT_WIRE_BEGIN;
unsigned long initTimer = 0;
int countdownSeconds = 5;

void setup()
{
    Serial.begin(115200);
    delay(1000);  // Wait for Serial connection
    Serial.println("\n\n========================================");
    Serial.println("BMM350 Magnetometer Initialization");
    Serial.println("========================================");
    Serial.println("\nCommands:");
    Serial.println("  R - Recalibrate (if readings are wrong)");
    Serial.println("  M - Magnetic reset (demagnetize sensor)");
    Serial.println("  H - Help");
    Serial.println("========================================\n");
}

void loop()
{
    // Check for serial commands
    if (Serial.available() > 0)
    {
        char cmd = Serial.read();
        
        if (cmd == 'R' || cmd == 'r')
        {
            Serial.println("\nRecalibration command received!");
            enterCalibrationMode();
        }
        else if (cmd == 'M' || cmd == 'm')
        {
            Serial.println("\nManual magnetic reset triggered!");
            magneticReset();
        }
        else if (cmd == 'H' || cmd == 'h')
        {
            Serial.println("\n========================================");
            Serial.println("AVAILABLE COMMANDS:");
            Serial.println("========================================");
            Serial.println("R - Enter recalibration mode");
            Serial.println("M - Perform magnetic reset (demagnetize)");
            Serial.println("H - Show this help");
            Serial.println("========================================\n");
        }
    }
    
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
            Serial.println("\n========================================");
            Serial.println("Performing Magnetic Reset...");
            Serial.println("========================================");
            magneticReset();
            Serial.println("Magnetic Reset Complete!");
            Serial.println("\nStarting in:");
            countdownSeconds = 5;
            initTimer = currentMillis;
            initState = INIT_COUNTDOWN;
            break;

        case INIT_COUNTDOWN:
            if (currentMillis - initTimer >= 1000)
            {
                Serial.print(countdownSeconds);
                Serial.println("...");
                countdownSeconds--;
                initTimer = currentMillis;
                
                if (countdownSeconds < 0)
                {
                    Serial.println("\n*** READY ***\n");
                    lastReadTime = currentMillis;
                    initState = INIT_DONE;
                }
            }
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

            float heading_mag = atan2f(ema_y, ema_x) * 180.0f / M_PI;
            if (heading_mag < 0.0f) heading_mag += 360.0f;

            float heading_true = heading_mag + DECLINATION_DEG + HEADING_OFFSET;
            if (heading_true < 0.0f) heading_true += 360.0f;
            if (heading_true >= 360.0f) heading_true -= 360.0f;

            float degrees_from_north = heading_true;

            if (baseline_B < 0.0f)
                baseline_B = B_ema;
            else if (warmup_count < WARMUP_SAMPLES)
            {
                baseline_B = 0.1f * B_ema + 0.9f * baseline_B;
                warmup_count++;
            }
            else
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

            Serial.print("RAW (counts) -> X: "); Serial.print(x);
            Serial.print("  Y: "); Serial.print(y);
            Serial.print("  Z: "); Serial.println(z);

            Serial.print("Field (uT) -> X: "); Serial.print(x_uT,2); Serial.print(" uT");
            Serial.print("  Y: "); Serial.print(y_uT,2); Serial.print(" uT");
            Serial.print("  Z: "); Serial.print(z_uT,2); Serial.println(" uT");

            Serial.print("Filtered (uT) -> X: "); Serial.print(ema_x,2); Serial.print(" uT");
            Serial.print("  Y: "); Serial.print(ema_y,2); Serial.print(" uT");
            Serial.print("  Z: "); Serial.print(ema_z,2); Serial.println(" uT");

            Serial.print("|B| Raw: "); Serial.print(B_raw,2); Serial.print(" uT");
            Serial.print("  |B| Corrected: "); Serial.print(B_si,2); Serial.print(" uT");
            Serial.print("  |B| Filtered: "); Serial.print(B_ema,2); Serial.println(" uT");

            Serial.print("Heading (Magnetic): "); Serial.print(heading_mag,1); Serial.println(" deg");
            Serial.print("Heading (True): "); Serial.print(heading_true,1); Serial.println(" deg");
            Serial.print("Degrees from North: "); Serial.print(degrees_from_north,1); Serial.println(" deg");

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