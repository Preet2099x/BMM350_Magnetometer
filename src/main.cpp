#include <Arduino.h>
#include <Wire.h>
#include <math.h>

#define BMM350_ADDR 0x14

/* ---------------- I2C ---------------- */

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

bool writeReg(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(BMM350_ADDR);
    Wire.write(reg);
    Wire.write(value);
    return (Wire.endTransmission() == 0);
}

/* ---------------- Magnetic Reset ---------------- */

void magneticReset()
{
    Serial.println("Performing Magnetic Reset...");
    writeReg(0x06, 0x07);
    delay(20);
    Serial.println("Magnetic Reset Done");
}

/* ---------------- ODR LIST ---------------- */

struct ODR_Config {
    uint8_t regValue;
    uint16_t hz;
};

ODR_Config odrList[] = {
    {0x07, 10},
    {0x06, 25},
    {0x05, 50},
    {0x04, 100},
    {0x03, 200}
};

const int NUM_ODR = sizeof(odrList) / sizeof(odrList[0]);
int currentODRIndex = 0;

/* ---------------- TEST CONTROL ---------------- */

const unsigned long TEST_DURATION = 30000;
unsigned long testStartTime = 0;
bool testRunning = false;
bool settling = false;
unsigned long settleStart = 0;

/* ---------------- STATS ---------------- */

float sumHeading = 0;
float minHeading = 9999;
float maxHeading = -9999;
uint32_t sampleCount = 0;

float lastHeading = 0;
bool firstValidSample = true;

int discardCount = 20;          // discard first N samples
const float MAX_JUMP = 5.0;     // reject >5 degree sudden jumps

void resetStats()
{
    sumHeading = 0;
    minHeading = 9999;
    maxHeading = -9999;
    sampleCount = 0;
    discardCount = 20;
    firstValidSample = true;
}

/* ---------------- INIT ---------------- */

enum InitState {
    INIT_WIRE,
    INIT_RESET,
    INIT_WAIT,
    INIT_NORMAL,
    INIT_DONE
};

InitState initState = INIT_WIRE;
unsigned long initTimer = 0;

void setup()
{
    Serial.begin(115200);
}

void loop()
{
    unsigned long now = millis();

    /* -------- INIT -------- */
    if (initState != INIT_DONE)
    {
        switch (initState)
        {
        case INIT_WIRE:
            Wire.begin();
            initTimer = now;
            initState = INIT_RESET;
            break;

        case INIT_RESET:
            writeReg(0x7E, 0xB6);
            initTimer = now;
            initState = INIT_WAIT;
            break;

        case INIT_WAIT:
            if (now - initTimer > 50)
                initState = INIT_NORMAL;
            break;

        case INIT_NORMAL:
            writeReg(0x06, 0x01);
            initState = INIT_DONE;
            Serial.println("BMM350 Ready");
            Serial.println("ODR | Mean | Min | Max | ±Var | P2P");
            break;

        case INIT_DONE:
            break;
        }
        return;
    }

    /* -------- START NEW ODR -------- */
    if (!testRunning && !settling)
    {
        if (currentODRIndex >= NUM_ODR)
        {
            Serial.println("All ODR tests completed.");
            while (1);
        }

        writeReg(0x04, odrList[currentODRIndex].regValue);
        delay(10);

        magneticReset();

        settling = true;
        settleStart = now;

        Serial.print("Testing ");
        Serial.print(odrList[currentODRIndex].hz);
        Serial.println(" Hz...");
        return;
    }

    /* -------- SETTLE PERIOD (500ms) -------- */
    if (settling)
    {
        if (now - settleStart >= 500)
        {
            settling = false;
            testRunning = true;
            testStartTime = now;
            resetStats();
        }
        return;
    }

    /* -------- SENSOR READ -------- */
    if (testRunning)
    {
        uint8_t raw[9];

        if (readReg(0x31, raw, 9))
        {
            int32_t x = (raw[2] << 16) | (raw[1] << 8) | raw[0];
            int32_t y = (raw[5] << 16) | (raw[4] << 8) | raw[3];

            if (x & 0x800000) x |= 0xFF000000;
            if (y & 0x800000) y |= 0xFF000000;

            const float SENS = 300.0f;
            float x_uT = x / SENS;
            float y_uT = y / SENS;

            float heading = atan2(y_uT, x_uT) * 180.0 / PI;
            if (heading < 0) heading += 360.0;

            /* ---- Discard warmup samples ---- */
            if (discardCount > 0)
            {
                discardCount--;
                return;
            }

            /* ---- Outlier rejection ---- */
            if (!firstValidSample)
            {
                float delta = fabs(heading - lastHeading);
                if (delta > MAX_JUMP)
                    return;
            }

            firstValidSample = false;
            lastHeading = heading;

            sumHeading += heading;
            sampleCount++;

            if (heading < minHeading) minHeading = heading;
            if (heading > maxHeading) maxHeading = heading;
        }

        /* -------- END TEST -------- */
        if (now - testStartTime >= TEST_DURATION)
        {
            float mean = sumHeading / sampleCount;
            float p2p = maxHeading - minHeading;
            float variation = p2p / 2.0;

            Serial.print(odrList[currentODRIndex].hz); Serial.print(" | ");
            Serial.print(mean, 3); Serial.print(" | ");
            Serial.print(minHeading, 3); Serial.print(" | ");
            Serial.print(maxHeading, 3); Serial.print(" | ");
            Serial.print("±"); Serial.print(variation, 3); Serial.print(" | ");
            Serial.println(p2p, 3);

            testRunning = false;
            currentODRIndex++;
            delay(2000);
        }
    }
}