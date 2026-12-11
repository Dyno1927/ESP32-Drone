// ESP32-Drone - phase A bench-test firmware.
//
// Goal of this phase: prove the wiring safely over USB serial. Spin each
// brushed motor one at a time through its IRLZ44N MOSFET and read the
// MPU6050. No Wi-Fi, no LiteWing app and no stabilisation yet - those come
// after the bench test passes, so a wiring bug can't become a flying bug.
//
// Safety model (do not weaken casually):
//  - Motors are OFF at boot, after every reset and whenever disarmed.
//  - Nothing spins until you type `arm`, then a throttle command.
//  - Throttle is hard-capped at kMaxBenchThrottlePercent (60%).
//  - `test <n>` spins exactly one motor, at 25% for 3 seconds, then stops.
//  - Outputs ramp up instead of slamming on, and the drone auto-disarms
//    if motors are commanded but no serial command arrives for 10 s.
//  - `disarm` / `stop` / `estop` cut the motors immediately.

#include <Arduino.h>
#include <Wire.h>

#include <math.h>
#include <stdlib.h>

// ---------------------------------------------------------------------------
// Pins (see PinMapping.md). Change these two lines if your I2C wires land
// somewhere else - everything else follows from here.
// ---------------------------------------------------------------------------
constexpr uint8_t kMotorPins[4] = {12, 13, 14, 15}; // M1 FR, M2 BR, M3 BL, M4 FL
constexpr uint8_t kMotorCount = 4;
constexpr uint8_t kBuiltInLedPin = 2; // solid ON = armed, OFF = disarmed
constexpr int kI2cSdaPin = 21;
constexpr int kI2cSclPin = 22;
constexpr uint8_t kMpu6050Address = 0x68; // AD0 tied low

constexpr uint32_t kBaudRate = 115200;

// 20 kHz PWM: above audible whine for these little coreless motors, and the
// IRLZ44N switches it easily. 10-bit duty gives a smooth low end.
constexpr uint32_t kMotorPwmFrequencyHz = 20000;
constexpr uint8_t kMotorPwmResolutionBits = 10;
constexpr uint32_t kMotorPwmMaxDuty = (1u << kMotorPwmResolutionBits) - 1;

constexpr int kMaxBenchThrottlePercent = 60; // hard cap for bench testing
constexpr float kTestThrottlePercent = 25.0f;
constexpr uint32_t kTestDurationMs = 3000;
constexpr float kRampRatePercentPerSecond = 100.0f; // 0 -> 60% in 0.6 s
constexpr uint32_t kAutoDisarmTimeoutMs = 10000;

struct ImuSample
{
    float accelG[3] = {0.0f, 0.0f, 0.0f};
    float gyroDps[3] = {0.0f, 0.0f, 0.0f};
    float temperatureC = 0.0f;
};

struct MotorTestState
{
    bool active = false;
    int motorIndex = -1;
    uint32_t startedMs = 0;
};

bool armedState = false;
bool imuReady = false;
bool imuStreamEnabled = false;
float motorTargetPercent[kMotorCount] = {0.0f, 0.0f, 0.0f, 0.0f};
float motorOutputPercent[kMotorCount] = {0.0f, 0.0f, 0.0f, 0.0f};
float accelOffsetG[3] = {0.0f, 0.0f, 0.0f};
float gyroOffsetDps[3] = {0.0f, 0.0f, 0.0f};
uint32_t lastCommandMs = 0;
uint32_t lastRampMs = 0;
uint32_t lastImuStreamMs = 0;
MotorTestState motorTest;
String serialBuffer;

// ---------------------------------------------------------------------------
// Motors
// ---------------------------------------------------------------------------
uint32_t percentToDuty(float percent)
{
    float clamped = percent;
    if (clamped < 0.0f)
        clamped = 0.0f;
    if (clamped > 100.0f)
        clamped = 100.0f;
    return (uint32_t)(clamped / 100.0f * (float)kMotorPwmMaxDuty + 0.5f);
}

void writeMotorOutput(int motorIndex)
{
    // LEDC channel == motor index (see setup). espressif32 6.9.0 ships
    // Arduino-ESP32 core 2.0.x, i.e. the ledcSetup/ledcAttachPin API.
    ledcWrite((uint8_t)motorIndex, percentToDuty(motorOutputPercent[motorIndex]));
}

void setAllMotorTargets(float percent)
{
    for (uint8_t i = 0; i < kMotorCount; i++)
    {
        motorTargetPercent[i] = percent;
    }
}

bool anyMotorCommanded()
{
    for (uint8_t i = 0; i < kMotorCount; i++)
    {
        if (motorTargetPercent[i] > 0.0f || motorOutputPercent[i] > 0.0f)
        {
            return true;
        }
    }
    return false;
}

// Immediate cut - no ramp-down. This is the one path allowed to be abrupt.
void disarmDrone(const char *reason)
{
    armedState = false;
    motorTest.active = false;
    motorTest.motorIndex = -1;
    setAllMotorTargets(0.0f);
    for (uint8_t i = 0; i < kMotorCount; i++)
    {
        motorOutputPercent[i] = 0.0f;
        writeMotorOutput(i);
    }
    digitalWrite(kBuiltInLedPin, LOW);
    Serial.printf("DISARMED (%s) - all motors off\n", reason);
}

void armDrone()
{
    armedState = true;
    digitalWrite(kBuiltInLedPin, HIGH);
    Serial.println("ARMED - motors still off until you send throttle / m<n> / test");
}

// Slews each output toward its target so a motor never slams on at full step.
void updateMotorRamp(uint32_t nowMs)
{
    uint32_t elapsedMs = nowMs - lastRampMs;
    lastRampMs = nowMs;
    if (elapsedMs == 0)
        return;

    float maxStep = kRampRatePercentPerSecond * ((float)elapsedMs / 1000.0f);
    for (uint8_t i = 0; i < kMotorCount; i++)
    {
        float diff = motorTargetPercent[i] - motorOutputPercent[i];
        if (diff > maxStep)
            diff = maxStep;
        if (diff < -maxStep)
            diff = -maxStep;
        motorOutputPercent[i] += diff;
        writeMotorOutput(i);
    }
}

void updateMotorTest(uint32_t nowMs)
{
    if (!motorTest.active)
        return;
    if (nowMs - motorTest.startedMs >= kTestDurationMs)
    {
        int motorNumber = motorTest.motorIndex + 1;
        motorTargetPercent[motorTest.motorIndex] = 0.0f;
        motorTest.active = false;
        motorTest.motorIndex = -1;
        Serial.printf("test done: motor %d stopping. send 'disarm' when you're clear\n", motorNumber);
    }
}

// ---------------------------------------------------------------------------
// Status / help
// ---------------------------------------------------------------------------
void printHelp()
{
    Serial.println("commands:");
    Serial.println("  help                 this list");
    Serial.println("  status               armed state + motor targets/outputs");
    Serial.println("  ping                 liveness check");
    Serial.println("  arm                  enable motors (still off until throttle)");
    Serial.println("  disarm | stop        motors off now (built-in LED off)");
    Serial.println("  estop                same instant cut as disarm");
    Serial.println("  test <1-4>          spin ONE motor at 25% for 3 s (start here)");
    Serial.println("  m<n> <0-60>         one motor, e.g. `m1 25`  (must be armed)");
    Serial.println("  throttle <0-60>     all four motors together (must be armed)");
    Serial.println("  imu                  one MPU6050 sample (accel/gyro/temp/pitch/roll)");
    Serial.println("  imu stream           toggle streaming samples every 100 ms");
    Serial.println("  calibrate            re-zero gyro/accel offsets (disarmed, level, ~2 s)");
    Serial.println("notes: throttle is hard-capped at 60% on the bench.");
    Serial.println("       if motors are commanded and no command arrives for 10 s,");
    Serial.println("       the drone auto-disarms. send `ping` to stay armed.");
}

void printStatus()
{
    Serial.printf("armed=%s  imu=%s  imu_stream=%s\n", armedState ? "yes" : "no", imuReady ? "ready" : "NOT FOUND",
                  imuStreamEnabled ? "on" : "off");
    for (uint8_t i = 0; i < kMotorCount; i++)
    {
        Serial.printf("  motor %d: target=%.0f%% output=%.0f%% (gpio %d)\n", i + 1, motorTargetPercent[i],
                      motorOutputPercent[i], kMotorPins[i]);
    }
    Serial.printf("max bench throttle=%d%%  uptime_ms=%lu\n", kMaxBenchThrottlePercent, (unsigned long)millis());
}

// ---------------------------------------------------------------------------
// IMU (MPU6050, minimal register driver - no external library needed)
// ---------------------------------------------------------------------------
bool i2cWriteByte(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(kMpu6050Address);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

bool readImuRawSample(ImuSample &sample)
{
    Wire.beginTransmission(kMpu6050Address);
    Wire.write(0x3B); // ACCEL_XOUT_H
    if (Wire.endTransmission(false) != 0)
        return false;
    if (Wire.requestFrom(kMpu6050Address, (uint8_t)14) != 14)
        return false;

    auto readInt16 = []() -> int16_t
    {
        uint8_t hi = (uint8_t)Wire.read();
        uint8_t lo = (uint8_t)Wire.read();
        return (int16_t)(((uint16_t)hi << 8) | lo);
    };

    // Ranges configured in imuInit(): accel +-2 g, gyro +-500 dps.
    for (int axis = 0; axis < 3; axis++)
    {
        sample.accelG[axis] = (float)readInt16() / 16384.0f;
    }
    int16_t tempRaw = readInt16();
    sample.temperatureC = (float)tempRaw / 340.0f + 36.53f;
    for (int axis = 0; axis < 3; axis++)
    {
        sample.gyroDps[axis] = (float)readInt16() / 65.5f;
    }
    return true;
}

bool readImuCalibratedSample(ImuSample &sample)
{
    if (!readImuRawSample(sample))
        return false;
    for (int axis = 0; axis < 3; axis++)
    {
        sample.accelG[axis] -= accelOffsetG[axis];
        sample.gyroDps[axis] -= gyroOffsetDps[axis];
    }
    return true;
}

void printImuSample(const ImuSample &sample)
{
    float ax = sample.accelG[0], ay = sample.accelG[1], az = sample.accelG[2];
    float pitchDeg = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.29578f;
    float rollDeg = atan2f(ay, az) * 57.29578f;
    Serial.printf("accel[g] x=%.3f y=%.3f z=%.3f | gyro[dps] x=%.1f y=%.1f z=%.1f | "
                  "temp=%.1fC | pitch=%.1f roll=%.1f deg\n",
                  (double)ax, (double)ay, (double)az, (double)sample.gyroDps[0], (double)sample.gyroDps[1],
                  (double)sample.gyroDps[2], (double)sample.temperatureC, (double)pitchDeg, (double)rollDeg);
}

void printSingleImuSample()
{
    ImuSample sample;
    if (readImuCalibratedSample(sample))
    {
        printImuSample(sample);
    }
    else
    {
        Serial.println("imu read failed - check I2C wiring/pull-ups/power");
    }
}

// Averages ~200 raw samples. Assumes the board is level and motionless, so
// accel should read (0, 0, 1) g afterwards. Gyro bias is the part that
// matters most for the later flight phase.
void calibrateImu()
{
    if (!imuReady)
    {
        Serial.println("calibrate refused: imu not ready");
        return;
    }
    Serial.println("calibrating imu - keep the drone perfectly still and level for ~2 s...");

    float accelSum[3] = {0.0f, 0.0f, 0.0f};
    float gyroSum[3] = {0.0f, 0.0f, 0.0f};
    int goodSamples = 0;
    const int sampleCount = 200;
    for (int i = 0; i < sampleCount; i++)
    {
        ImuSample raw;
        if (readImuRawSample(raw))
        {
            for (int axis = 0; axis < 3; axis++)
            {
                accelSum[axis] += raw.accelG[axis];
                gyroSum[axis] += raw.gyroDps[axis];
            }
            goodSamples++;
        }
        delay(10);
    }
    if (goodSamples < 50)
    {
        Serial.printf("calibration failed: only %d good samples\n", goodSamples);
        return;
    }

    for (int axis = 0; axis < 3; axis++)
    {
        gyroOffsetDps[axis] = gyroSum[axis] / (float)goodSamples;
        accelOffsetG[axis] = accelSum[axis] / (float)goodSamples;
    }
    accelOffsetG[2] -= 1.0f; // level board reads +1 g on Z

    Serial.printf("imu calibrated from %d samples. gyro offsets[dps] x=%.2f y=%.2f z=%.2f\n", goodSamples,
                  (double)gyroOffsetDps[0], (double)gyroOffsetDps[1], (double)gyroOffsetDps[2]);
}

bool imuInit()
{
    Wire.beginTransmission(kMpu6050Address);
    Wire.write(0x75); // WHO_AM_I
    if (Wire.endTransmission(false) != 0)
    {
        Serial.printf("imu NOT FOUND at 0x%02X - motor bench test still works. "
                      "Check MPU6050 VCC(3V3)/GND and SCL/SDA wires.\n",
                      kMpu6050Address);
        return false;
    }
    if (Wire.requestFrom(kMpu6050Address, (uint8_t)1) != 1)
    {
        Serial.println("imu found but WHO_AM_I read failed");
        return false;
    }
    uint8_t whoAmI = (uint8_t)Wire.read();
    if (whoAmI != 0x68)
    {
        Serial.printf("imu WHO_AM_I mismatch: expected 0x68, got 0x%02X\n", whoAmI);
        return false;
    }

    if (!i2cWriteByte(0x6B, 0x00))
        return false; // PWR_MGMT_1: wake up
    delay(100);
    i2cWriteByte(0x19, 0x04); // SMPLRT_DIV  -> 200 Hz sample rate
    i2cWriteByte(0x1A, 0x03); // CONFIG      -> DLPF on (~43 Hz bandwidth)
    i2cWriteByte(0x1B, 0x08); // GYRO_CONFIG -> +-500 dps
    i2cWriteByte(0x1C, 0x00); // ACCEL_CONFIG -> +-2 g

    Serial.println("imu MPU6050 ready (WHO_AM_I ok, +-2 g / +-500 dps)");
    return true;
}

// ---------------------------------------------------------------------------
// Serial command parsing
// ---------------------------------------------------------------------------
bool parsePercentArg(const String &arg, int &outPercent)
{
    if (arg.length() == 0)
    {
        Serial.printf("missing value - expected an integer 0-%d\n", kMaxBenchThrottlePercent);
        return false;
    }
    char *endPtr = nullptr;
    long parsed = strtol(arg.c_str(), &endPtr, 10);
    if (endPtr == arg.c_str() || *endPtr != '\0')
    {
        Serial.println("invalid number - send an integer percent, e.g. `m1 25`");
        return false;
    }
    if (parsed < 0 || parsed > 100)
    {
        Serial.println("value must be between 0 and 100");
        return false;
    }
    if (parsed > kMaxBenchThrottlePercent)
    {
        Serial.printf("refused: %ld%% is above the %d%% bench cap. Raise "
                      "kMaxBenchThrottlePercent in src/main.cpp only with props "
                      "off and a reason.\n",
                      parsed, kMaxBenchThrottlePercent);
        return false;
    }
    outPercent = (int)parsed;
    return true;
}

bool requireArmed(const char *what)
{
    if (armedState)
        return true;
    Serial.printf("refused: not armed - send `arm` before `%s`\n", what);
    return false;
}

void handleCommand(String rawLine)
{
    rawLine.trim();
    if (rawLine.length() == 0)
        return;
    lastCommandMs = millis();

    String lower = rawLine;
    lower.toLowerCase();

    int spaceIndex = lower.indexOf(' ');
    String cmd = (spaceIndex < 0) ? lower : lower.substring(0, spaceIndex);
    String arg = (spaceIndex < 0) ? String("") : lower.substring(spaceIndex + 1);
    arg.trim();

    if (cmd == "help")
    {
        printHelp();
    }
    else if (cmd == "ping")
    {
        Serial.printf("pong uptime_ms=%lu\n", (unsigned long)millis());
    }
    else if (cmd == "status")
    {
        printStatus();
    }
    else if (cmd == "arm")
    {
        if (armedState)
        {
            Serial.println("already armed");
        }
        else
        {
            armDrone();
        }
    }
    else if (cmd == "disarm" || cmd == "stop")
    {
        disarmDrone("serial command");
    }
    else if (cmd == "estop")
    {
        disarmDrone("ESTOP serial command");
    }
    else if (cmd == "throttle" || cmd == "all")
    {
        int percent = 0;
        if (parsePercentArg(arg, percent) && requireArmed("throttle"))
        {
            motorTest.active = false;
            setAllMotorTargets((float)percent);
            Serial.printf("throttle -> all motors %d%%\n", percent);
        }
    }
    else if (cmd.length() == 2 && cmd.charAt(0) == 'm' && cmd.charAt(1) >= '1' && cmd.charAt(1) <= '4')
    {
        int percent = 0;
        if (parsePercentArg(arg, percent) && requireArmed("m<n>"))
        {
            motorTest.active = false;
            int motorIndex = cmd.charAt(1) - '1';
            motorTargetPercent[motorIndex] = (float)percent;
            Serial.printf("motor %d -> %d%%\n", motorIndex + 1, percent);
        }
    }
    else if (cmd == "test")
    {
        if (arg.length() == 0)
        {
            Serial.println("usage: test <1-4>");
            return;
        }
        char *endPtr = nullptr;
        long parsed = strtol(arg.c_str(), &endPtr, 10);
        if (endPtr == arg.c_str() || *endPtr != '\0' || parsed < 1 || parsed > 4)
        {
            Serial.println("usage: test <1-4>");
            return;
        }
        if (!requireArmed("test"))
            return;
        setAllMotorTargets(0.0f);
        motorTest.motorIndex = (int)parsed - 1;
        motorTest.startedMs = millis();
        motorTest.active = true;
        motorTargetPercent[motorTest.motorIndex] = kTestThrottlePercent;
        Serial.printf("test motor %ld: %.0f%% for %.1f s, then auto-stop. "
                      "`disarm` stops it now.\n",
                      parsed, (double)kTestThrottlePercent, (double)kTestDurationMs / 1000.0);
    }
    else if (cmd == "imu")
    {
        if (arg == "stream")
        {
            if (!imuReady)
            {
                Serial.println("imu stream unavailable: imu not ready");
            }
            else
            {
                imuStreamEnabled = !imuStreamEnabled;
                Serial.printf("imu stream %s\n", imuStreamEnabled ? "on (every 100 ms)" : "off");
            }
        }
        else if (arg.length() == 0)
        {
            if (!imuReady)
            {
                Serial.println("imu not ready - see boot messages, check wiring");
            }
            else
            {
                printSingleImuSample();
            }
        }
        else
        {
            Serial.println("usage: imu | imu stream");
        }
    }
    else if (cmd == "calibrate")
    {
        if (armedState || anyMotorCommanded())
        {
            Serial.println("calibrate refused: disarm and stop all motors first");
        }
        else
        {
            calibrateImu();
        }
    }
    else
    {
        Serial.printf("unknown command '%s' - type 'help'\n", cmd.c_str());
    }
}

// ---------------------------------------------------------------------------
// Arduino entry points
// ---------------------------------------------------------------------------
void setup()
{
    Serial.begin(kBaudRate);

    pinMode(kBuiltInLedPin, OUTPUT);
    digitalWrite(kBuiltInLedPin, LOW);

    // Drive every gate LOW before handing the pins to LEDC, so nothing can
    // so much as twitch while the hardware/pwm layer is coming up.
    for (uint8_t i = 0; i < kMotorCount; i++)
    {
        pinMode(kMotorPins[i], OUTPUT);
        digitalWrite(kMotorPins[i], LOW);
        uint8_t channel = ledcSetup(i, kMotorPwmFrequencyHz, kMotorPwmResolutionBits);
        ledcAttachPin(kMotorPins[i], channel);
        ledcWrite(channel, 0);
    }

    Serial.println();
    Serial.println("=== ESP32-Drone bench firmware (phase A) ===");
    Serial.println("SAFETY: props OFF. Motors cannot spin until you send `arm`.");
    Serial.println("Bench power: ESP32 from USB. Battery feeds motors only, common GND.");
    Serial.println("Type `help` for commands. Start with: status, imu, arm, test 1");

    Wire.begin(kI2cSdaPin, kI2cSclPin, 400000);
    imuReady = imuInit();
    if (imuReady)
    {
        calibrateImu();
    }

    lastCommandMs = millis();
    lastRampMs = millis();
    printStatus();
}

void loop()
{
    uint32_t nowMs = millis();

    while (Serial.available() > 0)
    {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r')
        {
            if (serialBuffer.length() > 0)
            {
                handleCommand(serialBuffer);
                serialBuffer = "";
            }
        }
        else if (serialBuffer.length() < 64)
        {
            serialBuffer += c;
        }
    }

    updateMotorRamp(nowMs);
    updateMotorTest(nowMs);

    if (armedState && anyMotorCommanded() && (nowMs - lastCommandMs) > kAutoDisarmTimeoutMs)
    {
        disarmDrone("auto-disarm: no command for 10 s while motors were commanded");
    }

    if (imuStreamEnabled && imuReady && (nowMs - lastImuStreamMs) >= 100)
    {
        lastImuStreamMs = nowMs;
        printSingleImuSample();
    }

    delay(2);
}
