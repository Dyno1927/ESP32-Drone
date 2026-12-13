// ESP32-Drone flight firmware (X-quad, brushed coreless, MPU6050, Wi-Fi).
//
// Hardware: ESP32 DevKit V1 | M1 FR CCW GPIO12 | M2 BR CW GPIO13 |
//           M3 BL CCW GPIO14 | M4 FL CW GPIO15 | MPU6050 SDA21 SCL22.
//
// Safety defaults: motors OFF at boot, nothing spins until armed, ground
// throttle cut below kGroundCutoffPercent, link-loss failsafe, bench-motor
// commands capped at 60%. Serial console (115200) gives bench commands;
// Wi-Fi SoftAP + UDP gives phone control (CRTP-style commander packets on
// Wi-Fi SoftAP + UDP on drone port 2390 (app side 2399), CRTP commander/echo
// packets plus a simple text protocol on the same port - see help).

#include <Arduino.h>
#include <WebServer.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "Secrets.h" // AP credentials (gitignored)

// --- Pins -------------------------------------------------------------------
constexpr uint8_t kMotorPins[4] = {12, 13, 14, 15}; // M1 FR, M2 BR, M3 BL, M4 FL
constexpr uint8_t kMotorCount = 4;
constexpr uint8_t kBuiltInLedPin = 2; // ON = armed
constexpr int kI2cSdaPin = 21;
constexpr int kI2cSclPin = 22;
constexpr uint8_t kBatteryAdcPin = 35; // ADC1, divider 100k/47k to VBAT

// --- Tuning (edit here, reflash) ---------------------------------------------
constexpr float kRollKp = 2.0f, kRollKi = 0.3f, kRollKd = 0.08f;
constexpr float kPitchKp = 2.0f, kPitchKi = 0.3f, kPitchKd = 0.08f;
constexpr float kYawKp = 0.15f, kYawKi = 0.02f;
constexpr float kMaxCorrectionPercent = 35.0f; // PID authority vs throttle
constexpr float kFlightMaxDutyPercent = 90.0f; // stick 100% -> this duty
constexpr float kGroundCutoffPercent = 3.0f;   // below this: motors 0
constexpr float kMaxStickAngleDeg = 30.0f;
constexpr float kMaxYawRateDps = 180.0f;
constexpr float kMaxAltitudeM = 1.52f;   // HARD CEILING: 5 ft school-demo limit
constexpr float kAltitudeResetM = 1.20f; // ceiling releases below this estimate
// IMU axis signs (IMU assumed X-forward/Y-left/Z-up; flip if bench test shows inverted)
constexpr float kGyroRollSign = 1.0f;   // gx -> roll-right rate
constexpr float kGyroPitchSign = -1.0f; // gy -> pitch-up rate
constexpr float kGyroYawSign = 1.0f;    // gz -> yaw-CCW rate
// CRTP (app) sign conversion to our frame (pitch+ = nose-up here)
constexpr float kCrtpRollSign = 1.0f;
constexpr float kCrtpPitchSign = -1.0f;
constexpr float kCrtpYawSign = 1.0f;
// Set true after fitting the 100k/47k divider to GPIO35 and calibrating (status shows reading either way)
constexpr bool kBatteryDividerFitted = false;
constexpr float kLowBatWarnVolts = 3.5f;
constexpr float kLowBatCutoffVolts = 3.2f;

// --- Bench / timing ------------------------------------------------------------
constexpr uint32_t kBaudRate = 115200;
constexpr uint32_t kMotorPwmFrequencyHz = 20000;
constexpr uint8_t kMotorPwmResolutionBits = 10;
constexpr uint32_t kMotorPwmMaxDuty = (1u << kMotorPwmResolutionBits) - 1;
constexpr int kMaxBenchThrottlePercent = 60;
constexpr float kTestThrottlePercent = 25.0f;
constexpr uint32_t kTestDurationMs = 3000;
constexpr float kRampRatePercentPerSecond = 100.0f;
constexpr uint32_t kBenchAutoDisarmMs = 10000;
constexpr uint32_t kControlPeriodMs = 4; // 250 Hz target
constexpr uint32_t kLinkTimeoutMs = 1500;

constexpr const char *kApPassword = ESPDRONE_AP_PASSWORD;
constexpr uint16_t kUdpPort = 2390;    // drone-side ESP-Drone/LiteWing UDP port
constexpr uint16_t kUdpAltPort = 2399; // app-side port; also listened on, for robustness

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

struct PidAxis
{
    float kp = 0.0f, ki = 0.0f, kd = 0.0f, outLimit = 35.0f;
    float integral = 0.0f;
    PidAxis(float kp_, float ki_, float kd_, float outLimit_)
        : kp(kp_), ki(ki_), kd(kd_), outLimit(outLimit_), integral(0.0f)
    {
    }
    void reset()
    {
        integral = 0.0f;
    }
    float update(float error, float rate, float dt)
    {
        integral += error * dt;
        if (integral > 100.0f)
            integral = 100.0f;
        if (integral < -100.0f)
            integral = -100.0f;
        float out = kp * error + ki * integral - kd * rate;
        if (out > outLimit)
            out = outLimit;
        if (out < -outLimit)
            out = -outLimit;
        return out;
    }
};

PidAxis rollPid{kRollKp, kRollKi, kRollKd, kMaxCorrectionPercent};
PidAxis pitchPid{kPitchKp, kPitchKi, kPitchKd, kMaxCorrectionPercent};
PidAxis yawPid{kYawKp, kYawKi, 0.0f, 25.0f};

bool armedState = false;
bool manualMode = false; // true = serial bench direct motor control
bool hasLink = false;
bool imuReady = false;
bool imuCalibrated = false;
bool imuStreamEnabled = false;
uint8_t imuAddress = 0x68;
uint8_t imuWhoAmI = 0;
float motorTargetPercent[kMotorCount] = {0.0f, 0.0f, 0.0f, 0.0f};
float motorOutputPercent[kMotorCount] = {0.0f, 0.0f, 0.0f, 0.0f};
float accelOffsetG[3] = {0.0f, 0.0f, 0.0f};
float gyroOffsetDps[3] = {0.0f, 0.0f, 0.0f};
float attitudeRollDeg = 0.0f;    // + = rolled right
float attitudePitchDeg = 0.0f;   // + = nose up
float attitudeYawDeg = 0.0f;     // gyro-integrated only, drifts (no compass)
float estimatedAltitudeM = 0.0f; // IMU vertical estimate, zeroed at arm (no baro/ToF fitted)
float verticalVelocityMps = 0.0f;
bool ceilingCutActive = false;
bool attitudeValid = false;
float stickThrustPercent = 0.0f;
float stickRollDeg = 0.0f;
float stickPitchDeg = 0.0f;   // + = nose up
float stickYawRateDps = 0.0f; // + = nose left (CCW from above)
float batteryVolts = 0.0f;
uint32_t lastCommandMs = 0;
uint32_t lastLinkMs = 0;
uint32_t lastRampMs = 0;
uint32_t lastControlMs = 0;
uint32_t lastImuStreamMs = 0;
uint32_t lastBatteryMs = 0;
MotorTestState motorTest;
String serialBuffer;
WiFiUDP udp;
WiFiUDP udpAlt;
WebServer webServer(80);
String apSsidStr = "LiteWing_ESP32D001"; // replaced at boot with LiteWing_<MAC>
uint32_t udpRxCount = 0;
uint32_t lastArmRefuseMs = 0;
uint32_t lastArmAttemptMs = 0;

bool imuInit();
void calibrateImu();

// Phone browser controller served at http://192.168.43.42/ (no app install needed).
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html><head><meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no">
<title>ESP32-Drone</title>
<style>
body{font-family:sans-serif;background:#111;color:#eee;text-align:center;margin:8px;touch-action:none}
#pad{position:relative;width:280px;height:280px;margin:10px auto;background:#222;border:2px solid #555;border-radius:12px}
#knob{position:absolute;width:56px;height:56px;border-radius:50%;background:#4af;left:112px;top:112px;pointer-events:none}
.row{margin:10px} input[type=range]{width:280px}
button{font-size:20px;padding:12px 24px;margin:6px;border-radius:10px;border:0}
#armBtn{background:#2a2}#disBtn{background:#a22;color:#fff}
#stat{color:#8f8;min-height:20px}
</style></head><body>
<h2>ESP32-Drone</h2>
<div id="pad"><div id="knob"></div></div>
<div>drag pad: roll/pitch (up = nose up)</div>
<div class="row">Throttle <span id="tv">0</span>%<br><input id="thr" type="range" min="0" max="100" value="0"></div>
<div class="row">Yaw <span id="yv">0</span><br><input id="yaw" type="range" min="-180" max="180" value="0"></div>
<div><button id="armBtn">ARM</button><button id="disBtn">DISARM</button></div>
<div id="stat">not armed - tap ARM (needs IMU wired + calibrated)</div>
<div id="alt">alt 0.00 m (limit 1.52 m / 5 ft)</div>
<script>
var armed=false,t=0,r=0,p=0,y=0;
var pad=document.getElementById('pad'),knob=document.getElementById('knob'),stat=document.getElementById('stat');
function setPad(cx,cy){var b=pad.getBoundingClientRect();var x=(cx-b.left)/b.width*2-1,y2=(cy-b.top)/b.height*2-1;
x=Math.max(-1,Math.min(1,x));y2=Math.max(-1,Math.min(1,y2));r=Math.round(x*30);p=Math.round(-y2*30);
knob.style.left=(112+x*110)+'px';knob.style.top=(112+y2*110)+'px';}
var down=false;
pad.addEventListener('pointerdown',function(e){down=true;pad.setPointerCapture(e.pointerId);setPad(e.clientX,e.clientY);});
pad.addEventListener('pointermove',function(e){if(down)setPad(e.clientX,e.clientY);});
function endPad(){down=false;r=0;p=0;knob.style.left='112px';knob.style.top='112px';}
pad.addEventListener('pointerup',endPad);pad.addEventListener('pointercancel',endPad);
document.getElementById('thr').addEventListener('input',function(e){t=+e.target.value;document.getElementById('tv').textContent=t;});
document.getElementById('yaw').addEventListener('input',function(e){y=+e.target.value;document.getElementById('yv').textContent=y;});
document.getElementById('armBtn').onclick=function(){fetch('/arm').then(function(x){return x.text();}).then(function(s){stat.textContent=s;armed=s.indexOf('OK')===0;});};
document.getElementById('disBtn').onclick=function(){armed=false;t=0;document.getElementById('thr').value=0;document.getElementById('tv').textContent='0';fetch('/disarm').then(function(x){return x.text();}).then(function(s){stat.textContent=s;});};
setInterval(function(){if(armed){fetch('/set?t='+t+'&r='+r+'&p='+p+'&y='+y).catch(function(){});}},100);
setInterval(function(){fetch('/alt').then(function(x){return x.text();}).then(function(s){document.getElementById('alt').textContent=s;}).catch(function(){});},500);
</script></body></html>
)rawliteral";

// --- Motors --------------------------------------------------------------------
uint32_t percentToDuty(float percent)
{
    float clamped = percent;
    if (clamped < 0.0f)
        clamped = 0.0f;
    if (clamped > 100.0f)
        clamped = 100.0f;
    return (uint32_t)(clamped / 100.0f * (float)kMotorPwmMaxDuty + 0.5f);
}

void writeMotorDutyPercent(int motorIndex, float percent)
{
    motorOutputPercent[motorIndex] = percent;
    motorTargetPercent[motorIndex] = percent;
    ledcWrite((uint8_t)motorIndex, percentToDuty(percent)); // channel == motor index
}

void setAllMotorsImmediate(float percent)
{
    for (uint8_t i = 0; i < kMotorCount; i++)
        writeMotorDutyPercent(i, percent);
}

bool anyMotorCommanded()
{
    for (uint8_t i = 0; i < kMotorCount; i++)
        if (motorTargetPercent[i] > 0.0f || motorOutputPercent[i] > 0.0f)
            return true;
    return false;
}

void disarmDrone(const char *reason)
{
    armedState = false;
    manualMode = false;
    hasLink = false;
    motorTest.active = false;
    motorTest.motorIndex = -1;
    stickThrustPercent = stickRollDeg = stickPitchDeg = stickYawRateDps = 0.0f;
    rollPid.reset();
    pitchPid.reset();
    yawPid.reset();
    setAllMotorsImmediate(0.0f);
    digitalWrite(kBuiltInLedPin, LOW);
    Serial.printf("DISARMED (%s) - all motors off\n", reason);
}

bool armDrone()
{
    if (armedState)
    {
        Serial.println("already armed");
        return true;
    }
    if (!imuReady)
    {
        imuReady = imuInit(); // re-probe: module may have been wired after boot
        if (imuReady)
            calibrateImu();
    }
    uint32_t nowMs = millis();
    auto refuse = [&](const char *msg) -> bool
    {
        if (nowMs - lastArmRefuseMs > 1000)
        {
            lastArmRefuseMs = nowMs;
            Serial.println(msg);
        }
        return false;
    };
    if (!imuReady)
        return refuse("arm refused: IMU not ready");
    if (!imuCalibrated)
        return refuse("arm refused: IMU not calibrated (send `calibrate` disarmed)");
    if (attitudeValid && (fabsf(attitudeRollDeg) > 30.0f || fabsf(attitudePitchDeg) > 30.0f))
    {
        if (nowMs - lastArmRefuseMs > 1000)
        {
            lastArmRefuseMs = nowMs;
            Serial.printf("arm refused: not level (roll=%.1f pitch=%.1f)\n", (double)attitudeRollDeg,
                          (double)attitudePitchDeg);
        }
        return false;
    }
    armedState = true;
    manualMode = false;
    estimatedAltitudeM = 0.0f;
    verticalVelocityMps = 0.0f;
    ceilingCutActive = false;
    digitalWrite(kBuiltInLedPin, HIGH);
    Serial.println("ARMED - send sticks (serial `sticks ...` or app). Motors stay 0 below 3% throttle.");
    return true;
}

void updateMotorRamp(uint32_t nowMs)
{
    if (!manualMode)
        return;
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
        float out = motorOutputPercent[i] + diff;
        motorOutputPercent[i] = out;
        ledcWrite((uint8_t)i, percentToDuty(out));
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
        Serial.printf("test done: motor %d stopping\n", motorNumber);
    }
}

// --- IMU (MPU6050, +-4 g / +-1000 dps, DLPF on) ----------------------------------
bool i2cWriteByte(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(imuAddress);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

bool probeImuAddress(uint8_t address)
{
    Wire.beginTransmission(address);
    Wire.write(0x75); // WHO_AM_I
    if (Wire.endTransmission(false) != 0)
        return false;
    if (Wire.requestFrom(address, (uint8_t)1) != 1)
        return false;
    uint8_t who = (uint8_t)Wire.read();
    if (who == 0x68 || who == 0x70) // 0x68 = MPU6050, 0x70 = MPU6500 (register-compatible here)
    {
        imuWhoAmI = who;
        return true;
    }
    return false;
}

bool readImuRawSample(ImuSample &sample)
{
    Wire.beginTransmission(imuAddress);
    Wire.write(0x3B);
    if (Wire.endTransmission(false) != 0)
        return false;
    if (Wire.requestFrom(imuAddress, (uint8_t)14) != 14)
        return false;
    auto readInt16 = []() -> int16_t
    {
        uint8_t hi = (uint8_t)Wire.read();
        uint8_t lo = (uint8_t)Wire.read();
        return (int16_t)(((uint16_t)hi << 8) | lo);
    };
    for (int axis = 0; axis < 3; axis++)
        sample.accelG[axis] = (float)readInt16() / 8192.0f; // +-4 g
    int16_t tempRaw = readInt16();
    sample.temperatureC = (float)tempRaw / 340.0f + 36.53f;
    for (int axis = 0; axis < 3; axis++)
        sample.gyroDps[axis] = (float)readInt16() / 32.8f; // +-1000 dps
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

void updateAttitude(const ImuSample &sample, float dt)
{
    float ax = sample.accelG[0], ay = sample.accelG[1], az = sample.accelG[2];
    float accelRoll = -atan2f(ay, az) * 57.29578f;                        // + = rolled right
    float accelPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.29578f; // + = nose up
    float gyroRoll = sample.gyroDps[0] * kGyroRollSign;
    float gyroPitch = sample.gyroDps[1] * kGyroPitchSign;
    if (!attitudeValid)
    {
        attitudeRollDeg = accelRoll;
        attitudePitchDeg = accelPitch;
        attitudeYawDeg = 0.0f;
        attitudeValid = true;
        return;
    }
    const float tau = 0.5f; // complementary filter time constant (s)
    float alpha = tau / (tau + dt);
    attitudeRollDeg = alpha * (attitudeRollDeg + gyroRoll * dt) + (1.0f - alpha) * accelRoll;
    attitudePitchDeg = alpha * (attitudePitchDeg + gyroPitch * dt) + (1.0f - alpha) * accelPitch;
    attitudeYawDeg += sample.gyroDps[2] * kGyroYawSign * dt;
    if (attitudeYawDeg > 180.0f)
        attitudeYawDeg -= 360.0f;
    if (attitudeYawDeg < -180.0f)
        attitudeYawDeg += 360.0f;
}

void printImuSample(const ImuSample &sample)
{
    Serial.printf("accel[g] x=%.3f y=%.3f z=%.3f | gyro[dps] x=%.1f y=%.1f z=%.1f | temp=%.1fC | "
                  "roll=%.1f pitch=%.1f yaw=%.1f deg\n",
                  (double)sample.accelG[0], (double)sample.accelG[1], (double)sample.accelG[2],
                  (double)sample.gyroDps[0], (double)sample.gyroDps[1], (double)sample.gyroDps[2],
                  (double)sample.temperatureC, (double)attitudeRollDeg, (double)attitudePitchDeg,
                  (double)attitudeYawDeg);
}

void printSingleImuSample()
{
    ImuSample sample;
    if (readImuCalibratedSample(sample))
    {
        updateAttitude(sample, 0.004f);
        printImuSample(sample);
    }
    else
    {
        Serial.println("imu read failed - check I2C wiring/pull-ups/power");
    }
}

void calibrateImu()
{
    if (!imuReady)
    {
        Serial.println("calibrate refused: imu not ready");
        return;
    }
    Serial.println("calibrating imu - keep drone perfectly still and level for ~2 s...");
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
    accelOffsetG[2] -= 1.0f;
    attitudeValid = false; // re-seed from accel on next read
    imuCalibrated = true;
    Serial.printf("imu calibrated from %d samples. gyro offsets[dps] x=%.2f y=%.2f z=%.2f\n", goodSamples,
                  (double)gyroOffsetDps[0], (double)gyroOffsetDps[1], (double)gyroOffsetDps[2]);
}

bool imuInit()
{
    if (probeImuAddress(0x68))
        imuAddress = 0x68;
    else if (probeImuAddress(0x69))
        imuAddress = 0x69; // AD0 high
    else
    {
        if (millis() - lastArmRefuseMs > 1000)
        {
            lastArmRefuseMs = millis();
            Serial.printf("imu NOT FOUND at 0x68/0x69 - flight arm will refuse. Check VCC(3V3)/GND/SCL/SDA.\n");
        }
        return false;
    }
    if (!i2cWriteByte(0x6B, 0x00))
        return false; // wake
    delay(100);
    i2cWriteByte(0x19, 0x04); // 200 Hz sample
    i2cWriteByte(0x1A, 0x03); // DLPF ~43 Hz
    i2cWriteByte(0x1B, 0x08); // gyro +-1000 dps
    i2cWriteByte(0x1C, 0x08); // accel +-4 g
    Serial.printf("imu ready at 0x%02X WHO=0x%02X (%s, +-4 g / +-1000 dps)\n", imuAddress, imuWhoAmI,
                  imuWhoAmI == 0x70 ? "MPU6500" : "MPU6050");
    return true;
}

// --- Flight control --------------------------------------------------------------
// Diagnostic: scan a bus for ACKing addresses, then (re)try IMU init on the
// configured pins. Swapped SCL/SDA shows up as ACKs only on the swapped bus.
void scanI2cBus(int sdaPin, int sclPin, const char *label)
{
    Wire.end();
    Wire.begin(sdaPin, sclPin, 400000);
    delay(100);
    Serial.printf("scan [%s] SDA=%d SCL=%d: ", label, sdaPin, sclPin);
    bool found = false;
    for (int addr = 8; addr < 120; addr++)
    {
        Wire.beginTransmission(addr);
        if (Wire.endTransmission() == 0)
        {
            Serial.printf("ACK 0x%02X ", addr);
            found = true;
        }
    }
    Serial.println(found ? "" : "(nothing ACKs - check VCC/GND/pull-ups)");
}

void whoCommand()
{
    for (int attempt = 0; attempt < 2; attempt++)
    {
        uint32_t speed = (attempt == 0) ? 400000 : 100000;
        Wire.end();
        Wire.begin(kI2cSdaPin, kI2cSclPin, speed);
        delay(50);
        Serial.printf("who @ %lu Hz:\n", (unsigned long)speed);
        const uint8_t addrs[2] = {0x68, 0x69};
        for (int a = 0; a < 2; a++)
        {
            uint8_t address = addrs[a];
            Wire.beginTransmission(address);
            Wire.write(0x75);
            uint8_t err = Wire.endTransmission(false);
            uint8_t n = Wire.requestFrom(address, (uint8_t)1);
            int val = -1;
            if (n >= 1)
                val = Wire.read();
            Serial.printf("  addr 0x%02X write_err=%d req_bytes=%d who=%d (0x%02X)\n", address, err, n, val,
                          (uint8_t)(val < 0 ? 0 : val));
        }
    }
    Wire.end();
    Wire.begin(kI2cSdaPin, kI2cSclPin, 400000);
    delay(50);
}

void scanImuBuses()
{
    bool wasReady = imuReady;
    scanI2cBus(kI2cSdaPin, kI2cSclPin, "configured");
    scanI2cBus(kI2cSclPin, kI2cSdaPin, "swapped SCL/SDA");
    Wire.end();
    Wire.begin(kI2cSdaPin, kI2cSclPin, 400000);
    delay(50);
    imuReady = imuInit();
    if (imuReady && !wasReady)
        calibrateImu();
    if (!imuReady)
        Serial.println("scan done: IMU not usable on configured pins - if ACKs appeared only on swapped bus, cross "
                       "SCL/SDA wires at the ESP32 end");
}
float clampFloat(float v, float lo, float hi)
{
    if (v < lo)
        return lo;
    if (v > hi)
        return hi;
    return v;
}

void applyStickSetpoint(float thrustPct, float rollDeg, float pitchDeg, float yawRateDps)
{
    stickThrustPercent = clampFloat(thrustPct, 0.0f, 100.0f);
    stickRollDeg = clampFloat(rollDeg, -kMaxStickAngleDeg, kMaxStickAngleDeg);
    stickPitchDeg = clampFloat(pitchDeg, -kMaxStickAngleDeg, kMaxStickAngleDeg);
    stickYawRateDps = clampFloat(yawRateDps, -kMaxYawRateDps, kMaxYawRateDps);
    manualMode = false;
    hasLink = true;
    lastLinkMs = millis();
}

void controlTick(uint32_t nowMs)
{
    float dt = (float)(nowMs - lastControlMs) / 1000.0f;
    lastControlMs = nowMs;
    if (dt <= 0.0f || dt > 0.05f)
        dt = 0.004f;

    ImuSample sample;
    if (!readImuCalibratedSample(sample))
    {
        if (armedState && !manualMode)
            disarmDrone("imu read failed in flight");
        return;
    }
    updateAttitude(sample, dt);
    {
        // Vertical altitude estimate: accel rotated to earth-up, minus gravity,
        // integrated with leak (bounds drift; short-flight estimate only).
        float rollRad = attitudeRollDeg * 0.0174533f;
        float pitchRad = attitudePitchDeg * 0.0174533f;
        float specUpG = sample.accelG[0] * (-sinf(pitchRad)) + sample.accelG[1] * (sinf(rollRad)) +
                        sample.accelG[2] * (cosf(pitchRad) * cosf(rollRad));
        float vertAccel = (specUpG - 1.0f) * 9.81f;
        verticalVelocityMps += vertAccel * dt;
        verticalVelocityMps *= (1.0f - 0.5f * dt);
        estimatedAltitudeM += verticalVelocityMps * dt;
        estimatedAltitudeM *= (1.0f - 0.3f * dt);
    }
    if (!armedState || manualMode)
        return;

    if (stickThrustPercent < kGroundCutoffPercent)
    {
        rollPid.reset();
        pitchPid.reset();
        yawPid.reset();
        setAllMotorsImmediate(0.0f);
        return;
    }

    if (estimatedAltitudeM > kMaxAltitudeM)
        ceilingCutActive = true;
    else if (estimatedAltitudeM < kAltitudeResetM)
        ceilingCutActive = false;
    if (ceilingCutActive)
    {
        setAllMotorsImmediate(0.0f); // hard 5 ft ceiling: cut thrust until estimate falls
        return;
    }

    float gyroRoll = sample.gyroDps[0] * kGyroRollSign;
    float gyroPitch = sample.gyroDps[1] * kGyroPitchSign;
    float gyroYaw = sample.gyroDps[2] * kGyroYawSign;

    float rollTorque = rollPid.update(stickRollDeg - attitudeRollDeg, gyroRoll, dt);
    float pitchTorque = pitchPid.update(stickPitchDeg - attitudePitchDeg, gyroPitch, dt);
    float yawTorque = yawPid.update(stickYawRateDps - gyroYaw, 0.0f, dt);

    float base = stickThrustPercent / 100.0f * kFlightMaxDutyPercent;
    // X mixer: M1 FR CCW, M2 BR CW, M3 BL CCW, M4 FL CW. Verify signs on bench (props off).
    writeMotorDutyPercent(0, clampFloat(base - pitchTorque - rollTorque - yawTorque, 0.0f, 100.0f));
    writeMotorDutyPercent(1, clampFloat(base + pitchTorque - rollTorque + yawTorque, 0.0f, 100.0f));
    writeMotorDutyPercent(2, clampFloat(base + pitchTorque + rollTorque - yawTorque, 0.0f, 100.0f));
    writeMotorDutyPercent(3, clampFloat(base - pitchTorque + rollTorque + yawTorque, 0.0f, 100.0f));
}

// --- Battery -----------------------------------------------------------------------
float readBatteryVolts()
{
    int mv = analogReadMilliVolts(kBatteryAdcPin);
    float vadc = (float)mv / 1000.0f;
    return vadc * (100000.0f + 47000.0f) / 47000.0f; // 100k/47k divider
}

// --- Status / help -------------------------------------------------------------------
void printHelp()
{
    Serial.println("commands:");
    Serial.println("  help / status / ping / volt");
    Serial.println("  arm                    flight-arm (needs IMU ready + calibrated + level)");
    Serial.println("  disarm | stop | estop  motors off now");
    Serial.println(
        "  sticks <t% r> <p> <y>  flight setpoint, e.g. `sticks 40 0 0 0` (+ = roll right / nose up / yaw left)");
    Serial.println("  test <1-4>              bench: one motor 25% for 3 s (armed, manual mode)");
    Serial.println("  m<n> <0-60>            bench: one motor (armed, manual mode)");
    Serial.println("  throttle <0-60>        bench: all motors (armed, manual mode)");
    Serial.println("  imu / imu stream        IMU sample / stream 10 Hz (re-probes if not found at boot)");
    Serial.println("  scan                    I2C scan: configured pins + swapped SCL/SDA diagnostic");
    Serial.println("  calibrate               re-zero IMU (disarmed, level, still ~2 s)");
    Serial.println("wifi: join LiteWing_<MAC> AP (pass " ESPDRONE_AP_PASSWORD "), drone UDP port 2390 (2399 also listened).");
    Serial.println("web: open http://192.168.43.42/ in phone browser for joystick controller.");
    Serial.println("  CRTP commander packets (app) or text: ARM, DISARM, ESTOP, PING,");
    Serial.println("  SET <t% roll pitch yawrate>   e.g. SET 40 0 0 0");
    Serial.println("failsafe: flight mode with no sticks/link for 1.5 s -> disarm.");
}

void printStatus()
{
    Serial.printf("armed=%s mode=%s imu=%s(cal=%s addr=0x%02X) link=%s\n", armedState ? "yes" : "no",
                  manualMode ? "manual" : "flight", imuReady ? "ready" : "NOT FOUND", imuCalibrated ? "yes" : "no",
                  imuAddress, hasLink ? "seen" : "never");
    Serial.printf("attitude roll=%.1f pitch=%.1f yaw=%.1f deg | sticks t=%.0f%% r=%.1f p=%.1f y=%.1f | alt=%.2f m "
                  "(ceil %.2f%s)\n",
                  (double)attitudeRollDeg, (double)attitudePitchDeg, (double)attitudeYawDeg, (double)stickThrustPercent,
                  (double)stickRollDeg, (double)stickPitchDeg, (double)stickYawRateDps, (double)estimatedAltitudeM,
                  (double)kMaxAltitudeM, ceilingCutActive ? " CUT" : "");
    for (uint8_t i = 0; i < kMotorCount; i++)
        Serial.printf("  motor %d: target=%.0f%% output=%.0f%% (gpio %d)\n", i + 1, motorTargetPercent[i],
                      motorOutputPercent[i], kMotorPins[i]);
    Serial.printf("battery=%.2f V%s (warn %.1f, cutoff %.1f%s) | wifi AP %s udp/%d ip %s | uptime_ms=%lu\n",
                  (double)batteryVolts, kBatteryDividerFitted ? "" : " raw-reading-divider-not-fitted",
                  (double)kLowBatWarnVolts, (double)kLowBatCutoffVolts,
                  kBatteryDividerFitted ? "-enforced" : "-cutoff OFF until divider fitted (kBatteryDividerFitted)",
                  apSsidStr.c_str(), kUdpPort, WiFi.softAPIP().toString().c_str(), (unsigned long)millis());
    Serial.printf("udp_packets_received=%lu\n", (unsigned long)udpRxCount);
}

// --- Serial commands -------------------------------------------------------------------
bool parsePercentArg(const String &arg, int &outPercent)
{
    if (arg.length() == 0)
    {
        Serial.printf("missing value - expected integer 0-%d\n", kMaxBenchThrottlePercent);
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
        Serial.printf("refused: %ld%% is above the %d%% bench cap\n", parsed, kMaxBenchThrottlePercent);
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

void enterManualMode()
{
    manualMode = true;
    hasLink = false;
    stickThrustPercent = stickRollDeg = stickPitchDeg = stickYawRateDps = 0.0f;
    rollPid.reset();
    pitchPid.reset();
    yawPid.reset();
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
    else if (cmd == "volt")
    {
        Serial.printf("battery=%.2f V%s\n", (double)batteryVolts,
                      kBatteryDividerFitted ? "" : " (raw reading: divider not fitted yet)");
    }
    else if (cmd == "status")
    {
        printStatus();
    }
    else if (cmd == "arm")
    {
        armDrone();
    }
    else if (cmd == "disarm" || cmd == "stop")
    {
        disarmDrone("serial command");
    }
    else if (cmd == "estop")
    {
        disarmDrone("ESTOP serial command");
    }
    else if (cmd == "sticks")
    {
        float t = 0, r = 0, p = 0, y = 0;
        if (sscanf(arg.c_str(), "%f %f %f %f", &t, &r, &p, &y) != 4)
        {
            Serial.println("usage: sticks <thrust%> <rollDeg> <pitchDeg(nose-up+)> <yawRateDps>");
            return;
        }
        if (!requireArmed("sticks"))
            return;
        applyStickSetpoint(t, r, p, y);
        Serial.printf("sticks t=%.0f%% r=%.1f p=%.1f y=%.1f (repeat within %lu ms or failsafe disarms)\n",
                      (double)stickThrustPercent, (double)stickRollDeg, (double)stickPitchDeg, (double)stickYawRateDps,
                      (unsigned long)kLinkTimeoutMs);
    }
    else if (cmd == "throttle" || cmd == "all")
    {
        int percent = 0;
        if (parsePercentArg(arg, percent) && requireArmed("throttle"))
        {
            enterManualMode();
            motorTest.active = false;
            for (uint8_t i = 0; i < kMotorCount; i++)
                motorTargetPercent[i] = (float)percent;
            Serial.printf("manual throttle -> all motors %d%%\n", percent);
        }
    }
    else if (cmd.length() == 2 && cmd.charAt(0) == 'm' && cmd.charAt(1) >= '1' && cmd.charAt(1) <= '4')
    {
        int percent = 0;
        if (parsePercentArg(arg, percent) && requireArmed("m<n>"))
        {
            enterManualMode();
            motorTest.active = false;
            int motorIndex = cmd.charAt(1) - '1';
            motorTargetPercent[motorIndex] = (float)percent;
            Serial.printf("manual motor %d -> %d%%\n", motorIndex + 1, percent);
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
        enterManualMode();
        for (uint8_t i = 0; i < kMotorCount; i++)
            motorTargetPercent[i] = 0.0f;
        motorTest.motorIndex = (int)parsed - 1;
        motorTest.startedMs = millis();
        motorTest.active = true;
        motorTargetPercent[motorTest.motorIndex] = kTestThrottlePercent;
        Serial.printf("test motor %ld: %.0f%% for %.1f s, then auto-stop. `disarm` stops now.\n", parsed,
                      (double)kTestThrottlePercent, (double)kTestDurationMs / 1000.0);
    }
    else if (cmd == "scan")
    {
        scanImuBuses();
    }
    else if (cmd == "who")
    {
        whoCommand();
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
                imuReady = imuInit(); // re-probe: wiring may have been fixed after boot
                if (imuReady)
                    calibrateImu();
            }
            if (!imuReady)
                Serial.println("imu not ready after re-probe - try `scan` (checks normal + swapped SCL/SDA)");
            else
                printSingleImuSample();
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

// --- Wi-Fi / UDP link ---------------------------------------------------------------------
void handleLinkSetpoint(float thrustPct, float rollDeg, float pitchDeg, float yawRateDps, bool allowAutoArm)
{
    if (!armedState)
    {
        if (!allowAutoArm)
            return;
        uint32_t nowMs = millis();
        if (nowMs - lastArmAttemptMs < 500)
            return; // apps stream setpoints at ~100 Hz; don't re-attempt arm every packet
        lastArmAttemptMs = nowMs;
        if (!armDrone())
            return;
    }
    applyStickSetpoint(thrustPct, rollDeg, pitchDeg, yawRateDps);
}

void pollUdpFrom(WiFiUDP &sock)
{
    int packetSize = sock.parsePacket();
    if (packetSize <= 0)
        return;
    uint8_t buf[128];
    int len = sock.read(buf, sizeof(buf));
    if (len <= 0)
        return;
    IPAddress remoteIp = sock.remoteIP();
    uint16_t remotePort = sock.remotePort();
    udpRxCount++;
    if (((buf[0] & 0xF0) == 0xF0) || udpRxCount <= 10 || (udpRxCount % 100 == 0))
    {
        Serial.printf("UDP rx #%lu from %s:%d len=%d hdr=0x%02X data=", (unsigned long)udpRxCount,
                      remoteIp.toString().c_str(), remotePort, len, buf[0]);
        int show = len < 24 ? len : 24;
        for (int i = 0; i < show; i++)
            Serial.printf("%02X ", buf[i]);
        Serial.println();
    }

    auto sendRaw = [&](const uint8_t *data, int n)
    {
        sock.beginPacket(remoteIp, remotePort);
        sock.write(data, n);
        sock.endPacket();
    };

    // ESP-Drone UDP packets carry a 1-byte checksum (sum of all preceding
    // bytes mod 256) after the CRTP packet. Detect and strip it.
    int crtpLen = len;
    bool hasChecksum = false;
    if (len >= 2)
    {
        uint32_t sum = 0;
        for (int i = 0; i < len - 1; i++)
            sum += buf[i];
        if ((sum % 256) == buf[len - 1])
        {
            crtpLen = len - 1;
            hasChecksum = true;
        }
    }

    // Link layer (port 15): ch0 = echo (reply unaltered), ch1 = source (reply with id).
    // The app's Link button probes with echo/source packets - no reply, no link.
    // NB: channel is only the low 2 bits; apps set reserved bits 2-3 (e.g. source probe = 0xFD).
    if ((buf[0] & 0xF0) == 0xF0)
    {
        uint8_t channel = buf[0] & 0x03;
        if (channel == 0)
        {
            sendRaw(buf, len);
        }
        else if (channel == 1)
        {
            uint8_t resp[33];
            memset(resp, 0, sizeof(resp));
            resp[0] = buf[0];                      // mirror request header, as Crazyflie crtpservice reuses the packet
            const char *id = "Bitcraze Crazyflie"; // exact string clients check for
            memcpy(resp + 1, id, strlen(id));
            uint32_t sum = 0;
            for (int i = 0; i < 32; i++)
                sum += resp[i];
            resp[32] = (uint8_t)(sum % 256);
            sendRaw(resp, 33);
        }
        return; // ch2 sink / ch3 null packets are dropped
    }

    // Commander (port 0x30, ch 0). ESP-Drone layout (checksummed packets):
    // roll f32 @1, negative-pitch f32 @5, yaw f32 @9, thrust u16 @13.
    // Fallback standard Crazyflie layout (no checksum): thrust u16 @1, roll @3, pitch @7, yaw @11.
    if (crtpLen >= 15 && (buf[0] & 0xF0) == 0x30 && (buf[0] & 0x03) == 0)
    {
        float roll = 0, pitch = 0, yaw = 0;
        uint16_t thrustRaw = 0;
        if (hasChecksum)
        {
            memcpy(&roll, buf + 1, 4);
            memcpy(&pitch, buf + 5, 4);
            memcpy(&yaw, buf + 9, 4);
            thrustRaw = (uint16_t)buf[13] | ((uint16_t)buf[14] << 8);
        }
        else
        {
            thrustRaw = (uint16_t)buf[1] | ((uint16_t)buf[2] << 8);
            memcpy(&roll, buf + 3, 4);
            memcpy(&pitch, buf + 7, 4);
            memcpy(&yaw, buf + 11, 4);
        }
        float thrustPct = (float)thrustRaw / 65535.0f * 100.0f;
        handleLinkSetpoint(thrustPct, roll * kCrtpRollSign, pitch * kCrtpPitchSign, yaw * kCrtpYawSign, true);
        return;
    }

    // Text protocol
    String msg;
    msg.reserve(len);
    for (int i = 0; i < len; i++)
        msg += (char)buf[i];
    msg.trim();
    String lower = msg;
    lower.toLowerCase();
    String reply = "";
    if (lower == "ping")
    {
        reply = "pong";
    }
    else if (lower == "arm")
    {
        reply = armDrone() ? "OK ARMED" : "ERR arm refused (imu/cal/level)";
    }
    else if (lower == "disarm" || lower == "estop" || lower == "stop")
    {
        disarmDrone("udp command");
        reply = "OK DISARMED";
    }
    else if (lower.startsWith("set "))
    {
        float t = 0, r = 0, p = 0, y = 0;
        String arg = msg.substring(4);
        if (sscanf(arg.c_str(), "%f %f %f %f", &t, &r, &p, &y) == 4)
        {
            handleLinkSetpoint(t, r, p, y, false);
            reply = armedState ? "OK" : "ERR not armed";
        }
        else
        {
            reply = "ERR usage SET <t% roll pitch yawrate>";
        }
    }
    if (reply.length() > 0)
    {
        sock.beginPacket(remoteIp, remotePort);
        sock.write((const uint8_t *)reply.c_str(), reply.length());
        sock.endPacket();
    }
}

void pollUdp()
{
    pollUdpFrom(udp);
    pollUdpFrom(udpAlt);
}

// --- Entry points ----------------------------------------------------------------------------
void setup()
{
    Serial.begin(kBaudRate);

    pinMode(kBuiltInLedPin, OUTPUT);
    digitalWrite(kBuiltInLedPin, LOW);

    for (uint8_t i = 0; i < kMotorCount; i++)
    {
        pinMode(kMotorPins[i], OUTPUT);
        digitalWrite(kMotorPins[i], LOW);
        uint8_t channel = ledcSetup(i, kMotorPwmFrequencyHz, kMotorPwmResolutionBits);
        ledcAttachPin(kMotorPins[i], channel);
        ledcWrite(channel, 0);
    }

    analogSetWidth(12);
    analogSetAttenuation(ADC_11db);
    batteryVolts = readBatteryVolts();

    Serial.println();
    Serial.println("=== ESP32-Drone flight firmware ===");
    Serial.println("Motors OFF until armed. Type `help`.");
    Serial.println(
        "Bench motors: `arm` then `test 1`. Flight: `arm` then `sticks ...` (repeat), or phone app via Wi-Fi.");

    Wire.begin(kI2cSdaPin, kI2cSclPin, 400000);
    imuReady = imuInit();
    if (imuReady)
        calibrateImu();

    WiFi.mode(WIFI_AP);
    {
        uint8_t mac[6] = {0};
        if (WiFi.softAPmacAddress(mac) && (mac[0] | mac[1] | mac[2] | mac[3] | mac[4] | mac[5]))
        {
            char ssidBuf[24];
            snprintf(ssidBuf, sizeof(ssidBuf), "LiteWing_%02X%02X%02X%02X%02X%02X", mac[0], mac[1], mac[2], mac[3],
                     mac[4], mac[5]);
            apSsidStr = ssidBuf;
        }
    }
    // LiteWing/ESP-Drone clients hardcode udp://192.168.43.42 - our AP must own that IP.
    IPAddress apIp(192, 168, 43, 42);
    WiFi.softAPConfig(apIp, apIp, IPAddress(255, 255, 255, 0));
    WiFi.softAP(apSsidStr.c_str(), kApPassword);
    udp.begin(kUdpPort);
    udpAlt.begin(kUdpAltPort);
    webServer.on("/", HTTP_GET, []() { webServer.send(200, "text/html", INDEX_HTML); });
    webServer.on("/arm", HTTP_GET,
                 []()
                 {
                     bool ok = armDrone();
                     webServer.send(200, "text/plain", ok ? "OK ARMED" : "ERR arm refused (imu/cal/level)");
                 });
    webServer.on("/disarm", HTTP_GET,
                 []()
                 {
                     disarmDrone("web command");
                     webServer.send(200, "text/plain", "OK DISARMED");
                 });
    webServer.on("/alt", HTTP_GET,
                 []()
                 {
                     char buf[64];
                     snprintf(buf, sizeof(buf), "ALT %.2f m (limit %.2f m)%s", (double)estimatedAltitudeM,
                              (double)kMaxAltitudeM, ceilingCutActive ? " CEILING CUT" : "");
                     webServer.send(200, "text/plain", buf);
                 });
    webServer.on("/set", HTTP_GET,
                 []()
                 {
                     float t = webServer.hasArg("t") ? webServer.arg("t").toFloat() : 0.0f;
                     float r = webServer.hasArg("r") ? webServer.arg("r").toFloat() : 0.0f;
                     float p = webServer.hasArg("p") ? webServer.arg("p").toFloat() : 0.0f;
                     float y = webServer.hasArg("y") ? webServer.arg("y").toFloat() : 0.0f;
                     handleLinkSetpoint(t, r, p, y, false);
                     webServer.send(200, "text/plain", armedState ? "OK" : "ERR not armed");
                 });
    webServer.begin();
    Serial.println("web controller at http://192.168.43.42/");
    Serial.printf("wifi AP %s (pass %s) ip %s udp/%d (+%d) - join it, then open LiteWing app or send UDP text SET\n",
                  apSsidStr.c_str(), kApPassword, WiFi.softAPIP().toString().c_str(), kUdpPort, kUdpAltPort);

    lastCommandMs = millis();
    lastRampMs = millis();
    lastControlMs = millis();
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

    pollUdp();
    webServer.handleClient();

    if (imuReady && (nowMs - lastControlMs) >= kControlPeriodMs)
        controlTick(nowMs);

    if (manualMode)
        updateMotorRamp(nowMs);
    updateMotorTest(nowMs);

    if (armedState && manualMode && anyMotorCommanded() && (nowMs - lastCommandMs) > kBenchAutoDisarmMs)
        disarmDrone("auto-disarm: no command for 10 s in manual mode");
    if (armedState && !manualMode && hasLink && (nowMs - lastLinkMs) > kLinkTimeoutMs)
        disarmDrone("link timeout failsafe");

    if (nowMs - lastBatteryMs >= 500)
    {
        lastBatteryMs = nowMs;
        batteryVolts = readBatteryVolts();
        if (kBatteryDividerFitted && armedState && batteryVolts > 0.5f && batteryVolts < kLowBatCutoffVolts)
            disarmDrone("low battery cutoff");
    }

    if (imuStreamEnabled && imuReady && (nowMs - lastImuStreamMs) >= 100)
    {
        lastImuStreamMs = nowMs;
        printSingleImuSample();
    }

    delay(1);
}
