/*
 ============================================================================
  Project:      ESP32-C3 SuperMini Mini Drone Flight Controller
  Author:       Jyven & Antigravity
  Description:  Complete Quadcopter Firmware with integrated LiteWing-style
                HTML5 Dual-Touch Web Controller, 200Hz MPU-6050 PID Loop,
                and Safety Failsafe Disarm.
 ============================================================================
  PIN CONFIGURATION:
   - I2C SDA:   GPIO 8  (MPU-6050 SDA)
   - I2C SCL:   GPIO 9  (MPU-6050 SCL)
   - Motor 1:   GPIO 0  (Front-Left,  CW)
   - Motor 2:   GPIO 1  (Front-Right, CCW)
   - Motor 3:   GPIO 2  (Rear-Right,  CW)
   - Motor 4:   GPIO 3  (Rear-Left,   CCW)

  REQUIRED LIBRARIES (Arduino Library Manager):
   1. "MPU6050_light" by rfetick (v1.2.1+)
   2. "WebSockets" by Markus Sattler (v2.4.0+)
   3. "ArduinoJson" by Benoît Blanchon (v6.x or v7.x)
 ============================================================================
  🎛️ PID Tuning Quick Reference

  Edit the PID parameters on Lines 80-82 in Firmware/Drone_Flight_Controller.ino:

  cpp
   float Kp_pitch = 1.25, Ki_pitch = 0.02, Kd_pitch = 0.38; // Line 65
   float Kp_roll  = 1.25, Ki_roll  = 0.02, Kd_roll  = 0.38; // Line 66
   float Kp_yaw   = 1.80, Ki_yaw   = 0.00, Kd_yaw   = 0.10; // Line 67
   Fast shaking / oscillation: Decrease Kp (Kp_pitch & Kp_roll) by 0.2
   Sluggish / slow to level: Increase Kp (Kp_pitch & Kp_roll) by 0.2
   Bounces after stick release: Increase Kd (Kd_pitch & Kd_roll) by 0.05
   Motors hot / jittery buzz: Decrease Kd (Kd_pitch & Kd_roll) by 0.05
   Slow drift after flat CAL: Increase Ki (Ki_pitch & Ki_roll) by 0.01
   Nose rotates on its own: Increase Kp_yaw (Line 67) by 0.2
 ============================================================================
*/

#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <Wire.h>
#include <MPU6050_light.h>
#include <ArduinoJson.h>
#include <esp_arduino_version.h>

// --- Wi-Fi Access Point Settings ---
const char* ssid = "ESP32-Mini-Drone";
const char* password = "DronePassword123";

// --- Hardware Pins ---
#define SDA_PIN 8
#define SCL_PIN 9

#define MOTOR_M1_PIN 0  // Front-Left  (CW)
#define MOTOR_M2_PIN 1  // Front-Right (CCW)
#define MOTOR_M3_PIN 2  // Rear-Right  (CW)
#define MOTOR_M4_PIN 3  // Rear-Left   (CCW)

// --- PWM Motor Channels & Frequency ---
const int PWM_FREQ = 10000;  // 10kHz eliminates audible brushed motor whine
const int PWM_RES  = 8;      // 8-bit resolution (0 to 255)

// --- Servers & Sensors ---
WebServer server(80);
WebSocketsServer webSocket(81);
MPU6050 mpu(Wire);

// --- Flight Control State ---
bool isArmed = false;
float targetThrust = 0;   // 0 to 255
float targetYaw    = 0;   // -100 to +100
float targetPitch  = 0;   // -20 to +20 degrees
float targetRoll   = 0;   // -20 to +20 degrees

unsigned long lastPacketTime = 0;
const unsigned long FAILSAFE_TIMEOUT_MS = 1000; // Auto-cut motors if phone disconnects >1s

// --- PID Tuning Parameters ---
float Kp_pitch = 1.25, Ki_pitch = 0.02, Kd_pitch = 0.38;
float Kp_roll  = 1.25, Ki_roll  = 0.02, Kd_roll  = 0.38;
float Kp_yaw   = 1.80, Ki_yaw   = 0.00, Kd_yaw   = 0.10;

float prevErrorPitch = 0, integralPitch = 0;
float prevErrorRoll  = 0, integralRoll  = 0;
float prevErrorYaw   = 0, integralYaw   = 0;

// Loop Timing (200Hz = 5ms interval)
unsigned long lastLoopTime = 0;
const unsigned long LOOP_INTERVAL_US = 5000;

// --- Embedded LiteWing HTML5 Web Controller ---
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no, viewport-fit=cover">
  <title>LiteWing ESP32-C3</title>
  <style>
    * {
      user-select: none;
      -webkit-user-select: none;
      -webkit-touch-callout: none;
      touch-action: none;
      margin: 0;
      padding: 0;
      box-sizing: border-box;
    }
    html, body {
      width: 100%;
      height: 100vh;
      height: 100dvh;
      background: #05060a;
      color: #f1f5f9;
      font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
      overflow: hidden;
    }
    .cockpit {
      width: 100%;
      height: 100%;
      display: grid;
      grid-template-columns: 1fr auto 1fr;
      align-items: center;
      padding: 8px 16px;
      gap: 8px;
    }
    .stick-col {
      display: flex;
      flex-direction: column;
      align-items: center;
      justify-content: center;
      height: 100%;
    }
    .readout {
      display: flex;
      justify-content: space-between;
      width: clamp(130px, 48dvh, 185px);
      font-family: monospace;
      font-size: 11px;
      color: #94a3b8;
      margin-bottom: 6px;
      letter-spacing: 0.3px;
    }
    .readout b {
      color: #ffffff;
      font-size: 12px;
    }
    .joystick-zone {
      position: relative;
      width: clamp(120px, 48dvh, 175px);
      height: clamp(120px, 48dvh, 175px);
      border-radius: 50%;
      background: radial-gradient(circle, rgba(255,255,255,0.03) 0%, rgba(16,20,30,0.85) 100%);
      border: 1.5px solid rgba(255, 255, 255, 0.18);
      box-shadow: 0 0 24px rgba(0, 0, 0, 0.8), inset 0 0 14px rgba(255, 255, 255, 0.03);
    }
    /* Crosshairs */
    .joystick-zone::before {
      content: '';
      position: absolute;
      top: 50%;
      left: 8%;
      right: 8%;
      height: 1px;
      background: rgba(255, 255, 255, 0.12);
      pointer-events: none;
    }
    .joystick-zone::after {
      content: '';
      position: absolute;
      left: 50%;
      top: 8%;
      bottom: 8%;
      width: 1px;
      background: rgba(255, 255, 255, 0.12);
      pointer-events: none;
    }
    .ring-inner {
      position: absolute;
      top: 50%;
      left: 50%;
      transform: translate(-50%, -50%);
      width: 52%;
      height: 52%;
      border-radius: 50%;
      border: 1px dashed rgba(255, 255, 255, 0.14);
      pointer-events: none;
    }
    .joystick-knob {
      position: absolute;
      top: 50%;
      left: 50%;
      width: clamp(38px, 15dvh, 54px);
      height: clamp(38px, 15dvh, 54px);
      transform: translate(-50%, -50%);
      border-radius: 50%;
      background: radial-gradient(circle at 35% 35%, #5c6473 0%, #272d38 70%, #161a22 100%);
      border: 2px solid rgba(255, 255, 255, 0.42);
      box-shadow: 0 4px 14px rgba(0, 0, 0, 0.75);
      pointer-events: none;
      will-change: transform;
    }
    .stick-label {
      margin-top: 6px;
      font-size: 10px;
      font-weight: 700;
      letter-spacing: 1.5px;
      color: #64748b;
      text-transform: uppercase;
    }
    /* Center Cockpit Column */
    .center-col {
      display: flex;
      flex-direction: column;
      align-items: center;
      justify-content: space-between;
      height: 100%;
      padding: 4px 6px;
      min-width: 135px;
    }
    .brand-box {
      display: flex;
      flex-direction: column;
      align-items: center;
      gap: 4px;
    }
    .brand {
      font-size: 14px;
      font-weight: 700;
      letter-spacing: 0.6px;
      color: #ffffff;
      display: flex;
      align-items: center;
      gap: 6px;
      white-space: nowrap;
    }
    .brand span { color: #10b981; }
    .status-badge {
      background: rgba(15, 23, 42, 0.8);
      border: 1px solid rgba(255, 255, 255, 0.14);
      border-radius: 8px;
      padding: 4px 12px;
      font-family: monospace;
      font-size: 11px;
      font-weight: 600;
      color: #ef4444;
      text-align: center;
    }
    .action-stack {
      display: flex;
      flex-direction: column;
      align-items: center;
      gap: 8px;
      width: 100%;
    }
    .btn-pill {
      width: 112px;
      height: 38px;
      border-radius: 999px;
      border: 1.5px solid rgba(255, 255, 255, 0.18);
      background: #171e2b;
      color: #e2e8f0;
      font-size: 12px;
      font-weight: 700;
      letter-spacing: 1px;
      cursor: pointer;
      display: flex;
      align-items: center;
      justify-content: center;
      transition: transform 0.1s;
    }
    .btn-pill:active { transform: scale(0.94); }
    .btn-arm {
      background: rgba(16, 185, 129, 0.18);
      border-color: #10b981;
      color: #34d399;
      box-shadow: 0 0 14px rgba(16, 185, 129, 0.2);
    }
    .btn-disarm {
      background: rgba(239, 68, 68, 0.25);
      border-color: #ef4444;
      color: #fca5a5;
      box-shadow: 0 0 14px rgba(239, 68, 68, 0.25);
    }
    .sub-btns {
      display: flex;
      gap: 10px;
    }
    .btn-circle {
      width: 40px;
      height: 40px;
      border-radius: 50%;
      border: 1px solid rgba(255, 255, 255, 0.15);
      background: #141923;
      color: #cbd5e1;
      font-size: 10px;
      font-weight: 700;
      cursor: pointer;
      display: flex;
      align-items: center;
      justify-content: center;
    }
    .btn-circle:active { transform: scale(0.92); }
    .btn-kill {
      border-color: rgba(239, 68, 68, 0.5);
      color: #f87171;
      background: rgba(127, 29, 29, 0.25);
    }
  </style>
</head>
<body>
  <div class="cockpit">

    <!-- LEFT STICK: THRUST / YAW -->
    <div class="stick-col">
      <div class="readout">
        <span>THRUST: <b id="tVal">0%</b></span>
        <span>YAW: <b id="yVal">0°/s</b></span>
      </div>
      <div class="joystick-zone" id="lZone">
        <div class="ring-inner"></div>
        <div class="joystick-knob" id="lKnob"></div>
      </div>
      <div class="stick-label">Thrust / Yaw</div>
    </div>

    <!-- CENTER COCKPIT: STATUS & CONTROLS -->
    <div class="center-col">
      <div class="brand-box">
        <div class="brand"><span>▲</span> C3-Mini Drone</div>
        <div class="status-badge" id="netStatus">CONNECTING...</div>
      </div>

      <div class="action-stack">
        <button class="btn-pill btn-arm" id="armBtn" onclick="toggleArm()">ARM</button>
        <div class="sub-btns">
          <button class="btn-circle" onclick="calibrateGyro()" title="Calibrate Gyro">CAL</button>
          <button class="btn-circle btn-kill" onclick="emergencyStop()" title="Emergency Stop">KILL</button>
        </div>
      </div>

      <div style="font-size: 9px; color: #475569; font-family: monospace;">192.168.4.1</div>
    </div>

    <!-- RIGHT STICK: ROLL / PITCH -->
    <div class="stick-col">
      <div class="readout">
        <span>ROLL: <b id="rVal">0°</b></span>
        <span>PITCH: <b id="pVal">0°</b></span>
      </div>
      <div class="joystick-zone" id="rZone">
        <div class="ring-inner"></div>
        <div class="joystick-knob" id="rKnob"></div>
      </div>
      <div class="stick-label">Roll / Pitch</div>
    </div>

  </div>

  <script>
    let ws = null;
    let isArmed = false;
    let thrust = 0, yaw = 0, pitch = 0, roll = 0;

    const lZone = document.getElementById('lZone'), lKnob = document.getElementById('lKnob');
    const rZone = document.getElementById('rZone'), rKnob = document.getElementById('rKnob');
    const tVal = document.getElementById('tVal'), yVal = document.getElementById('yVal');
    const pVal = document.getElementById('pVal'), rVal = document.getElementById('rVal');
    const armBtn = document.getElementById('armBtn'), netStatus = document.getElementById('netStatus');

    let lId = null, rId = null;

    function getMaxR(zone, knob) {
      return Math.max(20, (zone.clientWidth - knob.offsetWidth) / 2);
    }

    function setKnobPos(knob, dx, dy) {
      knob.style.transform = `translate(calc(-50% + ${dx}px), calc(-50% + ${dy}px))`;
    }

    function initWS() {
      ws = new WebSocket('ws://' + window.location.hostname + ':81/');
      ws.onopen = () => {
        netStatus.innerText = "CONNECTED";
        netStatus.style.color = "#10b981";
        netStatus.style.borderColor = "rgba(16, 185, 129, 0.35)";
      };
      ws.onclose = () => {
        netStatus.innerText = "DISCONNECTED";
        netStatus.style.color = "#ef4444";
        netStatus.style.borderColor = "rgba(239, 68, 68, 0.35)";
        setTimeout(initWS, 1000);
      };
    }
    initWS();

    function sendCmd() {
      if (ws && ws.readyState === WebSocket.OPEN) {
        ws.send(JSON.stringify({ t: thrust, y: yaw, p: pitch, r: roll, a: isArmed ? 1 : 0 }));
      }
    }
    setInterval(sendCmd, 30);

    function toggleArm() {
      if (!isArmed && thrust > 5) {
        alert("Safety: Lower Thrust to 0% before Arming!");
        return;
      }
      isArmed = !isArmed;
      if (isArmed) {
        armBtn.innerText = "DISARM";
        armBtn.className = "btn-pill btn-disarm";
      } else {
        armBtn.innerText = "ARM";
        armBtn.className = "btn-pill btn-arm";
        thrust = 0;
        tVal.innerText = "0%";
        setKnobPos(lKnob, 0, getMaxR(lZone, lKnob));
      }
      sendCmd();
    }

    function emergencyStop() {
      isArmed = false;
      thrust = 0;
      tVal.innerText = "0%";
      armBtn.innerText = "ARM";
      armBtn.className = "btn-pill btn-arm";
      setKnobPos(lKnob, 0, getMaxR(lZone, lKnob));
      sendCmd();
    }

    function calibrateGyro() {
      if (isArmed) {
        alert("Disarm the drone before calibrating!");
        return;
      }
      if (ws && ws.readyState === WebSocket.OPEN) {
        ws.send(JSON.stringify({ calib: 1 }));
      }
    }

    function getCenter(el) {
      const rect = el.getBoundingClientRect();
      return { x: rect.left + rect.width / 2, y: rect.top + rect.height / 2 };
    }

    // Left Stick (Thrust + Yaw)
    lZone.addEventListener('touchstart', (e) => {
      e.preventDefault();
      for (let t of e.changedTouches) {
        if (lId === null) { lId = t.identifier; handleLeft(t); }
      }
    }, { passive: false });

    lZone.addEventListener('touchmove', (e) => {
      e.preventDefault();
      for (let t of e.touches) {
        if (t.identifier === lId) handleLeft(t);
      }
    }, { passive: false });

    function resetLeft() {
      lId = null;
      yaw = 0;
      yVal.innerText = '0°/s';
      const maxR = getMaxR(lZone, lKnob);
      const curY = (1 - (thrust / 100)) * (maxR * 2) - maxR;
      setKnobPos(lKnob, 0, isArmed ? curY : maxR);
    }
    lZone.addEventListener('touchend', (e) => {
      for (let t of e.changedTouches) { if (t.identifier === lId) resetLeft(); }
    });
    lZone.addEventListener('touchcancel', resetLeft);

    function handleLeft(t) {
      const c = getCenter(lZone);
      const maxR = getMaxR(lZone, lKnob);
      let dx = t.clientX - c.x, dy = t.clientY - c.y;
      const dist = Math.hypot(dx, dy);
      if (dist > maxR) { dx = (dx / dist) * maxR; dy = (dy / dist) * maxR; }
      setKnobPos(lKnob, dx, dy);
      yaw = Math.round((dx / maxR) * 100);
      yVal.innerText = `${yaw}°/s`;
      thrust = Math.round(((maxR - dy) / (2 * maxR)) * 100);
      thrust = Math.min(100, Math.max(0, thrust));
      tVal.innerText = `${thrust}%`;
    }

    // Right Stick (Roll + Pitch)
    rZone.addEventListener('touchstart', (e) => {
      e.preventDefault();
      for (let t of e.changedTouches) {
        if (rId === null) { rId = t.identifier; handleRight(t); }
      }
    }, { passive: false });

    rZone.addEventListener('touchmove', (e) => {
      e.preventDefault();
      for (let t of e.touches) {
        if (t.identifier === rId) handleRight(t);
      }
    }, { passive: false });

    function resetRight() {
      rId = null;
      pitch = 0;
      roll = 0;
      pVal.innerText = '0°';
      rVal.innerText = '0°';
      setKnobPos(rKnob, 0, 0);
    }
    rZone.addEventListener('touchend', (e) => {
      for (let t of e.changedTouches) { if (t.identifier === rId) resetRight(); }
    });
    rZone.addEventListener('touchcancel', resetRight);

    function handleRight(t) {
      const c = getCenter(rZone);
      const maxR = getMaxR(rZone, rKnob);
      let dx = t.clientX - c.x, dy = t.clientY - c.y;
      const dist = Math.hypot(dx, dy);
      if (dist > maxR) { dx = (dx / dist) * maxR; dy = (dy / dist) * maxR; }
      setKnobPos(rKnob, dx, dy);
      roll = Math.round((dx / maxR) * 20);
      rVal.innerText = `${roll}°`;
      pitch = Math.round((-dy / maxR) * 20);
      pVal.innerText = `${pitch}°`;
    }

    // Initialize stick positions cleanly on load & orientation change
    function initPositions() {
      setKnobPos(lKnob, 0, getMaxR(lZone, lKnob));
      setKnobPos(rKnob, 0, 0);
    }
    window.addEventListener('resize', initPositions);
    initPositions();
  </script>
</body>
</html>
)rawliteral";

// --- WebSocket Event Handler ---
void webSocketEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t length) {
  if (type == WStype_CONNECTED) {
    lastPacketTime = millis();
    Serial.printf("[WS] Client #%u connected\n", num);
  }
  else if (type == WStype_DISCONNECTED) {
    Serial.printf("[WS] Client #%u disconnected\n", num);
    isArmed = false; // Disarm on client drop
  }
  else if (type == WStype_TEXT) {
    lastPacketTime = millis();
    StaticJsonDocument<256> doc;
    DeserializationError error = deserializeJson(doc, payload);
    if (!error) {
      if (doc.containsKey("calib")) {
        if (!isArmed) {
          Serial.println("Re-calibrating gyro...");
          mpu.calcOffsets();
          Serial.println("Gyro calibration complete!");
        }
        return;
      }
      targetThrust = map(constrain((int)(doc["t"] | 0), 0, 100), 0, 100, 0, 255);
      targetYaw    = doc["y"] | 0;
      targetPitch  = doc["p"] | 0;
      targetRoll   = doc["r"] | 0;
      isArmed      = (doc["a"] | 0) == 1;
    }
  }
}

// --- Motor Output Helper ---
void writeMotors(int m1, int m2, int m3, int m4) {
  m1 = constrain(m1, 0, 255);
  m2 = constrain(m2, 0, 255);
  m3 = constrain(m3, 0, 255);
  m4 = constrain(m4, 0, 255);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(MOTOR_M1_PIN, m1);
  ledcWrite(MOTOR_M2_PIN, m2);
  ledcWrite(MOTOR_M3_PIN, m3);
  ledcWrite(MOTOR_M4_PIN, m4);
#else
  ledcWrite(0, m1);
  ledcWrite(1, m2);
  ledcWrite(2, m3);
  ledcWrite(3, m4);
#endif
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n--- Starting ESP32-C3 Flight Controller ---");

  // 1. Setup Motor PWM Channels FIRST (Safety: motors locked at 0)
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttach(MOTOR_M1_PIN, PWM_FREQ, PWM_RES);
  ledcAttach(MOTOR_M2_PIN, PWM_FREQ, PWM_RES);
  ledcAttach(MOTOR_M3_PIN, PWM_FREQ, PWM_RES);
  ledcAttach(MOTOR_M4_PIN, PWM_FREQ, PWM_RES);
#else
  ledcSetup(0, PWM_FREQ, PWM_RES);
  ledcSetup(1, PWM_FREQ, PWM_RES);
  ledcSetup(2, PWM_FREQ, PWM_RES);
  ledcSetup(3, PWM_FREQ, PWM_RES);

  ledcAttachPin(MOTOR_M1_PIN, 0);
  ledcAttachPin(MOTOR_M2_PIN, 1);
  ledcAttachPin(MOTOR_M3_PIN, 2);
  ledcAttachPin(MOTOR_M4_PIN, 3);
#endif
  writeMotors(0, 0, 0, 0);

  // 2. Check & Calibrate MPU-6050 FIRST (before starting Wi-Fi)
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000); // 400kHz fast I2C mode

  byte status = mpu.begin();
  Serial.print("MPU-6050 status: ");
  Serial.println(status);
  while (status != 0) {
    Serial.println("MPU-6050 connection failed! Check SDA(GPIO8) & SCL(GPIO9) wires.");
    delay(1000);
    status = mpu.begin();
  }

  Serial.println("Calculating MPU-6050 offsets. Keep drone still on flat surface...");
  mpu.calcOffsets();
  Serial.println("MPU-6050 calibration complete!");

  // 3. Setup Wi-Fi Access Point & Web Server ONLY AFTER MPU-6050 is ready
  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssid, password);
  Serial.print("Access Point started! SSID: ");
  Serial.println(ssid);
  Serial.print("Connect phone and open browser at: http://");
  Serial.println(WiFi.softAPIP());

  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", INDEX_HTML);
  });
  server.begin();

  webSocket.begin();
  webSocket.onEvent(webSocketEvent);

  lastLoopTime = micros();
  lastPacketTime = millis();
}

void loop() {
  server.handleClient();
  webSocket.loop();

  // Failsafe Check: If no packet received from phone for > 1000ms, immediately DISARM!
  if (millis() - lastPacketTime > FAILSAFE_TIMEOUT_MS) {
    if (isArmed) {
      Serial.println("[FAILSAFE] Signal lost! Disarming motors immediately.");
      isArmed = false;
    }
  }

  // --- High-Speed 200Hz Flight Stabilization Loop (every 5000us) ---
  unsigned long currentMicros = micros();
  if (currentMicros - lastLoopTime >= LOOP_INTERVAL_US) {
    float dt = (currentMicros - lastLoopTime) / 1000000.0f;
    lastLoopTime = currentMicros;
    if (dt <= 0.0f || dt > 0.05f) dt = 0.005f;

    // Read IMU angles via complementary filter
    mpu.update();
    float actualPitch   = mpu.getAngleY(); // Angle in degrees
    float actualRoll    = mpu.getAngleX();
    float actualYawRate = mpu.getGyroZ();  // Angular rate in deg/sec

    // If disarmed or throttle zero, kill motors and reset PID integrals
    if (!isArmed || targetThrust < 10) {
      writeMotors(0, 0, 0, 0);
      integralPitch = 0;
      integralRoll  = 0;
      integralYaw   = 0;
      prevErrorPitch = 0;
      prevErrorRoll  = 0;
      prevErrorYaw   = 0;
      return;
    }

    // --- PID Calculations ---
    // 1. Pitch PID
    float errorPitch = targetPitch - actualPitch;
    integralPitch += errorPitch * dt;
    integralPitch = constrain(integralPitch, -50.0f, 50.0f);
    float derivativePitch = (errorPitch - prevErrorPitch) / dt;
    prevErrorPitch = errorPitch;
    float pidPitch = (Kp_pitch * errorPitch) + (Ki_pitch * integralPitch) + (Kd_pitch * derivativePitch);

    // 2. Roll PID
    float errorRoll = targetRoll - actualRoll;
    integralRoll += errorRoll * dt;
    integralRoll = constrain(integralRoll, -50.0f, 50.0f);
    float derivativeRoll = (errorRoll - prevErrorRoll) / dt;
    prevErrorRoll = errorRoll;
    float pidRoll = (Kp_roll * errorRoll) + (Ki_roll * integralRoll) + (Kd_roll * derivativeRoll);

    // 3. Yaw Rate PID
    float errorYaw = targetYaw - actualYawRate;
    integralYaw += errorYaw * dt;
    integralYaw = constrain(integralYaw, -30.0f, 30.0f);
    float derivativeYaw = (errorYaw - prevErrorYaw) / dt;
    prevErrorYaw = errorYaw;
    float pidYaw = (Kp_yaw * errorYaw) + (Ki_yaw * integralYaw) + (Kd_yaw * derivativeYaw);

    // --- Quadcopter X-Configuration Motor Mixing ---
    // M1 (Front-Left,  CW)
    // M2 (Front-Right, CCW)
    // M3 (Rear-Right,  CW)
    // M4 (Rear-Left,   CCW)
    int motor1 = targetThrust + pidPitch + pidRoll - pidYaw;
    int motor2 = targetThrust + pidPitch - pidRoll + pidYaw;
    int motor3 = targetThrust - pidPitch - pidRoll - pidYaw;
    int motor4 = targetThrust - pidPitch + pidRoll + pidYaw;

    writeMotors(motor1, motor2, motor3, motor4);
  }
}
