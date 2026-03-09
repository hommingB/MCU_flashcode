// #include <Arduino.h>
// #define BLYNK_PRINT Serial

// /* Fill in information from Blynk Device Info here */
// #define BLYNK_TEMPLATE_ID "TMPL6M2y7x92g"
// #define BLYNK_TEMPLATE_NAME "ESPWIFI"
// #define BLYNK_AUTH_TOKEN "3lh14UpEIrYr03duc50yOLMdROTOUF5t"

// #include <WiFi.h>
// #include <WiFiClient.h>
// #include <BlynkSimpleEsp32.h>

// // Your WiFi credentials.
// // Set password to "" for open networks.
// char ssid[] = "Hoang Thien";
// char pass[] = "thien2021";

// WidgetLED LED1(V4);
// WidgetLED LED2(V5);
// WidgetLED LED3(V6);
// WidgetLED LED4(V7);


// BLYNK_WRITE(V0){
//   int value = param.asInt();
//   if(value){
//     digitalWrite(4, LOW);
//     LED1.on();
//     Serial.println("LED on V4: on"); 
//   } else {
//     digitalWrite(4, HIGH);
//     LED1.off();
//     Serial.println("LED on V4: off");
//   }
// }

// BLYNK_WRITE(V1){
//   int value = param.asInt();
//   if(value){
//     digitalWrite(5, LOW);
//     LED2.on();
//     Serial.println("LED on V5: on"); 
//   } else {
//     digitalWrite(5, HIGH);
//     LED2.off();
//     Serial.println("LED on V5: off");
//   }
// }

// BLYNK_WRITE(V2){
//   int value = param.asInt();
//   if(value){
//     digitalWrite(6, LOW);
//     LED3.on();
//     Serial.println("LED on V6: on"); 
//   } else {
//     digitalWrite(6, HIGH);
//     LED3.off();
//     Serial.println("LED on V6: off");
//   }
// }

// BLYNK_WRITE(V3){
//   int value = param.asInt();
//   if(value){
//     digitalWrite(7, LOW);
//     LED4.on();
//     Serial.println("LED on V7: on"); 
//   } else {
//     digitalWrite(7, HIGH);
//     LED4.off();
//     Serial.println("LED on V7: off");
//   }
// }

// void setup()
// {
//   pinMode(4, OUTPUT);
//   digitalWrite(4, HIGH); //HIGH = tat, LOW = sang
//   pinMode(5, OUTPUT);
//   digitalWrite(5, HIGH); //HIGH = tat, LOW = sang
//   pinMode(6, OUTPUT);
//   digitalWrite(6, HIGH); //HIGH = tat, LOW = sang
//   pinMode(7, OUTPUT);
//   digitalWrite(7, HIGH); //HIGH = tat, LOW = sang
//   // Debug console
//   Serial.begin(9600);
//   Blynk.begin(BLYNK_AUTH_TOKEN, ssid, pass);
// }

// void loop()
// {
//   Blynk.run();
// }

// ----- Simple motor/encoder simulation -----
/**
 * ESP32-C3 DevKitM-1  —  Binary Serial Motor Controller
 * ======================================================
 * For use with the ros2_control esp32_hardware plugin (NOT micro-ROS).
 *
 * Protocol (see esp32_protocol.hpp):
 *   PC → ESP32 : CMD_SET_VEL  [float32 left_vel, float32 right_vel]  (rad/s)
 *                CMD_STOP
 *                CMD_PING
 *   ESP32 → PC : CMD_STATE    [float32 left_pos, float32 right_pos,
 *                               float32 left_vel, float32 right_vel]
 *                CMD_PONG     (reply to CMD_PING — also sends CMD_STATE)
 *
 * ── Pin assignments ──────────────────────────────────────────────────────────
 *   Motor 0 (LEFT)  : RPWM=2,  LPWM=3,  EN=4,  ENC_A=5,  ENC_B=6
 *   Motor 1 (RIGHT) : RPWM=7,  LPWM=8,  EN=9,  ENC_A=10, ENC_B=20
 * ─────────────────────────────────────────────────────────────────────────────
 */

#include <Arduino.h>
#include <math.h>

// ============================================================
//  PROTOCOL  (inline — copy of esp32_protocol.hpp for Arduino)
// ============================================================
static const uint8_t PROTO_START  = 0xAA;
static const uint8_t CMD_SET_VEL  = 0x01;
static const uint8_t CMD_STOP     = 0x02;
static const uint8_t CMD_PING     = 0x03;
static const uint8_t CMD_STATE    = 0x10;
static const uint8_t CMD_PONG     = 0x13;
static const uint8_t CMD_ERR      = 0xFF;

static const int PAYLOAD_SET_VEL  = 8;
static const int PAYLOAD_STATE    = 16;

uint8_t proto_checksum(uint8_t cmd, const uint8_t* buf, int len) {
    uint8_t c = cmd;
    if (buf) {
        for (int i = 0; i < len; i++) c ^= buf[i];
    }
    return c;
}
void pack_f32(uint8_t* b, float v) {
    uint32_t u; memcpy(&u, &v, 4);
    b[0]=u&0xFF; b[1]=(u>>8)&0xFF; b[2]=(u>>16)&0xFF; b[3]=(u>>24)&0xFF;
}
float unpack_f32(const uint8_t* b) {
    uint32_t u = (uint32_t)b[0]|((uint32_t)b[1]<<8)|((uint32_t)b[2]<<16)|((uint32_t)b[3]<<24);
    float v; memcpy(&v, &u, 4); return v;
}

// ============================================================
//  PIN DEFINITIONS  — edit to match your wiring
// ============================================================
struct MotorPins { int rpwm, lpwm, encA, encB; };
const MotorPins PIN[2] = {
    { 0,  1,  3,  10 },  // Motor 0 — LEFT
    { 18,  19,  6,  7 },  // Motor 1 — RIGHT
};

// ============================================================
//  CONFIGURATION
// ============================================================
const float TICKS_PER_REV    = 3584.0f;  // PPR × gear_ratio × 4 (quad)
const float TICKS_PER_RAD    = TICKS_PER_REV / (2.0f * M_PI);

const uint32_t CONTROL_MS    = 20;       // 50 Hz control loop
const float    DT            = CONTROL_MS / 1000.0f;

const float MAX_VEL          = 18.18f;    // rad/s
const float MAX_ACCEL        = 12.0f;    // rad/s²

// PID gains — tune Kp first, then Ki, then Kd
// PID gains
const float KP               = 1.0f;
const float KI               = 0.35f;
const float KD               = 0.0f;
const float FF               = 0.75f;    
const float I_LIMIT          = 30.0f;

const int   PWM_FREQ         = 20000;    // Hz (above audible range)
const int   PWM_BITS         = 8;        // 0–255
const int   PWM_MAX          = 255;
const int   PWM_DEADBAND     = 18;       // overcome stiction

// ============================================================
//  MOTOR STATE
// ============================================================
struct Motor {
    volatile int32_t enc_ticks = 0;
    volatile bool    lastA = false, lastB = false;

    float vel_target = 0.0f;   // commanded  (rad/s)
    float vel_ramp   = 0.0f;   // after accel limit (rad/s)
    float vel_meas   = 0.0f;   // measured   (rad/s)
    float vel_filtered = 0.0f;
    float pos_rad    = 0.0f;   // integrated (rad)
    int32_t prev_ticks = 0;

    float pid_integral = 0.0f;
    float pid_prev_err = 0.0f;

    int pwm_ch_fwd = -1, pwm_ch_rev = -1;
};

Motor motors[2];

// ============================================================
//  QUADRATURE ENCODER ISRs
// ============================================================
static const int8_t QEM[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

void IRAM_ATTR enc_isr(int idx) {
    bool a = digitalRead(PIN[idx].encA);
    bool b = digitalRead(PIN[idx].encB);
    uint8_t lut = (motors[idx].lastA<<3)|(motors[idx].lastB<<2)|(a<<1)|b;
    motors[idx].enc_ticks += QEM[lut];
    motors[idx].lastA = a;
    motors[idx].lastB = b;
}
void IRAM_ATTR enc0_isr() { enc_isr(0); }
void IRAM_ATTR enc1_isr() { enc_isr(1); }

// ============================================================
//  PWM / BTS7960
// ============================================================
void setupMotor(int i) {
    int chF = i * 2, chR = i * 2 + 1;
    motors[i].pwm_ch_fwd = chF;
    motors[i].pwm_ch_rev = chR;
    ledcSetup(chF, PWM_FREQ, PWM_BITS);
    ledcSetup(chR, PWM_FREQ, PWM_BITS);
    ledcAttachPin(PIN[i].rpwm, chF);
    ledcAttachPin(PIN[i].lpwm, chR);
    // if (PIN[i].en >= 0) { pinMode(PIN[i].en, OUTPUT); digitalWrite(PIN[i].en, HIGH); }
}

void applyPWM(int i, int duty) {
    if (duty != 0 && abs(duty) < PWM_DEADBAND)
        duty = (duty > 0) ? PWM_DEADBAND : -PWM_DEADBAND;
    duty = constrain(duty, -PWM_MAX, PWM_MAX);
    int chF = motors[i].pwm_ch_fwd, chR = motors[i].pwm_ch_rev;
    if (duty >= 0) { ledcWrite(chF, duty);  ledcWrite(chR, 0); }
    else           { ledcWrite(chF, 0);     ledcWrite(chR, -duty); }
}

void stopAll() {
    for (int i = 0; i < 2; i++) {
        motors[i].vel_target = 0;
        motors[i].vel_ramp   = 0;
        motors[i].pid_integral = 0;
        ledcWrite(motors[i].pwm_ch_fwd, 0);
        ledcWrite(motors[i].pwm_ch_rev, 0);
    }
}

// ============================================================
//  PID CONTROL  (called every CONTROL_MS ms)
// ============================================================
void updateMotor(int i) {
    Motor& m = motors[i];

    // 1. Acceleration ramp
    float dv = m.vel_target - m.vel_ramp;
    float step = MAX_ACCEL * DT;
    m.vel_ramp += constrain(dv, -step, step);

    // 2. Velocity measurement
    noInterrupts();
    int32_t ticks_now = m.enc_ticks;
    interrupts();
    int32_t delta = ticks_now - m.prev_ticks;
    m.prev_ticks = ticks_now;
    m.vel_meas = (float)delta / (TICKS_PER_RAD * DT);

    // 3. Low-pass filter on velocity
    m.vel_filtered = 0.3f * m.vel_meas + 0.7f * m.vel_filtered;

    // 4. Integrate position using filtered velocity
    m.pos_rad += m.vel_filtered * DT;

    // 5. PID using filtered velocity
    float err = m.vel_ramp - m.vel_filtered;

    // Integral — reset when stopped to prevent windup
    if (fabsf(m.vel_ramp) > 0.1f) {
        m.pid_integral = constrain(m.pid_integral + err * DT, -I_LIMIT, I_LIMIT);
    } else {
        m.pid_integral = 0.0f;
    }

    float deriv = (err - m.pid_prev_err) / DT;
    m.pid_prev_err = err;

    // 6. Feed-forward + PID
    float ff_out  = FF * (m.vel_ramp / MAX_VEL) * PWM_MAX;
    float pid_out = (KP * err + KI * m.pid_integral + KD * deriv) / MAX_VEL * PWM_MAX;
    int pwm = (int)(ff_out + pid_out);
    pwm = constrain(pwm, -PWM_MAX, PWM_MAX);
    applyPWM(i,pwm);
}

// ============================================================
//  SERIAL PROTOCOL
// ============================================================

// Send a complete frame
void sendFrame(uint8_t cmd, const uint8_t* payload, int len) {
    uint8_t frame[32];
    frame[0] = PROTO_START;
    frame[1] = cmd;
    if (len > 0 && payload) memcpy(frame + 2, payload, len);
    // proto_checksum is safe with len=0 now, but guard anyway
    frame[2 + len] = proto_checksum(cmd, (len > 0 && payload) ? payload : nullptr, len);
    Serial.write(frame, 3 + len);
    // Serial.flush();  // wait until all bytes are transmitted before returning
}

void sendState() {
    uint8_t payload[PAYLOAD_STATE];
    pack_f32(payload + 0,  motors[0].pos_rad);
    pack_f32(payload + 4,  motors[1].pos_rad);
    pack_f32(payload + 8,  motors[0].vel_filtered); 
    pack_f32(payload + 12, motors[1].vel_filtered);
    sendFrame(CMD_STATE, payload, PAYLOAD_STATE);
}

// ── Frame receive state machine ──────────────────────────────
enum RxState { RX_IDLE, RX_CMD, RX_PAYLOAD, RX_CSUM };
RxState   rxState   = RX_IDLE;
uint8_t   rxCmd     = 0;
uint8_t   rxBuf[16];
int       rxExpected = 0;
int       rxCount    = 0;

void processFrame(uint8_t cmd, const uint8_t* payload) {
    switch (cmd) {
    case CMD_SET_VEL: {
        float l = unpack_f32(payload + 0);
        float r = unpack_f32(payload + 4);
        motors[0].vel_target = constrain(l, -MAX_VEL, MAX_VEL);
        motors[1].vel_target = constrain(r, -MAX_VEL, MAX_VEL);
        // No ACK for SET_VEL — saves round-trip time.
        // Plugin reads state on next read() call.
        break;
    }
    case CMD_STOP:
        stopAll();
        break;
    case CMD_PING:
        sendState();   // reply with STATE directly — no PONG
        break;
    default: {
        uint8_t err = 0x01;
        sendFrame(CMD_ERR, &err, 1);
        break;
    }
    }
}

void feedByte(uint8_t b) {
    switch (rxState) {
    case RX_IDLE:
        if (b == PROTO_START) rxState = RX_CMD;
        break;

    case RX_CMD:
        rxCmd = b;
        rxCount = 0;
        switch (b) {
            case CMD_SET_VEL: rxExpected = PAYLOAD_SET_VEL; break;
            case CMD_STOP:
            case CMD_PING:    rxExpected = 0;               break;
            default:          rxExpected = 0;               break;
        }
        rxState = (rxExpected > 0) ? RX_PAYLOAD : RX_CSUM;
        break;

    case RX_PAYLOAD:
        rxBuf[rxCount++] = b;
        if (rxCount >= rxExpected) rxState = RX_CSUM;
        break;

    case RX_CSUM: {
        uint8_t calc = proto_checksum(rxCmd, rxBuf, rxExpected);
        if (b == calc) processFrame(rxCmd, rxBuf);
        // If checksum mismatch, silently drop — PC will retry on timeout
        rxState = RX_IDLE;
        break;
    }
    }
}

// ============================================================
//  SETUP / LOOP
// ============================================================
void setup() {
    Serial.begin(921600);   // ← must match baud_rate in URDF <param>

    for (int i = 0; i < 2; i++) {
        setupMotor(i);
        pinMode(PIN[i].encA, INPUT_PULLUP);
        pinMode(PIN[i].encB, INPUT_PULLUP);
        motors[i].lastA = digitalRead(PIN[i].encA);
        motors[i].lastB = digitalRead(PIN[i].encB);
    }

    attachInterrupt(digitalPinToInterrupt(PIN[0].encA), enc0_isr, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN[0].encB), enc0_isr, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN[1].encA), enc1_isr, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN[1].encB), enc1_isr, CHANGE);

    stopAll();
}

unsigned long lastControlMs = 0;

void loop() {
    // Drain serial RX into the frame state machine
    while (Serial.available()) {
        feedByte((uint8_t)Serial.read());
    }

    // Control loop at CONTROL_MS rate
    unsigned long now = millis();
    if (now - lastControlMs >= CONTROL_MS) {
        lastControlMs = now;
        for (int i = 0; i < 2; i++) updateMotor(i);
        sendState();   // push STATE every cycle — plugin drains latest frame
    }

    // Safety watchdog — stop if no SET_VEL received for 500ms
    static unsigned long lastCmdMs = 0;
    // In processFrame CMD_SET_VEL: lastCmdMs = millis();
    if (millis() - lastCmdMs > 500 && lastCmdMs > 0) {
        stopAll();
    }
}
