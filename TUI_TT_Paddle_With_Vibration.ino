
#include <Wire.h>
#include <I2Cdev.h>
#include <MPU6050.h>
#include <Mouse.h>

MPU6050 mpu;
int16_t ax, ay, az, gx, gy, gz;

// --- Calibration ---
long gx_offset = 0, gz_offset = 0;

// --- Tuning ---
const int   DEADZONE    = 800;
const float SENSITIVITY = 500.0;
const float SMOOTHING   = 0.25;

float smooth_vx = 0, smooth_vy = 0;

// --- Vibration ---
const int     MOTOR_PIN    = 9;
const int     SHAKE_THRESH = 4000;  // accel delta for flick
const int     TILT_THRESH  = 12000;  // sustained tilt
const int     VIB_SHORT    = 20;     // ms
const int     VIB_LONG     = 150;    // ms
unsigned long vib_until    = 0;
int16_t       prev_ax = 0, prev_ay = 0;

void vibrate(int duration_ms, int strength = 255) {
  analogWrite(MOTOR_PIN, strength);
  vib_until = millis() + duration_ms;
}

void calibrate(int samples = 500) {
  long sx = 0, sz = 0;
  for (int i = 0; i < samples; i++) {
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    sx += gx;
    sz += gz;
    delay(3);
  }
  gx_offset = sx / samples;
  gz_offset = sz / samples;
  Serial.print("Offsets — gx: "); Serial.print(gx_offset);
  Serial.print("  gz: ");         Serial.println(gz_offset);
}

void setup() {
  Serial.begin(9600);
  Wire.begin();
  mpu.initialize();
  if (!mpu.testConnection()) { while (1); }

  pinMode(MOTOR_PIN, OUTPUT);
  analogWrite(MOTOR_PIN, 0);

  // Startup confirmation buzz
  vibrate(100); delay(150);
  vibrate(100); delay(150);

  Serial.println("Keep sensor STILL for calibration...");
  delay(1000);
  calibrate();
  Serial.println("Done. Move!");

  // Ready buzz
  vibrate(300);
  delay(400);

  Mouse.begin();
}

void loop() {
  // Stop motor when timer expires (non-blocking)
  if (millis() > vib_until) {
    analogWrite(MOTOR_PIN, 0);
  }

  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  // --- Gesture detection ---
  int16_t dax = ax - prev_ax;
  int16_t day = ay - prev_ay;
  int flick = abs(dax) + abs(day);

  if (flick > SHAKE_THRESH) {
    vibrate(VIB_SHORT, 200);           // soft short buzz
    Serial.println("GESTURE: flick");
  } else if (abs(ax) > TILT_THRESH || abs(ay) > TILT_THRESH) {                                                                                // strong long buzz
    Serial.println("GESTURE: tilt");                                  
  }

  prev_ax = ax;
  prev_ay = ay;

  // --- Mouse movement (unchanged) ---
  long rx = gx - gx_offset;
  long rz = gz - gz_offset;

  if (abs(rx) < DEADZONE) rx = 0;
  if (abs(rz) < DEADZONE) rz = 0;

  float raw_vx =  (float)rx / SENSITIVITY;
  float raw_vy =  (float)rz / SENSITIVITY;

  smooth_vx = SMOOTHING * raw_vx + (1.0 - SMOOTHING) * smooth_vx;
  smooth_vy = SMOOTHING * raw_vy + (1.0 - SMOOTHING) * smooth_vy;

  int move_x = (int)smooth_vx;
  int move_y = (int)smooth_vy;

  if (move_x != 0 || move_y != 0) {
    Mouse.move(move_x, move_y, 0);
  }

  Serial.print("rx="); Serial.print(rx);
  Serial.print(" rz="); Serial.print(rz);
  Serial.print(" | vx="); Serial.print(move_x);
  Serial.print(" vy="); Serial.println(move_y);

  delay(10);
}