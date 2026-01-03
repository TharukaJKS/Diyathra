#include <Arduino.h>

/*
 * 8-Thruster Vector ROV - Autonomous 15s Run
 * Features: Kalman Velocity, Gyro Stabilization (Roll/Pitch), Mag Heading Lock
 */

#include <Servo.h>
#include <Wire.h>
#include <MPU6050_light.h>
#include <QMC5883LCompass.h>
#include <SimpleKalmanFilter.h>

// --- CONFIGURATION ---

// 1. PIN MAPPING (Check your wiring!)
// Horizontal Motors (Blue in your diagram)
#define PIN_H_FL 2  // Front Left
#define PIN_H_FR 3  // Front Right
#define PIN_H_RL 4  // Rear Left
#define PIN_H_RR 5  // Rear Right

// Vertical Motors (Red in your diagram)
#define PIN_V_FL 6
#define PIN_V_FR 7
#define PIN_V_RL 8
#define PIN_V_RR 9

// 2. TUNING (PID Gains)
// Forward Velocity PID
float vel_Kp = 80.0, vel_Ki = 2.0, vel_Kd = 5.0;

// Heading (Yaw) PID - Keeps it straight
float yaw_Kp = 10.0, yaw_Ki = 0.0, yaw_Kd = 0.5;

// Stability (Pitch/Roll) PID - Keeps it flat
float stab_Kp = 20.0, stab_Kd = 1.5; 

// Kalman Filter Settings (Meas uncertainty, Est uncertainty, Noise)
SimpleKalmanFilter kf(2, 2, 0.01);

// Objects
Servo hFL, hFR, hRL, hRR;
Servo vFL, vFR, vRL, vRR;
MPU6050 mpu(Wire);
QMC5883LCompass compass;

// Global Variables
int neutrals[8] = {1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500};
float targetHeading = 0;
float velocityEstimate = 0;
unsigned long prevTime;

void setup() {
  Serial.begin(9600);
  Wire.begin();
  
  // Attach Motors
  hFL.attach(PIN_H_FL); hFR.attach(PIN_H_FR);
  hRL.attach(PIN_H_RL); hRR.attach(PIN_H_RR);
  vFL.attach(PIN_V_FL); vFR.attach(PIN_V_FR);
  vRL.attach(PIN_V_RL); vRR.attach(PIN_V_RR);

  // Arm ESCs
  Serial.println("Arming...");
  writeMotors(0, 0, 0, 0, 0, 0); // Send all 0s (Neutrals)
  delay(3000);

  // Init MPU6050
  mpu.begin();
  Serial.println("Calibrating Gyro (Keep Level)...");
  delay(500);
  mpu.calcOffsets();
  
  // Init Magnetometer
  compass.init();
  compass.setCalibration(-1000, 1000, -1000, 1000, -1000, 1000); // Dummy calib - YOU MUST CALIBRATE THIS
  
  Serial.println("Ready. Send 'G' to Go.");
}

void loop() {
  // We only run the mission when command is received
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'G') {
      runMission15s();
    }
  }
}

// --- MAIN MISSION LOOP ---
void runMission15s() {
  Serial.println("Mission Start: 15 Seconds Forward");
  
  // 1. Lock current heading as the target
  compass.read();
  targetHeading = compass.getAzimuth(); 
  
  // 2. Reset timers and state
  velocityEstimate = 0;
  prevTime = millis();
  unsigned long startMission = millis();
  
  // PID Error sums
  float velIntegral = 0, prevVelErr = 0;
  float prevYawErr = 0;
  
  bool missionRunning = true;

  while(missionRunning) {
    unsigned long currTime = millis();
    float dt = (currTime - prevTime) / 1000.0;
    if(dt < 0.005) dt = 0.005; // Safety

    // Check Time limit (15s)
    if (currTime - startMission > 15000) {
      missionRunning = false;
      break;
    }

    // --- SENSOR FUSION ---
    mpu.update();
    compass.read();
    
    // A. Kalman Velocity Estimate
    float rawAcc = mpu.getAccX() * 9.81; // Assuming X is forward
    float cleanAcc = kf.updateEstimate(rawAcc);
    
    // Deadband
    if(abs(cleanAcc) < 0.05) cleanAcc = 0;
    
    velocityEstimate += cleanAcc * dt;

    // --- PID CALCULATIONS ---

    // 1. Velocity PID (Target: 0.5 m/s constant)
    float velError = 0.5 - velocityEstimate;
    velIntegral += velError * dt;
    float velDeriv = (velError - prevVelErr) / dt;
    float fwdOutput = (vel_Kp * velError) + (vel_Ki * velIntegral) + (vel_Kd * velDeriv);
    
    // 2. Heading PID (Yaw)
    float currentHeading = compass.getAzimuth();
    float yawError = targetHeading - currentHeading;
    
    // Fix 360 wrap-around (e.g. 359 to 1 is diff of 2, not 358)
    if (yawError > 180) yawError -= 360;
    if (yawError < -180) yawError += 360;
    
    float yawOutput = (yaw_Kp * yawError) + (yaw_Kd * ((yawError - prevYawErr)/dt));

    // 3. Stability PIDs (Pitch & Roll) - Target is 0 (Level)
    float pitchErr = 0 - mpu.getAngleY(); // Check orientation!
    float rollErr  = 0 - mpu.getAngleX();
    
    float pitchOutput = stab_Kp * pitchErr; // Simple PD is usually enough for stab
    float rollOutput  = stab_Kp * rollErr;

    // --- MIXER ---
    // Combine forces for specific motors
    
    // Pass the calculated forces to the mixer
    writeMotors(fwdOutput, yawOutput, 0, 0, pitchOutput, rollOutput); // 0 strafe, 0 heave

    // Update History
    prevVelErr = velError;
    prevYawErr = yawError;
    prevTime = currTime;
    
    delay(20); // 50Hz Loop
  }

  // STOP
  writeMotors(0, 0, 0, 0, 0, 0);
  Serial.println("Mission Complete.");
}

/* * THE MIXER
 * Converts logical forces (Forward, Yaw, Pitch...) into physical motor PWMs
 * Based on BlueROV2 / Vector 8 Config
 */
void writeMotors(float fwd, float yaw, float strafe, float heave, float pitch, float roll) {
  
  // --- HORIZONTAL MIXING (Blue Thrusters) ---
  // Layout: X-Configuration
  // FL adds thrust, adds Yaw (turns right), adds strafe (moves right)
  // Signs depend heavily on prop direction (CW/CCW) - TUNE THESE!
  
  int pwm_H_FL = neutrals[0] + fwd + yaw + strafe;
  int pwm_H_FR = neutrals[1] + fwd - yaw - strafe;
  int pwm_H_RL = neutrals[2] + fwd - yaw + strafe; 
  int pwm_H_RR = neutrals[3] + fwd + yaw - strafe;

  // --- VERTICAL MIXING (Red Thrusters) ---
  // FL: Front Left
  int pwm_V_FL = neutrals[4] + heave + pitch + roll; 
  int pwm_V_FR = neutrals[5] + heave + pitch - roll;
  int pwm_V_RL = neutrals[6] + heave - pitch + roll;
  int pwm_V_RR = neutrals[7] + heave - pitch - roll;

  // Constrain and Write
  hFL.writeMicroseconds(constrain(pwm_H_FL, 1100, 1900));
  hFR.writeMicroseconds(constrain(pwm_H_FR, 1100, 1900));
  hRL.writeMicroseconds(constrain(pwm_H_RL, 1100, 1900));
  hRR.writeMicroseconds(constrain(pwm_H_RR, 1100, 1900));

  vFL.writeMicroseconds(constrain(pwm_V_FL, 1100, 1900));
  vFR.writeMicroseconds(constrain(pwm_V_FR, 1100, 1900));
  vRL.writeMicroseconds(constrain(pwm_V_RL, 1100, 1900));
  vRR.writeMicroseconds(constrain(pwm_V_RR, 1100, 1900));
}