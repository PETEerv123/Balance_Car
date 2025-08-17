#include "PinChangeInt.h"
#include "MsTimer2.h"
#include "BalanceCar.h"
#include "KalmanFilter.h"
#include "I2Cdev.h"
#include "MPU6050.h"
#include <Wire.h>

MPU6050 mpu;
BalanceCar balancecar;
KalmanFilter kalmanfilter;
int16_t ax, ay, az, gx, gy, gz;

#define IN1M 7
#define IN2M 6
#define IN3M 13
#define IN4M 12
#define PWMA 9
#define PWMB 10
#define STBY 8

#define PinA_left 2
#define PinA_right 4

float Voltage = 0;
int voltagepin = A0;
double Setpoint;
double Setpoints, Outputs = 0;
double kp = 38, ki = 0.0, kd = 0.58;
double kp_speed = 3.8, ki_speed = 0.11, kd_speed = 0.0;
double kp_turn = 28, ki_turn = 0, kd_turn = 0.29;
const double PID_Original[6] = {38, 0.0, 0.58, 4.0, 0.12, 0.0};
double setp0 = 0, dpwm = 0, dl = 0;
float value;

float Q;
float Angle_ax;
float Angle_ay;
float K1 = 0.05;
float angle0 = 0.00;

float Q_angle = 0.001, Q_gyro = 0.005;
float R_angle = 0.5, C_0 = 1;
float timeChange = 5;
float dt = timeChange * 0.001;

volatile long count_right = 0;
volatile long count_left = 0;
int speedcc = 0;

int lz = 0;
int rz = 0;
int rpluse = 0;
int lpluse = 0;
int sumam;

int turncount = 0;
float turnoutput = 0;

enum {
    enSTOP = 0,
    enRUN,
    enBACK,
    enLEFT,
    enRIGHT,
    enTLEFT,
    enTRIGHT
} enCarState;

int incomingByte = 0;
String inputString = "";
boolean newLineReceived = false;
boolean startBit = false;
int g_carstate = enSTOP;
String returntemp = "";
boolean g_autoup = false;
int g_uptimes = 5000;

int front = 0;
int back = 0;
int turnl = 0;
int turnr = 0;
int spinl = 0;
int spinr = 0;
int bluetoothvalue;

void Code_left() {
    count_left++;
}

void Code_right() {
    count_right++;
}
void countpluse() {
    lz = count_left;
    rz = count_right;

    count_left = 0;
    count_right = 0;

    lpluse = lz;
    rpluse = rz;

    if ((balancecar.pwm1 < 0) && (balancecar.pwm2 < 0)) {
        rpluse = -rpluse;
        lpluse = -lpluse;
    } else if ((balancecar.pwm1 > 0) && (balancecar.pwm2 > 0)) {
        rpluse = rpluse;
        lpluse = lpluse;
    } else if ((balancecar.pwm1 < 0) && (balancecar.pwm2 > 0)) {
        rpluse = rpluse;
        lpluse = -lpluse;
    } else if ((balancecar.pwm1 > 0) && (balancecar.pwm2 < 0)) {
        rpluse = -rpluse;
        lpluse = lpluse;
    }

    balancecar.stopr += rpluse;
    balancecar.stopl += lpluse;

    balancecar.pulseright += rpluse;
    balancecar.pulseleft += lpluse;
    sumam = balancecar.pulseright + balancecar.pulseleft;
}
void angleout() {
    balancecar.angleoutput = kp * (kalmanfilter.angle + angle0) + kd * kalmanfilter.Gyro_x;
}
void inter() {
    sei();
    countpluse();
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    kalmanfilter.Angletest(ax, ay, az, gx, gy, gz, dt, Q_angle, Q_gyro, R_angle, C_0, K1);
    angleout();

    speedcc++;
    if (speedcc >= 8) {
        Outputs = balancecar.speedpiout(kp_speed, ki_speed, kd_speed, front, back, setp0);
        speedcc = 0;
    }
    turncount++;
    if (turncount > 4) {
        turnoutput = balancecar.turnspin(turnl, turnr, spinl, spinr, kp_turn, kd_turn, kalmanfilter.Gyro_z);
        turncount = 0;
    }
    balancecar.pwma(Outputs, turnoutput, kalmanfilter.angle, kalmanfilter.angle6, turnl, turnr, spinl, spinr, front, back, kalmanfilter.accelz, IN1M, IN2M, IN3M, IN4M, PWMA, PWMB);
}
void setup() {
    pinMode(IN1M, OUTPUT);
    pinMode(IN2M, OUTPUT);
    pinMode(IN3M, OUTPUT);
    pinMode(IN4M, OUTPUT);
    pinMode(PWMA, OUTPUT);
    pinMode(PWMB, OUTPUT);
    pinMode(STBY, OUTPUT);

    digitalWrite(IN1M, 0);
    digitalWrite(IN2M, 1);
    digitalWrite(IN3M, 1);
    digitalWrite(IN4M, 0);
    digitalWrite(STBY, 1);
    analogWrite(PWMA, 0);
    analogWrite(PWMB, 0);

    pinMode(PinA_left, INPUT);
    pinMode(PinA_right, INPUT);

    Wire.begin();
    Serial.begin(115200);
    mpu.initialize();
    balancecar.pwm1 = 0;
    balancecar.pwm2 = 0;
    attachInterrupt(0, Code_left, Fallen);
    attachPinChangeInterrupt(PinA_right, Code_right, CHANGE);
    Serial.println("Initializing MPU6050...");
  if(mpu.testConnection() ==  false){
    Serial.println("MPU6050 connection failed");
    while(true);
  }
  else{
    Serial.println("MPU6050 connection successful");
  }
}

void loop() {
  // put your main code here, to run repeatedly:

}
