#include <AccelStepper.h>

const int PIN_1 = 2;   // IN1
const int PIN_2 = 3;   // IN2
const int PIN_3 = 4;   // IN3
const int PIN_4 = 5;   // IN4

const int V2_PIN_1 = 8;
const int V2_PIN_2 = 9;
const int V2_PIN_3 = 10;
const int V2_PIN_4 = 11;

// Ordem exigida pela biblioteca: IN1, IN3, IN2, IN4
AccelStepper pan (AccelStepper::HALF4WIRE, PIN_1, PIN_3, PIN_2, PIN_4);
AccelStepper tilt (AccelStepper::HALF4WIRE, V2_PIN_1, V2_PIN_3, V2_PIN_2, V2_PIN_4);

void setup() {
  Serial.begin(115200);

  pan.setMaxSpeed(800);
  pan.setAcceleration(400);
  pan.setSpeed(600);
  pan.setCurrentPosition(0);
  pan.moveTo(4096);

  tilt.setMaxSpeed(800);
  tilt.setAcceleration(400);
  tilt.setSpeed(600);
  tilt.moveTo(4096);
}

void loop() {
  pan.run();
  tilt.run();

  if (Serial.available()) {
    String linha = Serial.readStringUntil('\n');

    long x, y;
    if (sscanf(linha.c_str(), "%ld,%ld", &x, &y) == 2) {
      pan.moveTo(pan.currentPosition() + x);
      tilt.moveTo(tilt.currentPosition() + y);
    }
  }


//  if (pan.distanceToGo() == 0) {
//     pan.moveTo(pan.currentPosition() == 0 ? 4096 : 0);
//   }
//   if (tilt.distanceToGo() == 0) {
//     tilt.moveTo(tilt.currentPosition() == 0 ? 4096 : 0);
//   }
}