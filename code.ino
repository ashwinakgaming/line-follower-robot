#ifndef cbi
#define cbi(sfr, bit) (_SFR_BYTE(sfr) &= ~_BV(bit))
#endif
#ifndef sbi
#define sbi(sfr, bit) (_SFR_BYTE(sfr) |= _BV(bit))
#endif

#define AIN1 4
#define BIN1 6
#define AIN2 3
#define BIN2 7
#define PWMA 9
#define PWMB 10

bool isBlackLine = 1;
unsigned int lineThickness = 15;
unsigned int numSensors = 7;

int P, D, I, previousError, PIDvalue;
double error;
int lsp, rsp;
int lfSpeed = 150;        // ← reduced from 150
int currentSpeed = 30;   // ← reduced from 30
int sensorWeight[7] = { 4, 2, 1, 0, -1, -2, -4 };
int activeSensors;
float Kp = 0.08;
float Kd = 0.15;
float Ki = 0;

int onLine = 1;
int minValues[7], maxValues[7], threshold[7], sensorValue[7], sensorArray[7];

void calibrate();
void readLine();
void linefollow();
void sharpTurn();
void uTurn();
void motor1run(int motorSpeed);
void motor2run(int motorSpeed);

void setup() {
  sbi(ADCSRA, ADPS2);
  cbi(ADCSRA, ADPS1);
  cbi(ADCSRA, ADPS0);

  Serial.begin(9600);

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(PWMB, OUTPUT);
  pinMode(11, INPUT_PULLUP);
  pinMode(12, INPUT_PULLUP);
  pinMode(13, OUTPUT);

  pinMode(5, OUTPUT);
  digitalWrite(5, HIGH);

  lineThickness = constrain(lineThickness, 10, 35);
  if (numSensors == 5) {
    sensorWeight[1] = 4;
    sensorWeight[5] = -4;
  }
}

void loop() {
  while (digitalRead(11)) {}
  delay(1000);
  calibrate();
  while (digitalRead(12)) {}
  delay(1000);

  while (1) {
    readLine();

    if (currentSpeed < lfSpeed) currentSpeed++;

    if (!onLine) {
      delay(50);
      readLine();
      if (!onLine) {
        uTurn();
        continue;
      }
    }

    if ((sensorArray[0] || sensorArray[1] || sensorArray[5] || sensorArray[6]) && !sensorArray[3]) {
      sharpTurn();
      continue;
    }

    if (onLine == 1) {
      linefollow();
      digitalWrite(13, HIGH);
    } else {
      digitalWrite(13, LOW);
      if (error > 0) {
        motor1run(-50);         // ← reduced from -50
        motor2run(lfSpeed);
      } else {
        motor1run(lfSpeed);
        motor2run(-50);         // ← reduced from -50
      }
    }
  }
}

void uTurn() {
  motor1run(-80);               // ← reduced from -80
  motor2run(80);                // ← reduced from 80

  while (!onLine) {
    readLine();
  }
}

void sharpTurn() {
  if ((sensorArray[0] || sensorArray[1]) && !sensorArray[3]) {
    motor1run(0);
    motor2run(95);              // ← reduced from 100
    while (!sensorArray[3]) {
      readLine();
    }
  }
  else if ((sensorArray[5] || sensorArray[6]) && !sensorArray[3]) {
    motor1run(95);              // ← reduced from 100
    motor2run(0);
    while (!sensorArray[3]) {
      readLine();
    }
  }
}

void linefollow() {
  error = 0;
  activeSensors = 0;

  if (numSensors == 7) {
    for (int i = 0; i < 7; i++) {
      error += sensorWeight[i] * sensorArray[i] * sensorValue[i];
      activeSensors += sensorArray[i];
    }
    error = error / activeSensors;
  }
  if (numSensors == 5) {
    for (int i = 1; i < 6; i++) {
      error += sensorWeight[i] * sensorArray[i] * sensorValue[i];
      activeSensors += sensorArray[i];
    }
    error = error / activeSensors;
  }

  P = error;
  I = I + error;
  D = error - previousError;

  PIDvalue = (Kp * P) + (Ki * I) + (Kd * D);
  previousError = error;

  lsp = currentSpeed - PIDvalue;
  rsp = currentSpeed + PIDvalue;

  lsp = constrain(lsp, 0, 255);   // ← capped at new lfSpeed
  rsp = constrain(rsp, 0, 255);   // ← capped at new lfSpeed

  motor1run(lsp);
  motor2run(rsp);
}

void calibrate() {
  for (int i = 0; i < 7; i++) {
    minValues[i] = analogRead(i);
    maxValues[i] = analogRead(i);
  }

  for (int i = 0; i < 10000; i++) {
    motor1run(50);
    motor2run(-50);

    for (int j = 0; j < 7; j++) {
      if (analogRead(j) < minValues[j]) minValues[j] = analogRead(j);
      if (analogRead(j) > maxValues[j]) maxValues[j] = analogRead(j);
    }
  }

  for (int i = 0; i < 7; i++) {
    threshold[i] = (minValues[i] + maxValues[i]) / 2;
    Serial.print(threshold[i]);
    Serial.print(" ");
  }
  Serial.println();

  motor1run(0);
  motor2run(0);
}

void readLine() {
  onLine = 0;
  int start = (numSensors == 5) ? 1 : 0;
  int end   = (numSensors == 5) ? 6 : 7;

  for (int i = start; i < end; i++) {
    if (isBlackLine) {
      sensorValue[i] = map(analogRead(i), minValues[i], maxValues[i], 0, 1000);
    } else {
      sensorValue[i] = map(analogRead(i), minValues[i], maxValues[i], 1000, 0);
    }
    sensorValue[i] = constrain(sensorValue[i], 0, 1000);
    sensorArray[i] = sensorValue[i] > 500;
    if (sensorArray[i]) onLine = 1;
  }
}

void motor1run(int motorSpeed) {
  motorSpeed = constrain(motorSpeed, -255, 255);
  if (motorSpeed > 0) {
    digitalWrite(AIN1, 1); digitalWrite(AIN2, 0);
    analogWrite(PWMA, motorSpeed);
  } else if (motorSpeed < 0) {
    digitalWrite(AIN1, 0); digitalWrite(AIN2, 1);
    analogWrite(PWMA, abs(motorSpeed));
  } else {
    digitalWrite(AIN1, 1); digitalWrite(AIN2, 1);
    analogWrite(PWMA, 0);
  }
}

void motor2run(int motorSpeed) {
  motorSpeed = constrain(motorSpeed, -255, 255);
  if (motorSpeed > 0) {
    digitalWrite(BIN1, 1); digitalWrite(BIN2, 0);
    analogWrite(PWMB, motorSpeed);
  } else if (motorSpeed < 0) {
    digitalWrite(BIN1, 0); digitalWrite(BIN2, 1);
    analogWrite(PWMB, abs(motorSpeed));
  } else {
    digitalWrite(BIN1, 1); digitalWrite(BIN2, 1);
    analogWrite(PWMB, 0);
  }
}