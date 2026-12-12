/*
  التحكم في صباع روبوت - Arduino Nano
  ------------------------------------
  التوصيل:
    السيرفو  : الإشارة (برتقالي) -> D9
               الموجب (أحمر)     -> 5V من باور خارجي
               السالب (بني/أسود) -> GND الباور + GND الأردوينو
    المقاومة : طرف -> 5V ، طرف -> GND ، النص -> A0

  أوامر السيريال (115200) من البايثون:
    M0 / M1      : التحكم من المقاومة / من الكاميرا
    P<0..100>    : نسبة تني الصباع من الكاميرا
    L<min>,<max> : حدود زاوية السيرفو
    R0 / R1      : عكس الاتجاه

  الفيدباك كل 50ms:
    F,mode,potRaw,percent,target,current
*/

#include <Servo.h>
#include <stdlib.h>
#include <string.h>

const byte SERVO_PIN = 9;
const byte POT_PIN   = A0;

const int STEP_DEG = 3;                  // أقصى حركة في الخطوة (أقل = أنعم وأبطأ)
const unsigned long MOVE_MS = 15;
const unsigned long REPORT_MS = 50;

Servo finger;

int  mode = 0;                           // 0 = مقاومة ، 1 = كاميرا
int  minAngle = 25;
int  maxAngle = 140;
bool reversed = false;

int   camPercent = 0;
int   percent = 0;
int   targetAngle = 20;
int   currentAngle = 20;
float potFiltered = 0;

char buf[24];
byte bufLen = 0;

unsigned long lastMove = 0;
unsigned long lastReport = 0;

void handleCommand(char *cmd) {
  char type = cmd[0];
  char *arg = cmd + 1;

  if (type == 'M') {
    int newMode = atoi(arg) ? 1 : 0;
    if (newMode == 1 && mode == 0) camPercent = percent;   // مايقفزش وقت التبديل
    mode = newMode;
  } else if (type == 'P') {
    camPercent = constrain(atoi(arg), 0, 100);
  } else if (type == 'R') {
    reversed = atoi(arg) != 0;
  } else if (type == 'L') {
    char *comma = strchr(arg, ',');
    if (comma != NULL) {
      int lo = constrain(atoi(arg), 0, 180);
      int hi = constrain(atoi(comma + 1), 0, 180);
      if (lo < hi) {
        minAngle = lo;
        maxAngle = hi;
      }
    }
  }
}

void readSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n') {
      buf[bufLen] = '\0';
      if (bufLen > 0) handleCommand(buf);
      bufLen = 0;
    } else if (c != '\r' && bufLen < sizeof(buf) - 1) {
      buf[bufLen++] = c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  potFiltered = analogRead(POT_PIN);
  percent = map((int)potFiltered, 0, 1023, 0, 100);
  targetAngle = map(percent, 0, 100, minAngle, maxAngle);
  currentAngle = targetAngle;
  finger.write(currentAngle);
  finger.attach(SERVO_PIN);
}

void loop() {
  readSerial();
  unsigned long now = millis();

  if (now - lastMove >= MOVE_MS) {
    lastMove = now;

    potFiltered += 0.2 * (analogRead(POT_PIN) - potFiltered);   // فلتر للرعشة

    percent = (mode == 0) ? map((int)(potFiltered + 0.5), 0, 1023, 0, 100) : camPercent;
    int p = reversed ? 100 - percent : percent;
    targetAngle = map(p, 0, 100, minAngle, maxAngle);

    currentAngle += constrain(targetAngle - currentAngle, -STEP_DEG, STEP_DEG);
    finger.write(currentAngle);
  }

  if (now - lastReport >= REPORT_MS) {
    lastReport = now;
    Serial.print(F("F,"));
    Serial.print(mode);
    Serial.print(',');
    Serial.print((int)(potFiltered + 0.5));
    Serial.print(',');
    Serial.print(percent);
    Serial.print(',');
    Serial.print(targetAngle);
    Serial.print(',');
    Serial.println(currentAngle);
  }
}
