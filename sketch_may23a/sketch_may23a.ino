#include <Wire.h>
#include <Servo.h>
#include "DFRobot_LCD.h"

const int colorR = 255, colorG = 0, colorB = 0;
DFRobot_LCD lcd(16, 2);

const int Moteur_Left  = 3;
const int Moteur_Right = 4;

const int Trig_Pin  = 10;
const int Echo_Pin  = 11;

const int Trig_Radar = 12;
const int Echo_Radar = 13;
const int Servo_Pin  = 2;

const int LM35_Pin = A0;            

const int distance_obstacle_CM = 50;

Servo radarServo;

int   radarAngle     = 0;
int   radarDirection = 1;
unsigned long lastRadarMove  = 0;
unsigned long lastLCDUpdate  = 0;
unsigned long lastMotorCheck = 0;
unsigned long lastTempRead   = 0;

const unsigned long Radar_Intervale  = 30;
const unsigned long LCD_INTERVAL    = 500;   
const unsigned long Moteur_Intervale  = 50;
const unsigned long TEMP_INTERVAL   = 1000;  

long  obstacleDistance = 999;
long  radarDistance    = 999;
float temperature      = 0.0;

void setup() {
  pinMode(Moteur_Left,  OUTPUT);
  pinMode(Moteur_Right, OUTPUT);

  pinMode(Trig_Pin,   OUTPUT);
  pinMode(Echo_Pin,   INPUT);
  pinMode(Trig_Radar, OUTPUT);
  pinMode(Echo_Radar, INPUT);
  pinMode(LM35_Pin, INPUT);

  radarServo.attach(Servo_Pin);
  radarServo.write(0);

  Serial.begin(9600);

  lcd.init();
  lcd.setRGB(colorR, colorG, colorB);
}


void loop() {
  unsigned long now = millis();

  // Radar Servo
  if (now - lastRadarMove >= Radar_Intervale) {
    lastRadarMove = now;

    radarServo.write(radarAngle);
    radarDistance = getDistance(Trig_Radar, Echo_Radar);

    Serial.print(radarAngle);
    Serial.print(",");
    Serial.println(radarDistance);

    radarAngle += radarDirection;
    if (radarAngle >= 180) radarDirection = -1;
    if (radarAngle <= 0)   radarDirection =  1;
  }

  
  if (now - lastMotorCheck >= Moteur_Intervale) {
    lastMotorCheck   = now;
    obstacleDistance = getDistance(Trig_Pin, Echo_Pin);

    if (obstacleDistance > distance_obstacle_CM) {
      digitalWrite(Moteur_Left,  HIGH);
      digitalWrite(Moteur_Right, HIGH);
    } else {
      digitalWrite(Moteur_Left,  HIGH);
      digitalWrite(Moteur_Right, LOW);
    }
  }

  // Temperature
  if (now - lastTempRead >= TEMP_INTERVAL) {
    lastTempRead = now;
    int raw = analogRead(LM35_Pin);          
    temperature = ((raw * 3.3 / 1023.0) * 100.0) - 282;
  }

  //LCD
  if (now - lastLCDUpdate >= LCD_INTERVAL) {
    lastLCDUpdate = now;

    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Obs:");
    lcd.print(obstacleDistance);
    lcd.print("cm");
    lcd.setCursor(0, 1);
    lcd.print("Temp:");
    lcd.print(temperature, 1);  
    lcd.print("C");
  }
}

// Distance par Ultrason
long getDistance(int trig, int echo) {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  long duration = pulseIn(echo, HIGH, 30000);
  if (duration == 0) return 999;
  return duration * 0.034 / 2;
}