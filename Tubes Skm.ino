#include <Wire.h> 
#include <LiquidCrystal_I2C.h>

LiquidCrystal_I2C lcd(0x27, 16, 2);

// --- KONFIGURASI PIN ---
const int pinPompa  = 5;
const int pinTrig   = 9;
const int pinEcho   = 8;
const int pinLed    = 6; // LED di Pin 6
const int pinBuzzer = 7; // Buzzer di Pin 7

// --- PARAMETER FISIK ---
const double TINGGI_WADAH = 16.5; 
const double SETPOINT     = 12.0; 

// --- PARAMETER PID OPTIMAL ---
double Kp = 20.0;  
double Ki = 1.5;   
double Kd = 20.0;  

// --- VARIABEL KONTROL ---
double levelAir, error, lastError, integral;
double levelFiltered = 0;          
const double filterWeight = 0.10; 

unsigned long lastTime;
const int sampleTime = 250; 

void setup() {
  Serial.begin(9600);
  
  pinMode(pinPompa, OUTPUT);
  pinMode(pinTrig, OUTPUT);
  pinMode(pinEcho, INPUT);
  pinMode(pinLed, OUTPUT);    // Inisialisasi LED
  pinMode(pinBuzzer, OUTPUT); // Inisialisasi Buzzer
  
  lcd.init();
  lcd.backlight();
  lcd.setCursor(0,0); lcd.print("PID LEVEL WATER");
  delay(2000);
  lcd.clear();
}

void loop() {
  unsigned long now = millis();
  
  if (now - lastTime < sampleTime) return;
  double dt = (now - lastTime) / 1000.0;
  lastTime = now;

  // 1. BACA SENSOR & FILTERING
  double jarak = bacaUltrasonic();
  if (jarak != -1) { 
      double rawLevel = TINGGI_WADAH - jarak;
      if (rawLevel < 0) rawLevel = 0;
      levelFiltered = (rawLevel * filterWeight) + (levelFiltered * (1.0 - filterWeight));
      levelAir = levelFiltered;
  }

  // 2. HITUNG PID
  error = SETPOINT - levelAir;
  double P = Kp * error;
  integral += error * dt;
  integral = constrain(integral, -100, 100); 
  double I = Ki * integral;
  double D = Kd * (error - lastError) / dt;
  
  double pidValue = P + I + D;
  lastError = error;

  // 3. OUTPUT MOTOR
  int pwmValue = (int)pidValue;
  if (pwmValue > 0 && pwmValue < 100) pwmValue = 100;
  if (pwmValue > 250) pwmValue = 250;
  if (pwmValue < 0) pwmValue = 0;
  if (levelAir >= 15.5) pwmValue = 0;

  analogWrite(pinPompa, pwmValue);

  // 4. LOGIKA LED & BUZZER (REVISI)
  
  // LED NYALA jika air sudah stabil (jarak error kurang dari 0.5 cm)
  if (abs(error) < 0.5) {
    digitalWrite(pinLed, HIGH);
  } else {
    digitalWrite(pinLed, LOW);
  }

  // BUZZER NYALA jika air hampir tumpah (Bahaya > 15 cm)
  if (levelAir >= 14.0) {
    digitalWrite(pinBuzzer, HIGH);
  } else {
    digitalWrite(pinBuzzer, LOW);
  }

  // 5. SERIAL MONITOR (Format Excel)
  Serial.print(now / 1000.0); Serial.print(",");
  Serial.print(SETPOINT); Serial.print(",");
  Serial.println(levelAir);

  // 6. UPDATE LCD
  lcd.setCursor(0, 0);
  lcd.print("Air:"); lcd.print(levelAir, 1); lcd.print("cm   ");
  lcd.setCursor(0, 1);
  lcd.print("PWM:"); lcd.print(pwmValue); lcd.print(" Err:"); lcd.print(error, 1);
}

double bacaUltrasonic() {
  digitalWrite(pinTrig, LOW); delayMicroseconds(2);
  digitalWrite(pinTrig, HIGH); delayMicroseconds(10);
  digitalWrite(pinTrig, LOW);
  long duration = pulseIn(pinEcho, HIGH, 30000); 
  if (duration == 0 || duration > 10000) return -1; 
  return duration * 0.034 / 2;
}