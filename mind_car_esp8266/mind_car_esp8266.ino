// Mind-controlled car: NodeMCU ESP8266 + L298N motor driver
//
// The NodeMCU creates its own Wi-Fi network "MindCar" (no router needed) and
// listens for one-letter commands on UDP port 4210:
//   F = forward, B = backward, L = left, R = right, S = stop
// Safety: the car stops by itself if no command arrives for 500 ms.
//
// Arduino IDE: add this board URL in File > Preferences > Additional boards:
//   https://arduino.esp8266.com/stable/package_esp8266com_index.json
// then Boards Manager > "esp8266 by ESP8266 Community", choose board
// "NodeMCU 1.0 (ESP-12E Module)", and upload.

#include <ESP8266WiFi.h>
#include <WiFiUdp.h>

const char* WIFI_NAME = "MindCar";
const char* WIFI_PASSWORD = "mindcar123";   // at least 8 characters
const int UDP_PORT = 4210;

// L298N inputs. Keep the ENA and ENB jumpers ON (full speed).
// D1, D2, D5, D6 are safe at boot; avoid D3, D4 and D8 for motors.
const int IN1 = D1, IN2 = D2;   // left motor  (L298N OUT1, OUT2)
const int IN3 = D5, IN4 = D6;   // right motor (L298N OUT3, OUT4)

const unsigned long FAILSAFE_MS = 500;

WiFiUDP udp;
unsigned long lastCommand = 0;
char current = 'S';

void setMotors(int l1, int l2, int r1, int r2) {
  digitalWrite(IN1, l1);
  digitalWrite(IN2, l2);
  digitalWrite(IN3, r1);
  digitalWrite(IN4, r2);
}

void drive(char c) {
  switch (c) {
    case 'F': setMotors(HIGH, LOW, HIGH, LOW); break;
    case 'B': setMotors(LOW, HIGH, LOW, HIGH); break;
    case 'L': setMotors(LOW, HIGH, HIGH, LOW); break;   // spin left
    case 'R': setMotors(HIGH, LOW, LOW, HIGH); break;   // spin right
    default:  setMotors(LOW, LOW, LOW, LOW); c = 'S'; break;
  }
  if (c != current) {
    current = c;
    Serial.print("Command: ");
    Serial.println(c);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  drive('S');

  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_NAME, WIFI_PASSWORD);
  udp.begin(UDP_PORT);
  Serial.println();
  Serial.print("Wi-Fi network \"");
  Serial.print(WIFI_NAME);
  Serial.print("\" ready. Car address: ");
  Serial.println(WiFi.softAPIP());   // 192.168.4.1
}

void loop() {
  int size = udp.parsePacket();
  if (size > 0) {
    char buf[8];
    int len = udp.read(buf, sizeof(buf) - 1);
    if (len > 0) {
      char c = (char)toupper(buf[0]);
      if (c == 'F' || c == 'B' || c == 'L' || c == 'R' || c == 'S') {
        drive(c);
        lastCommand = millis();
      }
    }
  }

  // Failsafe: no fresh command -> stop.
  if (current != 'S' && millis() - lastCommand > FAILSAFE_MS) {
    drive('S');
  }
}
