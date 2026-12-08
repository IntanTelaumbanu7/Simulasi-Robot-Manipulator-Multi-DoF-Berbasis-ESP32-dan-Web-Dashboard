#include <WiFi.h>
#include <PubSubClient.h>
#include <ESP32Servo.h>
#include <math.h>

// ==========================================
// KONFIGURASI WI-FI & MQTT
// ==========================================
const char* ssid = "Wokwi-GUEST";
const char* password = "";

const char* mqtt_server = "broker.hivemq.com";
const int mqtt_port = 1883;

// Ubah ID ini agar unik untuk setiap mahasiswa
const String DEVICE_ID = "arm_iot_01";

WiFiClient espClient;
PubSubClient client(espClient);

// ==========================================
// DEKLARASI SERVO & PIN GPIO
// ==========================================
Servo servoBase;
Servo servoShoulder;
Servo servoElbow;
Servo servoGripper;

const int pinBase = 13;       // Joint 1 (Base / theta1)
const int pinShoulder = 14;   // Joint 2 (Shoulder / theta2)
const int pinElbow = 27;      // Joint 3 (Elbow / theta3)
const int pinGripper = 26;    // End-Effector (Gripper)
const int pinLedStatus = 2;   // LED status Wi-Fi & MQTT

const int pinButtonHome = 32;   // btn1:1.r -> D32, btn1:2.r -> GND
const int pinLimitSwitch = 33;  // sw1:2 -> D33, sw1:1 -> GND

// Parameter panjang segmen lengan (dalam satuan cm untuk perhitungan IK)
const float L1 = 10.0; // Panjang segmen bahu ke siku
const float L2 = 10.0; // Panjang segmen siku ke pergelangan/end-effector

// Posisi sudut aktual tiap sendi
int curBase = 90;
int curShoulder = 90;
int curElbow = 90;
int curGripper = 45;

// Status pengaman & debounce
bool lastLimitState = false;
unsigned long lastButtonMillis = 0;
unsigned long lastTelemetryMillis = 0;
unsigned long lastMqttRetryMillis = 0;

// ==========================================
// FUNGSI STATUS PENGAMAN & TELEMETRI
// ==========================================
bool isLimitActive() {
  // INPUT_PULLUP: LOW berarti switch aktif (terhubung ke GND)
  return digitalRead(pinLimitSwitch) == LOW;
}

void publishTelemetry(const char* limitStatus) {
  if (!client.connected()) return;

  String stateTopic = "praktikum/" + DEVICE_ID + "/state";
  String payload = "{\"base\":" + String(curBase) +
                   ",\"shoulder\":" + String(curShoulder) +
                   ",\"elbow\":" + String(curElbow) +
                   ",\"gripper\":" + String(curGripper) +
                   ",\"limit\":\"" + String(limitStatus) + "\"}";

  client.publish(stateTopic.c_str(), payload.c_str());
}

// ==========================================
// GERAK HALUS (SMOOTH MOVEMENT) DENGAN PROTEKSI
// ==========================================
void moveSmoothAll(int targetBase, int targetShoulder, int targetElbow, int targetGripper) {
  targetBase = constrain(targetBase, 0, 180);
  targetShoulder = constrain(targetShoulder, 0, 180);
  targetElbow = constrain(targetElbow, 0, 180);
  targetGripper = constrain(targetGripper, 0, 180);

  while (curBase != targetBase || curShoulder != targetShoulder ||
         curElbow != targetElbow || curGripper != targetGripper) {
    if (client.connected()) {
      client.loop();
    }

    if (isLimitActive()) {
      Serial.println("PERINGATAN: Limit Switch aktif! Gerakan servo dihentikan otomatis.");
      publishTelemetry("LIMIT_REACHED");
      return;
    }

    if (curBase < targetBase) curBase++;
    else if (curBase > targetBase) curBase--;

    if (curShoulder < targetShoulder) curShoulder++;
    else if (curShoulder > targetShoulder) curShoulder--;

    if (curElbow < targetElbow) curElbow++;
    else if (curElbow > targetElbow) curElbow--;

    if (curGripper < targetGripper) curGripper++;
    else if (curGripper > targetGripper) curGripper--;

    servoBase.write(curBase);
    servoShoulder.write(curShoulder);
    servoElbow.write(curElbow);
    servoGripper.write(curGripper);

    delay(15);
  }

  publishTelemetry(isLimitActive() ? "LIMIT_REACHED" : "OK");
}

// ==========================================
// KINEMATIKA BALIK (INVERSE KINEMATICS X, Y, Z)
// ==========================================
bool computeInverseKinematics(float x, float y, float z, int &outBase, int &outShoulder, int &outElbow) {
  float r = sqrt(x * x + y * y);
  float d = sqrt(r * r + z * z);
  float maxReach = L1 + L2;
  float minReach = fabs(L1 - L2);

  if (d > maxReach || d < minReach || d == 0.0f) {
    Serial.println("Koordinat (X, Y, Z) di luar jangkauan ruang kerja robot!");
    return false;
  }

  float theta1Rad = atan2(y, x);
  float theta1Deg = theta1Rad * 180.0 / PI;

  float cosAngle2 = (L1 * L1 + d * d - L2 * L2) / (2.0 * L1 * d);
  cosAngle2 = constrain(cosAngle2, -1.0f, 1.0f);

  float alpha = atan2(z, r);
  float beta = acos(cosAngle2);
  float theta2Deg = (alpha + beta) * 180.0 / PI;

  float cosAngle3 = (L1 * L1 + L2 * L2 - d * d) / (2.0 * L1 * L2);
  cosAngle3 = constrain(cosAngle3, -1.0f, 1.0f);
  float theta3Deg = acos(cosAngle3) * 180.0 / PI;

  outBase = constrain((int)round(theta1Deg + 90.0), 0, 180);
  outShoulder = constrain((int)round(theta2Deg), 0, 180);
  outElbow = constrain((int)round(theta3Deg), 0, 180);

  Serial.printf("IK (%.1f, %.1f, %.1f) -> Base:%d, Shoulder:%d, Elbow:%d\n",
                x, y, z, outBase, outShoulder, outElbow);
  return true;
}

// ==========================================
// KONEKSI WI-FI (DENGAN TIMEOUT AMAN)
// ==========================================
void setup_wifi() {
  delay(10);
  Serial.println();
  Serial.print("Menghubungkan ke Wi-Fi: ");
  Serial.println(ssid);

  WiFi.disconnect(true);
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);

  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 30) {
    delay(500);
    Serial.print(".");
    attempts++;
  }

  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("Wi-Fi Terhubung!");
    Serial.print("Alamat IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("Wi-Fi belum terhubung (timeout). Kendali lokal tetap aktif.");
  }
}

// ==========================================
// CALLBACK MQTT
// ==========================================
void callback(char* topic, byte* payload, unsigned int length) {
  String topikStr = String(topic);
  String pesanStr = "";

  for (unsigned int i = 0; i < length; i++) {
    pesanStr += (char)payload[i];
  }
  pesanStr.trim();

  Serial.print("Topik: ");
  Serial.print(topikStr);
  Serial.print(" | Payload: ");
  Serial.println(pesanStr);

  if (isLimitActive()) {
    Serial.println("Perintah ditolak: Limit Switch aktif (LIMIT_REACHED).");
    publishTelemetry("LIMIT_REACHED");
    return;
  }

  if (topikStr.endsWith("/cmd/ik")) {
    int firstComma = pesanStr.indexOf(',');
    int secondComma = pesanStr.indexOf(',', firstComma + 1);

    if (firstComma > 0 && secondComma > firstComma) {
      float x = pesanStr.substring(0, firstComma).toFloat();
      float y = pesanStr.substring(firstComma + 1, secondComma).toFloat();
      float z = pesanStr.substring(secondComma + 1).toFloat();

      int tBase, tShoulder, tElbow;
      if (computeInverseKinematics(x, y, z, tBase, tShoulder, tElbow)) {
        moveSmoothAll(tBase, tShoulder, tElbow, curGripper);
      }
    } else {
      Serial.println("Format IK tidak valid. Gunakan format: x,y,z");
    }
    return;
  }

  int sudut = constrain(pesanStr.toInt(), 0, 180);
  int nextBase = curBase;
  int nextShoulder = curShoulder;
  int nextElbow = curElbow;
  int nextGripper = curGripper;

  if (topikStr.endsWith("/base")) {
    nextBase = sudut;
  } else if (topikStr.endsWith("/shoulder")) {
    nextShoulder = sudut;
  } else if (topikStr.endsWith("/elbow")) {
    nextElbow = sudut;
  } else if (topikStr.endsWith("/gripper")) {
    nextGripper = sudut;
  }

  moveSmoothAll(nextBase, nextShoulder, nextElbow, nextGripper);
}

// ==========================================
// KONEKSI MQTT (NON-BLOCKING RETRY)
// ==========================================
void checkMqttConnection() {
  if (WiFi.status() != WL_CONNECTED) {
    digitalWrite(pinLedStatus, LOW);
    return;
  }

  if (client.connected()) {
    client.loop();
    return;
  }

  digitalWrite(pinLedStatus, LOW);
  if (millis() - lastMqttRetryMillis < 2000) {
    return;
  }
  lastMqttRetryMillis = millis();

  Serial.print("Menghubungkan ke MQTT Broker...");
  String clientId = "ESP32Arm-" + String(random(0xffff), HEX);

  if (client.connect(clientId.c_str())) {
    Serial.println("Terhubung!");
    digitalWrite(pinLedStatus, HIGH);

    String subTopic = "praktikum/" + DEVICE_ID + "/cmd/#";
    client.subscribe(subTopic.c_str());
    Serial.println("Subscribe ke: " + subTopic);

    publishTelemetry(isLimitActive() ? "LIMIT_REACHED" : "OK");
  } else {
    Serial.print("Gagal, rc=");
    Serial.print(client.state());
    Serial.println(" mencoba lagi dalam 2 detik...");
  }
}

// ==========================================
// SETUP & LOOP
// ==========================================
void setup() {
  Serial.begin(115200);

  pinMode(pinLedStatus, OUTPUT);
  pinMode(pinButtonHome, INPUT_PULLUP);
  pinMode(pinLimitSwitch, INPUT_PULLUP);

  servoBase.attach(pinBase, 500, 2400);
  servoShoulder.attach(pinShoulder, 500, 2400);
  servoElbow.attach(pinElbow, 500, 2400);
  servoGripper.attach(pinGripper, 500, 2400);

  // Posisi awal (Home Position)
  servoBase.write(curBase);
  servoShoulder.write(curShoulder);
  servoElbow.write(curElbow);
  servoGripper.write(curGripper);

  setup_wifi();

  client.setServer(mqtt_server, mqtt_port);
  client.setCallback(callback);
}

void loop() {
  checkMqttConnection();

  // Pantau status Limit Switch (GPIO 33)
  bool limitNow = isLimitActive();
  if (limitNow != lastLimitState) {
    lastLimitState = limitNow;
    if (limitNow) {
      Serial.println("STATUS: LIMIT_REACHED (Switch Aktif)");
      publishTelemetry("LIMIT_REACHED");
    } else {
      Serial.println("STATUS: Limit Switch Normal (OK)");
      publishTelemetry("OK");
    }
  }

  // Pantau Push Button Home Position (GPIO 32)
  if (digitalRead(pinButtonHome) == LOW && (millis() - lastButtonMillis > 300)) {
    lastButtonMillis = millis();
    Serial.println("Tombol Home ditekan -> Kembali ke Home Position (90, 90, 90, 45)");
    moveSmoothAll(90, 90, 90, 45);
  }

  // Kirim telemetri berkala setiap 2 detik
  if (millis() - lastTelemetryMillis > 2000) {
    lastTelemetryMillis = millis();
    publishTelemetry(limitNow ? "LIMIT_REACHED" : "OK");
  }
}