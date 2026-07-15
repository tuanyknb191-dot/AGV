#define BLYNK_TEMPLATE_ID "TMPL6YtFDGeo3"
#define BLYNK_TEMPLATE_NAME "AGV"
#define BLYNK_AUTH_TOKEN "NFDK6MnquXvaHMQywKcTvUTL9Yn1Thsb"
#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <BlynkSimpleEsp32.h>

char auth[] = "NFDK6MnquXvaHMQywKcTvUTL9Yn1Thsb";
char ssid[] = "P1016";
char pass[] = "Lemingngoc@123";
// 8 chân cảm biến 
const int pin[6] = {33, 32, 35, 34, 39, 36};

const int IN1 = 21;
const int IN2 = 19;
const int IN3 = 18;
const int IN4 = 5;

Preferences prefs;

const int COI = 15;
volatile bool dangChay = false;
volatile bool cheDoAuto = true;
volatile int khoangCach = 400;

#define TRIG 23
#define ECHO 22

int baseSpeed = 170;
int leftSpeed = 0;
int rightSpeed = 0;
float P = 0; float D = 0;
float error;
int nodeHienTai = 0;
bool NodeFlag = false;
float lastError = 0;         
bool sensorValue[6];
int diemNhan = 0;
int diemTra = 0;

#define STOP_DIST 15
#define GO_DIST   20

// threshold tạm (bạn có thể chỉnh)
int threshold[6] = {2000,2000,2000,2000,2000,2000};
const int weight[] = {-300, -150, -50, 50, 150, 300};

// P: dừng xe
// D: thực hiện nâng hạ và quay xe
// K: thực hiện quay xe k nâng hạ
// L: rẽ trái
// R: rẽ phải
// S: đi thẳng
String hanhTrinh[6][6] = {
  {"P", "KLD", "KRD", "KSLD", "KSRD", "KSSD" },
  {"RP", "", "SD", "LLD", "LRD", "LSD"  },
  {"LP", "SD", "", "RLD", "RRD", "RSD"  },
  {"RSP", "RRD", "RLD", " ", "SD", "LD" },
  {"LSP", "LRD", "LLD", "SD", "", "RD" },
  {"SSP", "SRD", "SLD", "RD", "LD", "" },
};

void moveMotorLeft(int speed) {
  if (speed >= 0) {
    analogWrite(IN4, constrain(abs(speed), 0, 200)); // PWM
    analogWrite(IN3, 0);
  } else {
    analogWrite(IN4, 0);
    analogWrite(IN3, constrain(abs(speed), 0, 200)); // PWM
  }
}
void moveMotorRight(int speed) {
  if (speed >= 0) {
    analogWrite(IN1, constrain(abs(speed), 0, 200)); // PWM
    analogWrite(IN2, 0);
  } else {
    analogWrite(IN1, 0);
    analogWrite(IN2, constrain(abs(speed), 0, 200)); // PWM
  }
}
void Tien(){
    moveMotorLeft(baseSpeed);
    moveMotorRight(baseSpeed);
}
void Lui(){
    moveMotorLeft(-baseSpeed);
    moveMotorRight(-baseSpeed);
}
void Dung(){
    moveMotorLeft(0);
    moveMotorRight(0);
}
void Re_Trai(){
    moveMotorLeft(-baseSpeed);
    moveMotorRight(baseSpeed);
}
void Re_Phai(){
    moveMotorLeft(baseSpeed);
    moveMotorRight(-baseSpeed);
}
void Quay_Dau(){
  moveMotorLeft(baseSpeed);
  moveMotorRight(-baseSpeed);
}
long readDistance(){
  long duration;
  long distance;

  // Tạo xung trigger
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);

  // Đọc echo với TIMEOUT 20ms (~3.4m)
  duration = pulseIn(ECHO, HIGH, 30000);

  // Không có phản xạ → bỏ qua
  if (duration == 0) {
    return 400;
  }

  // Tính khoảng cách (cm)
  distance = duration * 0.034 / 2;

  // Lọc giá trị nhiễu
  if (distance < 2 || distance > 400) {
    return -1;
  }

  return distance;
}
int readDistanceFiltered() {
  int sum = 0;
  int valid = 0;

  for(int i=0;i<3;i++){
    int d = readDistance();
    if(d > 0) {
      sum += d;
      valid++;
    }
    delay(5);
  }

  return (valid > 0) ? sum/valid : -1;
}
void TaskDistance(void *pvParameters){
    while(1)
    {
        khoangCach = readDistanceFiltered();
        vTaskDelay(50 / portTICK_PERIOD_MS);
    }
}
void TitTit(int intervalMs) {
  digitalWrite(COI, HIGH);
  delay(intervalMs);
  digitalWrite(COI, LOW);
  delay(intervalMs);
}
float getError() {
  int sum = 0;
  int count = 0;
  readSensor();
  for(int i = 0; i < 6; i++) {
    sum += weight[i]*sensorValue[i];
    count += sensorValue[i];
  }
  return (count>0) ? (float)sum/count : NAN; // outline thì trả về NAN
}
float getPID() {
  error = getError();
  float kp = 0.5; float kd = 0.5; 
  P = kp*error;
  float dE = error - lastError;
  //dE = (error > 200) ? dE : (error < -200) ? -dE : error - lastError;
  D = kd*dE;
  lastError = error;  
  /*Serial.print("error = "); Serial.print(error); Serial.print(" | ");  
  Serial.print("P = "); Serial.print(P); Serial.print(" | ");  
  Serial.print("D = "); Serial.print(D); Serial.println(" | ");  */
  return P+D;
}
void calibrateSensor() {
  int inlineValue[6];
  int outlineValue[6];

  for(int i=0;i<6;i++){
    inlineValue[i] = 4095;
    outlineValue[i] = 0;
  }

  // Đọc trên line
  for(int i=0;i<500;i++){
    for(int j=0;j<6;j++){
      inlineValue[j] =
        min(inlineValue[j], (int)analogRead(pin[j]));
    }
    delay(2);
  }

  // Tiến ra ngoài line
  Tien();
  delay(500);
  Dung();
  delay(300);

  // Đọc ngoài line
  for(int i=0;i<500;i++){
    for(int j=0;j<6;j++){
      outlineValue[j] =
        max(outlineValue[j], (int)analogRead(pin[j]));
    }
    delay(2);
  }

  // Tính threshold
  for(int i=0;i<6;i++){
    threshold[i] =
      (inlineValue[i] + outlineValue[i]) / 2;

    Serial.print(threshold[i]);
    Serial.print(" ");
  }
  Serial.println();

  // Lưu bộ nhớ
  prefs.begin("storage", false);
  prefs.putBytes("thresholdData",
                 threshold,
                 sizeof(threshold));
  prefs.end();

  // Lùi về vị trí cũ
  Lui();
  delay(500);
  Dung();

  Serial.println("Calibration OK");
}
void readSensor() {
  int count = 0;
  int sumArr[] = {0,0,0,0,0,0};
  while(count < 5) {
    for(int i=0; i<6; i++){
      sumArr[i] += analogRead(pin[i]);
    }
    count++;
  }
  int cnt = 0;
  for(int i=0; i<6; i++) {
    if((sumArr[i]/count) > threshold[i]) sensorValue[i] = 1;
    else sensorValue[i] = 0;
    cnt += sensorValue[i];
  } 
  if(cnt >= 5) NodeFlag = 1; 
  else NodeFlag = 0; 
}
void FollowLine() {
  float PID = getPID(); 
  if(!isnan(error)) {
    leftSpeed = baseSpeed + PID;
    rightSpeed = baseSpeed - PID;
  }
    moveMotorLeft(leftSpeed);
    moveMotorRight(rightSpeed);
}
void diTuNodeDenNode(int tu, int den) {
  if (tu < 0 || tu > 5 || den < 0 || den > 5) return;
  String chuoi = hanhTrinh[tu][den];
  if (chuoi == "") return;
  diTheoHanhTrinh(chuoi);
}
void diTheoHanhTrinh(String chuoi) {
  Serial.println(chuoi);
  char ky;
  for (int k = 0; k < chuoi.length(); k++) {
    ky = chuoi[k];
    Serial.print("Thực hiện ký tự: "); Serial.println(ky);
    readSensor();
    while (!NodeFlag) {
      if (khoangCach > 0 && khoangCach < STOP_DIST) {
          Dung();
          while (true) {
            TitTit(100);
            if (khoangCach == -1 || khoangCach > GO_DIST) break; 
          }
      }
      readSensor(); FollowLine();
    } Serial.print("Đang Thực hiện");
      switch (ky) {
        case 'P': Dung(); delay(800); break;
        case 'S': Tien(); delay(400); FollowLine(); break;
        case 'L':{
              Tien(); delay(600); Re_Trai(); delay(600);
              while(1){
                readSensor();
                if(sensorValue[4] == 1 || sensorValue[5] == 1 ) { Dung(); break;} 
              } FollowLine(); break; 
        }
        case 'R':{
              Tien(); delay(600); Re_Phai(); delay(600);
              while(1){
                readSensor();
                if(sensorValue[1] == 1 || sensorValue[2] == 1 ) { Dung(); break;} 
              } FollowLine(); break; 
        }
        case 'D': {
              Dung(); delay(3000); 
              if(nodeHienTai == diemNhan) {
                Tien(); delay(700); Quay_Dau(); delay(1000);   
                while(1){
                  readSensor();
                  if(sensorValue[4] == 1 || sensorValue[5] == 1 ) { Dung(); break;} 
                } FollowLine(); break; 
              } 
        }
        case 'K': {
              Tien(); delay(700); Quay_Dau(); delay(1000);   
              while(1){
                readSensor();
                if(sensorValue[4] == 1 || sensorValue[5] == 1 ) { Dung(); break;} 
              } FollowLine(); break; 
        }
        default:  Serial.println("Không khớp"); break;
      }
  }
}
BLYNK_WRITE(V0) {
    diemNhan = param.asInt();
}
BLYNK_WRITE(V1) {
    diemTra = param.asInt();
}
BLYNK_WRITE(V2){
   if(cheDoAuto){
      if(param.asInt()==1 && !dangChay){
          dangChay=true;
      }
   }
}
BLYNK_WRITE(V5){      // tiến
   if(!cheDoAuto && param.asInt()==1){
      Tien();
   }
}
BLYNK_WRITE(V6){      // lùi
   if(!cheDoAuto && param.asInt()==1){
      Lui();
   }
}
BLYNK_WRITE(V7){      // trái
   if(!cheDoAuto && param.asInt()==1){
      Re_Trai();
   }
}
BLYNK_WRITE(V8){      // phải
   if(!cheDoAuto && param.asInt()==1){
      Re_Phai();
   }
}
BLYNK_WRITE(V9){      // STOP
   if(param.asInt()==1){
      dangChay = false;
      Dung();
   }
}
BLYNK_WRITE(V12){
   if(param.asInt()==1){
      dangChay=false;
      Dung();

      cheDoAuto=true;

      Blynk.virtualWrite(V13,0);
   }
}
BLYNK_WRITE(V13){
   if(param.asInt()==1){
      dangChay=false;
      Dung();

      cheDoAuto=false;

      Blynk.virtualWrite(V12,0);
   }
}
BLYNK_WRITE(V14){
    if(param.asInt() == 1)
    {
        calibrateSensor();
    }
}
void TaskBlynk(void *pvParameters){
    while(1)
    {
        Blynk.run();
        vTaskDelay(10 / portTICK_PERIOD_MS);
    }
}
void resetRunState() {
  NodeFlag = false;
  lastError = 0;
  error = 0;
  P = 0;
  D = 0;
  leftSpeed = 0;
  rightSpeed = 0;
  Dung();
  delay(200);
  readSensor();
}
void batDauChay() {
    resetRunState();
    nodeHienTai = diemNhan;
    diTuNodeDenNode(0, diemNhan);

    nodeHienTai = diemTra;
    diTuNodeDenNode(diemNhan, diemTra);

    diTuNodeDenNode(diemTra, 0);

    dangChay = false;
    Dung();
    Blynk.virtualWrite(V2, 0);
}
void setup() {
  Serial.begin(115200);
  pinMode(COI,OUTPUT); digitalWrite(COI,0);
  pinMode(IN1,OUTPUT); digitalWrite(IN1,0);
  pinMode(IN2,OUTPUT); digitalWrite(IN2,0);
  pinMode(IN3,OUTPUT); digitalWrite(IN3,0);
  pinMode(IN4,OUTPUT); digitalWrite(IN4,0);
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);
  digitalWrite(TRIG, LOW);
  for(int i=0;i<6;i++){
    pinMode(pin[i], INPUT);
  }
  WiFi.begin(ssid, pass);
  Serial.println("Connecting ...");
  Blynk.begin(auth, ssid, pass);
  Serial.println("Connected");
  readSensor();
  prefs.begin("storage", true);
  prefs.getBytes("thresholdData", threshold, sizeof(threshold));
  prefs.end();
  xTaskCreatePinnedToCore(
      TaskDistance,
      "Distance",
      4096,
      NULL,
      1,
      NULL,
      0      // Core 0
  );
  xTaskCreatePinnedToCore(
      TaskBlynk,
      "Blynk",
      4096,
      NULL,
      1,
      NULL,
      0
  );
}

void loop() {
  //Serial.println(xPortGetCoreID());
  if (dangChay && cheDoAuto) {
        dangChay=false;
        batDauChay();
        Blynk.virtualWrite(V2,0);
  }
}