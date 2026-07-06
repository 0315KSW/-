#include <MFRC522.h>
#include <MFRC522Extended.h>
#include <require_cpp11.h>
#include <SPI.h>
#include <Servo.h>


// =====================================================
// 2026 ILRC 물류로봇경진대회 JELLIBI AGV
// FINAL MASTER CODE V4.0
// 집 데모 V3.4 성공값 대회용 이식 버전
// =====================================================


// =====================================================
// 대회 당일 수정 영역
// =====================================================


// 출발 위치: A=0, B=1, C=2, D=3, E=4, F=5, G=6, H=7
int START_ROW = 5;


// 출발은 왼쪽에서 오른쪽으로 진입하므로 기본 0
int START_COL = 0;


// 팔레트 운반 개수
#define PALLET_COUNT 5


// 물류창고 번호 1~8 중 운반할 창고 입력
int palletWarehouse[PALLET_COUNT] = {7, 7, 7, 7, 7};


// =====================================================
// RFID
// =====================================================
#define RFID_SS_PIN  2
#define RFID_RST_PIN 4
MFRC522 mfrc522(RFID_SS_PIN, RFID_RST_PIN);


// =====================================================
// Buzzer / Servo / Sensor / Motor Pin
// =====================================================
#define pinBuzzer 3


#define SERVO_DOWN 50
#define SERVO_UP   170
#define pinServo   9
Servo servo;


#define pinLT1 A6
#define pinLT2 A7


#define LT_MAX_WHITE 550
#define LT_MID_VALUE 625
#define LT_MIN_BLACK 700


#define pinDIR1 7
#define pinPWM1 5
#define pinDIR2 8
#define pinPWM2 6


#define FORWARD  0
#define BACKWARD 1


#define LEFT_FORWARD_LEVEL  HIGH
#define RIGHT_FORWARD_LEVEL LOW


// =====================================================
// 주행 튜닝값 - 집 데모 V3.4 성공값 반영
// =====================================================
bool carryingPallet = false;


int Power = 60;
int LineTurnLowPower = 38;
int LostLinePower = 48;


int TurnPower = 80;


// 상차 후 턴 안정화 값
int LoadedTurnPower = 90;


// 기본 턴 시간
int Turn90Time = 500;
int Turn180Time = 1050;


// 턴 후 라인 재진입 보정 시간
int TurnAfterForwardTime = 130;
int LoadedTurnAfterForwardTime = 80;


int SkipLineTime = 140;


int LeftMotorTrim = 0;
int RightMotorTrim = -3;


int RunState = 0;


// 팔레트 중앙 보정
int PalletCenterPower = 45;
int PalletCenterTime = 300;


// =====================================================
// Direction
// =====================================================
#define NORTH 0
#define EAST  1
#define SOUTH 2
#define WEST  3


int heading = EAST;


// =====================================================
// Grid
// =====================================================
#define ROWS 8
#define COLS 8
#define MAX_PATH 64


// A=0, B=1, C=2, D=3, E=4, F=5, G=6, H=7
// 1=0, 2=1, 3=2, 4=3, 5=4, 6=5, 7=6, 8=7


// =====================================================
// City
// 서울 인천 세종 대전 대구 광주 부산 제주
// =====================================================
#define SEOUL   0
#define INCHEON 1
#define SEJONG  2
#define DAEJEON 3
#define DAEGU   4
#define GWANGJU 5
#define BUSAN   6
#define JEJU    7


int cityRow[8] = {7, 7, 7, 7, 7, 7, 7, 7};
int cityCol[8] = {0, 1, 2, 3, 4, 5, 6, 7};


// =====================================================
// RFID UID Database
// 대회 당일 도시 RFID 전부 추가
// =====================================================
struct CityTag {
  byte uid[4];
  int city;
};


CityTag cityDB[] = {
  {{0x74, 0x5C, 0xF9, 0x73}, JEJU},


  // 대회 당일 아래 UID 수정/추가
  // {{0x00, 0x00, 0x00, 0x00}, SEOUL},
  // {{0x00, 0x00, 0x00, 0x00}, INCHEON},
  // {{0x00, 0x00, 0x00, 0x00}, SEJONG},
  // {{0x00, 0x00, 0x00, 0x00}, DAEJEON},
  // {{0x00, 0x00, 0x00, 0x00}, DAEGU},
  // {{0x00, 0x00, 0x00, 0x00}, GWANGJU},
  // {{0x00, 0x00, 0x00, 0x00}, BUSAN},
};


// =====================================================
// BFS Data
// =====================================================
bool blocked[ROWS][COLS];


int pathRow[MAX_PATH];
int pathCol[MAX_PATH];
int pathLength = 0;


int currentRow = 0;
int currentCol = 0;


// =====================================================
// Utility
// =====================================================
int limitPower(int p) {
  if (p < 0) return 0;
  if (p > 255) return 255;
  return p;
}


int getTurnPowerNow() {
  if (carryingPallet) return LoadedTurnPower;
  return TurnPower;
}


int getTurnAfterForwardTimeNow() {
  if (carryingPallet) return LoadedTurnAfterForwardTime;
  return TurnAfterForwardTime;
}


// =====================================================
// Motor
// =====================================================
void drive(int dir1, int power1, int dir2, int power2) {
  int leftDir = (dir1 == FORWARD) ? LEFT_FORWARD_LEVEL : !LEFT_FORWARD_LEVEL;
  int rightDir = (dir2 == FORWARD) ? RIGHT_FORWARD_LEVEL : !RIGHT_FORWARD_LEVEL;


  power1 = limitPower(power1 + LeftMotorTrim);
  power2 = limitPower(power2 + RightMotorTrim);


  digitalWrite(pinDIR1, leftDir);
  analogWrite(pinPWM1, power1);


  digitalWrite(pinDIR2, rightDir);
  analogWrite(pinPWM2, power2);
}


void Forward(int power) {
  drive(FORWARD, power, FORWARD, power);
}


void Backward(int power) {
  drive(BACKWARD, power, BACKWARD, power);
}


void TurnLeft(int power) {
  drive(BACKWARD, power, FORWARD, power);
}


void TurnRight(int power) {
  drive(FORWARD, power, BACKWARD, power);
}


void Stop() {
  analogWrite(pinPWM1, 0);
  analogWrite(pinPWM2, 0);
}


// =====================================================
// Buzzer
// =====================================================
void beepStart() {
  tone(pinBuzzer, 262); delay(100);
  tone(pinBuzzer, 330); delay(200);
  noTone(pinBuzzer);
}


void beepCross() {
  tone(pinBuzzer, 330); delay(50);
  noTone(pinBuzzer);
}


void beepArrive() {
  tone(pinBuzzer, 392); delay(200);
  noTone(pinBuzzer);
}
                    

void beepError() {
  tone(pinBuzzer, 150); delay(800);
  noTone(pinBuzzer);
}


void beepFinish() {
  tone(pinBuzzer, 392); delay(120);
  tone(pinBuzzer, 330); delay(120);
  tone(pinBuzzer, 262); delay(250);
  noTone(pinBuzzer);
}


// =====================================================
// Lifter
// =====================================================
void LifterUp() {
  servo.attach(pinServo);
  delay(10);
  servo.write(SERVO_UP);
  delay(500);
  servo.detach();
  delay(10);
}


void LifterDown() {
  servo.attach(pinServo);
  delay(10);
  servo.write(SERVO_DOWN);
  delay(500);
  servo.detach();
  delay(10);
}


// =====================================================
// Pallet Centering
// =====================================================
void palletCenteringMove() {
  Forward(PalletCenterPower);
  delay(PalletCenterTime);
  Stop();
  delay(150);
}


// =====================================================
// Line Tracing
// =====================================================
bool isCrossRaw() {
  int v1 = analogRead(pinLT1);
  int v2 = analogRead(pinLT2);
  return (v1 > LT_MIN_BLACK && v2 > LT_MIN_BLACK);
}


bool isStableCross() {
  int count = 0;


  for (int i = 0; i < 8; i++) {
    int v1 = analogRead(pinLT1);
    int v2 = analogRead(pinLT2);


    if (v1 > LT_MIN_BLACK && v2 > LT_MIN_BLACK) {
      count++;
    }


    delay(3);
  }


  return count >= 6;
}


void lineTraceStep() {
  int v1 = analogRead(pinLT1);
  int v2 = analogRead(pinLT2);


  if (v1 > LT_MIN_BLACK && v2 > LT_MIN_BLACK) {
    Forward(Power);
  }
  else if (v1 > LT_MIN_BLACK) {
    drive(FORWARD, LineTurnLowPower, FORWARD, Power);
  }
  else if (v2 > LT_MIN_BLACK) {
    drive(FORWARD, Power, FORWARD, LineTurnLowPower);
  }
  else {
    Forward(LostLinePower);
  }
}


void escapeCurrentCross() {
  while (isCrossRaw()) {
    Forward(Power);
    delay(5);
  }
}


void passCrossWithoutStop() {
  beepCross();
  Forward(Power);
  delay(SkipLineTime);
}


void moveUntilNextCross(bool stopAtCross) {
  escapeCurrentCross();


  bool wasOnCross = false;


  while (true) {
    bool onCross = isStableCross();


    if (onCross && !wasOnCross) {
      if (stopAtCross) {
        Stop();
        delay(150);
        beepCross();
      } else {
        passCrossWithoutStop();
      }
      break;
    }


    wasOnCross = onCross;
    lineTraceStep();
    delay(5);
  }
}


void goToFirstCrossStart() {
  moveUntilNextCross(false);


  currentRow = START_ROW;
  currentCol = START_COL;
}


// =====================================================
// Turn - 집 데모 V3.4 성공값 반영
// =====================================================
void TurnLeft90() {
  Stop();
  delay(120);


  TurnLeft(getTurnPowerNow());
  delay(Turn90Time);


  Stop();
  delay(170);


  Forward(Power);
  delay(getTurnAfterForwardTimeNow());


  Stop();
  delay(120);
}


void TurnRight90() {
  Stop();
  delay(120);


  TurnRight(getTurnPowerNow());
  delay(Turn90Time);


  Stop();
  delay(170);


  Forward(Power);
  delay(getTurnAfterForwardTimeNow());


  Stop();
  delay(120);
}


void Turn180() {
  Stop();
  delay(150);


  Backward(55);
  delay(120);


  Stop();
  delay(120);


  TurnRight(getTurnPowerNow());
  delay(Turn180Time);


  Stop();
  delay(180);


  Forward(Power);
  delay(100);


  Stop();
  delay(120);
}


// =====================================================
// Direction Logic
// =====================================================
int getDirection(int fromRow, int fromCol, int toRow, int toCol) {
  if (toRow < fromRow) return NORTH;
  if (toRow > fromRow) return SOUTH;
  if (toCol > fromCol) return EAST;
  if (toCol < fromCol) return WEST;
  return heading;
}


void turnToDirection(int targetDir) {
  int diff = (targetDir - heading + 4) % 4;


  if (diff == 1) {
    TurnRight90();
  } else if (diff == 3) {
    TurnLeft90();
  } else if (diff == 2) {
    Turn180();
  }


  heading = targetDir;
}


// =====================================================
// BFS
// =====================================================
bool inRange(int r, int c) {
  return (r >= 0 && r < ROWS && c >= 0 && c < COLS);
}


bool findPathBFS(int sr, int sc, int gr, int gc) {
  bool visited[ROWS][COLS];
  int parentR[ROWS][COLS];
  int parentC[ROWS][COLS];


  for (int r = 0; r < ROWS; r++) {
    for (int c = 0; c < COLS; c++) {
      visited[r][c] = false;
      parentR[r][c] = -1;
      parentC[r][c] = -1;
    }
  }


  int qR[MAX_PATH];
  int qC[MAX_PATH];
  int front = 0;
  int rear = 0;


  visited[sr][sc] = true;
  qR[rear] = sr;
  qC[rear] = sc;
  rear++;


  int dr[4] = {0, 1, -1, 0};
  int dc[4] = {1, 0, 0, -1};


  while (front < rear) {
    int r = qR[front];
    int c = qC[front];
    front++;


    if (r == gr && c == gc) break;


    for (int i = 0; i < 4; i++) {
      int nr = r + dr[i];
      int nc = c + dc[i];


      if (!inRange(nr, nc)) continue;
      if (visited[nr][nc]) continue;
      if (blocked[nr][nc]) continue;


      visited[nr][nc] = true;
      parentR[nr][nc] = r;
      parentC[nr][nc] = c;


      qR[rear] = nr;
      qC[rear] = nc;
      rear++;
    }
  }


  if (!visited[gr][gc]) {
    pathLength = 0;
    return false;
  }


  int tempR[MAX_PATH];
  int tempC[MAX_PATH];
  int len = 0;


  int r = gr;
  int c = gc;


  while (!(r == sr && c == sc)) {
    tempR[len] = r;
    tempC[len] = c;
    len++;


    int pr = parentR[r][c];
    int pc = parentC[r][c];


    r = pr;
    c = pc;
  }


  tempR[len] = sr;
  tempC[len] = sc;
  len++;


  pathLength = len;


  for (int i = 0; i < len; i++) {
    pathRow[i] = tempR[len - 1 - i];
    pathCol[i] = tempC[len - 1 - i];
  }


  return true;
}


// =====================================================
// Path Driving
// =====================================================
void driveCurrentPath(bool stopAtGoal) {
  if (pathLength <= 1) return;


  for (int i = 0; i < pathLength - 1; i++) {
    int fromR = pathRow[i];
    int fromC = pathCol[i];
    int toR = pathRow[i + 1];
    int toC = pathCol[i + 1];


    int targetDir = getDirection(fromR, fromC, toR, toC);


    turnToDirection(targetDir);


    bool isLastMove = (i == pathLength - 2);


    moveUntilNextCross(isLastMove && stopAtGoal);


    currentRow = toR;
    currentCol = toC;
  }


  Stop();
}


// =====================================================
// RFID
// =====================================================
bool isUID(byte a, byte b, byte c, byte d) {
  if (mfrc522.uid.size != 4) return false;


  return mfrc522.uid.uidByte[0] == a &&
         mfrc522.uid.uidByte[1] == b &&
         mfrc522.uid.uidByte[2] == c &&
         mfrc522.uid.uidByte[3] == d;
}


int getCityFromRFID() {
  int count = sizeof(cityDB) / sizeof(cityDB[0]);


  for (int i = 0; i < count; i++) {
    if (isUID(
      cityDB[i].uid[0],
      cityDB[i].uid[1],
      cityDB[i].uid[2],
      cityDB[i].uid[3]
    )) {
      return cityDB[i].city;
    }
  }


  return -1;
}


int readDestinationRFID() {
  unsigned long start = millis();


  while (millis() - start < 5000) {
    if (mfrc522.PICC_IsNewCardPresent()) {
      if (mfrc522.PICC_ReadCardSerial()) {
        int city = getCityFromRFID();


        mfrc522.PICC_HaltA();
        mfrc522.PCD_StopCrypto1();


        if (city != -1) {
          return city;
        }
      }
    }


    delay(100);
  }


  return -1;
}


// =====================================================
// Obstacles
// 진입불가 경로 / 장애물 설정
// =====================================================
void setupObstacles() {
  for (int r = 0; r < ROWS; r++) {
    for (int c = 0; c < COLS; c++) {
      blocked[r][c] = false;
    }
  }


  // 대회 당일 진입불가 좌표 입력 예시
   B3 = row 1, col 2
   blocked[1][2] = true;


   C2 = row 2, col 1
   blocked[2][1] = true;


   D1 = row 3, col 0
   blocked[3][0] = true;

   D6 = row 3, col 5
   blocked[3][5] = true;

   E4 = row 4, col 3
   blocked[4][3] = true;

   E7 = row 4, col 6
   blocked[4][6] = true;

   F5 = row 5, col 4
   blocked[5][4] = true;
 
   G7 = row 7, col 6
   blocked[7][6] = true;

}


// =====================================================
// Mission
// =====================================================
bool goToCoordinate(int targetRow, int targetCol, bool stopAtGoal) {
  bool ok = findPathBFS(currentRow, currentCol, targetRow, targetCol);


  if (!ok) {
    Stop();
    beepError();
    return false;
  }


  driveCurrentPath(stopAtGoal);
  return true;
}


bool goToCity(int city) {
  if (city < 0 || city > 7) {
    beepError();
    return false;
  }


  return goToCoordinate(cityRow[city], cityCol[city], true);
}


bool goToWarehouse(int warehouseNumber) {
  if (warehouseNumber < 1 || warehouseNumber > 8) {
    beepError();
    return false;
  }


  int targetRow = 0;
  int targetCol = warehouseNumber - 1;


  return goToCoordinate(targetRow, targetCol, true);
}


void runMission() {
  for (int i = 0; i < PALLET_COUNT; i++) {


    // 1. 물류창고 위치로 이동
    if (!goToWarehouse(palletWarehouse[i])) return;


    beepArrive();
    delay(300);


    // 2. 팔레트 중앙으로 조금 더 진입
    palletCenteringMove();


    // 3. 리프터 상승
    LifterUp();
    delay(700);


    // 4. 상차 상태 ON
    carryingPallet = true;


    // 5. 팔레트 RFID 읽기
    int destCity = readDestinationRFID();


    if (destCity < 0) {
      Stop();
      beepError();
      carryingPallet = false;
      return;
    }


    // 6. 행선지 도시로 이동
    if (!goToCity(destCity)) {
      carryingPallet = false;
      return;
    }


    beepArrive();
    delay(300);


    // 7. 하역
    LifterDown();
    delay(500);


    // 8. 상차 상태 OFF
    carryingPallet = false;


    // 9. 다음 팔레트 준비
    delay(500);
  }


  Stop();
  beepFinish();
}


// =====================================================
// Setup / Loop
// =====================================================
void setup() {
  pinMode(pinDIR1, OUTPUT);
  pinMode(pinPWM1, OUTPUT);
  pinMode(pinDIR2, OUTPUT);
  pinMode(pinPWM2, OUTPUT);


  pinMode(pinBuzzer, OUTPUT);
  noTone(pinBuzzer);


  Serial.begin(9600);


  LifterDown();


  SPI.begin();
  mfrc522.PCD_Init();


  setupObstacles();


  Stop();


  Serial.println("JELLIBI AGV FINAL MASTER CODE V4.0 READY");
  Serial.println("DEMO V3.4 SUCCESS VALUES APPLIED");
}


void loop() {
  if (RunState == 0) {
    if (mfrc522.PICC_IsNewCardPresent()) {
      if (mfrc522.PICC_ReadCardSerial()) {


        mfrc522.PICC_HaltA();
        mfrc522.PCD_StopCrypto1();


        RunState = 1;


        beepStart();


        heading = EAST;


        goToFirstCrossStart();


        runMission();


        RunState = 0;
        delay(1000);
      }
    }
  }
}



