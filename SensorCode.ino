/*
  M5Stack ATOM S3 - Movement Monitor & ESP-NOW Sender

  WHITE = STILL
  GREEN = MOVEMENT
  RED   = TOO FAST

  Features:
- Built-in accelerometer
- Smoothed acceleration readings
- Movement hysteresis
- ESP-NOW telemetry
- Serial telemetry logging
- ESP-NOW delivery confirmation
- Receives threshold updates from XIAO ESP32S3
- Applies thresholds immediately
- Request ID protection
- Display updates only when status or thresholds change

  Receiver: Seeed XIAO ESP32S3
*/

// =====================================================
// 1. LIBRARIES
// =====================================================

#include <M5Unified.h>
#include <esp_now.h>
#include <esp_idf_version.h>
#include <WiFi.h>
#include <math.h>
#include <string.h>

// =====================================================
// 2. RECEIVER MAC ADDRESS
// =====================================================

uint8_t receiverAddress[] = {
  0x14, 0xC1, 0x9F, 0x51, 0x4C, 0x88
};

// =====================================================
// 3. ESP-NOW STRUCTURES
// IMPORTANT: Must match XIAO receiver exactly.
// =====================================================

typedef struct struct_message {
  char a[32];
  int b;
  float c;
  bool d;
  float e;
  float f;
  uint32_t g;
} struct_message;

typedef struct command_message {
  uint32_t request_num;
  float new_movement_th;
  float new_speed_th;
  uint8_t flags;
} command_message;

struct_message outgoingData;

esp_now_peer_info_t peerInfo;

// =====================================================
// 4. THRESHOLDS
// =====================================================

// Initial values (tuned for total acceleration magnitude, ~1.0 g at rest).
// Replaced when a valid command arrives from the XIAO controller.

float movementThreshold = 1.2f;
float speedThreshold = 3.0f;

uint32_t lastAppliedRequest = 0;

// =====================================================
// 5. ACCELEROMETER
// =====================================================

float ax = 0.0f, ay = 0.0f, az = 1.0f;

float movementMagnitude = 1.0f;
float filteredMagnitude = 1.0f;

// Higher alpha = faster response to movement (0.0 to 1.0)
const float MOVEMENT_FILTER = 0.45f;

// =====================================================
// 6. TIMING
// =====================================================

unsigned long lastSample = 0;
unsigned long lastSend = 0;

const unsigned long SAMPLE_INTERVAL = 20;
const unsigned long SEND_INTERVAL = 150;

// =====================================================
// 7. MOVEMENT STATUS
// =====================================================

enum MovementStatus {
  STILL,
  MOVING,
  TOO_FAST
};

MovementStatus currentStatus = STILL;

const float MOVEMENT_HYSTERESIS = 0.15f;
const float SPEED_HYSTERESIS = 0.25f;

// =====================================================
// 8. COMMAND RECEIVING
// =====================================================

volatile bool commandReceived = false;

portMUX_TYPE commandMux =
  portMUX_INITIALIZER_UNLOCKED;

command_message pendingCommand;

// =====================================================
// 9. DELIVERY CALLBACK TRACKING
// =====================================================

volatile uint32_t pendingSuccessCount = 0;
volatile uint32_t pendingFailureCount = 0;

portMUX_TYPE sendMux =
  portMUX_INITIALIZER_UNLOCKED;

// =====================================================
// 10. HELPER FUNCTIONS
// =====================================================

const char* getStatusName(MovementStatus status) {

  switch (status) {

    case STILL:
      return "STILL";

    case MOVING:
      return "MOVEMENT";

    case TOO_FAST:
      return "TOO FAST";
  }

  return "UNKNOWN";
}

MovementStatus evaluateStatus(float mag, MovementStatus prevStatus) {

  float moveLow = movementThreshold - MOVEMENT_HYSTERESIS;
  if (moveLow < 0.0f) {
    moveLow = 0.0f;
  }

  float speedLow = speedThreshold - SPEED_HYSTERESIS;
  if (speedLow < movementThreshold) {
    speedLow = movementThreshold;
  }

  switch (prevStatus) {

    case STILL:
      if (mag >= speedThreshold) {
        return TOO_FAST;
      }
      if (mag >= movementThreshold) {
        return MOVING;
      }
      return STILL;

    case MOVING:
      if (mag >= speedThreshold) {
        return TOO_FAST;
      }
      if (mag < moveLow) {
        return STILL;
      }
      return MOVING;

    case TOO_FAST:
      if (mag < speedLow) {
        if (mag >= movementThreshold) {
          return MOVING;
        }
        return STILL;
      }
      return TOO_FAST;
  }

  return STILL;
}

// =====================================================
// 11. DISPLAY
// =====================================================

void updateDisplay() {

  uint16_t backgroundColor;
  uint16_t textColor;

  switch (currentStatus) {

    case STILL:
      backgroundColor = TFT_WHITE;
      textColor = TFT_BLACK;
      break;

    case MOVING:
      backgroundColor = TFT_GREEN;
      textColor = TFT_BLACK;
      break;

    case TOO_FAST:
      backgroundColor = TFT_RED;
      textColor = TFT_WHITE;
      break;
  }

  M5.Display.startWrite();
  M5.Display.fillScreen(backgroundColor);

  M5.Display.setTextColor(textColor, backgroundColor);
  M5.Display.setTextDatum(middle_center);

  M5.Display.setTextSize(2);

  M5.Display.drawString(
    getStatusName(currentStatus),
    M5.Display.width() / 2,
    14
  );

  M5.Display.setTextSize(1);

  char buffer[40];

  snprintf(
    buffer,
    sizeof(buffer),
    "Accel: %.2f g",
    movementMagnitude
  );

  M5.Display.drawString(
    buffer,
    M5.Display.width() / 2,
    32
  );

  snprintf(
    buffer,
    sizeof(buffer),
    "Move: %.1f Fast: %.1f",
    movementThreshold,
    speedThreshold
  );

  M5.Display.drawString(
    buffer,
    M5.Display.width() / 2,
    46
  );

  snprintf(
    buffer,
    sizeof(buffer),
    "Request: %lu",
    (unsigned long)lastAppliedRequest
  );

  M5.Display.drawString(
    buffer,
    M5.Display.width() / 2,
    60
  );

  M5.Display.endWrite();
}

// =====================================================
// 12. ACCELEROMETER PROCESSING
// =====================================================

void readMovement() {

  M5.Imu.getAccelData(&ax, &ay, &az);

  if (!isfinite(ax) || !isfinite(ay) || !isfinite(az)) {
    return;
  }

  float rawMagnitude = sqrt(ax * ax + ay * ay + az * az);

  filteredMagnitude += MOVEMENT_FILTER *
    (rawMagnitude - filteredMagnitude);

  movementMagnitude = filteredMagnitude;

  MovementStatus previousStatus = currentStatus;
  currentStatus = evaluateStatus(movementMagnitude, previousStatus);

  if (currentStatus != previousStatus) {

    Serial.println();
    Serial.println("========== STATUS CHANGED ==========");

    Serial.printf(
      "Previous: %s\n",
      getStatusName(previousStatus)
    );

    Serial.printf(
      "Current: %s\n",
      getStatusName(currentStatus)
    );

    Serial.printf(
      "Acceleration: %.3f g\n",
      movementMagnitude
    );

    Serial.println("====================================");

    updateDisplay();
  }
}

// =====================================================
// 13. ESP-NOW SEND CALLBACK
// =====================================================

#if ESP_IDF_VERSION_MAJOR >= 5

void OnDataSent(
  const wifi_tx_info_t *info,
  esp_now_send_status_t status
) {

#else

void OnDataSent(
  const uint8_t *mac_addr,
  esp_now_send_status_t status
) {

#endif

  portENTER_CRITICAL(&sendMux);

  if (status == ESP_NOW_SEND_SUCCESS) {
    pendingSuccessCount++;
  }
  else {
    pendingFailureCount++;
  }

  portEXIT_CRITICAL(&sendMux);
}

// =====================================================
// 14. CHECK DELIVERY RESULTS
// =====================================================

void checkSendResult() {

  uint32_t successes;
  uint32_t failures;

  portENTER_CRITICAL(&sendMux);

  successes = pendingSuccessCount;
  failures = pendingFailureCount;

  pendingSuccessCount = 0;
  pendingFailureCount = 0;

  portEXIT_CRITICAL(&sendMux);

  for (uint32_t i = 0; i < successes; i++) {

    Serial.println(
      "[DELIVERY SUCCESS] Receiver acknowledged packet."
    );
  }

  for (uint32_t i = 0; i < failures; i++) {

    Serial.println(
      "[DELIVERY FAILED] Receiver did not acknowledge packet."
    );
  }
}

// =====================================================
// 15. SEND TELEMETRY TO XIAO
// =====================================================

void sendTelemetry() {

  memset(&outgoingData, 0, sizeof(outgoingData));

  switch (currentStatus) {

    case STILL:
      strcpy(outgoingData.a, "STILL");
      outgoingData.b = 0;
      break;

    case MOVING:
      strcpy(outgoingData.a, "MOVEMENT");
      outgoingData.b = 1;
      break;

    case TOO_FAST:
      strcpy(outgoingData.a, "TOO FAST");
      outgoingData.b = 2;
      break;
  }

  outgoingData.c = movementMagnitude;

  outgoingData.d = (currentStatus != STILL);

  outgoingData.e = movementThreshold;

  outgoingData.f = speedThreshold;

  outgoingData.g = lastAppliedRequest;

  Serial.println();
  Serial.println("========== ESP-NOW SENDING ==========");

  Serial.printf(
    "Status: %s\n",
    outgoingData.a
  );

  Serial.printf(
    "Status ID: %d\n",
    outgoingData.b
  );

  Serial.printf(
    "Acceleration: %.3f g\n",
    outgoingData.c
  );

  Serial.printf(
    "Movement detected: %s\n",
    outgoingData.d ? "YES" : "NO"
  );

  Serial.printf(
    "Movement threshold: %.2f g\n",
    outgoingData.e
  );

  Serial.printf(
    "Too fast threshold: %.2f g\n",
    outgoingData.f
  );

  Serial.printf(
    "Applied request ID: %lu\n",
    (unsigned long)outgoingData.g
  );

  esp_err_t result = esp_now_send(
    receiverAddress,
    (uint8_t*)&outgoingData,
    sizeof(outgoingData)
  );

  if (result == ESP_OK) {
    Serial.println("[ESP-NOW] Packet queued.");
  }
  else {
    Serial.printf(
      "[ESP-NOW] Send error: %d\n",
      result
    );
  }

  Serial.println("=====================================");
}

// =====================================================
// 16. RECEIVE THRESHOLD COMMAND FROM XIAO
// =====================================================

void OnDataRecv(
  const esp_now_recv_info_t *info,
  const uint8_t *data,
  int len
) {

  if (len != sizeof(command_message)) {
    return;
  }

  command_message received;

  memcpy(
    &received,
    data,
    sizeof(received)
  );

  if (received.flags != 1) {
    return;
  }

  if (
    !isfinite(received.new_movement_th) ||
    !isfinite(received.new_speed_th)
  ) {
    return;
  }

  if (
    received.new_movement_th < 0.1f ||
    received.new_speed_th <= received.new_movement_th
  ) {
    return;
  }

  portENTER_CRITICAL(&commandMux);

  pendingCommand = received;
  commandReceived = true;

  portEXIT_CRITICAL(&commandMux);
}

// =====================================================
// 17. PROCESS RECEIVED THRESHOLD COMMAND
// =====================================================

void processCommand() {

  command_message cmd;
  bool available = false;

  portENTER_CRITICAL(&commandMux);

  if (commandReceived) {

    cmd = pendingCommand;
    commandReceived = false;
    available = true;
  }

  portEXIT_CRITICAL(&commandMux);

  if (!available) {
    return;
  }

  if (cmd.request_num <= lastAppliedRequest) {

    Serial.printf(
      "[COMMAND IGNORED] Old request ID: %lu\n",
      (unsigned long)cmd.request_num
    );

    return;
  }

  movementThreshold = cmd.new_movement_th;
  speedThreshold = cmd.new_speed_th;
  lastAppliedRequest = cmd.request_num;

  Serial.println();
  Serial.println("=====================================");
  Serial.println("      NEW THRESHOLDS RECEIVED");
  Serial.println("=====================================");

  Serial.printf(
    "Request ID: %lu\n",
    (unsigned long)lastAppliedRequest
  );

  Serial.printf(
    "New movement threshold: %.2f g\n",
    movementThreshold
  );

  Serial.printf(
    "New too fast threshold: %.2f g\n",
    speedThreshold
  );

  Serial.println("Thresholds successfully applied.");
  Serial.println("=====================================");

  MovementStatus previousStatus = currentStatus;
  currentStatus = evaluateStatus(movementMagnitude, previousStatus);

  updateDisplay();

  if (currentStatus != previousStatus) {

    Serial.printf(
      "Status changed to: %s\n",
      getStatusName(currentStatus)
    );
  }
}

// =====================================================
// 18. SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  auto cfg = M5.config();

  M5.begin(cfg);

  M5.Display.setRotation(0);
  M5.Display.setTextDatum(middle_center);

  M5.Display.fillScreen(TFT_BLACK);

  M5.Display.setTextColor(TFT_WHITE);
  M5.Display.setTextSize(2);

  M5.Display.drawString(
    "STARTING...",
    M5.Display.width() / 2,
    M5.Display.height() / 2
  );

  delay(1000);

  if (!M5.Imu.begin()) {

    Serial.println("IMU initialization failed!");

    M5.Display.fillScreen(TFT_RED);

    M5.Display.drawString(
      "IMU ERROR",
      M5.Display.width() / 2,
      M5.Display.height() / 2
    );

    while (true) {
      delay(1000);
    }
  }

  Serial.println("IMU initialized.");

  WiFi.mode(WIFI_STA);
  WiFi.setChannel(1);

  Serial.print("ATOM S3 MAC: ");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {

    Serial.println("ESP-NOW initialization failed!");

    while (true) {
      delay(1000);
    }
  }

  esp_now_register_recv_cb(OnDataRecv);
  esp_now_register_send_cb(OnDataSent);

  memset(&peerInfo, 0, sizeof(peerInfo));

  memcpy(
    peerInfo.peer_addr,
    receiverAddress,
    6
  );

  peerInfo.channel = 1;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {

    Serial.println("Failed to add XIAO receiver!");

    while (true) {
      delay(1000);
    }
  }

  Serial.println();
  Serial.println("=====================================");
  Serial.println("           ATOM S3 READY");
  Serial.println("=====================================");

  Serial.println("ESP-NOW initialized.");
  Serial.println("XIAO peer added.");
  Serial.println("Waiting for threshold commands...");

  Serial.println();
  Serial.println("Display colours:");
  Serial.println("WHITE = STILL");
  Serial.println("GREEN = MOVEMENT");
  Serial.println("RED = TOO FAST");

  Serial.println();
  Serial.println("Default thresholds:");
  Serial.printf("Movement: %.2f g\n", movementThreshold);
  Serial.printf("Too fast: %.2f g\n", speedThreshold);

  Serial.println("=====================================");

  updateDisplay();
}

// =====================================================
// 19. MAIN LOOP
// =====================================================

void loop() {

  M5.update();

  unsigned long now = millis();

  checkSendResult();
  processCommand();

  if (now - lastSample >= SAMPLE_INTERVAL) {

    lastSample = now;

    readMovement();
  }

  if (now - lastSend >= SEND_INTERVAL) {

    lastSend = now;

    sendTelemetry();
  }

  delay(1);
}