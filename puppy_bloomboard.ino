#include <ESP_I2S.h>
#include <esp_now.h>
#include <WiFi.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Adafruit_NeoPixel.h>
#include <Preferences.h>
#include <string.h>

// ===============================================================
// PREFERENCES (PERMANENT STORAGE)
// ===============================================================
Preferences preferences;

// ===============================================================
// I2S AUDIO CONFIGURATION (MAX98357)
// ===============================================================
I2SClass I2S;

const int bclkPin = 2;   // BCLK connected to D1
const int lrclkPin = 9;  // LRC connected to D10
const int dataPin = 1;   // Data (DIN) connected to D0

const int sampleRate = 16000; // 16 kHz sample rate

// Volume settings (stored in preferences)
int speakerVolume = 50; // Default 50% (Range: 0 to 100)
const int VOLUME_STEP = 5;

// ===============================================================
// PIN CONFIGURATION
// ===============================================================

const int PIN_BTN_SEND = D6;
const int PIN_BTN_UP   = D8;
const int PIN_BTN_DOWN = D9;

const int PIN_CLK = D2;
const int PIN_DT  = D3;

#define PIN_NEOPIXEL D7
#define NUM_LEDS 768
#define LED_BRIGHTNESS 100

LiquidCrystal_I2C lcd(0x27, 16, 2);

Adafruit_NeoPixel pixels(
    NUM_LEDS,
    PIN_NEOPIXEL,
    NEO_GRB + NEO_KHZ800
);

// ===============================================================
// CUSTOM LED GROUPS CONFIGURATION
// ===============================================================

const int groups[][72] = {
  {152, 153, 154, 161, 162, 163, 169, 170, 186, 320, 321, 324, 329, 330, 331, 337, 338, 339, 345, 346, 348, 354}, // Group 1
  {63, 80, 81, 82, 83, 84, 85, 88, 89, 90, 91, 92, 93, 112, 112, 113, 115, 116, 120, 123, 124, 199, 215, 256, 265, 266, 272, 273, 274, 275, 280, 281, 282, 289, 290, 291, 292, 298, 299, 306, 307}, // Group 2
  {117, 118, 119, 127, 278, 279, 294, 295, 302, 303, 311, 319, 344, 352, 353, 360, 361, 362, 368, 369},  // Group 3
  {20, 21, 26, 27, 28, 29, 30, 31, 32, 35, 38, 39, 45, 46, 47, 51, 52, 53, 54, 55, 59, 60, 61, 88, 195, 196, 197, 203, 204, 205, 206, 207, 213, 214, 215, 222, 231, 288, 296, 304, 305, 312, 313, 314, 315, 316, 449, 450, 451, 457, 458, 459, 466, 467},  // Group 4
  {453, 454, 460, 461, 462, 463, 468, 469, 470, 471, 477, 478, 479, 512, 513, 514, 515, 520, 521, 522, 523, 528, 529, 530, 536, 537, 538, 539, 540, 544, 545, 546, 547, 548, 552, 553, 554, 555, 556, 557, 564, 565, 571, 572, 573, 574, 575, 711},  // Group 5
  {474, 475, 481, 482, 489, 490, 491, 497, 498, 499, 505, 506, 507, 508, 643, 644, 649, 650, 651, 652, 657, 658, 659},  // Group 6
  {483, 484, 485, 486, 491, 492, 493, 494, 500, 501, 502, 503, 509, 510, 511, 560, 561, 568, 569, 570, 645, 646, 647, 704, 705, 706, 707, 714, 715, 722, 723, 731},  // Group 7
  {655, 661, 662, 663, 666, 669, 670, 671, 672, 677, 678, 679, 685, 686, 712, 720, 736, 738, 739, 744, 745, 746, 747, 752, 753, 754, 755},  // Group 8
  {674, 675, 682, 683, 690, 691, 699, 700},  // Group 9
  {709, 710, 716, 717, 718, 719, 724, 725, 726, 727, 732, 733, 734},  // Group 10
  {767}   // Group 11
};

const int groupSizes[] = {
  22, 41, 20, 60, 48, 23, 32, 27, 8, 13, 1
};

const int NUM_GROUPS = 11;

uint32_t groupColors[11];

// ===============================================================
// ATOMS3 MAC ADDRESS
// ===============================================================

uint8_t atomS3Address[] = {
    0x7C, 0xE8, 0xB1, 0xE4, 0x44, 0x8C
};

// ===============================================================
// ESP-NOW DATA STRUCTURES
// ===============================================================

typedef struct struct_message {
    char a[32];
    int b;
    float c;
    bool d;
    float e;
    float f;
    uint32_t g;
} struct_message;

struct_message incomingData;

typedef struct command_message {
    uint32_t request_num;
    float new_movement_th;
    float new_speed_th;
    uint8_t flags;
} command_message;

command_message outgoingCmd;

esp_now_peer_info_t peerInfo;

// ===============================================================
// ADJUSTABLE SETTINGS
// ===============================================================

float targetMovementThreshold = 2;
float targetSpeedThreshold = 3.0;

const float THRESHOLD_STEP = 0.1;

const float MIN_MOVE_THRESHOLD = 0.1;
const float MIN_FAST_THRESHOLD = 0.2;

// LED cooldown (Local only)
unsigned long MOVEMENT_COOLDOWN = 1000;
const unsigned long MIN_COOLDOWN = 1000;
const unsigned long MAX_COOLDOWN = 60000;
const unsigned long COOLDOWN_STEP = 1000;

// ===============================================================
// OPERATION MODES
// ===============================================================
enum OperatingMode {
    MODE_REPETITION,
    MODE_ENDURANCE
};

OperatingMode currentMode = MODE_REPETITION;

// ===============================================================
// ENDURANCE MODE SETTINGS
// ===============================================================
unsigned long enduranceTotalTime = 60000; // Default 60 seconds
unsigned long enduranceStartTime = 0;
int enduranceActiveGroupsCount = 0;
bool enduranceHolding = false;
unsigned long enduranceHoldStartTime = 0;

// ===============================================================
// MENU SYSTEM
// ===============================================================

enum MenuItem {
    MOVE_THRESHOLD,
    FAST_THRESHOLD,
    LED_COOLDOWN,
    SPEAKER_VOLUME,
    ENDURANCE_TIME,
    OPERATION_MODE_MENU
};

MenuItem selectedMenu = MOVE_THRESHOLD;
const int MENU_ITEMS = 6;

// ===============================================================
// ESP-NOW STATE
// ===============================================================

uint32_t currentRequestNum = 1;

volatile bool displayNeedsUpdate = true;
volatile bool newTelemetryReceived = false;
volatile bool movementDetected = false;
volatile bool tooFastDetected = false;

// ===============================================================
// BUTTON DEBOUNCING
// ===============================================================

const unsigned long DEBOUNCE_DELAY = 250;

unsigned long lastSendPress = 0;
unsigned long lastUpPress = 0;
unsigned long lastDownPress = 0;

// ===============================================================
// ROTARY ENCODER
// ===============================================================

int lastEncoderState = 0;
int encoderPosition = 0;

const int encoderTable[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

// ===============================================================
// NEOPIXEL PROGRESS & ANIMATIONS
// ===============================================================

uint32_t redColor;

int currentGroup = 0;
bool celebrationPlayed = false;

unsigned long lastMovementMillis = 0;

// ===============================================================
// RED ALERT SETTINGS
// ===============================================================

unsigned long fastAlertStart = 0;
volatile bool isFastAlertActive = false;
const unsigned long FAST_ALERT_DURATION = 1000;

// ===============================================================
// AUDIO FUNCTIONS
// ===============================================================

void playTone(float freq, int durationMs) {
    float phaseStep = 2.0f * PI * freq / sampleRate;
    float phase = 0.0f;

    int16_t buffer[64];
    float volumeScale = (float)speakerVolume / 100.0f;

    unsigned long startMillis = millis();
    while (millis() - startMillis < durationMs) {
        for (int i = 0; i < 64; i++) {
            buffer[i] = (int16_t)(sinf(phase) * 12000.0f * volumeScale);
            phase += phaseStep;
            if (phase >= 2.0f * PI) {
                phase -= 2.0f * PI;
            }
        }
        I2S.write((uint8_t*)buffer, sizeof(buffer));
    }
}

void playTwoToneCheer() {
    playTone(1318.51f, 70);  // E6
    playTone(1975.54f, 120); // B6
}

void playFiveToneCelebration() {
    playTone(523.25f, 80);   // C5
    playTone(659.25f, 80);   // E5
    playTone(783.99f, 80);   // G5
    playTone(1046.50f, 100); // C6
    playTone(1567.98f, 220); // G6
}

// ===============================================================
// RESTORE ACTIVE LED GROUPS
// ===============================================================

void restoreGroupPixels() {
    pixels.clear();
    for (int i = 0; i < currentGroup; i++) {
        for (int j = 0; j < groupSizes[i]; j++) {
            int ledPosition = groups[i][j];
            if (ledPosition >= 0 && ledPosition < NUM_LEDS) {
                pixels.setPixelColor(ledPosition, groupColors[i]);
            }
        }
    }
    pixels.show();
}

// ===============================================================
// MOVEMENT ANIMATION (REPETITION MODE)
// ===============================================================

void triggerMovementAnimation() {
    unsigned long now = millis();

    if (now - lastMovementMillis < MOVEMENT_COOLDOWN) {
        return;
    }

    if (currentGroup >= NUM_GROUPS) {
        Serial.println("[MOVEMENT] Cycle complete! Restarting from Group 1...");
        pixels.clear();
        pixels.show();
        currentGroup = 0;
        celebrationPlayed = false;
    }

    for (int j = 0; j < groupSizes[currentGroup]; j++) {
        int ledPosition = groups[currentGroup][j];
        if (ledPosition >= 0 && ledPosition < NUM_LEDS) {
            pixels.setPixelColor(ledPosition, groupColors[currentGroup]);
        }
    }
    pixels.show();

    int activatedGroupNumber = currentGroup + 1;
    currentGroup++;
    lastMovementMillis = now;

    if (activatedGroupNumber == 10) {
        playFiveToneCelebration();
        celebrationPlayed = true;
    } else if (currentGroup == NUM_GROUPS) {
        if (!celebrationPlayed) {
            playFiveToneCelebration();
            celebrationPlayed = true;
        } else {
            playTwoToneCheer();
        }
    } else {
        playTwoToneCheer();
    }
}

// ===============================================================
// TOO FAST RED ALERT
// ===============================================================

void triggerTooFastAnimation() {
    if (isFastAlertActive) {
        return;
    }

    isFastAlertActive = true;
    fastAlertStart = millis();

    for (int i = 0; i < NUM_LEDS; i++) {
        pixels.setPixelColor(i, redColor);
    }

    pixels.show();
    Serial.println("[NEOPIXEL] TOO FAST - RED ALERT STARTED");
}

// ===============================================================
// LCD MENU DISPLAY
// ===============================================================

void updateDisplay() {
    char line0[17];
    char line1[17];

    switch (selectedMenu) {
        case MOVE_THRESHOLD:
            snprintf(line0, sizeof(line0), ">MOVE THRESHOLD");
            snprintf(line1, sizeof(line1), "Target: %.1f", targetMovementThreshold);
            break;
        case FAST_THRESHOLD:
            snprintf(line0, sizeof(line0), ">TOO FAST THRESH");
            snprintf(line1, sizeof(line1), "Target: %.1f", targetSpeedThreshold);
            break;
        case LED_COOLDOWN:
            snprintf(line0, sizeof(line0), ">LED COOLDOWN");
            snprintf(line1, sizeof(line1), "Time: %lu sec", MOVEMENT_COOLDOWN / 1000);
            break;
        case SPEAKER_VOLUME:
            snprintf(line0, sizeof(line0), ">SPEAKER VOLUME");
            snprintf(line1, sizeof(line1), "Volume: %d %%", speakerVolume);
            break;
        case ENDURANCE_TIME:
            snprintf(line0, sizeof(line0), ">ENDURANCE TIME");
            snprintf(line1, sizeof(line1), "Time: %lu sec", enduranceTotalTime / 1000);
            break;
        case OPERATION_MODE_MENU:
            snprintf(line0, sizeof(line0), ">MODE SELECT");
            if (currentMode == MODE_REPETITION) {
                snprintf(line1, sizeof(line1), "Mode: Repetition");
            } else {
                snprintf(line1, sizeof(line1), "Mode: Endurance");
            }
            break;
    }

    lcd.setCursor(0, 0);
    lcd.print("                ");
    lcd.setCursor(0, 0);
    lcd.print(line0);

    lcd.setCursor(0, 1);
    lcd.print("                ");
    lcd.setCursor(0, 1);
    lcd.print(line1);
}

// ===============================================================
// MENU NAVIGATION
// ===============================================================

void navigateMenu(int direction) {
    int current = (int)selectedMenu;
    current += direction;

    if (current < 0) {
        current = MENU_ITEMS - 1;
    }
    if (current >= MENU_ITEMS) {
        current = 0;
    }

    selectedMenu = (MenuItem)current;
    encoderPosition = 0;
    displayNeedsUpdate = true;
}

// ===============================================================
// ADJUST SELECTED SETTING
// ===============================================================

void adjustSelectedSetting(int direction) {
    switch (selectedMenu) {
        case MOVE_THRESHOLD:
            targetMovementThreshold += direction * THRESHOLD_STEP;
            if (targetMovementThreshold < MIN_MOVE_THRESHOLD) {
                targetMovementThreshold = MIN_MOVE_THRESHOLD;
            }
            if (targetMovementThreshold >= targetSpeedThreshold) {
                targetMovementThreshold = targetSpeedThreshold - THRESHOLD_STEP;
            }
            break;
        case FAST_THRESHOLD:
            targetSpeedThreshold += direction * THRESHOLD_STEP;
            if (targetSpeedThreshold < MIN_FAST_THRESHOLD) {
                targetSpeedThreshold = MIN_FAST_THRESHOLD;
            }
            if (targetSpeedThreshold <= targetMovementThreshold) {
                targetSpeedThreshold = targetMovementThreshold + THRESHOLD_STEP;
            }
            break;
        case LED_COOLDOWN:
            if (direction > 0) {
                if (MOVEMENT_COOLDOWN < MAX_COOLDOWN) {
                    MOVEMENT_COOLDOWN += COOLDOWN_STEP;
                }
            } else {
                if (MOVEMENT_COOLDOWN > MIN_COOLDOWN) {
                    MOVEMENT_COOLDOWN -= COOLDOWN_STEP;
                }
            }
            break;
        case SPEAKER_VOLUME:
            speakerVolume += direction * VOLUME_STEP;
            if (speakerVolume > 100) speakerVolume = 100;
            if (speakerVolume < 0) speakerVolume = 0;
            preferences.putInt("volume", speakerVolume);
            break;
        case ENDURANCE_TIME:
            if (direction > 0) {
                enduranceTotalTime += 15000; // Add 15 seconds
                if (enduranceTotalTime > 300000) enduranceTotalTime = 300000; // Max 5 mins
            } else {
                if (enduranceTotalTime > 15000) {
                    enduranceTotalTime -= 15000; // Subtract 15 seconds
                }
            }
            break;
        case OPERATION_MODE_MENU:
            if (direction > 0) {
                currentMode = MODE_ENDURANCE;
            } else {
                currentMode = MODE_REPETITION;
            }
            break;
    }
    displayNeedsUpdate = true;
}

// ===============================================================
// ESP-NOW CALLBACKS
// ===============================================================

void OnDataSent(const wifi_tx_info_t *txInfo, esp_now_send_status_t status) {}

void OnDataRecv(const esp_now_recv_info *info, const uint8_t *data, int len) {
    if (isFastAlertActive || (currentMode == MODE_ENDURANCE)) {
        return;
    }

    if (len != sizeof(struct_message)) {
        return;
    }

    memcpy(&incomingData, data, sizeof(struct_message));

    if (incomingData.c >= incomingData.f || strcasestr(incomingData.a, "fast") != NULL) {
        tooFastDetected = true;
        return;
    }

    if (incomingData.d == true) {
        movementDetected = true;
    }

    newTelemetryReceived = true;
    displayNeedsUpdate = true;
}

// ===============================================================
// SEND THRESHOLDS
// ===============================================================

void sendThresholdUpdate() {
    outgoingCmd.request_num = currentRequestNum;
    outgoingCmd.new_movement_th = targetMovementThreshold;
    outgoingCmd.new_speed_th = targetSpeedThreshold;
    outgoingCmd.flags = 1;

    esp_err_t result = esp_now_send(atomS3Address, (uint8_t *)&outgoingCmd, sizeof(outgoingCmd));

    if (result == ESP_OK) {
        currentRequestNum++;
    }
    displayNeedsUpdate = true;
}

// ===============================================================
// SETUP
// ===============================================================

void setup() {
    Serial.begin(115200);
    delay(1000);

    preferences.begin("settings", false);
    speakerVolume = preferences.getInt("volume", 50);

    I2S.setPins(bclkPin, lrclkPin, dataPin);
    if (!I2S.begin(I2S_MODE_STD, sampleRate, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO)) {
        Serial.println("Failed to initialize I2S engine!");
        while (1);
    }
    Serial.println("I2S Initialized.");

    Wire.begin(D4, D5);
    lcd.init();
    lcd.backlight();
    lcd.setCursor(0, 0);
    lcd.print("ATOM-S3 CTRL");
    lcd.setCursor(0, 1);
    lcd.print("Initializing...");

    pixels.begin();
    pixels.setBrightness(LED_BRIGHTNESS);

    groupColors[0] = pixels.Color(255, 180, 0);   
    groupColors[1] = pixels.Color(50, 100, 30);   
    groupColors[2] = pixels.Color(200, 0, 255);   
    groupColors[3] = pixels.Color(255, 100, 0);   
    groupColors[4] = pixels.Color(255, 180, 0);   
    groupColors[5] = pixels.Color(100, 50, 100);  
    groupColors[6] = pixels.Color(255, 100, 0);   
    groupColors[7] = pixels.Color(50, 100, 30);   
    groupColors[8] = pixels.Color(255, 180, 0);   
    groupColors[9] = pixels.Color(200, 0, 255);   
    groupColors[10] = pixels.Color(200, 0, 255);  

    redColor = pixels.Color(255, 0, 0);

    pixels.clear();
    pixels.show();

    currentGroup = 0;
    celebrationPlayed = false;
    lastMovementMillis = millis() - MOVEMENT_COOLDOWN;

    pinMode(PIN_BTN_SEND, INPUT_PULLUP);
    pinMode(PIN_BTN_UP, INPUT_PULLUP);
    pinMode(PIN_BTN_DOWN, INPUT_PULLUP);

    pinMode(PIN_CLK, INPUT_PULLUP);
    pinMode(PIN_DT, INPUT_PULLUP);

    lastEncoderState = (digitalRead(PIN_CLK) << 1) | digitalRead(PIN_DT);
    encoderPosition = 0;

    delay(1000);

    WiFi.mode(WIFI_STA);
    WiFi.setChannel(1);

    if (esp_now_init() != ESP_OK) {
        lcd.clear();
        lcd.print("ESP-NOW ERROR");
        return;
    }

    esp_now_register_send_cb(OnDataSent);
    esp_now_register_recv_cb(OnDataRecv);

    memset(&peerInfo, 0, sizeof(peerInfo));
    memcpy(peerInfo.peer_addr, atomS3Address, 6);
    peerInfo.channel = 1;
    peerInfo.encrypt = false;

    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
        lcd.clear();
        lcd.print("PEER ERROR");
        return;
    }

    strcpy(incomingData.a, "Waiting...");
    incomingData.d = false;
    incomingData.e = 0.3;
    incomingData.f = 3.0;
    incomingData.g = 0;

    selectedMenu = MOVE_THRESHOLD;
    updateDisplay();

    Serial.println("Controller Ready with Mode Select menu added!");
}

// ===============================================================
// MAIN LOOP
// ===============================================================

void loop() {
    unsigned long now = millis();

    // OPERATION MODE HANDLERS
    if (currentMode == MODE_ENDURANCE) {
        // ENDURANCE MODE LOGIC
        if (!enduranceHolding) {
            unsigned long elapsed = now - enduranceStartTime;
            unsigned long timePerGroup = enduranceTotalTime / NUM_GROUPS;
            
            int targetGroupCount = elapsed / timePerGroup;
            if (targetGroupCount > NUM_GROUPS) {
                targetGroupCount = NUM_GROUPS;
            }

            // Light up new groups one by one quietly
            if (targetGroupCount > enduranceActiveGroupsCount) {
                enduranceActiveGroupsCount = targetGroupCount;
                
                pixels.clear();
                for (int i = 0; i < enduranceActiveGroupsCount; i++) {
                    for (int j = 0; j < groupSizes[i]; j++) {
                        int ledPosition = groups[i][j];
                        if (ledPosition >= 0 && ledPosition < NUM_LEDS) {
                            pixels.setPixelColor(ledPosition, groupColors[i]);
                        }
                    }
                }
                pixels.show();
            }

            // Check if all groups are reached
            if (enduranceActiveGroupsCount >= NUM_GROUPS) {
                playFiveToneCelebration();
                enduranceHolding = true;
                enduranceHoldStartTime = now;
                Serial.println("[ENDURANCE] Completed! Holding for 10 seconds...");
            }
        } else {
            // Hold all groups on for 10 seconds, then restart endurance cycle
            if (now - enduranceHoldStartTime >= 10000) {
                enduranceStartTime = millis();
                enduranceActiveGroupsCount = 0;
                enduranceHolding = false;
                pixels.clear();
                pixels.show();
                Serial.println("[ENDURANCE] Restarting cycle...");
            }
        }
    } else {
        // REPETITION MODE LOGIC (DEFAULT)

        // Reset endurance variables when entering repetition mode so it restarts cleanly if switched back
        enduranceStartTime = now;
        enduranceActiveGroupsCount = 0;
        enduranceHolding = false;

        // TOO FAST DETECTION
        if (tooFastDetected && !isFastAlertActive) {
            tooFastDetected = false;
            triggerTooFastAnimation();
        }

        // RED ALERT LOCKOUT
        if (isFastAlertActive && (now - fastAlertStart >= FAST_ALERT_DURATION)) {
            tooFastDetected = false;
            movementDetected = false;
            isFastAlertActive = false;
            restoreGroupPixels();
        }

        // MOVEMENT DETECTION
        if (movementDetected && !isFastAlertActive) {
            movementDetected = false;
            triggerMovementAnimation();
        }
    }

    // ROTARY ENCODER
    int currentEncoderState = (digitalRead(PIN_CLK) << 1) | digitalRead(PIN_DT);
    int transition = (lastEncoderState << 2) | currentEncoderState;
    encoderPosition += encoderTable[transition];
    lastEncoderState = currentEncoderState;

    if (encoderPosition >= 2 || encoderPosition <= -2) {
        int direction = (encoderPosition > 0) ? 1 : -1;
        encoderPosition = 0;
        adjustSelectedSetting(direction);
    }

    // BUTTONS
    if (digitalRead(PIN_BTN_UP) == LOW) {
        if (now - lastUpPress > DEBOUNCE_DELAY) {
            lastUpPress = now;
            navigateMenu(-1);
        }
    }

    if (digitalRead(PIN_BTN_DOWN) == LOW) {
        if (now - lastDownPress > DEBOUNCE_DELAY) {
            lastDownPress = now;
            navigateMenu(1);
        }
    }

    if (digitalRead(PIN_BTN_SEND) == LOW) {
        if (now - lastSendPress > DEBOUNCE_DELAY) {
            lastSendPress = now;
            if (selectedMenu != OPERATION_MODE_MENU) {
                sendThresholdUpdate();
            } else {
                // If on Mode select screen, hitting send clears the LEDs for a clean transition
                pixels.clear();
                pixels.show();
                displayNeedsUpdate = true;
            }
        }
    }

    // LCD UPDATE
    if (displayNeedsUpdate) {
        displayNeedsUpdate = false;
        updateDisplay();
    }
}