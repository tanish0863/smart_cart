#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <WebSocketsServer.h>
#include <ArduinoJson.h>
#include <NewPing.h>
#include "SPIFFS.h"

// ======================== Pin Definitions ========================
static const int L_IN1_PIN = 25;
static const int L_IN2_PIN = 26;
static const int R_IN3_PIN = 27;
static const int R_IN4_PIN = 14;
static const int ENA_PIN = 32;
static const int ENB_PIN = 33;
static const int TRIG_PIN = 18;
static const int ECHO_PIN = 19;
static const int LED_PIN = 2;

// ======================== WiFi ========================
static const char* WIFI_SSID = "SmartCart_Pro";
static const char* WIFI_PASSWORD = "12345678";

// ======================== PWM ========================
static const int PWM_FREQ = 1000;
static const int PWM_RESOLUTION = 8;
static const int PWM_CHANNEL_L = 0;
static const int PWM_CHANNEL_R = 1;

// ======================== Logic ========================
static const int MAX_DISTANCE_CM = 400;
static const int OBSTACLE_THRESHOLD_CM = 25;
static const unsigned long STATE_BROADCAST_INTERVAL_MS = 200;
static const unsigned long COMMAND_TIMEOUT_MS = 500;
// *** FIX: Interval is set to safely accommodate the median reading ***
static const unsigned long DISTANCE_CHECK_INTERVAL_MS = 175;
static const unsigned long REVERSE_DURATION_MS = 250; // Duration for auto-reverse
static const int DISTANCE_INVALID = 0;

AsyncWebServer server(80);
WebSocketsServer webSocket(81);
NewPing sonar(TRIG_PIN, ECHO_PIN, MAX_DISTANCE_CM);

// Simplified states for manual control + safety
enum class ControlState { MANUAL, REVERSING, BLOCKED_BY_OBSTACLE };
ControlState currentState = ControlState::MANUAL;

unsigned long lastCommandTime = 0;
unsigned long lastStateBroadcastTime = 0;
unsigned long reverseStartTime = 0;

int obstacleDistance = DISTANCE_INVALID;
int pwmSpeed = 200;
bool ledState = false;

// ======================== Function Prototypes ========================
void moveCar(const String& dir);
void stopMotors();
void updateDistance(); // We are using this function again
void onWebSocketEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t length);
void broadcastState();

// ======================== Setup ========================
void setup() {
    Serial.begin(115200);

    pinMode(L_IN1_PIN, OUTPUT); pinMode(L_IN2_PIN, OUTPUT);
    pinMode(R_IN3_PIN, OUTPUT); pinMode(R_IN4_PIN, OUTPUT);
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);

    ledcSetup(PWM_CHANNEL_L, PWM_FREQ, PWM_RESOLUTION);
    ledcSetup(PWM_CHANNEL_R, PWM_FREQ, PWM_RESOLUTION);
    ledcAttachPin(ENA_PIN, PWM_CHANNEL_L);
    ledcAttachPin(ENB_PIN, PWM_CHANNEL_R);

    stopMotors();
    lastCommandTime = millis();

    if(!SPIFFS.begin(true)){ Serial.println("SPIFFS Mount Failed"); return; }

    WiFi.softAP(WIFI_SSID, WIFI_PASSWORD);
    Serial.print("AP IP address: ");
    Serial.println(WiFi.softAPIP());

    server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
        request->send(SPIFFS, "/index.html", "text/html");
    });
    server.begin();

    webSocket.begin();
    webSocket.onEvent(onWebSocketEvent);
}

// ======================== Loop ========================
void loop() {
    // This loop is now simple and correct
    webSocket.loop();
    unsigned long currentMillis = millis();

    // State machine logic for the automatic reverse
    if (currentState == ControlState::REVERSING) {
        if (currentMillis - reverseStartTime > REVERSE_DURATION_MS) {
            stopMotors();
            currentState = ControlState::BLOCKED_BY_OBSTACLE; // Now it's blocked
        }
    }

    // Sensor check (this is a "blocking" check, but it's reliable)
    static unsigned long lastDistanceCheckTime = 0;
    if(currentMillis - lastDistanceCheckTime >= DISTANCE_CHECK_INTERVAL_MS){
        lastDistanceCheckTime = currentMillis;
        updateDistance(); // Call the stable sensor function
    }

    // Broadcast state
    if(currentMillis - lastStateBroadcastTime >= STATE_BROADCAST_INTERVAL_MS){
        lastStateBroadcastTime = currentMillis;
        broadcastState();
    }

    // Command timeout (only if in manual or blocked state)
    if(currentState != ControlState::REVERSING && currentMillis - lastCommandTime > COMMAND_TIMEOUT_MS){
        stopMotors();
    }
}

// ======================== WebSocket ========================
void onWebSocketEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t length){
    switch(type){
        case WStype_CONNECTED:
            Serial.printf("[%u] Connected from %s\n", num, webSocket.remoteIP(num).toString().c_str());
            broadcastState();
            break;
        case WStype_DISCONNECTED:
            Serial.printf("[%u] Disconnected\n", num);
            break;
        case WStype_TEXT: {
            // Only ignore user commands if in the middle of the auto-reverse
            if (currentState == ControlState::REVERSING) return;

            lastCommandTime = millis();
            StaticJsonDocument<128> doc;
            if(deserializeJson(doc, payload, length)) return;

            const char* msgType = doc["type"];
            if(strcmp(msgType,"control")==0){
                String dir = doc["dir"];
                pwmSpeed = doc["speed"];
                moveCar(dir);
            } else if(strcmp(msgType,"action")==0){
                const char* cmd = doc["cmd"];
                if(strcmp(cmd,"toggle_led")==0){
                    ledState = !ledState;
                    digitalWrite(LED_PIN, ledState);
                    broadcastState();
                }
            }
            break;
        }
        default: break;
    }
}

// ======================== Broadcast ========================
void broadcastState(){
    StaticJsonDocument<128> doc;
    doc["type"] = "state";
    doc["distance"] = obstacleDistance;
    doc["ledOn"] = ledState;
    // Let the web interface know if the path is clear or not
    doc["obstacle"] = (currentState != ControlState::MANUAL);

    char buffer[128];
    size_t len = serializeJson(doc, buffer);
    webSocket.broadcastTXT(buffer, len);
}

// ======================== Hardware Control ========================

/**
 * @brief This is the stable sensor function that fixes the "random stops"
 */
void updateDistance(){
    // *** FIX: Use ping_median to get a stable, noise-free reading ***
    unsigned int uS = sonar.ping_median(5); // Get median travel time from 5 pings
    int dist = sonar.convert_cm(uS);        // Convert time to distance in cm

    if(dist > 0 && dist < MAX_DISTANCE_CM) obstacleDistance = dist;
    else obstacleDistance = DISTANCE_INVALID;

    bool isBlocked = (obstacleDistance != DISTANCE_INVALID && obstacleDistance <= OBSTACLE_THRESHOLD_CM);

    if (isBlocked && currentState == ControlState::MANUAL) {
        // Path was clear, now it's blocked. Start auto-reverse.
        currentState = ControlState::REVERSING;
        reverseStartTime = millis();
        
        // --- Perform raw reverse movement ---
        int reverseSpeed = 180;
        digitalWrite(L_IN1_PIN, LOW); digitalWrite(L_IN2_PIN, HIGH);
        digitalWrite(R_IN3_PIN, LOW); digitalWrite(R_IN4_PIN, HIGH);
        ledcWrite(PWM_CHANNEL_L, reverseSpeed); ledcWrite(PWM_CHANNEL_R, reverseSpeed);
        // ---

    } else if (!isBlocked && currentState == ControlState::BLOCKED_BY_OBSTACLE) {
        // Path was blocked, now it's clear. Return to manual.
        currentState = ControlState::MANUAL;
    }
}

void moveCar(const String& dir){
    // Safety check 1: If the cart is in the auto-reverse maneuver, ignore commands.
    if (currentState == ControlState::REVERSING) {
        return; 
    }
    
    // Safety check 2: If we are blocked, only block the "forward" command.
    // Allow all other commands (turn, reverse) so the user can get unstuck.
    if(currentState == ControlState::BLOCKED_BY_OBSTACLE && dir == "f") {
        stopMotors();
        return; 
    }

    // --- If we pass the checks, proceed with movement ---
    
    int turnSpeed = pwmSpeed;

    if(dir == "f"){
        digitalWrite(L_IN1_PIN, HIGH); digitalWrite(L_IN2_PIN, LOW);
        digitalWrite(R_IN3_PIN, HIGH); digitalWrite(R_IN4_PIN, LOW);
        ledcWrite(PWM_CHANNEL_L, pwmSpeed); ledcWrite(PWM_CHANNEL_R, pwmSpeed);
    } else if(dir == "b"){
        digitalWrite(L_IN1_PIN, LOW); digitalWrite(L_IN2_PIN, HIGH);
        digitalWrite(R_IN3_PIN, LOW); digitalWrite(R_IN4_PIN, HIGH);
        ledcWrite(PWM_CHANNEL_L, pwmSpeed); ledcWrite(PWM_CHANNEL_R, pwmSpeed);
    } else if(dir == "l"){
        digitalWrite(L_IN1_PIN, LOW); digitalWrite(L_IN2_PIN, HIGH);
        digitalWrite(R_IN3_PIN, HIGH); digitalWrite(R_IN4_PIN, LOW);
        ledcWrite(PWM_CHANNEL_L, turnSpeed); ledcWrite(PWM_CHANNEL_R, turnSpeed);
    } else if(dir == "r"){
        digitalWrite(L_IN1_PIN, HIGH); digitalWrite(L_IN2_PIN, LOW);
        digitalWrite(R_IN3_PIN, LOW); digitalWrite(R_IN4_PIN, HIGH);
        ledcWrite(PWM_CHANNEL_L, turnSpeed); ledcWrite(PWM_CHANNEL_R, turnSpeed);
    } else {
        stopMotors();
    }
}

void stopMotors(){
    digitalWrite(L_IN1_PIN,LOW); digitalWrite(L_IN2_PIN,LOW);
    digitalWrite(R_IN3_PIN,LOW); digitalWrite(R_IN4_PIN,LOW);
    ledcWrite(PWM_CHANNEL_L,0); ledcWrite(PWM_CHANNEL_R,0);
}