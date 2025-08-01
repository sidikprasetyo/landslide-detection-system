#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_INA219.h>
#include <Wire.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <WebSocketsServer.h>

// FreeRTOS includes
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

// Network credentials
const char* ssid = "Galaxy M12 995F";
const char* password = "ywodbis827";

// Supabase settings
const char* SUPABASE_URL = "https://jcqzjfievmwhrmbdxpij.supabase.co/rest/v1/sensor_data";
const char* SUPABASE_KEY = "eyJhbGciOiJIUzI1NiIsInR5cCI6IkpXVCJ9.eyJpc3MiOiJzdXBhYmFzZSIsInJlZiI6ImpjcXpqZmlldm13aHJtYmR4cGlqIiwicm9sZSI6ImFub24iLCJpYXQiOjE3MzkwNzUwOTAsImV4cCI6MjA1NDY1MTA5MH0.Lh9HQefXmJu5tfFJox3pvYPny43xcQZA_LxyzYYkj9A";

// WebSocket server on port 81
WebSocketsServer webSocket = WebSocketsServer(81);

// Task intervals
const TickType_t SENSOR_READ_INTERVAL = pdMS_TO_TICKS(10);    // 10ms
const TickType_t DATA_SEND_INTERVAL = pdMS_TO_TICKS(5000);    // 5s
const TickType_t STATUS_UPDATE_INTERVAL = pdMS_TO_TICKS(10);  // 10ms

// Add WiFi timeout constant
const int WIFI_TIMEOUT = 10000; // 10 seconds timeout for WiFi connection

// WebSocket update intervals
const TickType_t WS_NORMAL_INTERVAL = pdMS_TO_TICKS(1000);  // 1 second
const TickType_t WS_WARNING_INTERVAL = pdMS_TO_TICKS(300);  // 300ms (~3 updates/sec)
const TickType_t WS_DANGER_INTERVAL = pdMS_TO_TICKS(200);   // 200ms (5 updates/sec)

// Pin definitions
const int BUZZER_PIN = 2;
const int RED_PIN = 16;
const int GREEN_PIN = 5;
const int BLUE_PIN = 17;
const int RAINDROP_ANALOG_PIN = 34;
const int SOIL_MOISTURE_PIN = 35;

// Thresholds
const float WARNING_ANGLE = 15.0; //In Degrees
const float DANGER_ANGLE = 30.0;
const float LIGHT_RAIN_THRESHOLD = 0.01; // > 0 mm/h
const float MODERATE_RAIN_THRESHOLD = 5.0; // > 5 mm/h
const float HEAVY_RAIN_THRESHOLD = 10.0; // > 10 mm/h
const int SOIL_WET_THRESHOLD = 70;
const int SOIL_MOIST_THRESHOLD = 40;

// Maximum tilt angle to record
const float MAX_TILT_ANGLE = 90.0;

// Rain sensor calibration
// Converting from analog value to mm/h
// Assumes 0 analog = 30 mm/h, 4095 analog = 0 mm/h
const float MAX_RAIN_INTENSITY = 30.0; // mm/h maximum measurable rain

// Filter constants (MPU6050)
const float ALPHA = 0.96;
const float TIME_STEP = 0.01;

// Buzzer control variables
unsigned long lastBuzzerTime = 0;
bool buzzerState = false;

// Objects
Adafruit_MPU6050 mpu;
Adafruit_INA219 ina219;

// FreeRTOS handles
SemaphoreHandle_t statusMutex;
TaskHandle_t sensorTaskHandle;
TaskHandle_t sendTaskHandle;
TaskHandle_t statusTaskHandle;
TaskHandle_t webSocketTaskHandle; // Add WebSocket task handle

// WebSocket client counter
int connectedClients = 0;

// Enums and Structs
enum PowerSource {
    BATTERY_POWER,
    USB_POWER
};

struct PowerStatus {
    float voltage;
    float current;
    float power;
    float batteryPercentage;
    PowerSource source;
};

struct SystemStatus {
    int rainIntensityRaw;
    int soilMoistureRaw;
    float rainIntensityMmh;  
    float soilMoisturePercent;
    float tiltAngle;
    bool isDangerTilt;
    bool isWarningTilt;
    PowerStatus powerInfo;
};

// Global variables protected by mutex
SystemStatus status;
float sudutX = 0;
float sudutY = 0;

// Function declarations
String getRainStatus(float rainMmh); 
String getSoilStatus(float moisturePercent);
bool setup_wifi();
float calculateBatteryPercentage(float voltage);
void setLED(int red, int green, int blue);
void playWarningSound();
void playDangerSound();
void webSocketEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t length);

// Function implementations
String getRainStatus(float rainMmh) {  // Changed parameter type
    if (rainMmh == 0) {
        return "Tidak Hujan";
    } else if (rainMmh > 0 && rainMmh <= 5) {
        return "Hujan Ringan";
    } else if (rainMmh > 5 && rainMmh <= 10) {
        return "Hujan Sedang";
    } else {
        return "Hujan Deras";
    }
}

String getSoilStatus(float moisturePercent) {
    if (moisturePercent >= SOIL_WET_THRESHOLD) {
        return "Sangat Basah";
    } else if (moisturePercent >= SOIL_MOIST_THRESHOLD) {
        return "Lembab";
    }
    return "Normal";
}

// Static IP configuration
IPAddress staticIP(192, 168, 152, 100);  // Desired static IP
IPAddress gateway(192, 168, 152, 186);     // Your network gateway
IPAddress subnet(255, 255, 255, 0);    // Subnet mask
IPAddress dns1(192, 168, 152, 186);            // Primary DNS (Google DNS)
IPAddress dns2(8, 8, 4, 4);            // Secondary DNS (Google DNS)

// Modify the setup_wifi function to return boolean
bool setup_wifi() {
    Serial.println("\nTrying to Connect WiFi...");
    
    // Configure static IP
    if (!WiFi.config(staticIP, gateway, subnet, dns1, dns2)) {
        Serial.println("STA Failed to configure");
        return false;
    }
    
    WiFi.begin(ssid, password);
    
    unsigned long startAttemptTime = millis();
    
    while (WiFi.status() != WL_CONNECTED && 
           millis() - startAttemptTime < WIFI_TIMEOUT) {
        delay(500);
        Serial.print(".");
    }
    
    if (WiFi.status() == WL_CONNECTED) {
        Serial.println("\nWiFi Connected!");
        Serial.print("Static IP Address: ");
        Serial.println(WiFi.localIP());
        return true;
    } else {
        Serial.println("\nFailed to Connect WiFi!");
        return false;
    }
}

float calculateBatteryPercentage(float voltage) {
    float percentage = ((voltage - 3.0) / (4.05 - 3.0)) * 100;
    return constrain(percentage, 0, 100);
}

void setLED(int red, int green, int blue) {
    digitalWrite(RED_PIN, red);
    digitalWrite(GREEN_PIN, green);
    digitalWrite(BLUE_PIN, blue);
}

void playWarningSound() {
    if (millis() - lastBuzzerTime >= 2000) {
        tone(BUZZER_PIN, 1500, 1000);
        lastBuzzerTime = millis();
    }
}

void playDangerSound() {
    if (millis() - lastBuzzerTime >= 500) {
        tone(BUZZER_PIN, 2000, 250);
        buzzerState = !buzzerState;
        lastBuzzerTime = millis();
    }
}

// WebSocket event handler
void webSocketEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t length) {
    switch(type) {
        case WStype_DISCONNECTED:
            Serial.printf("[WebSocket] Client #%u disconnected\n", num);
            connectedClients--;
            break;
        case WStype_CONNECTED:
            {
                IPAddress ip = webSocket.remoteIP(num);
                Serial.printf("[WebSocket] Client #%u connected from %d.%d.%d.%d\n", num, ip[0], ip[1], ip[2], ip[3]);
                connectedClients++;
                
                // Send initial status to the newly connected client
                SystemStatus currentStatus;
                if (xSemaphoreTake(statusMutex, portMAX_DELAY) == pdTRUE) {
                    currentStatus = status;
                    xSemaphoreGive(statusMutex);
                }
                
                String jsonData = "{";
                jsonData += "\"timestamp\":" + String(millis()) + ",";
                jsonData += "\"tilt_angle\":" + String(currentStatus.tiltAngle, 2) + ",";
                jsonData += "\"rain_intensity\":" + String(currentStatus.rainIntensityMmh, 2) + ",";
                jsonData += "\"soil_moisture\":" + String(currentStatus.soilMoisturePercent, 2) + ",";
                jsonData += "\"battery_percentage\":" + String(currentStatus.powerInfo.batteryPercentage, 2) + ",";
                jsonData += "\"power_source\":\"" + String(currentStatus.powerInfo.source == USB_POWER ? "USB" : "Battery") + "\",";
                jsonData += "\"status\":\"" + String(currentStatus.isDangerTilt ? "DANGER" : 
                                                   (currentStatus.isWarningTilt ? "WARNING" : "NORMAL")) + "\"";
                jsonData += "}";
                
                webSocket.sendTXT(num, jsonData);
            }
            break;
        case WStype_TEXT:
            // Handle incoming messages if needed
            Serial.printf("[WebSocket] Received text: %s\n", payload);
            break;
    }
}

// Task functions
void SensorReadTask(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    int tiltCounter = 0;
    int rainCounter = 0;
    int soilCounter = 0;
    int powerCounter = 0;
    
    while (1) {
        // Always read tilt data (every 10ms)
        if (tiltCounter % 1 == 0) {
            sensors_event_t a, g, temp;
            mpu.getEvent(&a, &g, &temp);
            
            float accX = -(atan2(a.acceleration.x, sqrt(a.acceleration.y * a.acceleration.y + 
                        a.acceleration.z * a.acceleration.z)) * 180.0) / M_PI;
            float accY = (atan2(a.acceleration.y, a.acceleration.z) * 180.0) / M_PI;
            
            if (xSemaphoreTake(statusMutex, portMAX_DELAY) == pdTRUE) {
                sudutX = ALPHA * (sudutX + g.gyro.x * TIME_STEP) + (1 - ALPHA) * accX;
                sudutY = ALPHA * (sudutY + g.gyro.y * TIME_STEP) + (1 - ALPHA) * accY;
                
                // Calculate tilt angle and limit to MAX_TILT_ANGLE
                float calculatedTiltAngle = max(abs(sudutX), abs(sudutY));
                status.tiltAngle = constrain(calculatedTiltAngle, 0, MAX_TILT_ANGLE);
                
                status.isDangerTilt = (status.tiltAngle >= DANGER_ANGLE);
                status.isWarningTilt = (status.tiltAngle >= WARNING_ANGLE);
                
                xSemaphoreGive(statusMutex);
            }
        }
        
        // Read rain sensor every 2000ms
        if (rainCounter % 200 == 0) {  // 10ms * 200 = 2000ms
            if (xSemaphoreTake(statusMutex, portMAX_DELAY) == pdTRUE) {
                // Read rain sensor
                status.rainIntensityRaw = analogRead(RAINDROP_ANALOG_PIN);
                // Convert analog reading to mm/h (0-100 mm/h range)
                status.rainIntensityMmh = map(status.rainIntensityRaw, 4095, 0, 0, MAX_RAIN_INTENSITY);
                
                xSemaphoreGive(statusMutex);
            }
        }
        
        // Read soil moisture every 3000ms
        if (soilCounter % 300 == 0) {  // 10ms * 300 = 3000ms
            if (xSemaphoreTake(statusMutex, portMAX_DELAY) == pdTRUE) {
                status.soilMoistureRaw = analogRead(SOIL_MOISTURE_PIN);
                status.soilMoisturePercent = map(status.soilMoistureRaw, 4095, 0, 0, 100);
                
                xSemaphoreGive(statusMutex);
            }
        }
        
        // Read power status every 1000ms (1 second)
        if (powerCounter % 100 == 0) {  // 10ms * 100 = 1000ms
            if (xSemaphoreTake(statusMutex, portMAX_DELAY) == pdTRUE) {
                // Update power status
                status.powerInfo.voltage = ina219.getBusVoltage_V();
                status.powerInfo.current = ina219.getCurrent_mA();
                status.powerInfo.power = ina219.getPower_mW();
                status.powerInfo.source = (status.powerInfo.current > 0) ? BATTERY_POWER : USB_POWER;
                status.powerInfo.batteryPercentage = calculateBatteryPercentage(status.powerInfo.voltage);
                
                xSemaphoreGive(statusMutex);
            }
        }
        
        // Increment counters
        tiltCounter++;
        rainCounter++;
        soilCounter++;
        powerCounter++;
        
        // Reset counters to prevent overflow
        if (tiltCounter >= 1000) tiltCounter = 0;
        if (rainCounter >= 1000) rainCounter = 0;
        if (soilCounter >= 1000) soilCounter = 0;
        if (powerCounter >= 1000) powerCounter = 0;
        
        vTaskDelayUntil(&xLastWakeTime, SENSOR_READ_INTERVAL);
    }
}

void WebSocketTask(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    TickType_t currentInterval = WS_NORMAL_INTERVAL;
    
    while (1) {
        // Only send data if we have clients connected
        if (connectedClients > 0) {
            SystemStatus currentStatus;
            
            if (xSemaphoreTake(statusMutex, portMAX_DELAY) == pdTRUE) {
                currentStatus = status;
                xSemaphoreGive(statusMutex);
            }
            
            // Create JSON data for WebSocket
            String jsonData = "{";
            jsonData += "\"timestamp\":" + String(millis()) + ",";
            jsonData += "\"tilt_angle\":" + String(currentStatus.tiltAngle, 2) + ",";
            jsonData += "\"rain_intensity\":" + String(currentStatus.rainIntensityMmh, 2) + ",";
            jsonData += "\"soil_moisture\":" + String(currentStatus.soilMoisturePercent, 2) + ",";
            jsonData += "\"battery_percentage\":" + String(currentStatus.powerInfo.batteryPercentage, 2) + ",";
            jsonData += "\"power_source\":\"" + String(currentStatus.powerInfo.source == USB_POWER ? "USB" : "Battery") + "\",";
            jsonData += "\"status\":\"" + String(currentStatus.isDangerTilt ? "DANGER" : 
                                               (currentStatus.isWarningTilt ? "WARNING" : "NORMAL")) + "\"";
            jsonData += "}";
            
            // Send the data via WebSocket to all clients
            webSocket.broadcastTXT(jsonData);
            
            // Adjust transmission interval based on system status
            if (currentStatus.isDangerTilt) {
                currentInterval = WS_DANGER_INTERVAL;
            } else if (currentStatus.isWarningTilt || currentStatus.rainIntensityMmh > HEAVY_RAIN_THRESHOLD 
                      || currentStatus.soilMoisturePercent >= SOIL_WET_THRESHOLD) {
                currentInterval = WS_WARNING_INTERVAL;
            } else {
                currentInterval = WS_NORMAL_INTERVAL;
            }
        }
        
        vTaskDelayUntil(&xLastWakeTime, currentInterval);
    }
}

void DataSendTask(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    
    while (1) {
        if (WiFi.status() == WL_CONNECTED) {
            SystemStatus currentStatus;
            
            if (xSemaphoreTake(statusMutex, portMAX_DELAY) == pdTRUE) {
                currentStatus = status;
                xSemaphoreGive(statusMutex);
            }
            
            HTTPClient http;
            http.begin(SUPABASE_URL);
            
            String jsonPayload = "{";
            jsonPayload += "\"tilt_angle\":" + String(currentStatus.tiltAngle, 2) + ",";
            jsonPayload += "\"rain_intensity\":" + String(currentStatus.rainIntensityMmh, 2) + ",";  // Changed to mm/h
            jsonPayload += "\"soil_moisture\":" + String(currentStatus.soilMoisturePercent, 2) + ",";
            jsonPayload += "\"created_at\":\"" + String("now()") + "\"";
            jsonPayload += "}";
            
            http.addHeader("Content-Type", "application/json");
            http.addHeader("apikey", SUPABASE_KEY);
            http.addHeader("Authorization", "Bearer " + String(SUPABASE_KEY));
            http.addHeader("Prefer", "return=minimal");
            
            int httpResponseCode = http.POST(jsonPayload);
            
            if (httpResponseCode == 201) {
                Serial.println("Sent data success to Supabase");
            } else {
                Serial.print("Error sending data. Code: ");
                Serial.println(httpResponseCode);
                Serial.println(http.getString()); // Print response for debugging
            }
            
            http.end();
        } else {
            Serial.println("WiFi disconnected. Attempting to reconnect...");
            setup_wifi();
        }
        
        vTaskDelayUntil(&xLastWakeTime, DATA_SEND_INTERVAL);
    }
}

void StatusUpdateTask(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    
    while (1) {
        SystemStatus currentStatus;
        
        if (xSemaphoreTake(statusMutex, portMAX_DELAY) == pdTRUE) {
            currentStatus = status;
            xSemaphoreGive(statusMutex);
        }
        
        // Update LED and buzzer based on current status
        if (currentStatus.isDangerTilt && 
            (currentStatus.rainIntensityMmh > HEAVY_RAIN_THRESHOLD || 
             currentStatus.soilMoisturePercent >= SOIL_WET_THRESHOLD)) {
            Serial.println("BAHAYA KRITIKAL! Kemiringan Ekstrim dengan Kondisi Basah!");
            setLED(LOW, HIGH, HIGH);  // Red
            playDangerSound();
        } else if (currentStatus.isDangerTilt) {
            Serial.println("BAHAYA! Kemiringan Ekstrim!");
            setLED(LOW, HIGH, HIGH);  // Red
            playDangerSound();
        } else if (currentStatus.isWarningTilt && 
                  (currentStatus.rainIntensityMmh > LIGHT_RAIN_THRESHOLD || 
                   currentStatus.soilMoisturePercent >= SOIL_WET_THRESHOLD)) {
            Serial.println("WASPADA TINGGI! Kemiringan Signifikan dengan Kondisi Basah!");
            setLED(LOW, LOW, HIGH);   // Orange
            playWarningSound();
        } else if (currentStatus.isWarningTilt) {
            Serial.println("WASPADA! Kemiringan Signifikan");
            setLED(LOW, LOW, HIGH);   // Orange
            playWarningSound();
        } else if (currentStatus.rainIntensityMmh > HEAVY_RAIN_THRESHOLD || 
                  currentStatus.soilMoisturePercent >= SOIL_WET_THRESHOLD) {
            Serial.println("PERHATIAN - Kondisi Sangat Basah");
            setLED(LOW, LOW, HIGH);   // Orange
            playWarningSound();
        } else {
            Serial.println("Normal");
            setLED(HIGH, LOW, HIGH);  // Green
            noTone(BUZZER_PIN);
        }
        
        // Get status strings
        String rainStatus = getRainStatus(currentStatus.rainIntensityMmh);  // Changed to mm/h
        String soilStatus = getSoilStatus(currentStatus.soilMoisturePercent);
        
        // Print complete status
        Serial.print("Kemiringan: ");
        Serial.print(currentStatus.tiltAngle, 1);
        Serial.print("° | Hujan: ");
        Serial.print(rainStatus);
        Serial.print(" (");
        Serial.print(currentStatus.rainIntensityMmh, 1);  // Changed to mm/h
        Serial.print(" mm/h) | Tanah: ");  // Updated unit
        Serial.print(soilStatus);
        Serial.print(" (");
        Serial.print(currentStatus.soilMoisturePercent, 1);
        Serial.print("%) | Sumber Daya: ");

        if (currentStatus.powerInfo.source == USB_POWER) {
            Serial.print("USB (Charging) | Arus: ");
            Serial.print(-currentStatus.powerInfo.current);
            Serial.print(" mA");
        } else {
            Serial.print("Baterai: ");
            Serial.print(currentStatus.powerInfo.batteryPercentage, 1);
            Serial.print("% (");
            Serial.print(currentStatus.powerInfo.voltage, 2);
            Serial.print("V, ");
            Serial.print(currentStatus.powerInfo.current);
            Serial.print(" mA)");
        }
        Serial.print(" | Status: ");
        
        // Print WebSocket connection status
        Serial.print(" | WebSocket Clients: ");
        Serial.println(connectedClients);
        
        vTaskDelayUntil(&xLastWakeTime, STATUS_UPDATE_INTERVAL);
    }
}

void setup() {
    Serial.begin(115200);
    Wire.begin();
    
    // Initialize pins
    pinMode(BUZZER_PIN, OUTPUT);
    pinMode(RED_PIN, OUTPUT);
    pinMode(GREEN_PIN, OUTPUT);
    pinMode(BLUE_PIN, OUTPUT);
    
    // Initialize all LEDs to OFF
    digitalWrite(RED_PIN, HIGH);
    digitalWrite(GREEN_PIN, HIGH);
    digitalWrite(BLUE_PIN, HIGH);
    
    Serial.println("Sistem Deteksi Dini Longsor Initializing...");
    
     // Try to connect to WiFi
    bool wifiConnected = false;
    int wifiAttempts = 0;
    const int MAX_WIFI_ATTEMPTS = 3;
    
    while (!wifiConnected && wifiAttempts < MAX_WIFI_ATTEMPTS) {
        wifiConnected = setup_wifi();
        if (!wifiConnected) {
            wifiAttempts++;
            Serial.printf("Failed to connect WiFi trying-%d .\n", wifiAttempts);
            // Blink red LED to indicate WiFi connection failure
            for(int i = 0; i < 3; i++) {
                digitalWrite(RED_PIN, HIGH);
                delay(200);
                digitalWrite(RED_PIN, LOW);
                delay(200);
                digitalWrite(RED_PIN, HIGH);
                delay(200);
                tone(BUZZER_PIN, 2000, 500);
                delay(200);
            }
            if (wifiAttempts < MAX_WIFI_ATTEMPTS) {
                Serial.println("Try to connect in 5 seconds...");
                delay(5000);
            }
        }
    }
    
    if (!wifiConnected) {
        Serial.println("Failed to connect WiFi after few tried.");
        Serial.println("System can't started without WiFi Connection.");
        // Continuous red LED to indicate system halt
        digitalWrite(RED_PIN, LOW);
        while(1) {
            digitalWrite(RED_PIN, HIGH);
            delay(500);
            digitalWrite(RED_PIN, LOW);
            delay(500);
            tone(BUZZER_PIN, 2000, 500);
            delay(500);
        }
    }
    
    // Initialize sensors
    if (!mpu.begin() || !ina219.begin()) {
        Serial.println("Error: Can't detection sensor!");
        while (1) {
            digitalWrite(RED_PIN, HIGH);
            delay(500);
            digitalWrite(RED_PIN, LOW);
            delay(500);
            tone(BUZZER_PIN, 2000, 500);
            delay(500);
        }
    }
    
    // Configure MPU6050
    mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
    mpu.setGyroRange(MPU6050_RANGE_250_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    
    // Initialize WebSocket server
    webSocket.begin();
    webSocket.onEvent(webSocketEvent);
    Serial.println("WebSocket server started on port 81");
    
    // Create mutex and queue
    statusMutex = xSemaphoreCreateMutex();
    
    // Create tasks
    xTaskCreatePinnedToCore(
        SensorReadTask,
        "SensorRead",
        4096,
        NULL,
        2,
        &sensorTaskHandle,
        1
    );
    
    xTaskCreatePinnedToCore(
        DataSendTask,
        "DataSend",
        8192,  // Larger stack for HTTP operations
        NULL,
        1,
        &sendTaskHandle,
        1
    );
    
    xTaskCreatePinnedToCore(
        StatusUpdateTask,
        "StatusUpdate",
        4096,
        NULL,
        1,
        &statusTaskHandle,
        1
    );
    
    // Add WebSocket task
    xTaskCreatePinnedToCore(
        WebSocketTask,
        "WebSocket",
        4096,
        NULL,
        1,
        &webSocketTaskHandle,
        1
    );
    
    // Startup sound
    tone(BUZZER_PIN, 1000, 200);
    delay(200);
    tone(BUZZER_PIN, 1500, 200);
    delay(200);
    
    Serial.println("Sistem siap beroperasi!");
}

void loop() {
    // Handle WebSocket events
    webSocket.loop();
    
    // FreeRTOS tasks handle everything else
    vTaskDelay(pdMS_TO_TICKS(1));  // Yield to other tasks
}
