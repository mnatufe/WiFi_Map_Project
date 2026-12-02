//ESP32 Client Code ------ Version 2.2.3
#include <WiFi.h>
#include <PubSubClient.h>
#include <stdio.h>
#include "setup.h"
#include <time.h>
#include <Arduino.h>
#include <math.h>


#define QUEUE_SIZE 5
#define DEVICE_ID "ESP32_2" 


//Initialize last message time, WiFi client, and MQTT client
long lastMsg = 0;
WiFiClient espClient;
PubSubClient client(espClient);

//Declare task handles
TaskHandle_t logRssiHandle = NULL;
TaskHandle_t sendRssiHandle = NULL;
QueueHandle_t rssiQueue = NULL;

//Use struct to hold RSSI values and timestamps
struct recvSignalStrength {
  int64_t timestamp;
  int32_t lastRssi;
};

//Logs and sends timestamped RSSI values to queue
void logRssi(void *pvParameters){
  recvSignalStrength rssiVals;

  for(;;){

    rssiVals.lastRssi = WiFi.RSSI(); //Log RSSI value (dBm)
    rssiVals.timestamp = getCurrentTime(); //Get current time since epoch (seconds)
    xQueueSend(rssiQueue, &rssiVals, portMAX_DELAY); //Send RSSI values and timestamps to queue

    vTaskDelay(100 / portTICK_PERIOD_MS); //Delay for 100 milliseconds
  }
}

void sendRssi(void *pvParameters){
  recvSignalStrength rssiVals_R;
  //Create receiving array
  recvSignalStrength rssiBatch[QUEUE_SIZE];
  for(;;){      
    for(uint8_t i = 0; i < QUEUE_SIZE; i++){
      //Receive RSSI values and timestamps from queue
      if(xQueueReceive(rssiQueue, &rssiVals_R, portMAX_DELAY)){
        rssiBatch[i] = rssiVals_R;
        //RSSI values and timestamps received from queue successfully
        Serial.println("Data received from queue:");
      }
    }
    
    //Convert RSSI values and timestamps to string format for MQTT publishing
    //String rssiMsg = "";
    int32_t rssiValue = 0;
    for(uint8_t i = 0; i < QUEUE_SIZE; i++){
      //rssiMsg += String(DEVICE_ID) + "," + String((long long)rssiBatch[i].timestamp) + "," + String(rssiBatch[i].lastRssi) + "\n";
      //rssiMsg += String(rssiBatch[i].lastRssi) + "\n"; //Send only RSSI
      rssiValue += rssiBatch[i].lastRssi;
    }
    int rssiAvg = round(rssiValue/5);
    String rssiMsg = String(rssiAvg);
    //Append device ID to MQTT topic for publishing
    char mqttTopic[100];
    snprintf(mqttTopic, sizeof(mqttTopic), "esp32/%s/rssi", DEVICE_ID);

    //Pass through MQTT to RPI 
    if (!client.connected()){
      connect_mqttServer();
    }
    if(client.publish(mqttTopic, rssiMsg.c_str())){
      Serial.println("[MQTT] Published data");
    }
    else{
      Serial.println("[MQTT] Failed to publish data");
    }

    client.loop();

  }  
}

void setup(){
  Serial.begin(115200);
  setup_wifi();
  client.setServer(mqtt_server,1883);
  client.setBufferSize(512);
  client.setCallback(callback);

  //Create Queue
  rssiQueue = xQueueCreate(QUEUE_SIZE,sizeof(struct recvSignalStrength));

  //Create freertos tasks
  xTaskCreatePinnedToCore(logRssi, "logRssi", 4096, NULL, 1, &logRssiHandle, 1);
  xTaskCreatePinnedToCore(sendRssi, "sendRssi", 4096, NULL, 1, &sendRssiHandle, 1);

}
void loop(){
  //Empty
}
