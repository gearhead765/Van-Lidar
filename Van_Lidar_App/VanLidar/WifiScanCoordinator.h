#pragma once

#include <Arduino.h>
#include <Arduino_JSON.h>
#include <ESPAsyncWebServer.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

class WifiScanCoordinator {
 public:
  bool begin() {
    mutex_ = xSemaphoreCreateMutex();
    return mutex_ != nullptr;
  }

  void lock() { xSemaphoreTake(mutex_, portMAX_DELAY); }
  void unlock() { xSemaphoreGive(mutex_); }

  bool busy() const {
    return state_ == State::Requested || state_ == State::Starting || state_ == State::Scanning;
  }

  // Called with the mutex held, alongside the normal station connection logic.
  void update(bool hasCredentials) {
    const unsigned long now = millis();
    if (state_ == State::Requested) {
      if (!WiFi.setAutoReconnect(false)) {
        fail("Could not pause Wi-Fi reconnection.");
        return;
      }
      reconnectPaused_ = true;
      wifi_ap_record_t ap;
      cancelConnection_ = hasCredentials && WiFi.status() != WL_CONNECTED &&
                          esp_wifi_sta_get_ap_info(&ap) != ESP_OK;
      if (cancelConnection_ && !cancelConnection()) return;
      startedAt_ = now;
      lastStartAttempt_ = now;
      state_ = State::Starting;
    } else if (state_ == State::Starting) {
      if (now - startedAt_ >= startTimeout_) {
        fail("Could not start Wi-Fi scan.");
      } else if (now - lastStartAttempt_ >= startRetryInterval_) {
        lastStartAttempt_ = now;
        if (WiFi.scanNetworks(true) == WIFI_SCAN_RUNNING) {
          startedAt_ = now;
          state_ = State::Scanning;
        } else if (cancelConnection_ && !cancelConnection()) {
          return;
        }
      }
    } else if (state_ == State::Scanning) {
      const int count = WiFi.scanComplete();
      if (count >= 0) {
        if (!resumeReconnect()) {
          WiFi.scanDelete();
          fail("Could not resume Wi-Fi automatic reconnection.");
          return;
        }
        count_ = count;
        finishedAt_ = now;
        state_ = State::Ready;
      } else if (count == WIFI_SCAN_FAILED || now - startedAt_ >= scanTimeout_) {
        const esp_err_t result = esp_wifi_scan_stop();
        if (result != ESP_OK) {
          Serial.printf("Failed to stop Wi-Fi scan: %s\n", esp_err_to_name(result));
        }
        WiFi.scanDelete();
        fail("Wi-Fi scan failed or timed out.");
      }
    } else if ((state_ == State::Ready || state_ == State::Failed) &&
               now - finishedAt_ >= resultLifetime_) {
      if (state_ == State::Ready) WiFi.scanDelete();
      state_ = State::Idle;
    }
  }

  void handleRequest(AsyncWebServerRequest *request) {
    lock();
    if (state_ == State::Idle) state_ = State::Requested;
    if (busy()) {
      request->send(202, "application/json", "{\"scanning\":true}");
    } else if (state_ == State::Failed) {
      request->send(503, "text/plain", error_);
      state_ = State::Idle;
    } else {
      JSONVar list = JSON.parse("[]");
      for (int i = 0; i < count_; ++i) {
        JSONVar network;
        network["rssi"] = WiFi.RSSI(i);
        network["ssid"] = WiFi.SSID(i);
        network["bssid"] = WiFi.BSSIDstr(i);
        network["channel"] = WiFi.channel(i);
        network["secure"] = (int)WiFi.encryptionType(i);
        list[i] = network;
      }
      WiFi.scanDelete();
      state_ = State::Idle;
      request->send(200, "application/json", JSON.stringify(list));
    }
    unlock();
  }

 private:
  enum class State { Idle, Requested, Starting, Scanning, Ready, Failed };
  static const unsigned long startTimeout_ = 5000;
  static const unsigned long startRetryInterval_ = 250;
  static const unsigned long scanTimeout_ = 20000;
  static const unsigned long resultLifetime_ = 30000;
  SemaphoreHandle_t mutex_ = nullptr;
  State state_ = State::Idle;
  unsigned long startedAt_ = 0;
  unsigned long lastStartAttempt_ = 0;
  unsigned long finishedAt_ = 0;
  int count_ = 0;
  const char *error_ = nullptr;
  bool reconnectPaused_ = false;
  bool cancelConnection_ = false;

  bool cancelConnection() {
    const esp_err_t result = esp_wifi_disconnect();
    if (result == ESP_OK || result == ESP_ERR_WIFI_NOT_CONNECT) return true;
    Serial.printf("Failed to stop Wi-Fi connection attempt: %s\n", esp_err_to_name(result));
    fail("Could not pause the Wi-Fi connection attempt.");
    return false;
  }

  bool resumeReconnect() {
    const bool restored = !reconnectPaused_ || WiFi.setAutoReconnect(true);
    if (!restored) {
      Serial.println("Failed to restore Wi-Fi automatic reconnection");
    }
    reconnectPaused_ = false;
    return restored;
  }

  void fail(const char *error) {
    Serial.println(error);
    error_ = resumeReconnect() ? error : "Wi-Fi scan failed; could not resume automatic reconnection.";
    finishedAt_ = millis();
    state_ = State::Failed;
  }
};
