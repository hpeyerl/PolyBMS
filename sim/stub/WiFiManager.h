// Host-sim stub for WiFiManager.h. The LVGL UI only calls isRunning()/getIP().
#pragma once
#include <Arduino.h>   // String (host shim)

class WiFiManager {
public:
    bool   isRunning() const { return running_; }
    String getIP()     const { return ip_; }
    bool   running_ = true;
    String ip_ = "192.168.34.223";
};
