#include "buzzer.h"
#include <esp_arduino_version.h>

Buzzer::Buzzer(uint8_t pin, uint8_t channel)
    : _pin(pin), _channel(channel), _stopTime(0), _playing(false) {
    // Configure PWM channel with 8-bit resolution
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    if (!ledcAttachChannel(_pin, 1000, PWM_RESOLUTION, _channel)) {
        Serial.printf("Failed to attach buzzer PWM pin %u to channel %u\n", _pin, _channel);
    }
#else
    ledcSetup(_channel, 1000, PWM_RESOLUTION);
    // Attach the channel to the GPIO pin
    ledcAttachPin(_pin, _channel);
#endif
    // Make sure buzzer is off initially
    toneOff();
}


void Buzzer::tone(uint32_t frequency, uint32_t duration) {
    // Blocking version - play tone and wait
    toneOn(frequency);
    delay(duration);
    toneOff();
}

void Buzzer::toneOn(uint32_t frequency) {
    if (frequency > 0) {
        // Set the frequency and start the tone with 50% duty cycle
#if ESP_ARDUINO_VERSION_MAJOR >= 3
        ledcWriteTone(_pin, frequency);
        ledcWrite(_pin, 128);
#else
        ledcWriteTone(_channel, frequency);
        ledcWrite(_channel, 128);  // 50% duty cycle (128/255)
#endif
        _playing = true;
    } else {
        toneOff();
    }
}

void Buzzer::toneOff() {
    // Stop the tone by setting duty cycle to 0
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(_pin, 0);
#else
    ledcWrite(_channel, 0);
#endif
    _playing = false;
    _stopTime = 0;
}

void Buzzer::playTone(uint32_t frequency, uint32_t duration) {
    // Non-blocking version - start tone and set stop time
    toneOn(frequency);
    _stopTime = millis() + duration;
}

void Buzzer::update() {
    // Check if it's time to stop the tone
    if (_playing && _stopTime > 0 && millis() >= _stopTime) {
        toneOff();
    }
}

bool Buzzer::isPlaying() const {
    return _playing;
}

void Buzzer::welcomeTune() {
    // Play a cheerful startup melody
    tone(523, 150);   // C5
    delay(50);
    tone(659, 150);   // E5
    delay(50);
    tone(784, 150);   // G5
    delay(50);
    tone(1047, 300);  // C6
    delay(100);
}

void Buzzer::errorTune() {
    // Play an error/alert sound
    tone(800, 200);   // High
    delay(50);
    tone(400, 200);   // Low
    delay(50);
    tone(800, 200);   // High
    delay(50);
    tone(400, 300);   // Low (longer)
}

void Buzzer::warningTune() {
    // Play a warning sound (alternating beeps)
    tone(1000, 150);  // High beep
    delay(100);
    tone(1000, 150);  // High beep
    delay(100);
    tone(1000, 150);  // High beep
    delay(200);
}

void Buzzer::byeTune() {
    // Play a goodbye melody (descending)
    tone(1047, 150);  // C6
    delay(50);
    tone(784, 150);   // G5
    delay(50);
    tone(659, 150);   // E5
    delay(50);
    tone(523, 300);   // C5
    delay(100);
}
