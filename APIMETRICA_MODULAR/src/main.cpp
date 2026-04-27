#include <Arduino.h>

#include "power/power.h"
#include "sensores/sensores.h"
#include "audio/audio.h"
#include "comunicaciones/ble.h"
#include "visualizacion/oled.h"
#include "logica/logica.h"

void setup() {
    Serial.begin(115200);
    delay(1000);

    Serial.println("=== APIMETRICA AUDIO TEST ===");

    power_init();
    sensores_init();
    audio_init();
    ble_init();
    oled_init();
}

void loop() {

    // 🔬 TEST AUDIO
    audio_update();

    Serial.print("{\"rms\":");
    Serial.print(audio_getRMS());
    Serial.print(",\"peak\":");
    Serial.print(audio_getPeak());
    Serial.println("}");

    delay(200);

    // 🎧 captura WAV cada 10 segundos
    static unsigned long last = 0;
    if (millis() - last > 10000) {
        last = millis();
        Serial.println("Capturando WAV...");
        audio_captureWAV();
    }
}