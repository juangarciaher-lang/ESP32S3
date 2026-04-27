#include <Arduino.h>
#include <base64.h>

#include <math.h>
#include "audio.h"
#include <Arduino.h>
#include <driver/i2s.h>

#define I2S_WS 16
#define I2S_SD 17
#define I2S_SCK 15

#define SAMPLE_RATE 16000
#define BUFFER_SIZE 256

static int16_t samples[BUFFER_SIZE];

static float rms = 0;
static int16_t peak = 0;

void audio_init() {
    i2s_config_t config = {
        .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
        .sample_rate = SAMPLE_RATE,
        .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
        .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
        .communication_format = I2S_COMM_FORMAT_STAND_I2S,
        .intr_alloc_flags = 0,
        .dma_buf_count = 4,
        .dma_buf_len = BUFFER_SIZE,
        .use_apll = false
    };

    i2s_pin_config_t pins = {
        .bck_io_num = I2S_SCK,
        .ws_io_num = I2S_WS,
        .data_out_num = -1,
        .data_in_num = I2S_SD
    };

    i2s_driver_install(I2S_NUM_0, &config, 0, NULL);
    i2s_set_pin(I2S_NUM_0, &pins);
}

void audio_update() {
    size_t bytesRead;
    int32_t raw[BUFFER_SIZE];

    i2s_read(I2S_NUM_0, raw, sizeof(raw), &bytesRead, portMAX_DELAY);

    int count = bytesRead / 4;

    peak = 0;
    float sum = 0;

    for (int i = 0; i < count; i++) {
        int16_t val = raw[i] >> 14; // ajustar ganancia

        samples[i] = val;

        if (abs(val) > peak) peak = abs(val);
        sum += val * val;
    }

    rms = sqrt(sum / count);
}

float audio_getRMS() { return rms; }
int16_t audio_getPeak() { return peak; }


void audio_captureWAV() {
    const int seconds = 1;
    const int totalSamples = SAMPLE_RATE * seconds;
    const int dataSize = totalSamples * 2;

    int32_t raw[BUFFER_SIZE];
    int16_t* buffer = (int16_t*)malloc(dataSize);

    if (!buffer) {
        Serial.println("ERROR: no memory");
        return;
    }

    size_t bytesRead = 0;
    int captured = 0;

    // 🎧 Captura
    while (captured < totalSamples) {
        i2s_read(I2S_NUM_0, raw, sizeof(raw), &bytesRead, portMAX_DELAY);

        int count = bytesRead / 4;

        for (int i = 0; i < count && captured < totalSamples; i++) {
            buffer[captured++] = raw[i] >> 14;  // mejor ajuste dinámico
        }
    }

    // 🎯 CABECERA WAV
    uint8_t header[44];

    int fileSize = dataSize + 36;

    memcpy(header, "RIFF", 4);
    header[4] = fileSize & 0xFF;
    header[5] = (fileSize >> 8) & 0xFF;
    header[6] = (fileSize >> 16) & 0xFF;
    header[7] = (fileSize >> 24) & 0xFF;

    memcpy(header + 8, "WAVEfmt ", 8);

    header[16] = 16; header[17] = 0; header[18] = 0; header[19] = 0;
    header[20] = 1; header[21] = 0;
    header[22] = 1; header[23] = 0;

    header[24] = SAMPLE_RATE & 0xFF;
    header[25] = (SAMPLE_RATE >> 8) & 0xFF;
    header[26] = (SAMPLE_RATE >> 16) & 0xFF;
    header[27] = (SAMPLE_RATE >> 24) & 0xFF;

    int byteRate = SAMPLE_RATE * 2;
    header[28] = byteRate & 0xFF;
    header[29] = (byteRate >> 8) & 0xFF;
    header[30] = (byteRate >> 16) & 0xFF;
    header[31] = (byteRate >> 24) & 0xFF;

    header[32] = 2; header[33] = 0;
    header[34] = 16; header[35] = 0;

    memcpy(header + 36, "data", 4);

    header[40] = dataSize & 0xFF;
    header[41] = (dataSize >> 8) & 0xFF;
    header[42] = (dataSize >> 16) & 0xFF;
    header[43] = (dataSize >> 24) & 0xFF;

    // 🚀 Enviar WAV por Serial (binario real)
    Serial.write(header, 44);
    Serial.write((uint8_t*)buffer, dataSize);

    free(buffer);
}