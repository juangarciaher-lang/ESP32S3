#pragma once

void audio_init();
void audio_update();

float audio_getRMS();
int16_t audio_getPeak();

void audio_captureWAV();  // captura ráfaga