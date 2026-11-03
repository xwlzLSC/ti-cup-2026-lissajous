#ifndef WAVEFORM_H
#define WAVEFORM_H

#include <stdint.h>

#define WAVEFORM_SAMPLE_COUNT 181U

void Waveform_Init(uint8_t touchAvailable);
void Waveform_SubmitFrame(const uint16_t samples[WAVEFORM_SAMPLE_COUNT],
                          uint32_t frequencyHz, uint32_t sampleDiv,
                          uint32_t periodCycles,
                          int32_t phaseDeltaTicks,
                          uint32_t appliedDelayTicks,
                          uint8_t telemetryValid,
                          uint8_t flags, uint8_t sequence);
void Waveform_Update(void);
void Waveform_SetTouchAvailable(uint8_t touchAvailable);
void Waveform_SetLinkStats(uint32_t bytesReceived, uint32_t validFrames,
                           uint32_t totalErrors);
void Waveform_SetControlState(uint8_t problem, uint8_t amplitudePercent,
                              uint8_t txOk);
void Waveform_SetAutoState(uint8_t target, uint8_t state,
                           uint32_t frequencyMilliHz,
                           int32_t correctionMilliHz, uint8_t stage,
                           uint8_t medianPoints, uint8_t quality,
                           uint8_t piOnline, uint8_t errorCode);
void Waveform_ClearPiRxFrame(void);
void Waveform_SetPiRxFrame(uint8_t sequence, uint8_t command,
                           const uint8_t payload[8]);
void Waveform_HandleTouch(uint16_t x, uint16_t y);
void Waveform_ShowTouch(uint16_t x, uint16_t y);

#endif
