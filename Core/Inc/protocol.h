// protocol.h
#ifndef PROTOCOL_H
#define PROTOCOL_H
#include "features.h"
int Protocol_BuildFeatureJson(const FeatureBlock *fb, char *out, int out_size);
// 新增：构建带波形的 JSON
int Protocol_BuildRawWaveJson(const int16_t *z_wave, int len, char *out, int out_size);
int Protocol_BuildPublishCmd(const char *json, const char *topic, char *out, int out_size);
int Protocol_BuildWaveHeader(uint8_t *out, uint16_t seq, uint16_t n, uint32_t tick);

#endif
