#pragma once

#ifdef __cplusplus
extern "C" {
#endif

// Publish a telemetry line so it is forwarded to all transports (USB/WiFi).
void PublishAppTelemetry(const char *line);

#ifdef __cplusplus
}
#endif
