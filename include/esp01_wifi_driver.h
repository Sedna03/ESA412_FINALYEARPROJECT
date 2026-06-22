#pragma once


#include <Arduino.h>

class Esp01WifiDriver {
 public:
  explicit Esp01WifiDriver(HardwareSerial &serial);

  struct InitStep {
    const char *command;
    uint32_t timeoutMs;
    uint8_t retries;
    const char *label;
  };

  void begin(Stream &debugStream);
  void tick();

  bool isReady() const;
  bool hasActiveClient() const;
  bool popReceivedLine(char *buffer, size_t bufferSize);
  bool queueTcpFrame(const uint8_t *data, size_t length);
  bool queueExampleOccupancyGridPacket();

 public:
  static constexpr size_t kTxBufferSize = 4200;
  static constexpr size_t kPacketQueueSize = 16;
  static constexpr size_t kMaxQueuedPacketLength = 256;

  struct WifiPacket {
    uint16_t length;
    uint8_t data[kMaxQueuedPacketLength];
  };

  uint32_t getQueueDroppedCount() const { return wifiQueueDroppedCount_; }

 private:
  enum class InitState {
    kBootDelay,
    kSendAt,
    kSendEchoOff,
    kSendWifiMode,
    kSendApConfig,
    kSendMultiConnect,
    kSendServerStart,
    kQueryIp,
    kReady,
    kRecoverDelay,
  };

  enum class TxState {
    kIdle,
    kSendCommand,
    kWaitPrompt,
    kSendPayload,
    kWaitSendOk,
  };

  static constexpr size_t kRxRingSize = 512;
  static constexpr size_t kLineBufferSize = 160;
  static constexpr size_t kAppLineQueueSize = 8;
  static constexpr size_t kChunkSize = 128;
  static constexpr uint32_t kBootDelayMs = 2000;
  static constexpr uint32_t kRecoveryDelayMs = 5000;

  static const InitStep &stepForState(InitState state);

  void resetInitSequence(const char *reason);
  void transitionTo(InitState nextState);
  void setStateFromIndex(size_t index);
  void updateInit(uint32_t now);
  void updateTx(uint32_t now);

  void sendCommand(const char *command);
  void sendRaw(const uint8_t *data, size_t length);
  void pumpUart();
  void handleLine(const char *line);
  void finalizeLine();
  void pushRx(uint8_t byte);
  bool popRx(uint8_t &byte);
  void pushApplicationLine(const char *line);
  void clearLine();
  void log(const char *message);
  void logLine(const char *prefix, const char *line);
  void logState(const char *message);
  void logCommand(const char *command);
  void failCurrentStep(const char *reason);
  bool queueTxFrameInternal(const uint8_t *data, size_t length);
  void completeTxTransaction();
  int8_t selectNextClient(int8_t afterClient) const;
  void clearClient(int8_t clientId);

  HardwareSerial &serial_;
  Stream *debug_;

  InitState initState_;
  TxState txState_;

  uint32_t bootDeadline_;
  uint32_t stateDeadline_;
  uint32_t recoveryDeadline_;
  uint32_t txDeadline_;
  uint32_t commandStartMs_;

  size_t initStepIndex_;
  uint8_t initRetriesLeft_;
  bool commandSent_;

  bool gotOk_;
  bool gotError_;
  bool gotFail_;
  bool gotPrompt_;

  bool txPending_;
  size_t txLength_;
  size_t txOffset_;
  size_t txChunkLength_;
  int8_t currentClientId_;
  uint8_t activeClientMask_;
  uint8_t txBuffer_[kTxBufferSize];

  WifiPacket packetQueue_[kPacketQueueSize];
  volatile size_t queueHead_;
  volatile size_t queueTail_;
  uint32_t wifiQueueDroppedCount_;

  uint8_t rxRing_[kRxRingSize];
  volatile size_t rxHead_;
  volatile size_t rxTail_;

  char appLineQueue_[kAppLineQueueSize][kLineBufferSize];
  volatile size_t appLineHead_;
  volatile size_t appLineTail_;

  char lineBuffer_[kLineBufferSize];
  size_t lineLength_;

  char lastLine_[kLineBufferSize];
  char ipAddress_[32];
  uint8_t txFailureCount_;
};