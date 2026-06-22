
#include "esp01_wifi_driver.h"

#include <cstdio>
#include <cctype>
#include <cstring>

namespace {
const Esp01WifiDriver::InitStep kInitSteps[] = {
    {"AT", 1000, 3, "AT test"},
    {"ATE0", 1000, 3, "echo off"},
    {"AT+CWMODE=2", 2000, 3, "AP mode"},
    {"AT+CWSAP=\"STM32_LIDAR_MAP\",\"12345678\",5,3", 5000, 3, "hotspot"},
    {"AT+CIPMUX=1", 2000, 3, "multi-connect"},
    {"AT+CIPSERVER=1,8080", 3000, 3, "TCP server"},
    {"AT+CIFSR", 3000, 3, "IP query"},
};
constexpr size_t kInitStepCount = sizeof(kInitSteps) / sizeof(kInitSteps[0]);
}  // namespace

Esp01WifiDriver::Esp01WifiDriver(HardwareSerial &serial)
    : serial_(serial),
      debug_(nullptr),
      initState_(InitState::kBootDelay),
      txState_(TxState::kIdle),
      bootDeadline_(0),
      stateDeadline_(0),
      recoveryDeadline_(0),
      txDeadline_(0),
      commandStartMs_(0),
      initStepIndex_(0),
      initRetriesLeft_(0),
      commandSent_(false),
      gotOk_(false),
      gotError_(false),
      gotFail_(false),
      gotPrompt_(false),
      txPending_(false),
      txLength_(0),
      txOffset_(0),
      txChunkLength_(0),
      currentClientId_(-1),
      activeClientMask_(0),
      queueHead_(0),
      queueTail_(0),
      wifiQueueDroppedCount_(0),
      rxHead_(0),
      rxTail_(0),
        appLineHead_(0),
        appLineTail_(0),
      lineLength_(0),
      txFailureCount_(0) {
  lineBuffer_[0] = '\0';
  lastLine_[0] = '\0';
  ipAddress_[0] = '\0';
  memset(txBuffer_, 0, sizeof(txBuffer_));
  memset(rxRing_, 0, sizeof(rxRing_));
      memset(appLineQueue_, 0, sizeof(appLineQueue_));
}

void Esp01WifiDriver::begin(Stream &debugStream) {
  debug_ = &debugStream;
  serial_.begin(115200);
  log("[WIFI] init_start");
  resetInitSequence("startup");
}

bool Esp01WifiDriver::isReady() const {
  return initState_ == InitState::kReady;
}

bool Esp01WifiDriver::hasActiveClient() const {
  return activeClientMask_ != 0U;
}

bool Esp01WifiDriver::popReceivedLine(char *buffer, size_t bufferSize) {
  if (buffer == nullptr || bufferSize == 0U || appLineTail_ == appLineHead_) {
    return false;
  }

  strncpy(buffer, appLineQueue_[appLineTail_], bufferSize - 1U);
  buffer[bufferSize - 1U] = '\0';
  appLineTail_ = (appLineTail_ + 1U) % kAppLineQueueSize;
  return true;
}

void Esp01WifiDriver::tick() {
  const uint32_t now = millis();
  pumpUart();
  updateInit(now);
  updateTx(now);
}

bool Esp01WifiDriver::queueTcpFrame(const uint8_t *data, size_t length) {
  return queueTxFrameInternal(data, length);
}

bool Esp01WifiDriver::queueExampleOccupancyGridPacket() {
  const uint8_t demoPacket[] = {
      0x47, 0x52, 0x49, 0x44, 0x3A, 0x20, 0x31, 0x2C, 0x31, 0x2C, 0x30, 0x2C, 0x30, 0x0D, 0x0A,
  };
  return queueTxFrameInternal(demoPacket, sizeof(demoPacket));
}

const Esp01WifiDriver::InitStep &Esp01WifiDriver::stepForState(InitState state) {
  switch (state) {
    case InitState::kSendAt:
      return kInitSteps[0];
    case InitState::kSendEchoOff:
      return kInitSteps[1];
    case InitState::kSendWifiMode:
      return kInitSteps[2];
    case InitState::kSendApConfig:
      return kInitSteps[3];
    case InitState::kSendMultiConnect:
      return kInitSteps[4];
    case InitState::kSendServerStart:
      return kInitSteps[5];
    case InitState::kQueryIp:
      return kInitSteps[6];
    default:
      return kInitSteps[0];
  }
}

void Esp01WifiDriver::resetInitSequence(const char *reason) {
  logState(reason);
  initState_ = InitState::kBootDelay;
  bootDeadline_ = millis() + kBootDelayMs;
  stateDeadline_ = 0;
  recoveryDeadline_ = 0;
  initStepIndex_ = 0;
  initRetriesLeft_ = kInitSteps[0].retries;
  commandSent_ = false;
  gotOk_ = false;
  gotError_ = false;
  gotFail_ = false;
  gotPrompt_ = false;
  txState_ = TxState::kIdle;
  txPending_ = false;
  txLength_ = 0;
  txOffset_ = 0;
  txChunkLength_ = 0;
  currentClientId_ = -1;
  activeClientMask_ = 0;
  txFailureCount_ = 0;
  queueHead_ = 0;
  queueTail_ = 0;
  wifiQueueDroppedCount_ = 0;
  clearLine();
  appLineHead_ = 0U;
  appLineTail_ = 0U;
  memset(appLineQueue_, 0, sizeof(appLineQueue_));
}

void Esp01WifiDriver::transitionTo(InitState nextState) {
  initState_ = nextState;
  commandSent_ = false;
  gotOk_ = false;
  gotError_ = false;
  gotFail_ = false;
  gotPrompt_ = false;
  stateDeadline_ = 0;
  commandStartMs_ = 0;
  clearLine();

  if (nextState == InitState::kReady) {
    log("ESP AP is ready");
    if (ipAddress_[0] != '\0') {
      log("AP IP address confirmed");
      log(ipAddress_);
    }
  }
}

void Esp01WifiDriver::setStateFromIndex(size_t index) {
  initStepIndex_ = index;
  initRetriesLeft_ = kInitSteps[index].retries;
  transitionTo(static_cast<InitState>(static_cast<size_t>(InitState::kSendAt) + index));
}

void Esp01WifiDriver::updateInit(uint32_t now) {
  if (initState_ == InitState::kBootDelay) {
    if (now >= bootDeadline_) {
      setStateFromIndex(0);
    }
    return;
  }

  if (initState_ == InitState::kRecoverDelay) {
    if (now >= recoveryDeadline_) {
      resetInitSequence("retry after recovery delay");
    }
    return;
  }

  if (initState_ == InitState::kReady) {
    if (hasActiveClient()) {
      log("[WIFI] client_connected=1");
    }
    return;
  }

  const InitStep &step = kInitSteps[initStepIndex_];

  if (!commandSent_) {
    if (debug_ != nullptr) {
      debug_->print("[WIFI] step=");
      debug_->print(step.label);
      debug_->print(" cmd=");
      debug_->println(step.command);
    }
    logCommand(step.command);
    sendCommand(step.command);
    commandSent_ = true;
    commandStartMs_ = now;
    stateDeadline_ = now + step.timeoutMs;
    return;
  }

  if (gotError_ || gotFail_) {
    failCurrentStep("ESP reported error");
    return;
  }

  if (gotOk_) {
    if (initStepIndex_ == 3) {
      log("Hotspot configured: STM32_LIDAR_MAP");
    } else if (initStepIndex_ == 5) {
      log("TCP server started on port 8080");
    } else if (initStepIndex_ == 6 && ipAddress_[0] != '\0') {
      log("AP IP address:");
      log(ipAddress_);
    }

    gotOk_ = false;
    initStepIndex_++;

    if (initStepIndex_ >= kInitStepCount) {
      log("[WIFI] server_start_ok=1");
      transitionTo(InitState::kReady);
      if (ipAddress_[0] != '\0') {
        if (debug_ != nullptr) {
          debug_->print("[WIFI] ip=");
          debug_->println(ipAddress_);
        }
      }
      return;
    }

    setStateFromIndex(initStepIndex_);
    return;
  }

  if (now >= stateDeadline_) {
    failCurrentStep("timeout");
  }
}

void Esp01WifiDriver::updateTx(uint32_t now) {
  if (!isReady() || !txPending_) {
    return;
  }

  if (currentClientId_ < 0 || currentClientId_ >= 5 || ((activeClientMask_ & static_cast<uint8_t>(1U << currentClientId_)) == 0U)) {
    const int8_t nextClient = selectNextClient(currentClientId_);
    if (nextClient >= 0) {
      currentClientId_ = nextClient;
    } else if (currentClientId_ < 0) {
      currentClientId_ = 0;
    }
  }

  if (currentClientId_ < 0) {
    completeTxTransaction();
    return;
  }

  if (txState_ == TxState::kSendCommand) {
    txChunkLength_ = txLength_ - txOffset_;
    if (txChunkLength_ > kChunkSize) {
      txChunkLength_ = kChunkSize;
    }

    char command[48];
    snprintf(command, sizeof(command), "AT+CIPSEND=%d,%u", currentClientId_, static_cast<unsigned>(txChunkLength_));
    logCommand(command);
    sendCommand(command);
    txState_ = TxState::kWaitPrompt;
    txDeadline_ = now + 2000;
    gotPrompt_ = false;
    return;
  }

  if (txState_ == TxState::kWaitPrompt) {
    if (gotPrompt_) {
      gotPrompt_ = false;
      txState_ = TxState::kSendPayload;
    } else if (now >= txDeadline_) {
      log("ESP send prompt timeout");
      completeTxTransaction();
      if (++txFailureCount_ >= 3U) {
        resetInitSequence("recovery after repeated send prompt timeouts");
      }
    }
    return;
  }

  if (txState_ == TxState::kSendPayload) {
    if (debug_ != nullptr) {
      debug_->print("ESP sending payload chunk len=");
      debug_->println(static_cast<unsigned>(txChunkLength_));
      // print first up to 16 bytes for quick inspection
      size_t hexLen = (txChunkLength_ < 16U) ? txChunkLength_ : 16U;
      debug_->print("ESP chunk hex: ");
      for (size_t i = 0; i < hexLen; ++i) {
        char buf[4];
        snprintf(buf, sizeof(buf), "%02X", txBuffer_[txOffset_ + i]);
        debug_->print(buf);
        debug_->print(' ');
      }
      debug_->println();
    }
    sendRaw(txBuffer_ + txOffset_, txChunkLength_);
    txState_ = TxState::kWaitSendOk;
    txDeadline_ = now + 5000;
    return;
  }

  if (txState_ == TxState::kWaitSendOk) {
    if (gotOk_) {
      gotOk_ = false;
      if (debug_ != nullptr) {
        debug_->print("ESP SEND OK chunk_len=");
        debug_->println(static_cast<unsigned>(txChunkLength_));
      }
      txOffset_ += txChunkLength_;
      txFailureCount_ = 0;

      if (txOffset_ < txLength_) {
        txState_ = TxState::kSendCommand;
        return;
      }

      const int8_t nextClient = selectNextClient(currentClientId_);
      if (nextClient >= 0) {
        currentClientId_ = nextClient;
        txOffset_ = 0;
        txState_ = TxState::kSendCommand;
        return;
      }

      completeTxTransaction();
      return;
    }

    if (gotError_ || gotFail_ || now >= txDeadline_) {
      log("TCP frame send failed");
      completeTxTransaction();
      gotError_ = false;
      gotFail_ = false;
      if (++txFailureCount_ >= 3U) {
        resetInitSequence("recovery after repeated TCP send failures");
      }
    }
  }
}

void Esp01WifiDriver::sendCommand(const char *command) {
  serial_.print(command);
  serial_.print("\r\n");
}

void Esp01WifiDriver::sendRaw(const uint8_t *data, size_t length) {
  serial_.write(data, length);
}

void Esp01WifiDriver::pumpUart() {
  while (serial_.available() > 0) {
    const uint8_t byte = static_cast<uint8_t>(serial_.read());

    if (byte == '>') {
      gotPrompt_ = true;
      log("ESP prompt received");
      continue;
    }

    if (byte == '\r') {
      continue;
    }

    if (byte == '\n') {
      finalizeLine();
      continue;
    }

    pushRx(byte);
  }
}

void Esp01WifiDriver::handleLine(const char *line) {
  if (line == nullptr || line[0] == '\0') {
    return;
  }

  logLine("ESP<", line);

  const bool isControlLine =
      (strncmp(line, "OK", 2) == 0) ||
      (strncmp(line, "ERROR", 5) == 0) ||
      (strncmp(line, "FAIL", 4) == 0) ||
      (strncmp(line, "busy", 4) == 0) ||
      (strncmp(line, "+CIFSR:", 7) == 0) ||
      (strncmp(line, "+IPD", 4) == 0) ||
      (strncmp(line, "WIFI DISCONNECT", 15) == 0) ||
      (strncmp(line, "WIFI CONNECTED", 14) == 0);

  if (strstr(line, "ERROR") != nullptr) {
    gotError_ = true;
  }

  if (strstr(line, "FAIL") != nullptr || strstr(line, "busy") != nullptr) {
    gotFail_ = true;
  }

  if (strstr(line, "OK") != nullptr) {
    gotOk_ = true;
  }

  if (strncmp(line, "+CIFSR:APIP,\"", 13) == 0) {
    const char *start = line + 13;
    const char *end = strchr(start, '"');
    if (end != nullptr) {
      const size_t length = static_cast<size_t>(end - start);
      if (length < sizeof(ipAddress_)) {
        memcpy(ipAddress_, start, length);
        ipAddress_[length] = '\0';
      }
    }
  }

  if (isdigit(static_cast<unsigned char>(line[0])) != 0 && strstr(line, ",CONNECT") != nullptr) {
    const int8_t clientId = static_cast<int8_t>(line[0] - '0');
    if (clientId >= 0 && clientId < 5) {
      activeClientMask_ |= static_cast<uint8_t>(1U << clientId);
    }
    if (debug_ != nullptr) {
      debug_->print("ESP client connected: ");
      debug_->println(clientId);
    }
  }

  if (isdigit(static_cast<unsigned char>(line[0])) != 0 && strstr(line, ",CLOSED") != nullptr) {
    const int8_t closedClientId = static_cast<int8_t>(line[0] - '0');
    clearClient(closedClientId);
    if (debug_ != nullptr) {
      debug_->print("ESP client closed: ");
      debug_->println(closedClientId);
    }
  }

  if (!isControlLine) {
    pushApplicationLine(line);
  }
}

void Esp01WifiDriver::finalizeLine() {
  lineBuffer_[lineLength_] = '\0';
  strncpy(lastLine_, lineBuffer_, sizeof(lastLine_) - 1);
  lastLine_[sizeof(lastLine_) - 1] = '\0';
  handleLine(lineBuffer_);
  clearLine();
}

void Esp01WifiDriver::pushRx(uint8_t byte) {
  const size_t nextHead = (rxHead_ + 1U) % kRxRingSize;
  if (nextHead == rxTail_) {
    rxTail_ = (rxTail_ + 1U) % kRxRingSize;
  }
  rxRing_[rxHead_] = byte;
  rxHead_ = nextHead;

  uint8_t ringByte = 0;
  while (popRx(ringByte)) {
    if (lineLength_ < (kLineBufferSize - 1U)) {
      lineBuffer_[lineLength_++] = static_cast<char>(ringByte);
    } else {
      clearLine();
    }
  }
}

bool Esp01WifiDriver::popRx(uint8_t &byte) {
  if (rxTail_ == rxHead_) {
    return false;
  }

  byte = rxRing_[rxTail_];
  rxTail_ = (rxTail_ + 1U) % kRxRingSize;
  return true;
}

void Esp01WifiDriver::pushApplicationLine(const char *line) {
  if (line == nullptr || line[0] == '\0') {
    return;
  }

  const size_t nextHead = (appLineHead_ + 1U) % kAppLineQueueSize;
  if (nextHead == appLineTail_) {
    appLineTail_ = (appLineTail_ + 1U) % kAppLineQueueSize;
  }

  strncpy(appLineQueue_[appLineHead_], line, kLineBufferSize - 1U);
  appLineQueue_[appLineHead_][kLineBufferSize - 1U] = '\0';
  appLineHead_ = nextHead;
}

void Esp01WifiDriver::clearLine() {
  lineLength_ = 0;
  lineBuffer_[0] = '\0';
}

void Esp01WifiDriver::log(const char *message) {
  if (debug_ != nullptr) {
    debug_->println(message);
  }
}

void Esp01WifiDriver::logLine(const char *prefix, const char *line) {
  if (debug_ != nullptr) {
    debug_->print(prefix);
    debug_->print(' ');
    debug_->println(line);
  }
}

void Esp01WifiDriver::logState(const char *message) {
  if (debug_ != nullptr) {
    debug_->print("ESP state: ");
    debug_->println(message);
  }
}

void Esp01WifiDriver::logCommand(const char *command) {
  if (debug_ != nullptr) {
    debug_->print("ESP> ");
    debug_->println(command);
  }
}

void Esp01WifiDriver::failCurrentStep(const char *reason) {
  if (debug_ != nullptr && initStepIndex_ < kInitStepCount) {
    const InitStep &step = kInitSteps[initStepIndex_];
    debug_->print("[WIFI] init_fail step=");
    debug_->print(step.label);
    debug_->print(" cmd=");
    debug_->print(step.command);
    debug_->print(" reason=");
    debug_->println(reason);
    debug_->print("[WIFI] esp_at_ok=");
    debug_->println((initStepIndex_ > 0U) ? 1 : 0);
    debug_->print("[WIFI] wifi_join_ok=");
    debug_->println((initStepIndex_ > 3U) ? 1 : 0);
    debug_->print("[WIFI] server_start_ok=");
    debug_->println((initStepIndex_ > 5U) ? 1 : 0);
    debug_->print("ESP init step failed: ");
    debug_->println(reason);
  }

  if (initRetriesLeft_ > 0U) {
    initRetriesLeft_--;
    commandSent_ = false;
    gotOk_ = false;
    gotError_ = false;
    gotFail_ = false;
    stateDeadline_ = 0;
    return;
  }

  recoveryDeadline_ = millis() + kRecoveryDelayMs;
  initState_ = InitState::kRecoverDelay;
}

bool Esp01WifiDriver::queueTxFrameInternal(const uint8_t *data, size_t length) {
  if (data == nullptr || length == 0U || length > kTxBufferSize || !isReady()) {
    return false;
  }

  if (!txPending_) {
    memcpy(txBuffer_, data, length);
    txLength_ = length;
    txOffset_ = 0;
    txChunkLength_ = 0;
    currentClientId_ = selectNextClient(-1);
    if (currentClientId_ < 0) {
      currentClientId_ = 0;
    }
    txPending_ = true;
    txState_ = TxState::kSendCommand;

    if (debug_ != nullptr) {
      debug_->print("Queued TCP frame bytes: ");
      debug_->println(static_cast<unsigned>(length));
    }
    return true;
  } else {
    if (length <= kMaxQueuedPacketLength) {
      const size_t nextHead = (queueHead_ + 1) % kPacketQueueSize;
      if (nextHead == queueTail_) {
        wifiQueueDroppedCount_++;
        if (debug_ != nullptr) {
          debug_->println("WiFi TX Queue full, dropping telemetry packet");
        }
        return false;
      }
      packetQueue_[queueHead_].length = static_cast<uint16_t>(length);
      memcpy(packetQueue_[queueHead_].data, data, length);
      queueHead_ = nextHead;
      if (debug_ != nullptr) {
        debug_->print("Queued telemetry packet to FIFO, len=");
        debug_->println(static_cast<unsigned>(length));
      }
      return true;
    } else {
      if (debug_ != nullptr) {
        debug_->print("WiFi TX busy, large packet dropped, len=");
        debug_->println(static_cast<unsigned>(length));
      }
      return false;
    }
  }
}

void Esp01WifiDriver::completeTxTransaction() {
  if (queueTail_ != queueHead_) {
    const WifiPacket &pkt = packetQueue_[queueTail_];
    memcpy(txBuffer_, pkt.data, pkt.length);
    txLength_ = pkt.length;
    txOffset_ = 0;
    txChunkLength_ = 0;
    currentClientId_ = selectNextClient(-1);
    if (currentClientId_ < 0) {
      currentClientId_ = 0;
    }
    queueTail_ = (queueTail_ + 1) % kPacketQueueSize;
    txPending_ = true;
    txState_ = TxState::kSendCommand;
    if (debug_ != nullptr) {
      debug_->print("Popped packet from WiFi TX Queue, len=");
      debug_->println(static_cast<unsigned>(txLength_));
    }
  } else {
    txPending_ = false;
    txState_ = TxState::kIdle;
  }
}


int8_t Esp01WifiDriver::selectNextClient(int8_t afterClient) const {
  if (activeClientMask_ == 0U) {
    return -1;
  }

  const uint8_t startClient = (afterClient < 0) ? 0U : static_cast<uint8_t>((afterClient + 1) % 5);
  for (uint8_t offset = 0U; offset < 5U; ++offset) {
    const uint8_t candidate = static_cast<uint8_t>((startClient + offset) % 5U);
    if ((activeClientMask_ & static_cast<uint8_t>(1U << candidate)) != 0U) {
      return static_cast<int8_t>(candidate);
    }
  }

  return -1;
}

void Esp01WifiDriver::clearClient(int8_t clientId) {
  if (clientId < 0 || clientId >= 5) {
    return;
  }

  activeClientMask_ &= static_cast<uint8_t>(~(1U << clientId));
  if (currentClientId_ == clientId) {
    currentClientId_ = -1;
  }
}
