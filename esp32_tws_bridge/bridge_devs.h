#pragma once
#include <Arduino.h>
#include <stdint.h>

// One discovered device. serial is 1-based for the current scan.
// addr is the Bluetooth address, printed with that serial.
struct FoundDev {
  uint16_t serial;
  String name;
  uint8_t addr[6];
};

struct ScanNote {
  uint16_t serial;
  String name;
};

enum TargetKind : uint8_t { TARGET_NAME = 0, TARGET_ADDR = 1 };

enum ConnResult : uint8_t {
  CONN_OK = 0,
  CONN_BAD,
  CONN_UNKNOWN,
  CONN_BT,
  CONN_SAVE
};

struct ConnChoice {
  bool missing;
  TargetKind kind;
  String name;
  uint8_t addr[6];
  bool hasAddr;
  uint16_t serial;
};
