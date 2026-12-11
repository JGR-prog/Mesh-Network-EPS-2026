#include <RadioHead.h>
#include <RH_RF95.h>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <iomanip>

constexpr uint8_t MOTHER_ID = 1;
constexpr uint8_t MAX_SENSORS = 3;
constexpr uint8_t MAX_STAMPS = 12;
constexpr uint8_t MAX_FRAME_SIZE = 240;

// Change these according to the Raspberry Pi GPIO wiring and RadioHead backend.
constexpr uint8_t RF95_CS = 8;       // CE0 / GPIO8 is a common SPI chip-select
constexpr uint8_t RF95_INT = 25;     // SX127x DIO0
constexpr uint8_t RF95_RST = 24;     // optional reset

RH_RF95 radio(RF95_CS, RF95_INT);

enum SensorType : uint8_t {
  FILL_LEVEL_PERCENT = 1,
  METHANE_PPM        = 2,
  CO2_PPM            = 3
};

struct SensorReading { uint8_t type; float value; };
struct HopStamp { uint8_t nodeId; uint32_t timeSeconds; };
struct MeshPacket {
  uint8_t version, originId, destinationId, nextHopId;
  uint32_t sequence;
  uint8_t sensorCount;
  SensorReading sensors[MAX_SENSORS];
  uint8_t stampCount;
  HopStamp stamps[MAX_STAMPS];
};

bool readU8(const uint8_t* b, uint8_t n, uint8_t& p, uint8_t& v) {
  if (p + 1 > n) return false; v = b[p++]; return true;
}

bool readU32(const uint8_t* b, uint8_t n, uint8_t& p, uint32_t& v) {
  if (p + 4 > n) return false;
  v = uint32_t(b[p]) | (uint32_t(b[p + 1]) << 8) |
      (uint32_t(b[p + 2]) << 16) | (uint32_t(b[p + 3]) << 24);
  p += 4; return true;
}

bool readFloat(const uint8_t* b, uint8_t n, uint8_t& p, float& v) {
  if (p + 4 > n) return false;
  std::memcpy(&v, &b[p], 4); p += 4; return true;
}

bool decodePacket(const uint8_t* b, uint8_t n, MeshPacket& p) {
  uint8_t pos = 0;
  if (!readU8(b,n,pos,p.version) || !readU8(b,n,pos,p.originId) ||
      !readU8(b,n,pos,p.destinationId) || !readU8(b,n,pos,p.nextHopId) ||
      !readU32(b,n,pos,p.sequence) || !readU8(b,n,pos,p.sensorCount)) return false;
  if (p.version != 1 || p.sensorCount > MAX_SENSORS) return false;
  for (uint8_t i = 0; i < p.sensorCount; ++i)
    if (!readU8(b,n,pos,p.sensors[i].type) || !readFloat(b,n,pos,p.sensors[i].value)) return false;
  if (!readU8(b,n,pos,p.stampCount) || p.stampCount > MAX_STAMPS) return false;
  for (uint8_t i = 0; i < p.stampCount; ++i)
    if (!readU8(b,n,pos,p.stamps[i].nodeId) || !readU32(b,n,pos,p.stamps[i].timeSeconds)) return false;
  return pos == n;
}

const char* sensorName(uint8_t type) {
  switch (type) {
    case FILL_LEVEL_PERCENT: return "fill_level_percent";
    case METHANE_PPM:        return "methane_ppm";
    case CO2_PPM:            return "co2_ppm";
    default:                 return "unknown";
  }
}

void printPacket(const MeshPacket& p) {
  std::cout << "\\nPacket received\\n"
            << "origin_node: " << unsigned(p.originId) << '\\n'
            << "sequence: " << p.sequence << '\\n';
  for (uint8_t i = 0; i < p.sensorCount; ++i)
    std::cout << sensorName(p.sensors[i].type) << ": "
              << std::fixed << std::setprecision(2) << p.sensors[i].value << '\\n';
  std::cout << "path: ";
  for (uint8_t i = 0; i < p.stampCount; ++i)
    std::cout << unsigned(p.stamps[i].nodeId) << (i + 1 == p.stampCount ? '\\n' : '-');
}

int main() {
  if (!radio.init()) { std::cerr << "LoRa initialisation failed\\n"; return 1; }
  radio.setFrequency(868.0);
  radio.setTxPower(17, false);
  std::cout << "Mother node " << unsigned(MOTHER_ID) << " listening\\n";

  while (true) {
    if (!radio.available()) continue;
    uint8_t buffer[MAX_FRAME_SIZE];
    uint8_t length = sizeof(buffer);
    if (!radio.recv(buffer, &length)) continue;
    MeshPacket packet;
    if (!decodePacket(buffer, length, packet)) continue;
    if (packet.destinationId != MOTHER_ID) continue;
    printPacket(packet);
  }
}
