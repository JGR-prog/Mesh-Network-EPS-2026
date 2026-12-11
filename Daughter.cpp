#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>
#include <stdint.h>
#include <string.h>

// Change node id for each daughter node since mother is 1.
constexpr uint8_t NODE_ID      = 2;
constexpr uint8_t MOTHER_ID    = 1;
constexpr uint8_t NEXT_HOP_ID  = 1;

// Our frequency , packet sizes , etc.
constexpr long LORA_FREQUENCY = 868E6;
constexpr uint8_t MAX_SENSORS = 3;
constexpr uint8_t MAX_STAMPS = 12;
constexpr uint8_t MAX_SEEN_PACKETS = 20;
constexpr uint16_t MAX_FRAME_SIZE = 240;

 //ESP32 board wiring.
constexpr int LORA_SCK  = 5;
constexpr int LORA_MISO = 19;
constexpr int LORA_MOSI = 27;
constexpr int LORA_SS   = 18;
constexpr int LORA_RST  = 14;
constexpr int LORA_DIO0 = 26;

enum SensorType : uint8_t {
  FILL_LEVEL_PERCENT = 1,
  METHANE_PPM        = 2,
  CO2_PPM            = 3
};

struct SensorReading {
  uint8_t type;
  float value;
};

struct HopStamp {
  uint8_t nodeId;
  uint32_t timeSeconds;
};

struct MeshPacket {
  uint8_t version = 1;
  uint8_t originId = 0;
  uint8_t destinationId = MOTHER_ID;
  uint8_t nextHopId = 0;
  uint32_t sequence = 0;
  uint8_t sensorCount = 0;
  SensorReading sensors[MAX_SENSORS]{};
  uint8_t stampCount = 0;
  HopStamp stamps[MAX_STAMPS]{};
};

struct SeenPacket {
  uint8_t originId;
  uint32_t sequence;
};

SeenPacket seenPackets[MAX_SEEN_PACKETS]{};
uint8_t seenCount = 0;
uint32_t nextSequence = 1;

bool hasSeen(const MeshPacket& p) {
  for (uint8_t i = 0; i < seenCount; ++i)
    if (seenPackets[i].originId == p.originId &&
        seenPackets[i].sequence == p.sequence) return true;
  return false;
}

void rememberPacket(const MeshPacket& p) {
  if (seenCount < MAX_SEEN_PACKETS) {
    seenPackets[seenCount++] = {p.originId, p.sequence};
    return;
  }
  for (uint8_t i = 1; i < MAX_SEEN_PACKETS; ++i)
    seenPackets[i - 1] = seenPackets[i];
  seenPackets[MAX_SEEN_PACKETS - 1] = {p.originId, p.sequence};
}

void writeU8(uint8_t* b, uint16_t& p, uint8_t v) { b[p++] = v; }

void writeU32(uint8_t* b, uint16_t& p, uint32_t v) {
  b[p++] = v & 0xff;
  b[p++] = (v >> 8) & 0xff;
  b[p++] = (v >> 16) & 0xff;
  b[p++] = (v >> 24) & 0xff;
}

void writeFloat(uint8_t* b, uint16_t& p, float v) {
  static_assert(sizeof(float) == 4, "This protocol requires 32-bit floats");
  memcpy(&b[p], &v, sizeof(v));
  p += sizeof(v);
}

bool readU8(const uint8_t* b, uint16_t n, uint16_t& p, uint8_t& v) {
  if (p + 1 > n) return false;
  v = b[p++];
  return true;
}

bool readU32(const uint8_t* b, uint16_t n, uint16_t& p, uint32_t& v) {
  if (p + 4 > n) return false;
  v = uint32_t(b[p]) | (uint32_t(b[p + 1]) << 8) |
      (uint32_t(b[p + 2]) << 16) | (uint32_t(b[p + 3]) << 24);
  p += 4;
  return true;
}

bool readFloat(const uint8_t* b, uint16_t n, uint16_t& p, float& v) {
  if (p + 4 > n) return false;
  memcpy(&v, &b[p], sizeof(v));
  p += sizeof(v);
  return true;
}

uint16_t encodePacket(const MeshPacket& p, uint8_t* b, uint16_t capacity) {
  const uint16_t required = 6 + 1 + p.sensorCount * 5 + 1 + p.stampCount * 5;
  if (p.sensorCount > MAX_SENSORS || p.stampCount > MAX_STAMPS ||
      required > capacity) return 0;

  uint16_t pos = 0;
  writeU8(b, pos, p.version);
  writeU8(b, pos, p.originId);
  writeU8(b, pos, p.destinationId);
  writeU8(b, pos, p.nextHopId);
  writeU32(b, pos, p.sequence);
  writeU8(b, pos, p.sensorCount);
  for (uint8_t i = 0; i < p.sensorCount; ++i) {
    writeU8(b, pos, p.sensors[i].type);
    writeFloat(b, pos, p.sensors[i].value);
  }
  writeU8(b, pos, p.stampCount);
  for (uint8_t i = 0; i < p.stampCount; ++i) {
    writeU8(b, pos, p.stamps[i].nodeId);
    writeU32(b, pos, p.stamps[i].timeSeconds);
  }
  return pos;
}

bool decodePacket(const uint8_t* b, uint16_t n, MeshPacket& p) {
  uint16_t pos = 0;
  if (!readU8(b, n, pos, p.version) || !readU8(b, n, pos, p.originId) ||
      !readU8(b, n, pos, p.destinationId) || !readU8(b, n, pos, p.nextHopId) ||
      !readU32(b, n, pos, p.sequence) || !readU8(b, n, pos, p.sensorCount)) return false;
  if (p.version != 1 || p.sensorCount > MAX_SENSORS) return false;
  for (uint8_t i = 0; i < p.sensorCount; ++i)
    if (!readU8(b, n, pos, p.sensors[i].type) ||
        !readFloat(b, n, pos, p.sensors[i].value)) return false;
  if (!readU8(b, n, pos, p.stampCount) || p.stampCount > MAX_STAMPS) return false;
  for (uint8_t i = 0; i < p.stampCount; ++i)
    if (!readU8(b, n, pos, p.stamps[i].nodeId) ||
        !readU32(b, n, pos, p.stamps[i].timeSeconds)) return false;
  return pos == n;
}

// Change to the library for the sensors, code needed for this can be found at the bottom unless the data is already processed in which case ignore the code.
float readFillLevelPercent() { return 63.5f; }
float readMethanePpm()        { return 18.2f; }
float readCo2Ppm()            { return 742.0f; }

MeshPacket makeLocalPacket() {
  MeshPacket p;
  p.originId = NODE_ID;
  p.destinationId = MOTHER_ID;
  p.nextHopId = NEXT_HOP_ID;
  p.sequence = nextSequence++;
  p.sensors[p.sensorCount++] = {FILL_LEVEL_PERCENT, readFillLevelPercent()};
  p.sensors[p.sensorCount++] = {METHANE_PPM, readMethanePpm()};
  p.sensors[p.sensorCount++] = {CO2_PPM, readCo2Ppm()};
  return p;
}

void addStamp(MeshPacket& p) {
  if (p.stampCount < MAX_STAMPS)
    p.stamps[p.stampCount++] = {NODE_ID, millis() / 1000UL};
}

bool sendPacket(const MeshPacket& p) {
  uint8_t frame[MAX_FRAME_SIZE];
  uint16_t length = encodePacket(p, frame, sizeof(frame));
  if (!length) return false;
  LoRa.beginPacket();
  LoRa.write(frame, length);
  return LoRa.endPacket() == 1;
}

void processReceived(const uint8_t* data, uint16_t length) {
  MeshPacket p;
  if (!decodePacket(data, length, p) || hasSeen(p)) return;
  rememberPacket(p);
  if (p.nextHopId != NODE_ID && p.destinationId != NODE_ID) return;
  addStamp(p);
  if (p.destinationId == NODE_ID) return; 
  p.nextHopId = NEXT_HOP_ID;
  delay(random(10, 80));
  sendPacket(p);
}

void receivePackets() {
  int n = LoRa.parsePacket();
  if (n <= 0 || n > MAX_FRAME_SIZE) return;
  uint8_t buffer[MAX_FRAME_SIZE];
  uint16_t length = 0;
  while (LoRa.available() && length < sizeof(buffer))
    buffer[length++] = uint8_t(LoRa.read());
  processReceived(buffer, length);
}

void setup() {
  Serial.begin(115200);
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_SS);
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(LORA_FREQUENCY)) while (true) delay(1000);
  LoRa.setSpreadingFactor(7);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.enableCrc();
  randomSeed(esp_random());
}

void loop() {
  receivePackets();
  static uint32_t lastMeasurement = 0;
  if (millis() - lastMeasurement >= 60000UL) {
    lastMeasurement = millis();
    MeshPacket p = makeLocalPacket();
    addStamp(p);
    rememberPacket(p);
    sendPacket(p);
  }
}




// full level
/*
const int FILL_EMPTY_ADC = 700;
const int FILL_FULL_ADC  = 3500;

float readFillLevelPercent() {
  int rawValue = analogRead(FILL_SENSOR_PIN);

  float percentage =
      100.0f * (rawValue - FILL_EMPTY_ADC) /
      (FILL_FULL_ADC - FILL_EMPTY_ADC);

  return constrain(percentage, 0.0f, 100.0f);
}

CO2 level
#include <Wire.h>
#include <YourCO2SensorLibrary.h>

YourCO2Sensor co2Sensor;

void setup() {
  Wire.begin();

  if (!co2Sensor.begin()) {
    Serial.println("CO2 sensor not detected");
  }
}

float readCo2Ppm() {
  float co2Ppm = co2Sensor.readCO2();

  if (co2Ppm < 0.0f) {
    return 0.0f;
  }

  return co2Ppm;
}

Methane level
const int METHANE_SENSOR_PIN = 35;

float readMethanePpm() {
  int rawValue = analogRead(METHANE_SENSOR_PIN);

  float voltage = (rawValue / 4095.0f) * 3.3f;

  // This conversion is only an example.
  // Use the calibration equation from the sensor datasheet.
  float methanePpm = voltage * 100.0f;

  return max(0.0f, methanePpm);
}

*/
