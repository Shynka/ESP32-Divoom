// ============================================================================
//  Divoom fake-Pixoo STANDALONE renderer for 16x16 WS2812B matrix
//
//  ESP32 acts as a fake Pixoo on Bluetooth SPP, accepts an animation upload
//  from the Divoom Android app, decodes the chunked palette+block format
//  in-place, and plays it back on a physical 16x16 WS2812B panel.
//
//  All protocol logic lives here (ported from DebugBridge.vb /
//  PixooDecoder.vb). No PC required.
//
//  Hardware:
//    - ESP32 dev board (any variant with BluetoothSerial library support)
//    - 16x16 WS2812B rigid panel (serpentine wiring, 256 LEDs)
//    - Data line: GPIO 5 (configurable below)
//    - USB-only power -- brightness aggressively capped so peak current
//      stays under what a USB port can supply.
//
//  Arduino IDE setup:
//    - Board: ESP32 Dev Module (or whatever matches your board)
//    - Library: FastLED (Library Manager -> "FastLED" by Daniel Garcia)
//    - Upload at 115200 baud
//
//  Pairing:
//    Phone -> Bluetooth -> Pair new device -> "Pixoo-Matrix"
//    Then open Divoom app, pick an animation, hit upload.
// ============================================================================

#include "BluetoothSerial.h"
#include <FastLED.h>

// ----- LED matrix config ----------------------------------------------------
#define LED_PIN          5         // data pin to WS2812B DIN
#define MATRIX_WIDTH     16
#define MATRIX_HEIGHT    16
#define NUM_LEDS         (MATRIX_WIDTH * MATRIX_HEIGHT)

// USB power budget: a USB-2.0 port nominally supplies 500 mA total. The
// ESP32 alone draws ~150-200 mA with BT active, leaving ~300 mA for the
// LEDs. At BRIGHTNESS=25 (out of 255) a single white LED draws ~6 mA, so
// all 256 lit white is ~1.5 A worst case -- the FastLED power manager
// will scale brightness down dynamically to stay within the cap.
#define BRIGHTNESS         25      // 0..255, ~10%
#define MAX_POWER_MA       350     // hard cap for FastLED.setMaxPower*

// Most rigid 16x16 panels are serpentine-wired with the data line entering
// at one corner and snaking row by row. Flip these if your panel is upside
// down or starts from a different corner.
#define SERPENTINE         1       // 0 = straight rows, 1 = zig-zag
#define ORIGIN_BOTTOM      0       // 1 = (0,0) is bottom-left, 0 = top-left
#define MIRROR_X           1       // 1 = mirror horizontally
#define ROTATION          90       // 0 / 90 / 180 / 270 degrees clockwise

// ----- BT name --------------------------------------------------------------
#define BT_DEVICE_NAME     "Pixoo-Matrix"

// ----- ACK strategy (mirrors DebugStrategy in DebugBridge.vb) ---------------
// 0x93 is the "deliberately invalid envelope" -- app discards content and
// falls into blind-send mode. The "correct" 0x04 envelope makes the app try
// to enter firmware-update state machines that we can't satisfy, locking
// the upload at 0%. See README for details.
#define ENVELOPE_BYTE        0x93
#define STATUS_BYTE          0x00
#define STATUS_LEN           1
#define PERIODIC_97_EVERY    4
#define PERIODIC_99_EVERY    8
#define DOUBLE_FINALIZE      1
#define FILE_VERSION         0x0000

// ----- Buffer sizes ---------------------------------------------------------
// DRAM is tight on ESP32 once BluetoothSerial reserves its Bluedroid stack
// (~80 KB static). These sizes are sized for typical Divoom animations
// (4-8 KB encoded bin, 30-60 frames) with comfortable headroom -- if you
// need to handle a giant animation, you'll need to free some BSS elsewhere
// (e.g. drop MAX_FRAMES) before growing these.
#define SPP_BUF_SIZE         1024
#define ANIM_BUF_SIZE        8192
#define SAVE_BUF_SIZE        8192
#define MAX_FRAMES           60
#define MAX_PALETTE          256

// ============================================================================
//  Globals
// ============================================================================
BluetoothSerial SerialBT;
CRGB leds[NUM_LEDS];

// SPP assembler state
uint8_t  sppBuf[SPP_BUF_SIZE];
uint16_t sppLen = 0;
bool     sppCollecting = false;
int32_t  sppExpected = -1;

// cmd=0x49 chunk accumulator (in-order, simple append)
uint8_t  animBuf[ANIM_BUF_SIZE];
uint16_t animLen = 0;
uint16_t animTotalLen = 0;
int16_t  lastChunkIdx = -1;

// cmd=0xB1 long-form save chunk accumulator
uint8_t  saveBuf[SAVE_BUF_SIZE];
uint16_t saveLen = 0;

// Decoded frames
struct Frame {
  uint8_t  pixels[NUM_LEDS * 3];   // 256 * 3 = 768 bytes
  uint16_t durationMs;
};
Frame    frames[MAX_FRAMES];
uint8_t  frameCount = 0;
uint8_t  currentFrame = 0;
uint32_t frameStartedAt = 0;

// Upload state machine (mirror of DebugProtocolHandler)
bool     uploadStarted = false;
uint16_t chunkCount = 0;

// ACK whitelist (probe responses)
const uint8_t ackWhitelist[] = {
  0x13, 0x15, 0x18, 0x1F, 0x20, 0x26, 0x27, 0x31,
  0x36, 0x37, 0x42, 0x57, 0x77,
  0x97, 0x98, 0x99, 0x9B, 0xA2, 0xB0
};
const size_t ackWhitelistLen = sizeof(ackWhitelist) / sizeof(ackWhitelist[0]);

bool isWhitelisted(uint8_t cmd) {
  for (size_t i = 0; i < ackWhitelistLen; i++) {
    if (ackWhitelist[i] == cmd) return true;
  }
  return false;
}

// ============================================================================
//  Matrix mapping (logical x,y -> LED strip index)
// ============================================================================
int xyToLed(int x, int y) {
  // Source-frame rotation (clockwise). Panel is square so dimensions match.
#if ROTATION == 90
  int rx = MATRIX_HEIGHT - 1 - y; int ry = x;
#elif ROTATION == 180
  int rx = MATRIX_WIDTH - 1 - x; int ry = MATRIX_HEIGHT - 1 - y;
#elif ROTATION == 270
  int rx = y; int ry = MATRIX_WIDTH - 1 - x;
#else
  int rx = x; int ry = y;
#endif
  if (MIRROR_X)      rx = MATRIX_WIDTH  - 1 - rx;
  if (ORIGIN_BOTTOM) ry = MATRIX_HEIGHT - 1 - ry;
  if (SERPENTINE && (ry & 1)) {
    return ry * MATRIX_WIDTH + (MATRIX_WIDTH - 1 - rx);
  }
  return ry * MATRIX_WIDTH + rx;
}

void drawFrame(const uint8_t* px) {
  for (int y = 0; y < MATRIX_HEIGHT; y++) {
    for (int x = 0; x < MATRIX_WIDTH; x++) {
      int src = (y * MATRIX_WIDTH + x) * 3;
      leds[xyToLed(x, y)] = CRGB(px[src], px[src + 1], px[src + 2]);
    }
  }
  FastLED.show();
}

void clearMatrix() {
  FastLED.clear();
  FastLED.show();
}

// Startup pattern: green sweep across each row, then off. Lets you verify
// wiring/orientation before any animation arrives.
void startupSweep() {
  for (int y = 0; y < MATRIX_HEIGHT; y++) {
    FastLED.clear();
    for (int x = 0; x < MATRIX_WIDTH; x++) {
      leds[xyToLed(x, y)] = CRGB::Green;
    }
    FastLED.show();
    delay(35);
  }
  // One white pixel at (0,0) so you can confirm the origin corner.
  FastLED.clear();
  leds[xyToLed(0, 0)] = CRGB::White;
  FastLED.show();
  delay(400);
  clearMatrix();
}

// ============================================================================
//  SPP wire helpers
//  Frame: 01 lenLo lenHi cmd payload[...] csumLo csumHi 02
//  declared length covers cmd + payload + checksum (on-wire = decl + 4)
// ============================================================================

// Build an SPP packet: 01 lenLo lenHi env sub 0x55 body... csumLo csumHi 02
// Returns total packet length written to `out`. `out` must be >= bodyLen+10.
size_t buildAck(uint8_t* out, uint8_t envelope, uint8_t ackedCmd,
                const uint8_t* body, uint8_t bodyLen) {
  uint16_t declared = 5 + bodyLen;
  out[0] = 0x01;
  out[1] = declared & 0xFF;
  out[2] = (declared >> 8) & 0xFF;
  out[3] = envelope;
  out[4] = ackedCmd;
  out[5] = 0x55;
  for (uint8_t i = 0; i < bodyLen; i++) out[6 + i] = body[i];
  uint16_t sum = 0;
  uint16_t csumEnd = 6 + bodyLen;
  for (uint16_t i = 1; i < csumEnd; i++) sum += out[i];
  out[csumEnd]     = sum & 0xFF;
  out[csumEnd + 1] = (sum >> 8) & 0xFF;
  out[csumEnd + 2] = 0x02;
  return csumEnd + 3;
}

void sendBt(const uint8_t* data, size_t len) {
  SerialBT.write(data, len);
}

void sendEnvelopedAck(uint8_t ackedCmd) {
  uint8_t body[STATUS_LEN];
  for (uint8_t i = 0; i < STATUS_LEN; i++) body[i] = STATUS_BYTE;
  uint8_t pkt[16];
  size_t n = buildAck(pkt, ENVELOPE_BYTE, ackedCmd, body, STATUS_LEN);
  sendBt(pkt, n);
}

void sendReady8B() {
  uint8_t body[1] = {0x00};
  uint8_t pkt[16];
  size_t n = buildAck(pkt, 0x04, 0x8B, body, 1);
  sendBt(pkt, n);
}

void sendFileVersion() {
  uint8_t body[3] = {
    0x00,
    (uint8_t)(FILE_VERSION & 0xFF),
    (uint8_t)((FILE_VERSION >> 8) & 0xFF)
  };
  uint8_t pkt[16];
  size_t n = buildAck(pkt, 0x04, 0x97, body, 3);
  sendBt(pkt, n);
}

void sendBd13NewMode() {
  uint8_t body[4] = {0x13, 0x00, 0xC8, 0x00};
  uint8_t pkt[16];
  size_t n = buildAck(pkt, 0x04, 0xBD, body, 4);
  sendBt(pkt, n);
}

// ============================================================================
//  Decoder (port of PixooDecoder.vb ParseAnimation)
// ============================================================================
void decodeAnimationBuffer(const uint8_t* data, uint16_t dataLen) {
  // Reset frame list -- newest upload replaces what's on screen.
  frameCount = 0;
  currentFrame = 0;

  uint8_t  palette[MAX_PALETTE * 3];
  uint16_t paletteSize = 0;
  uint16_t offset = 0;

  while (offset + 7 <= dataLen && frameCount < MAX_FRAMES) {
    if (data[offset] != 0xAA) {
      offset++;
      continue;
    }
    uint16_t blen = data[offset + 1] | (data[offset + 2] << 8);
    if (blen < 7 || offset + blen > dataLen) break;

    uint16_t timeMs = data[offset + 3] | (data[offset + 4] << 8);
    uint8_t  flag   = data[offset + 5];
    uint8_t  pc     = data[offset + 6];

    if (flag == 0x00) paletteSize = 0;       // keyframe = reset palette
    // delta (flag == 0x01) = APPEND, no reset

    // Append new palette entries
    for (uint16_t i = 0; i < pc && paletteSize < MAX_PALETTE; i++) {
      uint16_t src = offset + 7 + i * 3;
      if (src + 2 >= dataLen) break;
      palette[paletteSize * 3 + 0] = data[src + 0];
      palette[paletteSize * 3 + 1] = data[src + 1];
      palette[paletteSize * 3 + 2] = data[src + 2];
      paletteSize++;
    }

    uint16_t pixelStart = offset + 7 + pc * 3;
    int32_t  pixelLen   = (int32_t)(offset + blen) - (int32_t)pixelStart;
    if (pixelLen <= 0) { offset += blen; continue; }

    int bpp = (pixelLen * 8) / 256;
    if (bpp < 1) bpp = 1;
    if (bpp > 8) bpp = 8;
    uint16_t mask = (1 << bpp) - 1;

    Frame* f = &frames[frameCount];
    f->durationMs = timeMs > 0 ? timeMs : 200;
    const Frame* prev = (frameCount > 0) ? &frames[frameCount - 1] : nullptr;

    for (int i = 0; i < NUM_LEDS; i++) {
      uint32_t bitOffset = (uint32_t)i * bpp;
      uint16_t byteIdx   = pixelStart + (bitOffset >> 3);
      uint8_t  bitInByte = bitOffset & 7;
      uint16_t idx = (data[byteIdx] >> bitInByte) & mask;
      if (bpp + bitInByte > 8 && byteIdx + 1 < dataLen) {
        uint8_t overflow = bpp + bitInByte - 8;
        uint16_t hiMask  = (1 << overflow) - 1;
        idx |= (data[byteIdx + 1] & hiMask) << (bpp - overflow);
      }
      uint16_t target = i * 3;
      if (idx < paletteSize) {
        f->pixels[target + 0] = palette[idx * 3 + 0];
        f->pixels[target + 1] = palette[idx * 3 + 1];
        f->pixels[target + 2] = palette[idx * 3 + 2];
      } else if (prev) {
        f->pixels[target + 0] = prev->pixels[target + 0];
        f->pixels[target + 1] = prev->pixels[target + 1];
        f->pixels[target + 2] = prev->pixels[target + 2];
      } else {
        f->pixels[target + 0] = 0;
        f->pixels[target + 1] = 0;
        f->pixels[target + 2] = 0;
      }
    }
    frameCount++;
    offset += blen;
  }

  Serial.printf("[decode] %u frames from %u bytes\n",
                (unsigned)frameCount, (unsigned)dataLen);

  if (frameCount > 0) {
    currentFrame = 0;
    frameStartedAt = millis();
    drawFrame(frames[0].pixels);
  }
}

void finalizeAnimChunks() {
  if (animLen == 0) return;
  decodeAnimationBuffer(animBuf, animLen);
  animLen = 0;
  animTotalLen = 0;
  lastChunkIdx = -1;
}

void finalizeSaveBuf() {
  if (saveLen == 0) return;
  decodeAnimationBuffer(saveBuf, saveLen);
  saveLen = 0;
}

// ============================================================================
//  Per-cmd packet handlers
// ============================================================================

// cmd=0x49 OldMode chunk: payload = [0x49, totalLo, totalHi, chunkIdx, data...]
void handleCmd49(const uint8_t* payload, uint16_t plen) {
  if (plen < 5) return;
  uint16_t totalLen = payload[1] | (payload[2] << 8);
  uint8_t  chunkIdx = payload[3];
  uint16_t dataLen  = plen - 4;

  // New animation: total changed, or chunkIdx wraps to 0
  if (totalLen != animTotalLen || chunkIdx == 0) {
    animLen = 0;
    animTotalLen = totalLen;
    lastChunkIdx = -1;
  }

  // In-order append. Real Pixoo apps send chunks sequentially.
  bool inOrder = (lastChunkIdx == -1 && chunkIdx == 0)
              || ((int)chunkIdx == lastChunkIdx + 1);
  if (inOrder && animLen + dataLen <= ANIM_BUF_SIZE) {
    memcpy(animBuf + animLen, payload + 4, dataLen);
    animLen += dataLen;
    lastChunkIdx = chunkIdx;
  } else if (!inOrder) {
    Serial.printf("[49] out-of-order chunk idx=%u last=%d (dropping)\n",
                  chunkIdx, lastChunkIdx);
  }

  if (animTotalLen > 0 && animLen >= animTotalLen) {
    finalizeAnimChunks();
  }
}

// cmd=0x8B NewMode chunk: payload = [0x8B, 0x01, totLE32(4), idxLE16(2), data...]
void handleCmd8B(const uint8_t* payload, uint16_t plen) {
  if (plen < 9) return;
  if (payload[1] != 0x01) return;
  uint16_t chunkIdx = payload[6] | (payload[7] << 8);
  uint16_t dataLen  = plen - 8;

  // We don't get NewMode unless we answer BD/0x13, which is currently OFF.
  // Treat as in-order append for safety.
  if (chunkIdx == 0) animLen = 0;
  if (animLen + dataLen <= ANIM_BUF_SIZE) {
    memcpy(animBuf + animLen, payload + 8, dataLen);
    animLen += dataLen;
  }
}

// cmd=0xB1: either short finalize/slot or long save-chunk with `01 LL LL data`
void handleCmdB1(const uint8_t* payload, uint16_t plen) {
  if (plen < 5) {
    if (animLen > 0) finalizeAnimChunks();
    if (saveLen > 0) finalizeSaveBuf();
    return;
  }
  if (payload[1] == 0x01) {
    uint16_t sliceLen = payload[2] | (payload[3] << 8);
    if (sliceLen > plen - 4) sliceLen = plen - 4;

    bool startsWithMagic = (sliceLen > 0 && payload[4] == 0xAA);
    if (startsWithMagic && saveLen > 0) {
      finalizeSaveBuf();
    }
    if (saveLen + sliceLen <= SAVE_BUF_SIZE) {
      memcpy(saveBuf + saveLen, payload + 4, sliceLen);
      saveLen += sliceLen;
    }
  } else {
    if (animLen > 0) finalizeAnimChunks();
    if (saveLen > 0) finalizeSaveBuf();
  }
}

// ============================================================================
//  Protocol handler (port of DebugProtocolHandler.HandlePacket)
// ============================================================================
void onUploadStart(const uint8_t* packet, uint16_t plen) {
  uploadStarted = true;
  chunkCount = 0;
  Serial.println("[bd31] upload start");
  // Echo the BD/0x31 start packet -- real Pixoo does this.
  sendBt(packet, plen);
  // Burst ACKs.
  sendEnvelopedAck(0xBD);
  sendEnvelopedAck(0x97);
  sendEnvelopedAck(0x9F);
  // Unsolicited ready tickle (0x04/0x8B[0]).
  sendReady8B();
}

void onChunk(uint8_t chunkCmd) {
  chunkCount++;
  sendEnvelopedAck(chunkCmd);
  if (PERIODIC_97_EVERY > 0 && (chunkCount % PERIODIC_97_EVERY) == 0) {
    sendEnvelopedAck(0x97);
  }
  if (PERIODIC_99_EVERY > 0 && (chunkCount % PERIODIC_99_EVERY) == 0) {
    sendEnvelopedAck(0x99);
  }
}

void onFinalize() {
  Serial.printf("[b1] finalize after %u chunks\n", (unsigned)chunkCount);
  sendEnvelopedAck(0xB1);
  sendEnvelopedAck(0x97);
  sendEnvelopedAck(0x99);
  for (int i = 0; i < DOUBLE_FINALIZE; i++) {
    delay(20);
    sendEnvelopedAck(0xB1);
  }
  uploadStarted = false;
  chunkCount = 0;
}

void handleSppPacket(const uint8_t* packet, uint16_t plen) {
  if (plen < 7) return;
  uint8_t cmd  = packet[3];
  uint8_t sub  = (plen >= 5) ? packet[4] : 0;
  uint16_t payloadLen = plen - 6;       // strip 01 ll ll ... cc cc 02
  const uint8_t* payload = packet + 3;  // payload starts at cmd byte

  // Decode-bound packets need to be dispatched to the decoder too.
  switch (cmd) {
    case 0xBD:
      if (!uploadStarted && sub == 0x31) {
        onUploadStart(packet, plen);
      } else {
        sendEnvelopedAck(0xBD);
      }
      break;
    case 0x9F:
      sendEnvelopedAck(0x9F);
      sendEnvelopedAck(0x97);
      break;
    case 0x49:
      onChunk(0x49);
      handleCmd49(payload, payloadLen);
      break;
    case 0x8B:
      onChunk(0x8B);
      handleCmd8B(payload, payloadLen);
      break;
    case 0xB1:
      onFinalize();
      handleCmdB1(payload, payloadLen);
      break;
    case 0x97:
      sendFileVersion();
      break;
    default:
      if (isWhitelisted(cmd)) sendEnvelopedAck(cmd);
      break;
  }
}

// ============================================================================
//  SPP assembler (port of SppAssembler.FeedByte)
// ============================================================================
void sppFeedByte(uint8_t b) {
  if (!sppCollecting) {
    if (b == 0x01) {
      sppBuf[0] = b;
      sppLen = 1;
      sppCollecting = true;
      sppExpected = -1;
    }
    return;
  }
  if (sppLen >= SPP_BUF_SIZE) {
    // overrun -- abandon and resync
    sppCollecting = false;
    sppLen = 0;
    sppExpected = -1;
    return;
  }
  sppBuf[sppLen++] = b;
  if (sppLen == 3) {
    int decl = sppBuf[1] | (sppBuf[2] << 8);
    sppExpected = decl + 4;
    if (sppExpected <= 0 || sppExpected > SPP_BUF_SIZE) {
      sppCollecting = false;
      sppLen = 0;
      sppExpected = -1;
      return;
    }
  }
  if (sppExpected > 0 && sppLen == sppExpected) {
    if (sppBuf[sppLen - 1] == 0x02) {
      handleSppPacket(sppBuf, sppLen);
    }
    sppCollecting = false;
    sppLen = 0;
    sppExpected = -1;
  }
}

// ============================================================================
//  Frame playback tick
// ============================================================================
void playbackTick() {
  if (frameCount == 0) return;
  uint32_t now = millis();
  uint16_t dur = frames[currentFrame].durationMs;
  if (now - frameStartedAt >= dur) {
    currentFrame = (currentFrame + 1) % frameCount;
    frameStartedAt = now;
    drawFrame(frames[currentFrame].pixels);
  }
}

// ============================================================================
//  Arduino entry points
// ============================================================================
void setup() {
  Serial.begin(115200);

  FastLED.addLeds<WS2812B, LED_PIN, GRB>(leds, NUM_LEDS);
  FastLED.setBrightness(BRIGHTNESS);
  FastLED.setMaxPowerInVoltsAndMilliamps(5, MAX_POWER_MA);
  FastLED.clear();
  FastLED.show();

  Serial.println();
  Serial.println("================================");
  Serial.println(" Divoom standalone matrix");
  Serial.println(" BT name: " BT_DEVICE_NAME);
  Serial.println("================================");
  Serial.printf("free heap: %u bytes\n", (unsigned)ESP.getFreeHeap());

  startupSweep();

  SerialBT.begin(BT_DEVICE_NAME);
  Serial.println("BT advertising. Pair on phone, then open Divoom app.");
}

void loop() {
  // Drain BT first -- BluetoothSerial has only ~256B internal RX buffer.
  // A chunk packet is ~210 bytes so even one missed drain pass can corrupt
  // the stream.
  while (SerialBT.available()) {
    sppFeedByte((uint8_t)SerialBT.read());
  }
  playbackTick();
}
