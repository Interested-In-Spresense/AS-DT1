/*
 *  ASDT1Drv.cpp - AS-DT1 driver on Spresense.
 *  Author Interested-In-Spresense
 *
 *  This library is free software; you can redistribute it and/or
 *  modify it under the terms of the GNU Lesser General Public
 *  License as published by the Free Software Foundation; either
 *  version 2.1 of the License, or (at your option) any later version.
 *
 *  This library is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 *  Lesser General Public License for more details.
 *
 *  You should have received a copy of the GNU Lesser General Public
 *  License along with this library; if not, write to the Free Software
 *  Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301  USA
 */

#include "ASDT1Drv.h"

namespace {
static const uint32_t kCommandRxIdleMs = 120;
static const uint16_t kMap576[576] = {
  0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23,
  288, 289, 290, 291, 292, 293, 294, 295, 296, 297, 298, 299, 300, 301, 302, 303, 304, 305, 306, 307, 308, 309, 310, 311,
  24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47,
  312, 313, 314, 315, 316, 317, 318, 319, 320, 321, 322, 323, 324, 325, 326, 327, 328, 329, 330, 331, 332, 333, 334, 335,
  96, 97, 98, 99, 100, 101, 102, 103, 104, 105, 106, 107, 108, 109, 110, 111, 112, 113, 114, 115, 116, 117, 118, 119,
  384, 385, 386, 387, 388, 389, 390, 391, 392, 393, 394, 395, 396, 397, 398, 399, 400, 401, 402, 403, 404, 405, 406, 407,
  120, 121, 122, 123, 124, 125, 126, 127, 128, 129, 130, 131, 132, 133, 134, 135, 136, 137, 138, 139, 140, 141, 142, 143,
  408, 409, 410, 411, 412, 413, 414, 415, 416, 417, 418, 419, 420, 421, 422, 423, 424, 425, 426, 427, 428, 429, 430, 431,
  192, 193, 194, 195, 196, 197, 198, 199, 200, 201, 202, 203, 204, 205, 206, 207, 208, 209, 210, 211, 212, 213, 214, 215,
  480, 481, 482, 483, 484, 485, 486, 487, 488, 489, 490, 491, 492, 493, 494, 495, 496, 497, 498, 499, 500, 501, 502, 503,
  216, 217, 218, 219, 220, 221, 222, 223, 224, 225, 226, 227, 228, 229, 230, 231, 232, 233, 234, 235, 236, 237, 238, 239,
  504, 505, 506, 507, 508, 509, 510, 511, 512, 513, 514, 515, 516, 517, 518, 519, 520, 521, 522, 523, 524, 525, 526, 527,
  48, 49, 50, 51, 52, 53, 54, 55, 56, 57, 58, 59, 60, 61, 62, 63, 64, 65, 66, 67, 68, 69, 70, 71,
  336, 337, 338, 339, 340, 341, 342, 343, 344, 345, 346, 347, 348, 349, 350, 351, 352, 353, 354, 355, 356, 357, 358, 359,
  72, 73, 74, 75, 76, 77, 78, 79, 80, 81, 82, 83, 84, 85, 86, 87, 88, 89, 90, 91, 92, 93, 94, 95,
  360, 361, 362, 363, 364, 365, 366, 367, 368, 369, 370, 371, 372, 373, 374, 375, 376, 377, 378, 379, 380, 381, 382, 383,
  144, 145, 146, 147, 148, 149, 150, 151, 152, 153, 154, 155, 156, 157, 158, 159, 160, 161, 162, 163, 164, 165, 166, 167,
  432, 433, 434, 435, 436, 437, 438, 439, 440, 441, 442, 443, 444, 445, 446, 447, 448, 449, 450, 451, 452, 453, 454, 455,
  168, 169, 170, 171, 172, 173, 174, 175, 176, 177, 178, 179, 180, 181, 182, 183, 184, 185, 186, 187, 188, 189, 190, 191,
  456, 457, 458, 459, 460, 461, 462, 463, 464, 465, 466, 467, 468, 469, 470, 471, 472, 473, 474, 475, 476, 477, 478, 479,
  240, 241, 242, 243, 244, 245, 246, 247, 248, 249, 250, 251, 252, 253, 254, 255, 256, 257, 258, 259, 260, 261, 262, 263,
  528, 529, 530, 531, 532, 533, 534, 535, 536, 537, 538, 539, 540, 541, 542, 543, 544, 545, 546, 547, 548, 549, 550, 551,
  264, 265, 266, 267, 268, 269, 270, 271, 272, 273, 274, 275, 276, 277, 278, 279, 280, 281, 282, 283, 284, 285, 286, 287,
  552, 553, 554, 555, 556, 557, 558, 559, 560, 561, 562, 563, 564, 565, 566, 567, 568, 569, 570, 571, 572, 573, 574, 575
};

}

ASDT1Drv::ASDT1Drv()
    : _initialized(false), _timeoutMs(300), _captureFormat(CAPTURE_ASCII), _internalSyncMode(false), _captureActive(false),
  _syncSearching(false), _dataGapThreshold(150), _recieveTime(0), _captureBinLen(0),
      _lastDepthCount(0) {}

bool ASDT1Drv::begin(uint32_t baud, uint32_t timeoutMs) {
  _initialized = true;
  _timeoutMs = timeoutMs;
  Serial2.begin(baud);

  const uint32_t startMs = millis();
  while (!Serial2 && (millis() - startMs) < _timeoutMs) {
    delay(1);
  }

  delay(30);

  while (Serial2.available() > 0) {
    Serial2.read();
  }

  return true;
}

void ASDT1Drv::setTimeout(uint32_t timeoutMs) {
  _timeoutMs = timeoutMs;
}

bool ASDT1Drv::setBaudrate(uint32_t baud, String &response) {
  if (!_initialized) {
    response = "ERR: not initialized";
    return false;
  }

  // Do not wait for prompt here; the device may switch baud immediately.
  if (!sendCommandNoWait(String("fluart ") + String(baud))) {
    response = "ERR: fluart send failed";
    return false;
  }

  Serial2.flush();
  delay(30);
  Serial2.end();
  Serial2.begin(baud);
  delay(30);

  while (Serial2.available() > 0) {
    Serial2.read();
  }

  response = String("OK: switched device+host baudrate to ") + String(baud);
  return true;
}

bool ASDT1Drv::setFormat(const String &format, String &response) {
  return sendCommand(String("format ") + format, response);
}

bool ASDT1Drv::getVersion(String &response) {
  return sendCommand("ver", response);
}

bool ASDT1Drv::getSensorInfo(String &response) {
  return sendCommand("sensorinfo", response);
}

bool ASDT1Drv::sendCommand(const String &command, String &response) {
  if (!_initialized) {
    response = "ERR: not initialized";
    return false;
  }

  while (Serial2.available() > 0) {
    Serial2.read();
  }

  // Try fixed command packet first: [command + spaces] + CR (15 bytes total).
  char buffer[kCommandBytes];
  if (buildCommand(command, buffer, sizeof(buffer))) {
    if (writeCommand(buffer, sizeof(buffer))) {
      return readUntilPrompt(response);
    } else {
      response = "ERR: write failed";
      return false;
    }
  }

  response = "ERR: command too long";
  return false;
}

bool ASDT1Drv::sendCommandNoWait(const String &command) {
  if (!_initialized) {
    return false;
  }

  char buffer[kCommandBytes];
  if (!buildCommand(command, buffer, sizeof(buffer))) {
    return false;
  }

  return writeCommand(buffer, sizeof(buffer));
}

bool ASDT1Drv::setExternalTrigger(String &response) {
  if (!_initialized) {
    response = "ERR: not initialized";
    return false;
  }

  _internalSyncMode = false;
  sendCommandNoWait("fsync 0");
  sendCommandNoWait("trgin rise");
  sendCommandNoWait("flfsync 0");
  sendCommandNoWait("fltrgin rise");
  response = "trigger mode set";
  return true;
}

bool ASDT1Drv::setInternalTrigger(float fsyncHz, String &response) {
  if (!_initialized) {
    response = "ERR: not initialized";
    return false;
  }

  _internalSyncMode = true;
  String fs = String(fsyncHz, 2);
  sendCommandNoWait("trgin disable");
  sendCommandNoWait(String("fsync ") + fs);
  sendCommandNoWait("fltrgin disable");
  sendCommandNoWait(String("flfsync ") + fs);
  response = "internal trigger mode set";
  return true;
}

void ASDT1Drv::initCapture(bool clearInput) {
  if (!_initialized) {
    return;
  }

  if (clearInput) {
    while (Serial2.available() > 0) {
      Serial2.read();
    }
  }

  _captureActive = true;
  _syncSearching = (_captureFormat == CAPTURE_BINZ);
  _captureText = "";
  _captureBinLen = 0;
  _recieveTime = millis();

  // Trigger decision is derived from mode set by setExternalTrigger/setInternalTrigger.
  if (!_internalSyncMode) {
    sendCommandNoWait("t");
  }
}

bool ASDT1Drv::captureData() {
  if (!_initialized) {
    return false;
  }

  while (Serial2.available() > 0) {
    int b = Serial2.read();
    _recieveTime = millis();

    if (!_captureActive) {
      continue;
    }

    if (_captureFormat == CAPTURE_BINZ) {
      if (_syncSearching) {
        char ch = (b >= 32 && b <= 126) ? static_cast<char>(b) : ((b == '\n') ? '\n' : ((b == '\r') ? '\r' : ' '));
        if (_captureText.length() < static_cast<int>(kAsciiChars)) {
          _captureText += ch;
        }

        if (_captureText.indexOf("BEGIN MP\r\n") >= 0 || _captureText.indexOf("BEGIN MP\n") >= 0) {
          _syncSearching = false;
          _captureBinLen = 0;
        }
      } else {
        if (_captureBinLen < kBinzBytes) {
          _captureBin[_captureBinLen++] = static_cast<uint8_t>(b & 0xFF);
        }
        if (_captureBinLen >= kBinzBytes) {
          finishCaptureBinz();
          break;
        }
      }
    } else {
      char ch = (b == '\r') ? '\r' : ((b == '\n') ? '\n' : ((b >= 32 && b <= 126) ? static_cast<char>(b) : ' '));
      if (_captureText.length() < static_cast<int>(kAsciiChars)) {
        _captureText += ch;
      }

      if (_captureText.indexOf("BEGIN MP") >= 0 && hasEndMarker(_captureText)) {
        finishCaptureAscii();
        break;
      }
    }
  }

  if (_captureActive && _captureFormat == CAPTURE_BINZ && _captureBinLen > 0 && (millis() - _recieveTime) > _dataGapThreshold) {
    // Partial BINZ payload after an idle gap is treated as corrupted.
    // Drop it and return to sync-marker search instead of decoding partial data.
    _syncSearching = true;
    _captureBinLen = 0;
    _captureText = "";
    _recieveTime = millis();
  }

  if (_internalSyncMode && !_captureActive) {
    initCapture(false);
  }

  return _lastDepthCount > 0;
}

bool ASDT1Drv::read(float *outDepth, size_t outBytes) {
  if (outDepth == nullptr) {
    return false;
  }

  captureData();

  if (_lastDepthCount == 0) {
    return false;
  }

  size_t requiredBytes = _lastDepthCount * sizeof(float);
  if (outBytes < requiredBytes) {
    return false;
  }

  for (size_t i = 0; i < _lastDepthCount; i++) {
    outDepth[i] = _lastDepth[i];
  }

  // Treat read() as consume-once.
  _lastDepthCount = 0;
  return true;
}

bool ASDT1Drv::buildCommand(const String &command, char *buffer, size_t bufferSize) {
  if (buffer == nullptr || bufferSize != kCommandBytes) {
    return false;
  }

  // AS-DT1 EXTUART command format:
  // [command + spaces] + CR, fixed length 15 bytes.
  const size_t maxBody = kCommandBytes - 1;
  if (command.length() > maxBody) {
    return false;
  }

  for (size_t i = 0; i < maxBody; i++) {
    buffer[i] = ' ';
  }

  for (size_t i = 0; i < command.length(); i++) {
    buffer[i] = command[i];
  }

  buffer[kCommandBytes - 1] = '\r';
  return true;
}

bool ASDT1Drv::writeCommand(const char *buffer, size_t len) {
  if (!_initialized || buffer == nullptr || len == 0) {
    return false;
  }

  size_t written = Serial2.write(reinterpret_cast<const uint8_t *>(buffer), len);
  Serial2.flush();
  return written == len;
}

bool ASDT1Drv::readUntilPrompt(String &response) {
  response = "";
  const uint32_t start = millis();
  uint32_t lastRx = start;

  while ((millis() - start) < _timeoutMs) {
    while (Serial2.available() > 0) {
      char ch = static_cast<char>(Serial2.read());
      response += ch;
      lastRx = millis();

      if (ch == '>') {
        return true;
      }
    }

    // Some boards deliver command responses in split UART bursts.
    // Keep waiting a bit longer before deciding the response ended.
    if (response.length() > 0 && (millis() - lastRx) > kCommandRxIdleMs) {
      break;
    }

    delay(1);
  }

  if (response.length() == 0) {
    response = "ERR: timeout (no response)";
    return false;
  }

  response = "ERR: prompt not found";
  return false;
}

void ASDT1Drv::finishCaptureAscii() {
  _captureActive = false;
  _lastDepthCount = 0;

  if (_captureText.length() == 0) {
    return;
  }

  decodeAsciiToDepth(_captureText, _lastDepth, _lastDepthCount);
}

void ASDT1Drv::finishCaptureBinz() {
  _captureActive = false;
  _lastDepthCount = 0;

  if (_captureBinLen == 0) {
    return;
  }

  decodeBinzToDepth(_captureBin, _captureBinLen, _lastDepth, _lastDepthCount);
}

bool ASDT1Drv::hasEndMarker(const String &s) const {
  return s.indexOf("\nEND") >= 0 || s.indexOf("END\r\n") >= 0 || s.endsWith("END");
}

void ASDT1Drv::decodeAsciiToDepth(const String &payload, float *outDepth, size_t &outCount) {
  outCount = 0;
  float raw[kDepthPoints];
  size_t rawCount = 0;

  int start = 0;
  while (start < payload.length()) {
    int end = payload.indexOf('\n', start);
    if (end < 0) {
      end = payload.length();
    }

    String line = payload.substring(start, end);
    line.trim();

    if (line.length() > 0 && line != "END" && line.indexOf("BEGIN MP") < 0 && line.indexOf("tm=") < 0) {
      float v = line.toFloat();
      if (v > 0.0f || line == "0" || line == "0.0" || line == "0.00" || line == "00000.00") {
        if (rawCount < kDepthPoints) {
          raw[rawCount++] = v;
        }
      }
    }

    start = end + 1;
  }

  reorderDepthRowsToPicture(raw, rawCount, outDepth, outCount);
}

void ASDT1Drv::decodeBinzToDepth(const uint8_t *data, size_t len, float *outDepth, size_t &outCount) {
  outCount = 0;
  float raw[kDepthPoints];
  size_t rawCount = 0;

  size_t usable = (len / 5) * 5;
  for (size_t off = 0; off + 4 < usable; off += 5) {
    uint32_t z0 = (static_cast<uint32_t>(data[off + 0]) << 12) | (static_cast<uint32_t>(data[off + 1]) << 4) |
                  (static_cast<uint32_t>(data[off + 2]) >> 4);
    uint32_t z1 = ((static_cast<uint32_t>(data[off + 2]) & 0x0F) << 16) | (static_cast<uint32_t>(data[off + 3]) << 8) |
                  static_cast<uint32_t>(data[off + 4]);

    if (rawCount < kDepthPoints) raw[rawCount++] = static_cast<float>(z0) * 0.25f;
    if (rawCount < kDepthPoints) raw[rawCount++] = static_cast<float>(z1) * 0.25f;
  }

  reorderDepthRowsToPicture(raw, rawCount, outDepth, outCount);
}

void ASDT1Drv::reorderDepthRowsToPicture(const float *src, size_t srcCount, float *dst, size_t &dstCount) {
  dstCount = 0;
  if (src == nullptr || dst == nullptr || srcCount == 0) {
    return;
  }

  if (srcCount == kDepthPoints) {
    for (size_t i = 0; i < kDepthPoints; i++) {
      dst[i] = src[kMap576[i]];
    }
    dstCount = kDepthPoints;
    return;
  }

  dstCount = srcCount;
  for (size_t i = 0; i < srcCount; i++) {
    dst[i] = src[i];
  }
}
