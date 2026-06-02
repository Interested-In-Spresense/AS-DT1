/*
 *  ASDT1Drv.h - AS-DT1 driver header on Spresense.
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

#pragma once

#include <Arduino.h>

class ASDT1Drv {
public:
  enum CaptureFormat {
    CAPTURE_ASCII,
    CAPTURE_BINZ,
  };

  ASDT1Drv();

  bool begin(uint32_t baud = 115200, uint32_t timeoutMs = 300);

  void setTimeout(uint32_t timeoutMs);
  bool setBaudrate(uint32_t baud, String &response);

  bool setFormat(const String &format, String &response);
  bool getVersion(String &response);
  bool getSensorInfo(String &response);

  bool setExternalTrigger(String &response);
  bool setInternalTrigger(float fsyncHz, String &response);

  void initCapture(bool clearInput = true);
  bool read(float *outDepth, size_t outBytes);

private:
  bool captureData();
  bool sendCommand(const String &command, String &response);
  bool sendCommandNoWait(const String &command);

  static const size_t kCommandBytes = 15;
  static const size_t kDepthPoints = 24 * 24;            // 576 points/frame
  static const size_t kBinzBytes = kDepthPoints * 5 / 2; // 1440 bytes/frame (5 bytes for 2 points)
  static const size_t kAsciiChars = 12000;

  bool _initialized;
  uint32_t _timeoutMs;

  CaptureFormat _captureFormat;
  bool _internalSyncMode;

  bool _captureActive;
  bool _syncSearching;
  uint32_t _dataGapThreshold;
  uint32_t _recieveTime;

  String _captureText;
  uint8_t _captureBin[kBinzBytes];
  size_t _captureBinLen;

  float _lastDepth[kDepthPoints];
  size_t _lastDepthCount;

  bool buildCommand(const String &command, char *buffer, size_t bufferSize);
  bool writeCommand(const char *buffer, size_t len);
  bool readUntilPrompt(String &response);

  void finishCaptureAscii();
  void finishCaptureBinz();
  bool hasEndMarker(const String &s) const;
  void decodeAsciiToDepth(const String &payload, float *outDepth, size_t &outCount);
  void decodeBinzToDepth(const uint8_t *data, size_t len, float *outDepth, size_t &outCount);
  void reorderDepthRowsToPicture(const float *src, size_t srcCount, float *dst, size_t &dstCount);
};
