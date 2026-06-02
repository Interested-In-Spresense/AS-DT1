/*
 *  InternalBinzSample.ino - Internal trigger BINZ sample for ASDT1Drv.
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

ASDT1Drv ASDT1;

static const uint32_t kHostBaud = 115200;
static const uint32_t kSensorBaud = 115200;
static const uint32_t kCommandTimeoutMs = 2500;

static const float kInternalTriggerHz = 10.0f;
static const size_t kDepthPoints = 24 * 24;

// 4 means 1/4 x 1/4 (24x24 -> 6x6), 6 means 1/6 x 1/6 (24x24 -> 4x4)
static const size_t kDownsampleDiv = 4;
static const uint32_t kPrintEveryNFrames = 2;

uint32_t gFrameCount = 0;
uint32_t gReadOkCount = 0;
uint32_t gPrintCount = 0;

void printDownsampledGrid(const float *depth, size_t div) {
  if (div == 0 || (24 % div) != 0) {
    Serial.println("[grid] invalid div");
    return;
  }

  size_t outSide = 24 / div;
  Serial.print("[grid] ");
  Serial.print(outSide);
  Serial.print("x");
  Serial.print(outSide);
  Serial.print(" div=");
  Serial.println(div);

  for (size_t outR = 0; outR < outSide; outR++) {
    for (size_t outC = 0; outC < outSide; outC++) {
      float sum = 0.0f;
      size_t n = 0;

      for (size_t r = outR * div; r < (outR + 1) * div; r++) {
        for (size_t c = outC * div; c < (outC + 1) * div; c++) {
          size_t idx = r * 24 + c;
          sum += depth[idx];
          n++;
        }
      }

      float avg = (n > 0) ? (sum / static_cast<float>(n)) : 0.0f;
      Serial.print(avg, 1);
      if (outC + 1 < outSide) {
        Serial.print(",");
      }
    }
    Serial.println();
  }
}

void setup() {
  Serial.begin(kHostBaud);
  while (!Serial) {
    delay(10);
  }

  Serial.println("AS-DT1 internal trigger BINZ sample start");

  ASDT1.begin(kSensorBaud, kCommandTimeoutMs);

  String resp;

  if (ASDT1.getVersion(resp)) {
    Serial.println("[ver]");
    Serial.println(resp);
  }

  if (ASDT1.getSensorInfo(resp)) {
    Serial.println("[sensorinfo]");
    Serial.println(resp);
  }

  if (!ASDT1.setFormat("binz", resp)) {
    Serial.println("[format] binz failed");
    Serial.println(resp);
  }

  if (!ASDT1.setInternalTrigger(kInternalTriggerHz, resp)) {
    Serial.println("[mode] internal trigger failed");
    Serial.println(resp);
  }

  // internal sync mode: first start, then read() keeps capturing via internal restart path.
  ASDT1.initCapture();

  Serial.print("[ready] internal trigger hz=");
  Serial.print(kInternalTriggerHz, 2);
  Serial.print(" printEvery=");
  Serial.print(kPrintEveryNFrames);
  Serial.print(" downsampleDiv=");
  Serial.println(kDownsampleDiv);
}

void loop() {
  static float depth[kDepthPoints];

  gFrameCount++;
  if (!ASDT1.read(depth, sizeof(depth))) {
    return;
  }

  gReadOkCount++;

  if ((gReadOkCount % kPrintEveryNFrames) != 0) {
    return;
  }

  gPrintCount++;
  Serial.print("[stat] frames=");
  Serial.print(gFrameCount);
  Serial.print(" ok=");
  Serial.print(gReadOkCount);
  Serial.print(" printed=");
  Serial.println(gPrintCount);

  printDownsampledGrid(depth, kDownsampleDiv);
}
