/*
 *  ExternalAsciiSample.ino - External trigger ASCII sample for ASDT1Drv.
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

static const uint32_t kExternalTriggerIntervalMs = 1000;
static const size_t kDepthPoints = 24 * 24;

uint32_t gLastTriggerMs = 0;

void printFrameAll(const float *depth, size_t count) {
  Serial.print("[frame] points=");
  Serial.println(count);

  for (size_t row = 0; row < 24; row++) {
    for (size_t col = 0; col < 24; col++) {
      size_t idx = row * 24 + col;
      Serial.print(depth[idx], 2);
      if (col < 23) {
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

  Serial.println("AS-DT1 external trigger ASCII sample start");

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

  if (!ASDT1.setFormat("ascii", resp)) {
    Serial.println("[format] ascii failed");
    Serial.println(resp);
  }

  if (!ASDT1.setExternalTrigger(resp)) {
    Serial.println("[mode] external trigger failed");
    Serial.println(resp);
  }

  Serial.println("[ready] external trigger + full frame print");
}

void loop() {
  uint32_t now = millis();
  if ((now - gLastTriggerMs) < kExternalTriggerIntervalMs) {
    return;
  }
  gLastTriggerMs = now;

  ASDT1.initCapture();

  static float depth[kDepthPoints];
  if (ASDT1.read(depth, sizeof(depth))) {
    printFrameAll(depth, kDepthPoints);
  } else {
    Serial.println("[frame] no data");
  }
}
