import processing.serial.*;

// AS-DT1 CDC smoke test
// Send command + CR and read response until prompt "\r\n> " appears.

Serial asdt1;
String[] ports;
String connectedPortName = "";

int selectedPortIndex = 0;
int baud = 115200; // For CDC, this is usually ignored by device side but required by Serial API.

StringBuilder rxBuf = new StringBuilder();
ArrayList<String> logLines = new ArrayList<String>();

int logX = 18;
int logY = 280;
int logW;
int logH;
int logLineHeight = 18;
int logScrollLines = 0; // 0 means follow latest line.

boolean connected = false;
boolean waitPrompt = false;
long lastRxMs = 0;
int readTimeoutMs = 1500;

String lastCommandSent = "";
String sensorSummary = "No sensor data yet";
String sensorPreview = "";
String outputFormat = "ascii";
int b1 = -1;
int b2 = -1;
int b3 = -1;
int b4 = -1;

boolean captureActive = false;
boolean captureBinary = false;
boolean captureBinaryStarted = false;
boolean captureSeenBegin = false;
boolean captureSeenBeginLine = false;
long captureDeadlineMs = 0;
int captureTimeoutMs = 3500;
int captureIdleFinishMs = 150;
int captureBinaryExpectedBytes = 1440;
StringBuilder captureBuf = new StringBuilder();
IntList captureBin = new IntList();

FloatList lastDepthValues = new FloatList();
int lastGridCols = 24;
int lastGridRows = 0;

void setup() {
  size(980, 680);
  textFont(createFont("Consolas", 15));
  refreshPorts();
  appendLog("AS-DT1 CDC smoke test started");
  appendLog("Keys: [r]efresh ports, [c]onnect, [x]disconnect, [1] ver, [2] sensorinfo, [3] format(show), [4] trigger(t), [5] format ascii, [6] format binz");
}

void draw() {
  background(20);
  fill(220);

  text("AS-DT1 CDC Smoke Test", 18, 28);
  text("Port index: " + selectedPortIndex + " / Total: " + ports.length, 18, 56);
  text("Connected: " + connected + (connected ? (" (" + asdt1PortName() + ")") : ""), 18, 82);

  text("Available ports:", 18, 116);
  for (int i = 0; i < ports.length; i++) {
    String mark = (i == selectedPortIndex) ? "> " : "  ";
    text(mark + i + ": " + ports[i], 18, 144 + i * 24);
  }

  fill(180);
  text("Use Up/Down to change selected port", 520, 56);
  text("Command mode: CDC (command + CR)", 520, 82);
  text("Sensor key: [4] / ASCII set: [5] / BINZ set: [6]", 520, 108);
  text("Capture: " + (captureActive ? "running" : "idle"), 520, 134);
  text("Format: " + outputFormat, 520, 160);

  drawSensorPanel();
  drawDepthGrid();

  // Draw log window (left side only, keep right-bottom for large depth map)
  logW = 480;
  logH = height - logY - 18;
  fill(35);
  rect(logX, logY, logW, logH);
  drawLogWindow();

  if (connected) {
    pollSerial();
  }

  // Timeout guard while waiting prompt.
  if (waitPrompt && millis() - lastRxMs > readTimeoutMs) {
    waitPrompt = false;
    appendLog("[WARN] timeout before prompt");
    if (rxBuf.length() > 0) {
      appendLog("[RX-partial]\n" + normalizeRxForDisplay(rxBuf.toString()));
      rxBuf.setLength(0);
    }
  }

  if (captureActive && millis() > captureDeadlineMs) {
    finishCapture("timeout");
  }
  if (captureActive && captureBinary && captureBin.size() > 0 && (millis() - lastRxMs) > captureIdleFinishMs) {
    finishCapture("idle gap");
  }
}

void keyPressed() {
  if (keyCode == UP) {
    if (ports.length > 0) {
      selectedPortIndex = max(0, selectedPortIndex - 1);
    }
    return;
  }
  if (keyCode == DOWN) {
    if (ports.length > 0) {
      selectedPortIndex = min(ports.length - 1, selectedPortIndex + 1);
    }
    return;
  }

  if (key == 'r' || key == 'R') {
    refreshPorts();
    return;
  }
  if (key == 'c' || key == 'C') {
    connectSelected();
    return;
  }
  if (key == 'x' || key == 'X') {
    disconnectSerial();
    return;
  }

  if (!connected) {
    appendLog("[INFO] connect first");
    return;
  }

  if (key == '1') {
    sendCommand("ver");
  } else if (key == '2') {
    sendCommand("sensorinfo");
  } else if (key == '3') {
    sendCommand("format");
  } else if (key == '4') {
    triggerAndCapture();
  } else if (key == '5') {
    outputFormat = "ascii";
    sendCommand("format ascii");
  } else if (key == '6') {
    outputFormat = "binz";
    sendCommand("format binz");
  } else if (key == 'g' || key == 'G') {
    logScrollLines = 0;
    appendLog("[VIEW] jump to latest");
  }
}

void mouseWheel(processing.event.MouseEvent event) {
  // Scroll only when the cursor is in log area.
  if (mouseX < logX || mouseX > (logX + logW) || mouseY < logY || mouseY > (logY + logH)) {
    return;
  }

  int visibleLines = max(1, (logH - 24) / logLineHeight);
  int maxScroll = max(0, countWrappedLogLines(logW - 16) - visibleLines);
  int delta = (event.getCount() > 0) ? 3 : -3;
  logScrollLines = constrain(logScrollLines + delta, 0, maxScroll);
}

void refreshPorts() {
  ports = Serial.list();
  if (ports == null) {
    ports = new String[0];
  }
  selectedPortIndex = constrain(selectedPortIndex, 0, max(0, ports.length - 1));
  appendLog("[PORTS] found " + ports.length + " ports");
  for (int i = 0; i < ports.length; i++) {
    appendLog("  " + i + ": " + ports[i]);
  }
}

void connectSelected() {
  if (ports.length == 0) {
    appendLog("[ERR] no serial ports");
    return;
  }
  disconnectSerial();

  try {
    asdt1 = new Serial(this, ports[selectedPortIndex], baud);
    asdt1.clear();
    connected = true;
    connectedPortName = ports[selectedPortIndex];
    waitPrompt = false;
    rxBuf.setLength(0);
    appendLog("[OK] connected: " + connectedPortName);
  } catch (Exception e) {
    connected = false;
    connectedPortName = "";
    appendLog("[ERR] connect failed: " + e.getMessage());
  }
}

void disconnectSerial() {
  if (asdt1 != null) {
    try {
      asdt1.stop();
    } catch (Exception e) {
      // ignore
    }
    asdt1 = null;
  }
  connected = false;
  connectedPortName = "";
  waitPrompt = false;
}

void sendCommand(String cmd) {
  if (!connected || asdt1 == null) {
    appendLog("[ERR] not connected");
    return;
  }

  // CDC path: command + CR
  String frame = cmd + "\r";
  asdt1.write(frame);
  lastCommandSent = cmd;
  b1 = b2 = b3 = b4 = -1;
  rxBuf.setLength(0);
  waitPrompt = true;
  lastRxMs = millis();
  appendLog("[TX] " + cmd);
}

void sendCommandNoPromptWait(String cmd) {
  if (!connected || asdt1 == null) {
    appendLog("[ERR] not connected");
    return;
  }
  String frame = cmd + "\r";
  asdt1.write(frame);
  lastCommandSent = cmd;
  b1 = b2 = b3 = b4 = -1;
  appendLog("[TX] " + cmd + " (no prompt wait)");
}

void triggerAndCapture() {
  if (!connected || asdt1 == null) {
    appendLog("[ERR] not connected");
    return;
  }

  // Flush stale bytes first.
  while (asdt1.available() > 0) {
    asdt1.read();
  }

  captureActive = true;
  captureBinary = outputFormat.equals("binz");
  captureBinaryStarted = false;
  captureSeenBegin = false;
  captureSeenBeginLine = false;
  captureBuf.setLength(0);
  captureBin.clear();
  captureDeadlineMs = millis() + captureTimeoutMs;
  waitPrompt = false;
  rxBuf.setLength(0);

  sendCommandNoPromptWait("t");
  if (captureBinary) {
    appendLog("[INFO] waiting binz capture block: BEGIN MP + raw bytes");
  } else {
    appendLog("[INFO] waiting capture block: BEGIN MP ... END");
  }
}

void pollSerial() {
  while (asdt1 != null && asdt1.available() > 0) {
    int b = asdt1.read();
    lastRxMs = millis();

    if (captureActive) {
      if (captureBinary) {
        if (!captureBinaryStarted) {
          captureBuf.append(captureByteForText(b));
          if (!captureSeenBeginLine && captureBuf.indexOf("BEGIN MP") >= 0) {
            captureSeenBeginLine = true;
          }
          if (captureSeenBeginLine && (captureBuf.indexOf("BEGIN MP\r\n") >= 0 || captureBuf.indexOf("BEGIN MP\n") >= 0)) {
            captureBinaryStarted = true;
            captureBin.clear();
            appendLog("[INFO] BEGIN MP detected (binary)");
          }
        } else {
          captureBin.append(b & 0xFF);
          if (captureBin.size() >= captureBinaryExpectedBytes) {
            finishCapture("size reached");
          }
        }
      } else {
        captureBuf.append(captureByteForText(b));
        if (!captureSeenBegin && captureBuf.indexOf("BEGIN MP") >= 0) {
          captureSeenBegin = true;
          appendLog("[INFO] BEGIN MP detected");
        }
        if (captureSeenBegin && hasEndMarker(captureBuf)) {
          finishCapture("end marker");
        }
      }
      continue;
    }

    String p = printableByte(b);
    rxBuf.append(p);

    b1 = b2;
    b2 = b3;
    b3 = b4;
    b4 = b;

    if (endsWithPromptBytes()) {
      waitPrompt = false;
      String payload = rxBuf.toString();
      appendLog("[RX]\n" + normalizeRxForDisplay(payload));
      rxBuf.setLength(0);
      break;
    }
  }
}

String normalizeRxForDisplay(String s) {
  if (s == null || s.length() == 0) {
    return "";
  }

  // Handle both true CR/LF chars and escaped text "\\r"/"\\n" that may appear in responses.
  String out = s;
  out = out.replace("\\r\\n", "\n");
  out = out.replace("\\n", "\n");
  out = out.replace("\\r", "");
  out = out.replace("\r\n", "\n");
  out = out.replace("\r", "");
  return out;
}

boolean hasEndMarker(StringBuilder sb) {
  String s = sb.toString();
  return s.indexOf("\nEND") >= 0 || s.indexOf("END\r\n") >= 0 || s.endsWith("END");
}

void finishCapture(String reason) {
  if (!captureActive) {
    return;
  }

  if (captureBinary) {
    finishCaptureBinary(reason);
    return;
  }

  captureActive = false;
  appendLog("[INFO] capture finished: " + reason);

  String payload = captureBuf.toString();
  if (payload.length() == 0) {
    appendLog("[WARN] capture buffer empty");
    sensorSummary = "No capture payload";
    sensorPreview = "";
    return;
  }

  appendLog("[CAPTURE]\n" + payload);
  updateSensorSummaryFromCapture(payload);
}

void finishCaptureBinary(String reason) {
  captureActive = false;
  appendLog("[INFO] binz capture finished: " + reason + " bytes=" + captureBin.size());

  if (captureBin.size() == 0) {
    appendLog("[WARN] binz capture buffer empty");
    sensorSummary = "No binz capture payload";
    sensorPreview = "";
    return;
  }

  appendLog("[CAPTURE-BIN] " + buildHexPreview(captureBin, 64));
  updateSensorSummaryFromBinary();
}

void updateSensorSummaryFromBinary() {
  FloatList zvals = decodeBinzZ(captureBin);

  if (zvals.size() == 0) {
    String quality = (captureBin.size() >= captureBinaryExpectedBytes) ? "complete" : "partial";
    sensorSummary = "binz bytes=" + captureBin.size() + " (" + quality + ")";
    sensorPreview = "Binz decode failed or frame too short.";
    return;
  }

  lastDepthValues.clear();
  for (int i = 0; i < zvals.size(); i++) {
    lastDepthValues.append(zvals.get(i));
  }

  lastGridCols = 24;
  lastGridRows = zvals.size() / lastGridCols;

  float minV = Float.POSITIVE_INFINITY;
  float maxV = Float.NEGATIVE_INFINITY;
  float sumV = 0.0;
  for (int i = 0; i < zvals.size(); i++) {
    float v = zvals.get(i);
    if (v < minV) minV = v;
    if (v > maxV) maxV = v;
    sumV += v;
  }
  float avgV = sumV / zvals.size();

  String quality = (captureBin.size() >= captureBinaryExpectedBytes) ? "complete" : "partial";
  sensorSummary = "binz count=" + zvals.size() + " (" + quality + ") min=" + nf(minV, 1, 3) + " max=" + nf(maxV, 1, 3) + " avg=" + nf(avgV, 1, 3);
  sensorPreview = buildCoordPreview(zvals, lastGridCols, 6);
}

FloatList decodeBinzZ(IntList data) {
  FloatList raw = new FloatList();

  // BINZ frame packs two 20-bit Z values into 5 bytes.
  int blockBytes = 5;

  int usable = (data.size() / blockBytes) * blockBytes;
  if (usable < blockBytes) {
    return raw;
  }

  for (int off = 0; off < usable; off += blockBytes) {
    int z0 = (data.get(off + 0) << 12) | (data.get(off + 1) << 4) | (data.get(off + 2) >> 4);
    int z1 = ((data.get(off + 2) & 0x0F) << 16) | (data.get(off + 3) << 8) | data.get(off + 4);

    raw.append(z0 * 0.25);
    raw.append(z1 * 0.25);
  }

  return reorderDepthRowsToPicture(raw, 24);
}

FloatList reorderDepthRowsToPicture(FloatList src, int cols) {
  FloatList dst = new FloatList();
  if (src == null || src.size() == 0 || cols <= 0) {
    return dst;
  }

  int rows = src.size() / cols;
  if (rows * cols != src.size()) {
    return src;
  }

  // SDK MP output order -> picture order mapping for 24x24 (576 points).
  if (rows == 24) {
    int[] map576 = {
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
    for (int i = 0; i < map576.length; i++) {
      dst.append(src.get(map576[i]));
    }
    return dst;
  }

  // Unknown row layout: keep original ordering.
  return src;
}

void updateSensorSummaryFromCapture(String payload) {
  FloatList vals = extractNumericLines(payload);
  if (vals.size() == 0) {
    sensorSummary = "Capture has no numeric lines";
    sensorPreview = "";
    lastDepthValues.clear();
    lastGridRows = 0;
    return;
  }

  FloatList mapped = vals;
  if (vals.size() == 576) {
    mapped = reorderDepthRowsToPicture(vals, 24);
  }

  lastDepthValues.clear();
  for (int i = 0; i < mapped.size(); i++) {
    lastDepthValues.append(mapped.get(i));
  }
  lastGridCols = 24;
  lastGridRows = mapped.size() / lastGridCols;

  float minV = Float.POSITIVE_INFINITY;
  float maxV = Float.NEGATIVE_INFINITY;
  float sumV = 0.0;
  for (int i = 0; i < mapped.size(); i++) {
    float v = mapped.get(i);
    if (v < minV) minV = v;
    if (v > maxV) maxV = v;
    sumV += v;
  }
  float avgV = sumV / mapped.size();

  sensorSummary = "capture count=" + mapped.size() + "  min=" + nf(minV, 1, 3) + "  max=" + nf(maxV, 1, 3) + "  avg=" + nf(avgV, 1, 3);
  sensorPreview = buildCoordPreview(mapped, lastGridCols, 6);
}

FloatList extractNumericLines(String s) {
  FloatList vals = new FloatList();
  String[] lines = splitTokens(s, "\r\n");
  if (lines == null) {
    return vals;
  }

  for (int i = 0; i < lines.length; i++) {
    String line = trim(lines[i]);
    if (line.length() == 0) continue;
    if (line.equals("END")) continue;
    if (line.indexOf("BEGIN MP") >= 0) continue;
    if (line.indexOf("tm=") >= 0) continue;

    float v = parseFloatSafe(line);
    if (!Float.isNaN(v)) {
      vals.append(v);
    }
  }
  return vals;
}

String captureByteForText(int b) {
  if (b == 13) return "\r";
  if (b == 10) return "\n";
  if (b >= 32 && b <= 126) return str((char)b);
  return " ";
}

String buildHexPreview(IntList data, int maxBytes) {
  String out = "";
  int n = min(maxBytes, data.size());
  for (int i = 0; i < n; i++) {
    if (i > 0) out += " ";
    out += hex(data.get(i) & 0xFF, 2);
  }
  if (data.size() > maxBytes) {
    out += " ...";
  }
  return out;
}

boolean endsWithPromptBytes() {
  return (b1 == 13 && b2 == 10 && b3 == 62 && b4 == 32) || (b2 == 10 && b3 == 62 && b4 == 32) || (b3 == 62 && b4 == 32);
}

String printableByte(int b) {
  // Show normal line breaks in log instead of literal "\\r\\n" text.
  if (b == 13) return "";
  if (b == 10) return "\n";
  if (b >= 32 && b <= 126) return str((char)b);
  return "<" + hex(b, 2) + ">";
}

String asdt1PortName() {
  return connectedPortName;
}

void appendLog(String s) {
  boolean wasAtLatest = (logScrollLines == 0);
  String ts = nf(hour(), 2) + ":" + nf(minute(), 2) + ":" + nf(second(), 2);
  String[] parts = split(s, '\n');

  for (int i = 0; i < parts.length; i++) {
    String prefix = (i == 0) ? (ts + " ") : "         ";
    logLines.add(prefix + parts[i]);
  }

  // Keep log from growing forever by line count.
  int maxLines = 1000;
  while (logLines.size() > maxLines) {
    logLines.remove(0);
  }

  if (wasAtLatest) {
    logScrollLines = 0;
  }
}

void drawLogWindow() {
  ArrayList<String> wrapped = buildWrappedLogLines(logW - 16);
  int visibleLines = max(1, (logH - 24) / logLineHeight);
  int end = wrapped.size() - logScrollLines;
  int start = max(0, end - visibleLines);

  fill(220);
  float y = logY + 24;
  for (int i = start; i < end; i++) {
    text(wrapped.get(i), logX + 8, y);
    y += logLineHeight;
  }

  fill(170);
  text("Log lines: " + wrapped.size() + "  Scroll: " + logScrollLines + "  (Wheel: scroll, G: latest)", logX + 8, logY + logH - 8);
}

ArrayList<String> buildWrappedLogLines(float maxWidth) {
  ArrayList<String> out = new ArrayList<String>();
  for (int i = 0; i < logLines.size(); i++) {
    String line = logLines.get(i);
    ArrayList<String> parts = wrapLineByWidth(line, maxWidth);
    for (int j = 0; j < parts.size(); j++) {
      out.add(parts.get(j));
    }
  }
  return out;
}

int countWrappedLogLines(float maxWidth) {
  int n = 0;
  for (int i = 0; i < logLines.size(); i++) {
    n += wrapLineByWidth(logLines.get(i), maxWidth).size();
  }
  return n;
}

ArrayList<String> wrapLineByWidth(String s, float maxWidth) {
  ArrayList<String> out = new ArrayList<String>();
  if (s == null || s.length() == 0) {
    out.add("");
    return out;
  }

  String cur = "";
  for (int i = 0; i < s.length(); i++) {
    char ch = s.charAt(i);
    String next = cur + ch;
    if (cur.length() > 0 && textWidth(next) > maxWidth) {
      out.add(cur);
      cur = str(ch);
    } else {
      cur = next;
    }
  }
  out.add(cur);
  return out;
}

void drawSensorPanel() {
  int x = max(18, width - 440);
  int y = 150;
  int w = width - x - 18;
  int h = 128;

  fill(35);
  rect(x, y, w, h);

  fill(220);
  text("Sensor Summary", x + 10, y + 22);
  fill(180);
  text("Last command: " + (lastCommandSent.length() == 0 ? "none" : lastCommandSent), x + 10, y + 46, w - 20, 18);
  text(sensorSummary, x + 10, y + 66, w - 20, 20);
  text(sensorPreview, x + 10, y + 88, w - 20, h - 94);
}

void drawDepthGrid() {
  int x = max(18, width - 440);
  int y = 284;
  int panelW = width - x - 18;
  int panelH = height - y - 24;

  fill(35);
  rect(x, y, panelW, panelH);

  fill(220);
  text("Depth Map (x,y)", x + 10, y + 18);

  if (lastDepthValues.size() == 0 || lastGridRows <= 0) {
    fill(170);
    text("No frame yet. Press [4]", x + 10, y + 42);
    return;
  }

  int gx0 = x + 10;
  int gy0 = y + 26;
  int infoW = 120;
  int mapW = max(80, panelW - 20 - infoW);
  int cellW = max(2, mapW / lastGridCols);
  int cellH = max(2, (panelH - 52) / max(1, lastGridRows));
  int cell = min(cellW, cellH);
  int drawRows = min(lastGridRows, (panelH - 36) / cell);
  int mapPxW = lastGridCols * cell;
  int mapPxH = drawRows * cell;

  float minV = Float.POSITIVE_INFINITY;
  float maxV = Float.NEGATIVE_INFINITY;
  for (int i = 0; i < lastDepthValues.size(); i++) {
    float v = lastDepthValues.get(i);
    if (v < minV) minV = v;
    if (v > maxV) maxV = v;
  }
  float span = max(0.001, maxV - minV);

  for (int yy = 0; yy < drawRows; yy++) {
    for (int xx = 0; xx < lastGridCols; xx++) {
      int idx = yy * lastGridCols + xx;
      if (idx >= lastDepthValues.size()) {
        continue;
      }
      float v = lastDepthValues.get(idx);
      float t = (v - minV) / span;
      int c = lerpColor(color(20, 80, 220), color(255, 80, 40), constrain(t, 0, 1));
      fill(c);
      rect(gx0 + xx * cell, gy0 + yy * cell, cell, cell);
    }
  }

  noFill();
  stroke(180);
  rect(gx0, gy0, mapPxW, mapPxH);
  noStroke();

  fill(180);
  text("x:0", gx0, gy0 + mapPxH + 14);
  text("x:23", gx0 + mapPxW - 24, gy0 + mapPxH + 14);
  text("y:0", gx0 + mapPxW + 8, gy0 + 8);
  text("y:" + (drawRows - 1), gx0 + mapPxW + 8, gy0 + mapPxH);
  text("min=" + nf(minV, 1, 2) + " max=" + nf(maxV, 1, 2), x + 10, y + panelH - 8);

  if (mouseX >= gx0 && mouseX < gx0 + mapPxW && mouseY >= gy0 && mouseY < gy0 + mapPxH) {
    int hx = (mouseX - gx0) / cell;
    int hy = (mouseY - gy0) / cell;
    int idx = hy * lastGridCols + hx;
    if (idx >= 0 && idx < lastDepthValues.size()) {
      float hv = lastDepthValues.get(idx);
      fill(240);
      text("(x=" + hx + ", y=" + hy + ")\nidx=" + idx + "\nz=" + nf(hv, 1, 3), gx0 + mapPxW + 8, y + 16, panelW - (mapPxW + 18), 48);
    }
  }
}

float parseFloatSafe(String s) {
  try {
    return Float.parseFloat(s);
  }
  catch (Exception e) {
    return Float.NaN;
  }
}

String buildCoordPreview(FloatList vals, int cols, int maxItems) {
  String out = "first points: ";
  int n = min(maxItems, vals.size());
  for (int i = 0; i < n; i++) {
    if (i > 0) out += " | ";
    int x = i % cols;
    int y = i / cols;
    out += "(" + x + "," + y + ")=" + nf(vals.get(i), 1, 2);
  }
  if (vals.size() > maxItems) {
    out += " ...";
  }
  return out;
}

void exit() {
  disconnectSerial();
  super.exit();
}
