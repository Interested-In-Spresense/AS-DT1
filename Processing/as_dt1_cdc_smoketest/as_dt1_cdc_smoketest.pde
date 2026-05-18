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
int b1 = -1;
int b2 = -1;
int b3 = -1;
int b4 = -1;

boolean captureActive = false;
boolean captureSeenBegin = false;
long captureDeadlineMs = 0;
int captureTimeoutMs = 3500;
StringBuilder captureBuf = new StringBuilder();

FloatList lastDepthValues = new FloatList();
int lastGridCols = 24;
int lastGridRows = 0;

void setup() {
  size(980, 680);
  textFont(createFont("Consolas", 15));
  refreshPorts();
  appendLog("AS-DT1 CDC smoke test started");
  appendLog("Keys: [r]efresh ports, [c]onnect, [x]disconnect, [1] ver, [2] sensorinfo, [3] format(show), [4] trigger(t), [5] format ascii");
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
  text("Sensor key: [4] / ASCII set: [5]", 520, 108);
  text("Capture: " + (captureActive ? "running" : "idle"), 520, 134);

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
    sendCommand("format ascii");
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
  captureSeenBegin = false;
  captureBuf.setLength(0);
  captureDeadlineMs = millis() + captureTimeoutMs;
  waitPrompt = false;
  rxBuf.setLength(0);

  sendCommandNoPromptWait("t");
  appendLog("[INFO] waiting capture block: BEGIN MP ... END");
}

void pollSerial() {
  while (asdt1 != null && asdt1.available() > 0) {
    int b = asdt1.read();
    String p = printableByte(b);
    rxBuf.append(p);
    lastRxMs = millis();

    if (captureActive) {
      captureBuf.append(captureByteForText(b));
      if (!captureSeenBegin && captureBuf.indexOf("BEGIN MP") >= 0) {
        captureSeenBegin = true;
        appendLog("[INFO] BEGIN MP detected");
      }
      if (captureSeenBegin && hasEndMarker(captureBuf)) {
        finishCapture("end marker");
      }
      continue;
    }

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

void updateSensorSummaryFromCapture(String payload) {
  FloatList vals = extractNumericLines(payload);
  if (vals.size() == 0) {
    sensorSummary = "Capture has no numeric lines";
    sensorPreview = "";
    lastDepthValues.clear();
    lastGridRows = 0;
    return;
  }

  lastDepthValues.clear();
  for (int i = 0; i < vals.size(); i++) {
    lastDepthValues.append(vals.get(i));
  }
  lastGridCols = 24;
  lastGridRows = vals.size() / lastGridCols;

  float minV = Float.POSITIVE_INFINITY;
  float maxV = Float.NEGATIVE_INFINITY;
  float sumV = 0.0;
  for (int i = 0; i < vals.size(); i++) {
    float v = vals.get(i);
    if (v < minV) minV = v;
    if (v > maxV) maxV = v;
    sumV += v;
  }
  float avgV = sumV / vals.size();

  sensorSummary = "capture count=" + vals.size() + "  min=" + nf(minV, 1, 3) + "  max=" + nf(maxV, 1, 3) + "  avg=" + nf(avgV, 1, 3);
  sensorPreview = buildCoordPreview(vals, lastGridCols, 6);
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
