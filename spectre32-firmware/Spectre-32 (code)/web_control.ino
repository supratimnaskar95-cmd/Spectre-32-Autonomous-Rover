#include <WiFi.h>
#include <WebServer.h>

const char* AP_SSID = "Spectre-32-Control";
const char* AP_PASS = "12345678";

WebServer server(80);

bool autoMode = true;
bool aiBrainMode = false;
bool aiOnlyMode = false;
String manualCmd = "STOP";

extern const int LOW_SPEED;
extern const int MEDIUM_SPEED;
extern const int MAX_SPEED;
extern const int TURN_SPEED;
int selectedSpeed = MEDIUM_SPEED;

void stopCar();
void forwardCar(int speedValue);
void backwardCar(int speedValue);
void turnLeft(int speedValue);
void turnRight(int speedValue);

extern double TARGET_LAT, TARGET_LON;
extern double homeLat, homeLon;
extern bool homeSaved;
extern bool hasActiveTarget;
extern bool goalReached;
extern float worldHeading;
extern String navStatusText;

void setNewTarget(double lat, double lon);
bool setTargetToHome();
bool setHomeHere();
double getCurrentLat();
double getCurrentLon();
bool isGpsValid();
unsigned long getGpsSats();
double getDistToTarget();

bool isAutoMode()   { return autoMode; }
bool isAIOnlyMode() { return aiOnlyMode; }
int getSelectedSpeed() { return selectedSpeed; }

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Spectre-32 Control</title>
<style>
  body { font-family: Arial, sans-serif; background: #111827; color: #f3f4f6; text-align: center; margin: 0; padding: 12px; }
  .card { background: #1f2937; border-radius: 12px; padding: 12px; margin: 8px auto; max-width: 420px; }
  h2 { margin: 4px 0 8px; color: #38bdf8; }
  .status { text-align: left; font-size: 13px; line-height: 1.6; }
  .btn { border: none; border-radius: 10px; padding: 12px 14px; font-size: 15px; font-weight: bold; cursor: pointer; margin: 4px; color: #fff; }
  .dpad { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; max-width: 250px; margin: 8px auto; }
  .b-blue { background: #2563eb; }
  .b-red { background: #dc2626; }
  .b-green { background: #16a34a; }
  .b-amber { background: #d97706; }
  .b-purple { background: #7c3aed; }
  .b-gray { background: #374151; }
  input { width: 42%; padding: 9px; border-radius: 8px; border: 1px solid #4b5563; background: #111827; color: #fff; margin: 4px; font-size: 14px; }
  .badge { display: inline-block; padding: 2px 9px; border-radius: 20px; font-size: 12px; font-weight: bold; background: #374151; }
</style>
</head>
<body>
  <h2>Spectre-32 Control Panel</h2>
  <div class="card status">
    <div>Mode: <span id="mode" class="badge">--</span> | Speed: <b id="spd">160</b> | Sats: <b id="sats">0</b></div>
    <div>Status: <b id="st">--</b></div>
    <div>Now: <span id="curr">--</span></div>
    <div>Home (A): <span id="home">--</span></div>
    <div>Target (B): <span id="tgt">--</span></div>
    <div>Dist: <b id="dist">--</b> m | Heading: <b id="hd">--</b>&deg;</div>
  </div>

  <div class="card">
    <div style="font-weight:bold;margin-bottom:6px;">Speed Mode</div>
    <button class="btn b-gray" onclick="setSpd(110)">LOW (110)</button>
    <button class="btn b-blue" onclick="setSpd(160)">MED (160)</button>
    <button class="btn b-amber" onclick="setSpd(200)">MAX (200)</button>
  </div>

  <div class="card">
    <div style="font-weight:bold;margin-bottom:6px;">Auto Modes</div>
    <button class="btn b-green" style="width:92%;" onclick="fetch('/autoObstacle')">1. Auto (Hardware Obstacle Only)</button>
    <button class="btn b-purple" style="width:92%;" onclick="fetch('/aiOnly')">2. AI Only (PPO Brain)</button>
  </div>

  <div class="card">
    <div style="font-weight:bold;margin-bottom:6px;">Manual Control</div>
    <div class="dpad">
      <div></div><button class="btn b-blue" onclick="cmd('FWD')">FWD</button><div></div>
      <button class="btn b-blue" onclick="cmd('LEFT')">LEFT</button>
      <button class="btn b-red" onclick="cmd('STOP')">STOP</button>
      <button class="btn b-blue" onclick="cmd('RIGHT')">RIGHT</button>
      <div></div><button class="btn b-blue" onclick="cmd('BACK')">BACK</button><div></div>
    </div>
  </div>

  <div class="card">
    <div style="font-weight:bold;margin-bottom:6px;">GPS &amp; Home Control</div>
    <button class="btn b-blue" style="width:92%;" onclick="fetch('/setHome')">Set Current Spot as Home (A)</button>
    <input id="lat" type="text" placeholder="Target Latitude">
    <input id="lon" type="text" placeholder="Target Longitude"><br>
    <button class="btn b-green" style="width:92%;" onclick="goTarget()">Go to Target (Auto GPS)</button>
    <button class="btn b-amber" style="width:92%;" onclick="fetch('/goHome')">Return to Home (Point A)</button>
  </div>

<script>
function cmd(d) { fetch('/cmd?dir=' + d); }
function setSpd(s) { fetch('/speed?v=' + s); }
function goTarget() {
  var la = document.getElementById('lat').value.trim();
  var lo = document.getElementById('lon').value.trim();
  if(!la || !lo) { alert('Latitude এবং Longitude লিখুন!'); return; }
  fetch('/setTarget?lat=' + la + '&lon=' + lo);
}
setInterval(function() {
  fetch('/status').then(r => r.json()).then(d => {
    document.getElementById('mode').innerText = d.mode;
    document.getElementById('spd').innerText = d.spd;
    document.getElementById('sats').innerText = d.sats;
    document.getElementById('st').innerText = d.status;
    document.getElementById('curr').innerText = d.curr;
    document.getElementById('home').innerText = d.home;
    document.getElementById('tgt').innerText = d.tgt;
    document.getElementById('dist').innerText = d.dist;
    document.getElementById('hd').innerText = d.heading;
  }).catch(()=>{});
}, 1000);
</script>
</body>
</html>
)rawliteral";

void initWebControl() {
  WiFi.softAP(AP_SSID, AP_PASS);
  server.on("/", []() { server.send_P(200, "text/html", INDEX_HTML); });

  server.on("/cmd", []() {
    if (server.hasArg("dir")) {
      manualCmd = server.arg("dir");
      autoMode = false;
      aiOnlyMode = false;
      navStatusText = "Manual: " + manualCmd;
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/speed", []() {
    if (server.hasArg("v")) {
      int v = server.arg("v").toInt();
      if (v <= LOW_SPEED) selectedSpeed = LOW_SPEED;
      else if (v <= MEDIUM_SPEED) selectedSpeed = MEDIUM_SPEED;
      else selectedSpeed = MAX_SPEED;
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/autoObstacle", []() {
    hasActiveTarget = false;
    goalReached = false;
    aiOnlyMode = false;
    aiBrainMode = false;
    autoMode = true;
    navStatusText = "Auto: Hardware Obstacle";
    server.send(200, "text/plain", "OK");
  });

  server.on("/aiOnly", []() {
    goalReached = false;
    aiOnlyMode = true;
    aiBrainMode = true;
    autoMode = true;
    navStatusText = "AI Only Mode";
    server.send(200, "text/plain", "OK");
  });

  server.on("/setHome", []() {
    setHomeHere();
    server.send(200, "text/plain", "OK");
  });

  server.on("/setTarget", []() {
    if (server.hasArg("lat") && server.hasArg("lon")) {
      double la = server.arg("lat").toDouble();
      double lo = server.arg("lon").toDouble();
      if (la != 0.0 && lo != 0.0) {
        setNewTarget(la, lo);
        aiOnlyMode = false;
        autoMode = true;
      }
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/goHome", []() {
    if (setTargetToHome()) {
      aiOnlyMode = false;
      autoMode = true;
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/status", []() {
    String mStr = !autoMode ? "MANUAL" : (aiOnlyMode ? "AI ONLY" : "AUTO");
    String currStr = isGpsValid() ? (String(getCurrentLat(), 6) + ", " + String(getCurrentLon(), 6)) : "Searching...";
    String homeStr = homeSaved ? (String(homeLat, 6) + ", " + String(homeLon, 6)) : "Not Saved";
    String tgtStr  = hasActiveTarget ? (String(TARGET_LAT, 6) + ", " + String(TARGET_LON, 6)) : "None";
    String distStr = (isGpsValid() && hasActiveTarget) ? String(getDistToTarget(), 1) : "--";

    String json = "{";
    json += "\"mode\":\"" + mStr + "\",";
    json += "\"spd\":" + String(selectedSpeed) + ",";
    json += "\"sats\":" + String(getGpsSats()) + ",";
    json += "\"status\":\"" + navStatusText + "\",";
    json += "\"curr\":\"" + currStr + "\",";
    json += "\"home\":\"" + homeStr + "\",";
    json += "\"tgt\":\"" + tgtStr + "\",";
    json += "\"dist\":\"" + distStr + "\",";
    json += "\"heading\":\"" + String(worldHeading, 0) + "\"";
    json += "}";
    server.send(200, "application/json", json);
  });

  server.begin();
}

void handleWebControl() {
  server.handleClient();
  if (!autoMode) {
    if (manualCmd == "FWD")        forwardCar(selectedSpeed);
    else if (manualCmd == "BACK")  backwardCar(selectedSpeed);
    else if (manualCmd == "LEFT")  turnLeft(TURN_SPEED);
    else if (manualCmd == "RIGHT") turnRight(TURN_SPEED);
    else                           stopCar();
  }
}
