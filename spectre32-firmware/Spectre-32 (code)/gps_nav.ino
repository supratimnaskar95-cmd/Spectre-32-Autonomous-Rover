#include <TinyGPSPlus.h>

TinyGPSPlus gps;

// ===== ড্যাশবোর্ড থেকে সেট হওয়া টার্গেট ও হোম ভেরিয়েবল =====
double TARGET_LAT = 0.0;
double TARGET_LON = 0.0;
bool hasActiveTarget = false;

double homeLat = 0.0, homeLon = 0.0;
bool homeSaved = false;

const float GOAL_TOLERANCE_M = 3.0f; // ২ মিটারের কাছাকাছি গেলেই থেমে যাবে

// ===== GPS + MPU6050 হেডিং ফিউশন ভেরিয়েবল =====
bool headingLocked = false;
bool goalReached = false;
float worldHeading = 0.0f;
String navStatusText = "Manual Mode";

double refLat = 0.0, refLon = 0.0;
bool refPointSaved = false;
unsigned long lastGpsSteerTime = 0;

// ===== GPS STUCK DETECTION =====
double gpsStuckLat = 0.0, gpsStuckLon = 0.0;
bool gpsStuckInit = false;
unsigned long gpsStuckTimer = 0;
const unsigned long GPS_STUCK_WINDOW_MS = 10000UL;
const double GPS_MIN_MOVE_M = 1.5;

void stopCar();
void backwardCar(int speedValue);
bool pivotTurnRightSmart(float targetAngle, unsigned long backupTime);
bool pivotTurnLeftSmart(float targetAngle, unsigned long backupTime);
void avoidObstacle();
extern bool aiBrainMode;
int predictAIAction(float center_cm, float right_cm, float left_cm, float goal_dist_m, float goal_angle_deg);
float lookAt(int angle);
extern const int CENTER_ANGLE;
extern const int RIGHT_ANGLE;
extern const int LEFT_ANGLE;


float normalizeAngle360(float a) {
  while (a < 0.0f) a += 360.0f;
  while (a >= 360.0f) a -= 360.0f;
  return a;
}

float shortestAngleDiff(float target, float current) {
  float diff = target - current;
  while (diff > 180.0f) diff -= 360.0f;
  while (diff < -180.0f) diff += 360.0f;
  return diff;
}

void addWorldHeading(float deltaDeg) {
  if (!headingLocked) return;
  worldHeading = normalizeAngle360(worldHeading + deltaDeg);
}

void feedGPS() {
  while (Serial2.available() > 0) {
    gps.encode(Serial2.read());
  }
  if (!homeSaved && gps.location.isValid()) {
    homeLat = gps.location.lat();
    homeLon = gps.location.lng();
    homeSaved = true;
    Serial.printf("HOME SAVED: %.6f, %.6f\n", homeLat, homeLon);
  }
}

bool isGpsValid() { return gps.location.isValid(); }
double getCurrentLat() { return gps.location.lat(); }
double getCurrentLon() { return gps.location.lng(); }
unsigned long getGpsSats() { return gps.satellites.value(); }

double getDistToTarget() {
  if (!gps.location.isValid() || !hasActiveTarget) return 0.0;
  return TinyGPSPlus::distanceBetween(gps.location.lat(), gps.location.lng(), TARGET_LAT, TARGET_LON);
}

void setNewTarget(double lat, double lon) {
  TARGET_LAT = lat;
  TARGET_LON = lon;
  hasActiveTarget = true;
  goalReached = false;
  headingLocked = false;
  refPointSaved = false;
  gpsStuckInit = false;
  navStatusText = "Auto: Navigating to Target";
}

bool setTargetToHome() {
  if (!homeSaved) {
    navStatusText = "Home GPS not locked yet!";
    return false;
  }
  setNewTarget(homeLat, homeLon);
  navStatusText = "Returning to Home (Point A)";
  return true;
}

bool isGoalReached() {
  return goalReached;
}

// ===== ঠিক এইখানে পেস্ট করুন =====
bool setHomeHere() {
  if (!gps.location.isValid()) {
    navStatusText = "GPS not locked yet!";
    return false;
  }
  homeLat = gps.location.lat();
  homeLon = gps.location.lng();
  homeSaved = true;
  navStatusText = "Home (A) Saved Here!";
  return true;
}

void runAIOnlyStep(float frontDist) {
  feedGPS();
  float rDist = 200.0f;
  float lDist = 200.0f;

  if (frontDist <= 45.0f) {
    stopCar(); // বাধা দেখামাত্রই আগে গাড়ি থামবে!
    if (frontDist <= 18.0f) {
      backwardCar(160);
      delay(250);
      stopCar();
    }
    rDist = lookAt(RIGHT_ANGLE);
    lDist = lookAt(LEFT_ANGLE);
    lookAt(CENTER_ANGLE);
  }

  float gDist = 10.0f;
  float gAngle = 0.0f;
  if (hasActiveTarget && gps.location.isValid()) {
    double currLat = gps.location.lat();
    double currLon = gps.location.lng();
    gDist = (float)TinyGPSPlus::distanceBetween(currLat, currLon, TARGET_LAT, TARGET_LON);
    if (gDist <= GOAL_TOLERANCE_M) {
      stopCar();
      goalReached = true;
      navStatusText = "AI: GOAL REACHED!";
      return;
    }
    if (headingLocked) {
      float targetBearing = (float)TinyGPSPlus::courseTo(currLat, currLon, TARGET_LAT, TARGET_LON);
      gAngle = -shortestAngleDiff(targetBearing, worldHeading);
    }
  }

  int act = predictAIAction(frontDist, rDist, lDist, gDist, gAngle);
  if (frontDist <= 18.0f && act == 0) {
    act = (lDist >= rDist) ? 3 : 4; // ১৮ সেমি সেফটি গার্ড
  }

  if (act == 0)      navStatusText = "AI Only: FORWARD";
  else if (act == 1) { navStatusText = "AI Only: LEFT 60";  pivotTurnLeftSmart(60.0f, 420UL); }
  else if (act == 2) { navStatusText = "AI Only: RIGHT 60"; pivotTurnRightSmart(60.0f, 420UL); }
  else if (act == 3) { navStatusText = "AI Only: LEFT 90";  pivotTurnLeftSmart(90.0f, 630UL); }
  else if (act == 4) { navStatusText = "AI Only: RIGHT 90"; pivotTurnRightSmart(90.0f, 630UL); }
  else if (act == 5) { navStatusText = "AI Only: U-TURN";   pivotTurnRightSmart(180.0f, 1070UL); }
}

// ===================================

void initGPS() {
  Serial2.begin(9600, SERIAL_8N1, 17, 16); // RX=17 (GPS TX), TX=16 (GPS RX)
  Serial.println("GPS Navigation Initialized...");
}

void updateGPSNavigation(float frontDist) {
  feedGPS();

  if (!hasActiveTarget) {
    navStatusText = "Auto: Set a Target!";
    return;
  }

  if (!gps.location.isValid()) {
    navStatusText = "Searching Satellites...";
    return;
  }

  double currLat = gps.location.lat();
  double currLon = gps.location.lng();
  double distToGoal = TinyGPSPlus::distanceBetween(currLat, currLon, TARGET_LAT, TARGET_LON);

  // ১. গন্তব্যের কাছাকাছি (২ মিটার) এলে গাড়ি থেমে যাবে
  if (distToGoal <= GOAL_TOLERANCE_M) {
    stopCar();
    goalReached = true;
    navStatusText = "GOAL REACHED! Stopped.";
    return;
  }

  // ২. শুরুর ২.৫ মিটার সোজা চলে দিক লক করা
  if (!headingLocked) {
    navStatusText = "Locking Heading (2.5m)...";
    if (!refPointSaved) {
      refLat = currLat;
      refLon = currLon;
      refPointSaved = true;
      return;
    }

    double movedDist = TinyGPSPlus::distanceBetween(refLat, refLon, currLat, currLon);
    if (movedDist >= 3.0) {
      worldHeading = (float)TinyGPSPlus::courseTo(refLat, refLon, currLat, currLon);
      headingLocked = true;
      refLat = currLat;
      refLon = currLon;
      gpsStuckLat = currLat;
      gpsStuckLon = currLon;
      gpsStuckInit = true;
      gpsStuckTimer = millis();
      navStatusText = "Heading Locked! Moving...";
    }
    return;
  }

  // ৩. GPS Stuck Detection (১০ সেকেন্ডে ১.৫ মিটারের কম নড়লে avoidObstacle() চালাবে)
  if (!gpsStuckInit) {
    gpsStuckLat = currLat;
    gpsStuckLon = currLon;
    gpsStuckTimer = millis();
    gpsStuckInit = true;
  } else if (millis() - gpsStuckTimer >= GPS_STUCK_WINDOW_MS) {
    double movedInWindow = TinyGPSPlus::distanceBetween(gpsStuckLat, gpsStuckLon, currLat, currLon);
    gpsStuckLat = currLat;
    gpsStuckLon = currLon;
    gpsStuckTimer = millis();

    if (movedInWindow < GPS_MIN_MOVE_M) {
      navStatusText = "Stuck! Escaping Obstacle...";
      avoidObstacle();
      refLat = currLat;
      refLon = currLon;
      return;
    }
  }

  // ৪. সোজা চলার সময় জাইরো ড্রিফ্ট ঠিক করা
  double straightMoved = TinyGPSPlus::distanceBetween(refLat, refLon, currLat, currLon);
  if (straightMoved >= 4.0) {
    float gpsCourse = (float)TinyGPSPlus::courseTo(refLat, refLon, currLat, currLon);
    float diff = shortestAngleDiff(gpsCourse, worldHeading);
    worldHeading = normalizeAngle360(worldHeading + 0.5f * diff);
    refLat = currLat;
    refLon = currLon;
  }
  if (aiBrainMode) {
  if (millis() - lastGpsSteerTime >= 1500) {
    lastGpsSteerTime = millis();
    float targetBearing = (float)TinyGPSPlus::courseTo(currLat, currLon, TARGET_LAT, TARGET_LON);
    float angleErr = shortestAngleDiff(targetBearing, worldHeading);

    float rDist = (frontDist <= 45.0f) ? lookAt(RIGHT_ANGLE) : 200.0f;
    float lDist = (frontDist <= 45.0f) ? lookAt(LEFT_ANGLE)  : 200.0f;
    if (frontDist <= 45.0f) lookAt(CENTER_ANGLE);

    int act = predictAIAction(frontDist, rDist, lDist, (float)distToGoal, -angleErr);
    if (act == 0)      navStatusText = "AI: FORWARD";
    else if (act == 1) { navStatusText = "AI: LEFT 60";  pivotTurnLeftSmart(60.0f, 420UL); }
    else if (act == 2) { navStatusText = "AI: RIGHT 60"; pivotTurnRightSmart(60.0f, 420UL); }
    else if (act == 3) { navStatusText = "AI: LEFT 90";  pivotTurnLeftSmart(90.0f, 630UL); }
    else if (act == 4) { navStatusText = "AI: RIGHT 90"; pivotTurnRightSmart(90.0f, 630UL); }
    else if (act == 5) { navStatusText = "AI: U-TURN";   pivotTurnRightSmart(180.0f, 1070UL); }

    refLat = currLat;
    refLon = currLon;
  }
  return;
}


  // ৫. গন্তব্যের দিকে ঘোরা
  if (millis() - lastGpsSteerTime >= 2500 && frontDist > 40.0f) {
    lastGpsSteerTime = millis();
    float targetBearing = (float)TinyGPSPlus::courseTo(currLat, currLon, TARGET_LAT, TARGET_LON);
    float angleErr = shortestAngleDiff(targetBearing, worldHeading);

    if (fabsf(angleErr) > 25.0f) {
      float turnAmt = min(fabsf(angleErr), 90.0f);
      navStatusText = (angleErr > 0) ? "Steering RIGHT to Goal" : "Steering LEFT to Goal";
      if (angleErr > 0) pivotTurnRightSmart(turnAmt, (unsigned long)(turnAmt * 7.0f));
      else              pivotTurnLeftSmart(turnAmt, (unsigned long)(turnAmt * 7.0f));
      refLat = currLat;
      refLon = currLon;
    } else {
      navStatusText = "Moving toward Goal";
    }
  }
}
