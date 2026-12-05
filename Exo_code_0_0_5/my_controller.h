/*
 * ============================================================================
 *  my_controller.h  -  STRIDE PEAKS + STRIDE TIMING
 * ============================================================================
 *
 *  Watches each hip while the person walks with the motors limp. For every
 *  stride it records:
 *    - how far FORWARD and how far BACK the leg swings (the peaks), and the
 *      range between them                         (same as stride_peaks)
 *    - how LONG the stride takes, and how long each half of it takes  (NEW)
 *
 *  HOW THE PEAKS ARE FOUND (unchanged from stride_peaks)
 *   1. Every 0.1 s, storeVelocitySample() saves the joint's velocity (and
 *      position, and the time) into a history buffer.
 *   2. Right after each sample, checkForPeak() looks at the velocity:
 *        positive -> the leg is swinging FORWARD
 *        negative -> the leg is swinging BACK
 *      positive -> negative: the leg just reached its furthest-FORWARD point
 *      negative -> positive: the leg just reached its furthest-BACK point
 *   - DEADBAND: speeds within +/- VEL_DEADBAND_DPS keep the last direction,
 *     so a leg standing still doesn't produce fake peaks.
 *   - trackExtremes() runs on EVERY tick (500 per second) and keeps the
 *     furthest position of the current swing, because the real turn-around
 *     usually falls between two 0.1 s samples.
 *
 *  HOW THE STRIDE IS TIMED (new)
 *   One stride = forward peak -> the NEXT forward peak of the same leg, which
 *   is one full gait cycle. (Peak hip flexion comes just before heel strike,
 *   so this is close to the usual heel-strike-to-heel-strike stride time.)
 *   It's split into its two halves:
 *
 *     back swing time     forward peak -> back peak   leg moving back
 *                                                     (mostly foot on the ground)
 *     forward swing time  back peak -> forward peak   leg moving forward
 *                                                     (mostly foot in the air)
 *     stride time         = back swing + forward swing
 *
 *   In normal walking expect a stride of about 1.0-1.2 s, with the forward
 *   swing roughly 40% of it. Check against your own data.
 *
 *   Why not a timer that restarts when the direction change happens? The
 *   change is only NOTICED at the next 0.1 s sample, once the speed is past
 *   the deadband: 0.05-0.2 s after the real turn-around, and by a different
 *   amount every stride (in simulation that timer was off by up to 0.075 s).
 *   So instead, trackExtremes() also notes WHEN the leg was at its furthest
 *   point, at the 500 Hz tick rate, and the stride is timed between those
 *   moments. The motor reports position in 0.1 deg steps, so the top of a
 *   swing reads the same for several ticks; the middle of those ticks is
 *   used. In simulation, stride times came out within about 5 ms typically
 *   and 35 ms at worst; half-strides about twice that (back peaks are
 *   flatter). Holding the leg still AT a peak puts that peak's time in the
 *   middle of the hold.
 *
 *   Pauses and wiggles are not timed (a missing stride is better than a
 *   wrong one):
 *   - A half that takes longer than MAX_SWING_TIME_S means the person
 *     stopped. That half isn't counted, and neither is its stride.
 *   - A swing too small to count (under MIN_SWING_DEG) right after a peak
 *     means the leg wiggled, so that peak may not have been the real end of
 *     the swing. The times stored at that peak are taken back (a "#" line
 *     says so) and timing restarts at the next peak. Peak ANGLES are kept,
 *     as in stride_peaks. Stopping right after a peak can drop that last
 *     stride for the same reason.
 *   When that happens the values' .last become nan, so code reading them
 *   knows the most recent stride wasn't a clean one. Timing also restarts
 *   at every `run`, so the first stride after `run` is never timed.
 *
 *  THE VARIABLES (for your own code, all per joint i)
 *    strideTimes[i].last       newest stride time, s     (nan = see above)
 *    fwdSwingTimes[i].last     newest forward swing time, s
 *    backSwingTimes[i].last    newest back swing time, s
 *    forwardPeaks[i].last      newest forward peak, deg
 *    backPeaks[i].last         newest back peak, deg
 *    fwdPeakTimeS[i]           when the newest forward peak happened (s since `run`)
 *    backPeakTimeS[i]          when the newest back peak happened  (s since `run`)
 *
 *  USING IT
 *   1. Arduino IDE: open exo_template, File -> Save As... (e.g.
 *      hip_stride_timing), and replace the copy's my_controller.h with this file.
 *   2. Upload. Serial Monitor at 921600 baud, "Newline".
 *   3. Stand upright and type `zero`. Forward must read POSITIVE on each leg:
 *      check with `status` and flip MOTOR_DIR in config.h if needed.
 *   4. `run`. The motors stay limp (0 A); the code only watches.
 *      Each peak prints a line as it's found:
 *        # m1 right: back peak -12.1 deg (#5) | range 36.4 deg | back swing 0.66 s
 *        # m1 right: forward peak 24.3 deg (#6) | forward swing 0.44 s | stride 1.10 s
 *      "--" in place of a time = not timed (first stride, a pause, a wiggle).
 *   5. `peaks` lists the stored peaks and times with their averages, the
 *      forward swing's share of the stride, and the cadence.
 *      `clearpeaks` empties all the lists. They're kept across stop/run,
 *      but not after a power-off.
 *   `log on` adds 5 columns per leg: m1_fwd_peak_deg, m1_back_peak_deg,
 *   m1_stride_s, m1_fwd_swing_s, m1_back_swing_s (and m2_... with two motors).
 *
 *  TUNING (settings just below)
 *   - Real peaks missed?   lower VEL_DEADBAND_DPS or MIN_SWING_DEG.
 *   - Fake peaks while standing or shifting weight?  raise them.
 *   - Very slow walking marked as pauses ("--")?  raise MAX_SWING_TIME_S.
 *   - Short stops counted as long strides?  lower it.
 * ============================================================================
 */
#pragma once
#include "joints.h"
#include "console.h"
#include "logger.h"

// ---------------------------------------------------------------------------
//  Settings
// ---------------------------------------------------------------------------
const float SAMPLE_PERIOD_S  = 0.1f;   // how often the velocity is sampled
const float VEL_DEADBAND_DPS = 5.0f;   // speeds within +/- this count as "not moving"
const float MIN_SWING_DEG    = 5.0f;   // a swing must cover at least this much to count
const float MAX_SWING_TIME_S = 2.0f;   // a half-stride longer than this was a pause: not timed
const int   HISTORY_LEN      = 50;     // velocity samples kept per joint (50 x 0.1 s = 5 s)
const int   KEEP_LAST        = 20;     // newest values remembered in each list below

// This program logs 5 columns per joint; logger.h has room for MAX_LOG_COLUMNS.
static_assert(5 * NUM_MOTORS <= MAX_LOG_COLUMNS, "not enough log columns in logger.h");

// ---------------------------------------------------------------------------
//  Velocity history: a "ring buffer" per joint. New samples overwrite the
//  oldest once it's full, so it always holds the latest HISTORY_LEN samples.
// ---------------------------------------------------------------------------
struct VelocitySample {
  float tS;       // time since `run`, seconds
  float velDps;   // velocity, deg/s
  float posDeg;   // position, deg
};

VelocitySample history[NUM_MOTORS][HISTORY_LEN];
int historyNext[NUM_MOTORS];    // where the next sample will be written
int historyCount[NUM_MOTORS];   // how many samples are stored (max HISTORY_LEN)

// ---------------------------------------------------------------------------
//  Peak detection state, per joint
// ---------------------------------------------------------------------------
int   lastDirection[NUM_MOTORS];    // +1 forward, -1 back, 0 not known yet
float swingStartDeg[NUM_MOTORS];    // where the current swing started
float highestDeg[NUM_MOTORS];       // highest position in the current forward swing
float lowestDeg[NUM_MOTORS];        // lowest position in the current back swing
float highestFirstS[NUM_MOTORS];    // first tick at highestDeg (s since `run`)
float highestLastS[NUM_MOTORS];     // last tick still at highestDeg
float lowestFirstS[NUM_MOTORS];     // first tick at lowestDeg
float lowestLastS[NUM_MOTORS];      // last tick still at lowestDeg

// ---------------------------------------------------------------------------
//  Stride timing state, per joint (reset at every `run`)
// ---------------------------------------------------------------------------
int   lastPeakType[NUM_MOTORS];     // newest peak: +1 forward, -1 back, 0 none yet
float fwdPeakTimeS[NUM_MOTORS];     // when the newest forward peak happened, NAN if none
float backPeakTimeS[NUM_MOTORS];    // when the newest back peak happened, NAN if none

// ---------------------------------------------------------------------------
//  Results: lists of peaks (deg) and times (s), per joint.
//  Kept across stop/run, cleared by `clearpeaks`.
// ---------------------------------------------------------------------------
struct ValueList {
  float val[KEEP_LAST];   // the newest KEEP_LAST values (oldest get overwritten)
  int   total = 0;        // values stored since the last clear
  float last  = NAN;      // newest value, NAN if none (times: NAN if the newest wasn't clean)
};

ValueList forwardPeaks[NUM_MOTORS];     // deg
ValueList backPeaks[NUM_MOTORS];        // deg
ValueList strideTimes[NUM_MOTORS];      // s, forward peak -> next forward peak
ValueList fwdSwingTimes[NUM_MOTORS];    // s, back peak -> forward peak
ValueList backSwingTimes[NUM_MOTORS];   // s, forward peak -> back peak

float nextSampleTimeS = 0;   // when the next 0.1 s sample is due

// ===========================================================================
//  Function 1: save one velocity sample for joint i
// ===========================================================================
void storeVelocitySample(int i, float tS) {
  VelocitySample& s = history[i][historyNext[i]];
  s.tS     = tS;
  s.velDps = joint[i].vel.deg;
  s.posDeg = joint[i].pos.deg;
  historyNext[i] = (historyNext[i] + 1) % HISTORY_LEN;   // wrap around at the end
  if (historyCount[i] < HISTORY_LEN) historyCount[i]++;
}

// Get a stored sample: samplesAgo = 0 is the newest, 1 the one before, ...
// (Only valid for samplesAgo < historyCount[i].)
const VelocitySample& getSample(int i, int samplesAgo) {
  int index = (historyNext[i] - 1 - samplesAgo + HISTORY_LEN) % HISTORY_LEN;
  return history[i][index];
}

// ===========================================================================
//  Every tick: remember the furthest point of the swing joint i is in,
//  and WHEN it was there. The motor reports position in 0.1 deg steps, so
//  the top of a swing reads the same value for several ticks; the peak's
//  time is the MIDDLE of those ticks (first + last) / 2.
// ===========================================================================
void trackExtremes(int i, float tS) {
  float p = joint[i].pos.deg;
  if (lastDirection[i] == +1) {                 // forward swing
    if (p > highestDeg[i]) {                    // new furthest point
      highestDeg[i]    = p;
      highestFirstS[i] = tS;
      highestLastS[i]  = tS;
    } else if (p == highestDeg[i]) {            // still at it
      highestLastS[i] = tS;
    }
  }
  if (lastDirection[i] == -1) {                 // back swing
    if (p < lowestDeg[i]) {
      lowestDeg[i]    = p;
      lowestFirstS[i] = tS;
      lowestLastS[i]  = tS;
    } else if (p == lowestDeg[i]) {
      lowestLastS[i] = tS;
    }
  }
}

// Add a value to a list (keeps the newest KEEP_LAST)
void storeValue(ValueList& list, float v) {
  list.val[list.total % KEEP_LAST] = v;
  list.total++;
  list.last = v;
}

// Function 3, further down, times each peak (and takes the times back after
// a wiggle). checkForPeak() calls these.
void timePeak(int i, int type, float peakTimeS);
void cancelTiming(int i);

// ===========================================================================
//  Function 2: look at the newest sample and check for a change of direction.
//  Returns +1 if joint i just passed a FORWARD peak (velocity + to -),
//          -1 if it just passed a BACK peak (velocity - to +),
//           0 otherwise.
// ===========================================================================
int checkForPeak(int i) {
  if (historyCount[i] == 0) return 0;
  const VelocitySample& now = getSample(i, 0);

  // Which way is it moving? Inside the deadband: too slow to tell, so keep
  // the last known direction.
  int direction = 0;
  if (now.velDps >  VEL_DEADBAND_DPS) direction = +1;
  if (now.velDps < -VEL_DEADBAND_DPS) direction = -1;
  if (direction == 0 || direction == lastDirection[i]) return 0;

  // The direction just changed, so the swing that was happening has ended.
  // Only count it if it was big enough to be a real step.
  int found = 0;
  if (lastDirection[i] == +1) {
    // was moving forward, now back: highestDeg was the forward peak
    if (highestDeg[i] - swingStartDeg[i] >= MIN_SWING_DEG) {
      storeValue(forwardPeaks[i], highestDeg[i]);
      timePeak(i, +1, 0.5f * (highestFirstS[i] + highestLastS[i]));
      found = +1;
    } else {
      cancelTiming(i);   // too small: a wiggle
    }
  } else if (lastDirection[i] == -1) {
    // was moving back, now forward: lowestDeg was the back peak
    if (swingStartDeg[i] - lowestDeg[i] >= MIN_SWING_DEG) {
      storeValue(backPeaks[i], lowestDeg[i]);
      timePeak(i, -1, 0.5f * (lowestFirstS[i] + lowestLastS[i]));
      found = -1;
    } else {
      cancelTiming(i);   // too small: a wiggle
    }
  }

  // Start tracking the new swing from here
  swingStartDeg[i] = now.posDeg;
  highestDeg[i]    = now.posDeg;
  lowestDeg[i]     = now.posDeg;
  highestFirstS[i] = highestLastS[i] = now.tS;
  lowestFirstS[i]  = lowestLastS[i]  = now.tS;
  lastDirection[i] = direction;
  return found;
}

// ===========================================================================
//  Function 3: stride timing. Called for every peak checkForPeak() stores,
//  with the time the leg was actually AT the peak (from trackExtremes), not
//  the later moment the peak was noticed.
//    type +1, forward peak: a forward swing just ended -> forward swing time,
//                           and with the back swing before it, the stride time
//    type -1, back peak:    a back swing just ended    -> back swing time
// ===========================================================================

// A half-stride time counts if it was measured and wasn't a pause
bool swingTimeOk(float seconds) {
  return !isnan(seconds) && seconds <= MAX_SWING_TIME_S;
}

void timePeak(int i, int type, float peakTimeS) {
  if (type == +1) {
    // Forward swing: from the back peak right before this one. If the peak
    // before wasn't a back peak (a wiggle, or the first peak after `run`),
    // there's nothing clean to time.
    float swingS = (lastPeakType[i] == -1) ? peakTimeS - backPeakTimeS[i] : NAN;
    if (swingTimeOk(swingS)) {
      storeValue(fwdSwingTimes[i], swingS);
      // Stride = forward peak to forward peak (= back swing + forward swing).
      // backSwingTimes[i].last is the back swing that ended at that back
      // peak; it's NAN if that half wasn't clean, and then neither is the stride.
      if (!isnan(backSwingTimes[i].last)) {
        storeValue(strideTimes[i], peakTimeS - fwdPeakTimeS[i]);
      } else {
        strideTimes[i].last = NAN;
      }
    } else {
      fwdSwingTimes[i].last = NAN;
      strideTimes[i].last   = NAN;
    }
    fwdPeakTimeS[i] = peakTimeS;

  } else {
    // Back swing: from the forward peak right before this one
    float swingS = (lastPeakType[i] == +1) ? peakTimeS - fwdPeakTimeS[i] : NAN;
    if (swingTimeOk(swingS)) storeValue(backSwingTimes[i], swingS);
    else                     backSwingTimes[i].last = NAN;
    backPeakTimeS[i] = peakTimeS;
  }
  lastPeakType[i] = type;
}

// Remove the newest value from a list
void withdrawValue(ValueList& list) {
  if (list.total > 0) list.total--;
  list.last = NAN;
}

// checkForPeak() calls this when a swing ends too small to count. If it came
// right after a peak, the leg wiggled and that peak may not have been the
// real end of the swing, so the times stored AT that peak are taken back.
// timePeak() sets the .last values at every peak (a time, or NAN), so a
// non-NAN .last here means it was stored at the newest peak.
void cancelTiming(int i) {
  if (lastPeakType[i] == 0) return;   // nothing timed since the last restart
  bool tookBack = false;
  if (lastPeakType[i] == +1) {
    if (!isnan(strideTimes[i].last))   { withdrawValue(strideTimes[i]);   tookBack = true; }
    if (!isnan(fwdSwingTimes[i].last)) { withdrawValue(fwdSwingTimes[i]); tookBack = true; }
  } else {
    if (!isnan(backSwingTimes[i].last)) { withdrawValue(backSwingTimes[i]); tookBack = true; }
  }
  if (tookBack) {
    Serial.printf("# m%d %s: wiggle right after that peak, its times are taken back\n",
                  i + 1, joint[i].name);
  }
  // Restart timing: the next half only counts once it starts at a clean peak
  strideTimes[i].last    = NAN;
  fwdSwingTimes[i].last  = NAN;
  backSwingTimes[i].last = NAN;
  lastPeakType[i] = 0;
}

// ---------------------------------------------------------------------------
//  Printing and resetting
// ---------------------------------------------------------------------------

// Print " | label 1.23 s", or " | label --" when it wasn't timed
void printTime(const char* label, float seconds) {
  if (isnan(seconds)) Serial.printf(" | %s --", label);
  else                Serial.printf(" | %s %.2f s", label, seconds);
}

// Print one list oldest -> newest; returns its average (NAN if empty)
float printList(const char* label, const ValueList& list, const char* countWord,
                const char* unit, int decimals) {
  int stored = (list.total < KEEP_LAST) ? list.total : KEEP_LAST;   // how many are kept
  Serial.printf("#   %-13s %2d %s", label, list.total, countWord);
  if (stored == 0) { Serial.println(); return NAN; }
  float sum = 0;
  Serial.printf(", last %d:", stored);
  for (int k = stored; k >= 1; k--) {
    float v = list.val[(list.total - k) % KEEP_LAST];
    Serial.printf(" %.*f", decimals, v);
    sum += v;
  }
  float avg = sum / stored;
  Serial.printf(" | average %.*f %s\n", decimals, avg, unit);
  return avg;
}

void printPeaks() {
  for (int i = 0; i < NUM_MOTORS; i++) {
    Serial.printf("# m%d %s:\n", i + 1, joint[i].name);
    float avgFwd  = printList("forward peak", forwardPeaks[i], "found", "deg", 1);
    float avgBack = printList("back peak", backPeaks[i], "found", "deg", 1);
    if (!isnan(avgFwd) && !isnan(avgBack)) {
      Serial.printf("#   average range %.1f deg (average forward - average back)\n",
                    avgFwd - avgBack);
    }
    float avgStride   = printList("stride time", strideTimes[i], "timed", "s", 2);
    float avgFwdSwing = printList("fwd swing", fwdSwingTimes[i], "timed", "s", 2);
    float avgBackSwing = printList("back swing", backSwingTimes[i], "timed", "s", 2);
    if (!isnan(avgFwdSwing) && !isnan(avgBackSwing)) {
      Serial.printf("#   forward swing = %.0f%% of the stride (from the averages)\n",
                    100.0f * avgFwdSwing / (avgFwdSwing + avgBackSwing));
    }
    if (!isnan(avgStride)) {
      Serial.printf("#   cadence %.0f strides/min (%.0f steps/min counting both legs)\n",
                    60.0f / avgStride, 120.0f / avgStride);
    }
  }
}

void clearPeaks() {
  for (int i = 0; i < NUM_MOTORS; i++) {
    forwardPeaks[i]   = ValueList();
    backPeaks[i]      = ValueList();
    strideTimes[i]    = ValueList();
    fwdSwingTimes[i]  = ValueList();
    backSwingTimes[i] = ValueList();
  }
}

// Forget the velocity history, direction and stride timing (done at every
// `run`: the time t restarts at 0, so no stride can be timed across a stop)
void resetDetector() {
  for (int i = 0; i < NUM_MOTORS; i++) {
    historyNext[i]   = 0;
    historyCount[i]  = 0;
    lastDirection[i] = 0;
    swingStartDeg[i] = 0;
    highestDeg[i]    = 0;
    lowestDeg[i]     = 0;
    highestFirstS[i] = highestLastS[i] = 0;
    lowestFirstS[i]  = lowestLastS[i]  = 0;

    lastPeakType[i]  = 0;
    fwdPeakTimeS[i]  = NAN;
    backPeakTimeS[i] = NAN;
    strideTimes[i].last    = NAN;   // the stored lists stay; only "newest" is cleared
    fwdSwingTimes[i].last  = NAN;
    backSwingTimes[i].last = NAN;
  }
  nextSampleTimeS = 0;
}

// ===========================================================================
//  The three functions the template calls
// ===========================================================================
void controllerInit() {
  clearPeaks();
  resetDetector();

  addCommand("peaks", "peaks                peaks, stride times, averages and cadence",
             [](float*, int) { printPeaks(); });
  addCommand("clearpeaks", "clearpeaks           forget all stored peaks and times",
             [](float*, int) { clearPeaks(); Serial.println("# peaks and times cleared"); });

  // CSV columns with each leg's newest values (nan until there is one)
  static const char* const FWD_COLUMN[MAX_MOTORS]    = { "m1_fwd_peak_deg",  "m2_fwd_peak_deg" };
  static const char* const BACK_COLUMN[MAX_MOTORS]   = { "m1_back_peak_deg", "m2_back_peak_deg" };
  static const char* const STRIDE_COLUMN[MAX_MOTORS] = { "m1_stride_s",      "m2_stride_s" };
  static const char* const FSWING_COLUMN[MAX_MOTORS] = { "m1_fwd_swing_s",   "m2_fwd_swing_s" };
  static const char* const BSWING_COLUMN[MAX_MOTORS] = { "m1_back_swing_s",  "m2_back_swing_s" };
  for (int i = 0; i < NUM_MOTORS; i++) {
    logColumn(FWD_COLUMN[i],    &forwardPeaks[i].last);
    logColumn(BACK_COLUMN[i],   &backPeaks[i].last);
    logColumn(STRIDE_COLUMN[i], &strideTimes[i].last);
    logColumn(FSWING_COLUMN[i], &fwdSwingTimes[i].last);
    logColumn(BSWING_COLUMN[i], &backSwingTimes[i].last);
  }
}

void controllerStart() {
  float motorTorque = 0;
  resetDetector();
  Serial.printf("# watching for peaks and timing strides: velocity every %.1f s, deadband "
                "%.0f deg/s, min swing %.0f deg, half-strides over %.1f s = pause. "
                "Motors stay limp.\n",
                SAMPLE_PERIOD_S, VEL_DEADBAND_DPS, MIN_SWING_DEG, MAX_SWING_TIME_S);
}

float averageLast(const ValueList& list, int n) {
  if (n > list.total) n = list.total;   // fewer stored? use what's there
  if (n > KEEP_LAST)  n = KEEP_LAST;
  if (n == 0) return NAN;
  float sum = 0;
  for (int k = 1; k <= n; k++) sum += list.val[(list.total - k) % KEEP_LAST];
  return sum / n;
}
float motorTorque = 0;   // ABOVE controllerStep: keeps its value from tick to tick

void controllerStep(float t, float dt) {
  // Needed every tick, or no peaks are ever found
  for (int i = 0; i < NUM_MOTORS; i++) trackExtremes(i, t);

  float maxTorque  = 1.0;
  float realTorque = joint[0].torqueNm;

  float legPos   = joint[0].pos.deg;
  float backPos  = averageLast(backPeaks[0], 3);
  float frontPos = averageLast(forwardPeaks[0], 3);
  float range    = frontPos - backPos;

  // No torque until there's a forward AND back peak (and a real gap between them)
  float expectedTorque = 0;
  if (!isnan(range) && range > 1.0f) {
    float gaitPos = sinf(10*((legPos - backPos) / range) / 3.1415);
    expectedTorque = (maxTorque * (gaitPos * lastDirection[0])) - 0.1;
  }

  float motorTorque = 0;
  if (!isnan(range / (5 * averageLast(strideTimes[0], 3)))) {
  motorTorque += constrain((expectedTorque - realTorque) / (range / (5 * averageLast(strideTimes[0], 3))) , -maxTorque, maxTorque);
  motorTorque  = constrain(motorTorque, -maxTorque, maxTorque);   // total never over maxTorque
  }

  joint[0].setTorque(motorTorque);

  // Every 0.1 s: store a velocity sample, then check it for a peak
  if (t >= nextSampleTimeS) {
    nextSampleTimeS += SAMPLE_PERIOD_S;
    for (int i = 0; i < NUM_MOTORS; i++) {
      storeVelocitySample(i, t);
      int peak = checkForPeak(i);
      if (peak == +1) {
        Serial.printf("# m%d %s: forward peak %.1f deg (#%d)",
                      i + 1, joint[i].name, forwardPeaks[i].last, forwardPeaks[i].total);
        printTime("forward swing", fwdSwingTimes[i].last);
        printTime("stride", strideTimes[i].last);
        Serial.println();
      } else if (peak == -1) {
        Serial.printf("# m%d %s: back peak %.1f deg (#%d)",
                      i + 1, joint[i].name, backPeaks[i].last, backPeaks[i].total);
        if (!isnan(forwardPeaks[i].last)) {
          Serial.printf(" | range %.1f deg", forwardPeaks[i].last - backPeaks[i].last);
        }
        printTime("back swing", backSwingTimes[i].last);
        Serial.println();
      }
    }
  }
  (void)dt;
}