#include <Wire.h>
#include <Adafruit_AS7341.h>

// ── I²C ───────────────────────────────────────────────────────────────────────
#define SDA_PIN 20
#define SCL_PIN 21

Adafruit_AS7341 as7341;

// ── Channel centres (nm) ──────────────────────────────────────────────────────
const float CH_NM[8] = {415, 445, 480, 515, 555, 590, 630, 680};

// ── Mild QE correction (555 nm = 1.00 reference, 680 nm capped at 1.40) ──────
// These numbers adjust for the AS7341's unequal quantum efficiency across
// wavelengths WITHOUT over-amplifying the long-wavelength tail.
// Rule: never exceed 1.5× for any channel — beyond that, calibrate with a
// known source instead of guessing.
const float MILD_CORR[8] = {
  1.50f,  // 415 nm
  1.20f,  // 445 nm
  1.10f,  // 480 nm
  1.00f,  // 515 nm
  1.00f,  // 555 nm  ← reference
  1.05f,  // 590 nm
  1.10f,  // 630 nm
  1.40f   // 680 nm  (capped; aggressive corrections broke red LEDs)
};

// ── CIE 1931 2° CMFs at the 8 channel wavelengths ────────────────────────────
const float CIE_X[8] = {0.0743f,0.3362f,0.0950f,0.0049f,0.3608f,1.0142f,1.0674f,0.1649f};
const float CIE_Y[8] = {0.0019f,0.0380f,0.0600f,0.3230f,0.9540f,0.7570f,0.3210f,0.0610f};
const float CIE_Z[8] = {0.3554f,1.7721f,0.5437f,0.0549f,0.0045f,0.0000f,0.0000f,0.0000f};

// ── Spectral locus extended to 780 nm ────────────────────────────────────────
// CIE 015:2004 Table 1.  Beyond 680 nm the locus is nearly straight.
// Extending to 780 nm is essential for deep-red LEDs — without it the
// chromaticity ray misses the locus entirely and the algorithm fails.
static const float LOCUS_NM[] = {
  415,420,425,430,435,440,445,450,455,460,465,470,475,480,485,490,
  495,500,505,510,515,520,525,530,535,540,545,550,555,560,565,570,
  575,580,585,590,595,600,605,610,615,620,625,630,635,640,645,650,
  655,660,665,670,675,680,690,700,710,720,730,740,750,760,770,780
};
static const float LOCUS_X[] = {
  0.1726f,0.1714f,0.1703f,0.1689f,0.1669f,0.1644f,0.1611f,0.1566f,
  0.1510f,0.1440f,0.1355f,0.1241f,0.1096f,0.0913f,0.0687f,0.0454f,
  0.0235f,0.0082f,0.0039f,0.0139f,0.0389f,0.0743f,0.1142f,0.1547f,
  0.1929f,0.2296f,0.2658f,0.3016f,0.3373f,0.3731f,0.4087f,0.4441f,
  0.4788f,0.5125f,0.5449f,0.5752f,0.6029f,0.6270f,0.6482f,0.6658f,
  0.6801f,0.6915f,0.7006f,0.7079f,0.7140f,0.7190f,0.7230f,0.7260f,
  0.7283f,0.7300f,0.7311f,0.7320f,0.7327f,0.7334f,
  // Extended 690–780 nm (locus becomes nearly flat)
  0.7341f,0.7344f,0.7346f,0.7347f,0.7347f,0.7347f,0.7347f,0.7347f,0.7347f,0.7347f
};
static const float LOCUS_Y[] = {
  0.0050f,0.0050f,0.0051f,0.0052f,0.0053f,0.0055f,0.0057f,0.0060f,
  0.0067f,0.0080f,0.0099f,0.0139f,0.0214f,0.0390f,0.0663f,0.1655f,
  0.2342f,0.5384f,0.6548f,0.7502f,0.8120f,0.8338f,0.8262f,0.8059f,
  0.7816f,0.7543f,0.7243f,0.6923f,0.6589f,0.6245f,0.5896f,0.5547f,
  0.5202f,0.4866f,0.4544f,0.4242f,0.3965f,0.3725f,0.3514f,0.3340f,
  0.3197f,0.3083f,0.2993f,0.2920f,0.2859f,0.2809f,0.2770f,0.2740f,
  0.2717f,0.2700f,0.2689f,0.2680f,0.2673f,0.2666f,
  // Extended
  0.2659f,0.2656f,0.2655f,0.2654f,0.2653f,0.2653f,0.2653f,0.2653f,0.2653f,0.2653f
};
#define LOCUS_N  (sizeof(LOCUS_NM)/sizeof(LOCUS_NM[0]))

// ── Gain ladder ───────────────────────────────────────────────────────────────
const as7341_gain_t GAIN_TABLE[] = {
  AS7341_GAIN_0_5X, AS7341_GAIN_1X,  AS7341_GAIN_2X,   AS7341_GAIN_4X,
  AS7341_GAIN_8X,   AS7341_GAIN_16X, AS7341_GAIN_32X,  AS7341_GAIN_64X,
  AS7341_GAIN_128X, AS7341_GAIN_256X,AS7341_GAIN_512X
};
const char* GAIN_NAMES[] = {
  "0.5x","1x","2x","4x","8x","16x","32x","64x","128x","256x","512x"
};
#define GAIN_COUNT     (sizeof(GAIN_TABLE)/sizeof(GAIN_TABLE[0]))
#define GAIN_START     5     // 16×
#define SAT_THRESH     62000
#define TARGET_PEAK    40000

#define ATIME       29     // ≈ 83 ms per integration
#define ASTEP       599
#define AVG_SAMPLES  8

// ── Prototypes ────────────────────────────────────────────────────────────────
bool  readChannels(float raw[8]);
bool  autoGain(float raw[8], int &gainIdx);
float gaussianPeak(const float *raw);
float weightedCentroid(const float *raw, const float *corr, const bool *valid);
float cieDominant(const float *mild, const bool *valid, bool &inside, float &cx, float &cy);
String colorName(float nm);
void  printBar(float value, float maxVal, int width = 28);

// ─────────────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(800);

  Serial.println(F("\n╔══════════════════════════════════════════════╗"));
  Serial.println(F("║  AS7341 Precision Wavelength Meter  v3       ║"));
  Serial.println(F("║  ESP32-C3 Super Mini  SDA=20  SCL=21         ║"));
  Serial.println(F("╚══════════════════════════════════════════════╝\n"));

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  if (!as7341.begin()) {
    Serial.println(F("ERROR: AS7341 not found – check wiring."));
    while (1) delay(1000);
  }

  as7341.setATIME(ATIME);
  as7341.setASTEP(ASTEP);
  as7341.setGain(GAIN_TABLE[GAIN_START]);
  as7341.enableLED(false);

  Serial.println(F("Sensor OK. Auto-gain active. Measuring...\n"));
  delay(300);
}

// ─────────────────────────────────────────────────────────────────────────────
void loop() {
  float raw[8];
  int   gainIdx = GAIN_START;

  if (!autoGain(raw, gainIdx)) {
    Serial.println(F("⚠ Saturation even at 0.5× – move LED further away.\n"));
    delay(2000);
    return;
  }

  // Average AVG_SAMPLES at settled gain
  double accum[8] = {0};
  for (int s = 0; s < AVG_SAMPLES; s++) {
    float tmp[8];
    if (!readChannels(tmp)) { s--; delay(200); continue; }
    for (int i = 0; i < 8; i++) accum[i] += tmp[i];
  }

  float avg[8], mild[8];
  bool  valid[8];
  float maxMild = 0, maxRaw = 0;

  for (int i = 0; i < 8; i++) {
    avg[i]   = (float)(accum[i] / AVG_SAMPLES);
    valid[i] = (avg[i] < SAT_THRESH);
    mild[i]  = valid[i] ? avg[i] * MILD_CORR[i] : 0.0f;
    if (avg[i]  > maxRaw)  maxRaw  = avg[i];
    if (mild[i] > maxMild) maxMild = mild[i];
  }

  // ── Three wavelength estimates ────────────────────────────────────────────
  float nm_gauss    = gaussianPeak(avg);           // raw, no correction
  float nm_centroid = weightedCentroid(avg, mild, valid); // mild-corrected
  bool  cie_inside  = false;
  float cie_cx = 0, cie_cy = 0;
  float nm_cie      = cieDominant(mild, valid, cie_inside, cie_cx, cie_cy);

  // ── Best estimate logic ───────────────────────────────────────────────────
  // Gaussian is most accurate for narrow-band LEDs when peak is not at edge.
  // Fall back to centroid for broad sources or edge peaks.
  float nm_best;
  const char* method;

  int peakIdx = 0;
  for (int i = 1; i < 8; i++) if (avg[i] > avg[peakIdx]) peakIdx = i;

  bool gaussValid = (nm_gauss > 0) && (peakIdx > 0) && (peakIdx < 7);

  if (gaussValid) {
    nm_best = nm_gauss;
    method  = "Gaussian";
  } else {
    nm_best = nm_centroid;
    method  = "Centroid";
  }

  // ── Print spectrum ────────────────────────────────────────────────────────
  Serial.print(F("  Gain: "));
  Serial.println(GAIN_NAMES[gainIdx]);
  Serial.println(F("───────────────────────────────────────────────────────"));
  Serial.println(F("  Channel │  Raw Avg │ Mild-Corr │ Status │ Bar"));
  Serial.println(F("───────────────────────────────────────────────────────"));

  for (int i = 0; i < 8; i++) {
    char buf[60];
    sprintf(buf, "  %3dnm   │ %7.0f  │ %9.1f │  %-3s   │",
      (int)CH_NM[i], avg[i], mild[i], valid[i] ? "OK" : "SAT");
    Serial.print(buf);
    printBar(mild[i], maxMild);
    Serial.println();
  }
  Serial.println(F("───────────────────────────────────────────────────────"));

  // ── Results ───────────────────────────────────────────────────────────────
  Serial.println();

  Serial.print(F("  ► Gaussian sub-pixel peak : "));
  if (gaussValid) { Serial.print(nm_gauss, 1);    Serial.println(F(" nm")); }
  else              Serial.println(F("N/A (peak at sensor edge)"));

  Serial.print(F("  ► Weighted centroid       : "));
  Serial.print(nm_centroid, 1);
  Serial.println(F(" nm"));

  Serial.print(F("  ► CIE dominant λ          : "));
  if (nm_cie > 0 && cie_inside) { Serial.print(nm_cie, 1); Serial.println(F(" nm  [inside locus ✓]")); }
  else if (nm_cie > 0)           { Serial.print(nm_cie, 1); Serial.println(F(" nm  [outside locus – unreliable]")); }
  else                             Serial.println(F("N/A"));

  Serial.print(F("  ► CIE 1931 chromaticity   : Cx = "));
  Serial.print(cie_cx, 4);
  Serial.print(F("   Cy = "));
  Serial.println(cie_cy, 4);

  Serial.print(F("\n  ★ BEST ESTIMATE ["));
  Serial.print(method);
  Serial.print(F("]: "));
  Serial.print(nm_best, 1);
  Serial.print(F(" nm  →  "));
  Serial.println(colorName(nm_best));
  Serial.println();

  delay(1200);
}

// ─────────────────────────────────────────────────────────────────────────────
bool readChannels(float raw[8]) {
  if (!as7341.readAllChannels()) return false;
  raw[0] = as7341.getChannel(AS7341_CHANNEL_415nm_F1);
  raw[1] = as7341.getChannel(AS7341_CHANNEL_445nm_F2);
  raw[2] = as7341.getChannel(AS7341_CHANNEL_480nm_F3);
  raw[3] = as7341.getChannel(AS7341_CHANNEL_515nm_F4);
  raw[4] = as7341.getChannel(AS7341_CHANNEL_555nm_F5);
  raw[5] = as7341.getChannel(AS7341_CHANNEL_590nm_F6);
  raw[6] = as7341.getChannel(AS7341_CHANNEL_630nm_F7);
  raw[7] = as7341.getChannel(AS7341_CHANNEL_680nm_F8);
  return true;
}

// ─────────────────────────────────────────────────────────────────────────────
bool autoGain(float raw[8], int &gainIdx) {
  gainIdx = GAIN_START;
  for (int att = 0; att < (int)GAIN_COUNT * 2 + 2; att++) {
    as7341.setGain(GAIN_TABLE[gainIdx]);
    delay(160);
    if (!readChannels(raw)) { delay(200); continue; }
    float peak = 0; bool sat = false;
    for (int i = 0; i < 8; i++) {
      if (raw[i] > peak) peak = raw[i];
      if (raw[i] >= SAT_THRESH) sat = true;
    }
    if (sat) {
      if (gainIdx == 0) return false;
      gainIdx--;
    } else if (peak < TARGET_PEAK * 0.35f && gainIdx < (int)GAIN_COUNT - 1) {
      gainIdx++;
    } else {
      return true;
    }
  }
  return true;
}

// ─────────────────────────────────────────────────────────────────────────────
/**
 * Gaussian sub-pixel interpolation using raw counts.
 * Fits a parabola in log-space through the 3 channels centred on the peak.
 * Returns 0 if peak is at an edge channel or any of the three values is zero.
 *
 * WHY RAW: The sensor's spectral shape in raw counts already reflects which
 * channels have more photons from the LED.  Adding aggressive corrections here
 * distorts the shape (especially 680 nm) and moves the computed peak.
 */
float gaussianPeak(const float *raw) {
  int pk = 0;
  for (int i = 1; i < 8; i++) if (raw[i] > raw[pk]) pk = i;
  if (pk == 0 || pk == 7) return 0;                      // edge – can't fit
  float y0 = raw[pk-1], y1 = raw[pk], y2 = raw[pk+1];
  if (y0 <= 0 || y1 <= 0 || y2 <= 0) return 0;          // log undefined

  // Channel positions in nm
  float x0 = CH_NM[pk-1], x1 = CH_NM[pk], x2 = CH_NM[pk+1];
  float l0 = logf(y0), l1 = logf(y1), l2 = logf(y2);

  // Vertex of parabola ax²+bx+c in log-space  →  mu = -b/(2a)
  float denom = x0*(l1-l2) + x1*(l2-l0) + x2*(l0-l1);
  if (fabsf(denom) < 1e-8f) return CH_NM[pk];           // flat → peak channel
  float numer = x0*x0*(l1-l2) + x1*x1*(l2-l0) + x2*x2*(l0-l1);
  float mu    = 0.5f * numer / denom;

  // Sanity: result must lie between the three channel centres
  float lo = x0 < x2 ? x0 : x2;
  float hi = x0 > x2 ? x0 : x2;
  if (mu < lo || mu > hi) return CH_NM[pk];             // extrapolation – discard
  return mu;
}

// ─────────────────────────────────────────────────────────────────────────────
/**
 * Weighted centroid using mild-corrected counts.
 * Saturated channels contribute nothing.
 */
float weightedCentroid(const float *raw, const float *mild, const bool *valid) {
  double num = 0, den = 0;
  for (int i = 0; i < 8; i++) {
    if (!valid[i]) continue;
    num += CH_NM[i] * mild[i];
    den += mild[i];
  }
  return (den > 1e-6) ? (float)(num / den) : 0;
}

// ─────────────────────────────────────────────────────────────────────────────
/**
 * CIE dominant wavelength via ray-locus intersection.
 *
 * Computes XYZ from mild-corrected valid channels, converts to xy
 * chromaticity, draws the ray from D65 white point through (x,y),
 * and finds where it intersects the spectral locus (extended to 780 nm).
 *
 * Sets inside=true only when the intersection is found on the ray's
 * FORWARD direction (same side as the measured colour, not behind white).
 * When inside=false the CIE result is unreliable and should not be used.
 */
float cieDominant(const float *mild, const bool *valid, bool &inside, float &cx, float &cy) {
  inside = false;
  cx = 0; cy = 0;
  int vc = 0;
  for (int i = 0; i < 8; i++) if (valid[i]) vc++;
  if (vc < 3) return 0;

  // Interpolate missing channels
  float c[8];
  for (int i = 0; i < 8; i++) {
    if (valid[i]) { c[i] = mild[i]; continue; }
    int lo = -1, hi = -1;
    for (int j=i-1;j>=0;j--) if (valid[j]) { lo=j; break; }
    for (int j=i+1;j< 8;j++) if (valid[j]) { hi=j; break; }
    if      (lo<0&&hi<0) c[i]=0;
    else if (lo<0)       c[i]=mild[hi];
    else if (hi<0)       c[i]=mild[lo];
    else { float t=(float)(i-lo)/(hi-lo); c[i]=mild[lo]+t*(mild[hi]-mild[lo]); }
  }

  double X=0,Y=0,Z=0;
  for (int i=0;i<8;i++) { X+=c[i]*CIE_X[i]; Y+=c[i]*CIE_Y[i]; Z+=c[i]*CIE_Z[i]; }
  double s=X+Y+Z;
  if (s<1e-6) return 0;
  double x=X/s, y=Y/s;
  cx = (float)x;   // export chromaticity coordinates
  cy = (float)y;

  const double xw=0.3127, yw=0.3290;   // D65
  double dx=x-xw, dy=y-yw;

  // Ray-segment intersection: find where (xw,yw)+t*(dx,dy) crosses locus
  float best_nm = 0;
  float best_t  = 1e9f;

  for (int i=0; i<(int)LOCUS_N-1; i++) {
    double qx=LOCUS_X[i], qy=LOCUS_Y[i];
    double rx=LOCUS_X[i+1], ry=LOCUS_Y[i+1];
    double drx=rx-qx, dry=ry-qy;
    double denom = dx*dry - dy*drx;
    if (fabs(denom) < 1e-12) continue;
    double t = ((qx-xw)*dry - (qy-yw)*drx) / denom;
    double s2= ((qx-xw)*dy  - (qy-yw)*dx)  / denom;
    if (s2 >= 0.0 && s2 <= 1.0 && t > 0.01) {
      float nm = LOCUS_NM[i] + (float)s2*(LOCUS_NM[i+1]-LOCUS_NM[i]);
      if (t < best_t) { best_t=(float)t; best_nm=nm; }
    }
  }

  if (best_nm > 0) { inside = true; return best_nm; }

  // No intersection → colour outside locus → return nearest endpoint wavelength
  // (informational only, inside stays false)
  double d_start = sqrt((x-LOCUS_X[0])*(x-LOCUS_X[0]) + (y-LOCUS_Y[0])*(y-LOCUS_Y[0]));
  double d_end   = sqrt((x-LOCUS_X[LOCUS_N-1])*(x-LOCUS_X[LOCUS_N-1]) +
                        (y-LOCUS_Y[LOCUS_N-1])*(y-LOCUS_Y[LOCUS_N-1]));
  return (d_start < d_end) ? LOCUS_NM[0] : LOCUS_NM[LOCUS_N-1];
}

// ─────────────────────────────────────────────────────────────────────────────
String colorName(float nm) {
  if      (nm < 380) return F("UV");
  else if (nm < 450) return F("Violet");
  else if (nm < 485) return F("Blue");
  else if (nm < 500) return F("Blue-Cyan");
  else if (nm < 520) return F("Cyan");
  else if (nm < 565) return F("Green");
  else if (nm < 590) return F("Yellow / Yellow-Green");
  else if (nm < 625) return F("Orange");
  else if (nm < 740) return F("Red");
  else               return F("Near-Infrared");
}

// ─────────────────────────────────────────────────────────────────────────────
void printBar(float value, float maxVal, int width) {
  int filled = (maxVal > 0) ? (int)((value / maxVal) * width) : 0;
  Serial.print(F("|"));
  for (int i=0;i<width;i++) Serial.print(i<filled ? '#' : '-');
  Serial.print(F("|"));
}
