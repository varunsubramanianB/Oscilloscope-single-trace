/* INPUT (one channel):
 *   Signal --[100k]--+--> GPIO 35
 *                    +--[10k]--> 3.3V
 *                    +--[10k]--> GND
 *                    +--[10nF]-> GND
 *   Signal ground must be connected to the ESP32 GND.
 */

#include <Preferences.h>
#define LGFX_USE_V1
#include <LovyanGFX.hpp>

// Color names used by the sketch (RGB565)
#ifndef TFT_BLACK
  #define TFT_BLACK  0x0000
  #define TFT_WHITE  0xFFFF
  #define TFT_RED    0xF800
  #define TFT_GREEN  0x07E0
  #define TFT_CYAN   0x07FF
  #define TFT_YELLOW 0xFFE0
#endif

// ---- Display alignment knobs (change these if the picture is shifted / cropped) ----
#define PANEL_W      240    // visible pixels, short side
#define PANEL_H      320    // visible pixels, long side
#define MEM_W        240    // controller memory size; keep equal to PANEL_W / PANEL_H first
#define MEM_H        320
#define TFT_OFFSET_X 0      // shift the picture window right
#define TFT_OFFSET_Y 0      // shift the picture window down
#define TFT_ROTATION 1      // 1 or 3 = landscape; try 3 if the picture is upside down / mirrored
#define SHOW_ALIGN_TEST 1   // 1 = draw a border for 2 seconds at startup, 0 = off

class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ILI9486  _panel;   // ILI9486 controller
  lgfx::Bus_Parallel8  _bus;
public:
  LGFX() {
    {
      auto cfg = _bus.config();
      cfg.i2s_port   = I2S_NUM_0;
      cfg.freq_write = 20000000;
      cfg.pin_wr = 4;
      cfg.pin_rd = 2;
      cfg.pin_rs = 15;   // DC / RS
      cfg.pin_d0 = 12;
      cfg.pin_d1 = 13;
      cfg.pin_d2 = 26;
      cfg.pin_d3 = 25;
      cfg.pin_d4 = 17;
      cfg.pin_d5 = 16;
      cfg.pin_d6 = 27;
      cfg.pin_d7 = 14;
      _bus.config(cfg);
      _panel.setBus(&_bus);
    }
    {
      auto cfg = _panel.config();
      cfg.pin_cs   = 33;
      cfg.pin_rst  = 32;
      cfg.pin_busy = -1;
      cfg.memory_width  = MEM_W;
      cfg.memory_height = MEM_H;
      cfg.panel_width   = PANEL_W;
      cfg.panel_height  = PANEL_H;
      cfg.offset_x = TFT_OFFSET_X;
      cfg.offset_y = TFT_OFFSET_Y;
      cfg.offset_rotation = 0;
      cfg.readable   = false;
      cfg.invert     = true;    // set false if colors look inverted
      cfg.rgb_order  = false;   // set true if red and blue are swapped
      cfg.bus_shared = false;
      _panel.config(cfg);
    }
    setPanel(&_panel);
  }
};

LGFX tft;


// Hardware Pins
#define ANALOG_A 35
#define BTN_TIME 21
#define BTN_VOLT 22
#define BTN_FREEZE 23

// ---- Bipolar (AC) input front-end ----
// Vin --[R_IN]--+--> ADC pin
//               +--[R_BIAS]--> 3.3V
//               +--[R_BIAS]--> GND      (the two bias resistors hold the pin at about 1.65V)
const float R_IN   = 100000.0;   // series input resistor
const float R_BIAS = 10000.0;    // each of the two bias resistors
const float R_PAR  = R_BIAS / 2.0;                       // the two bias resistors in parallel
const float R_RATIO = (R_IN + R_PAR) / R_PAR;            // = 21 for 100k / 10k
const float V_ZERO  = 1.65 * R_IN / (R_IN + R_PAR);      // pin voltage when input = 0V (= 1.571V)
float zeroA = V_ZERO;   // measured pin voltage at 0V input (set by calibration)
Preferences prefs;

// Averaged, factory-calibrated ADC read (returns volts at the ESP32 pin)
float readPinVolts(int pin) {
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) sum += analogReadMilliVolts(pin);
  return (sum / 8.0) / 1000.0;
}

int x_pos = 45;
int y_old_A = 139;

bool freeze = false;
unsigned long last_volt_update = 0;
const int volt_update_interval = 300;

// Trace variables (Yellow)
float v_maxA = -100, v_minA = 100;
float freqA = 0;
int crossingsA = 0;
bool above_thresholdA = false;

unsigned long scan_start_time = 0;

int time_modes[] = {0, 5, 20, 50, 100};
int time_idx = 0;
int volt_div_modes[] = {1, 2, 5, 10};
int vdiv_idx = 2;

const int gridY[] = {235, 203, 171, 139, 107, 75, 43};

// Hold the FREEZE button while powering on to run this.
// Short the input to GND when asked; the sketch measures the real 0V level.
void calibrateZero() {
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_WHITE); tft.setTextSize(2);
  tft.setCursor(10, 50);  tft.print("ZERO CALIBRATION");
  tft.setTextSize(1);
  tft.setCursor(10, 90);  tft.print("Short the input to GND now.");
  tft.setCursor(10, 105); tft.print("Release the button. Starting in 4s...");
  while (digitalRead(BTN_FREEZE) == LOW) delay(10);
  delay(4000);

  float sumA = 0;
  for (int i = 0; i < 32; i++) sumA += readPinVolts(ANALOG_A);
  float a = sumA / 32.0;

  tft.setCursor(10, 135); tft.printf("Pin voltage: %.3fV", a);
  if (a > 1.0 && a < 2.3) {
    zeroA = a;
    prefs.putFloat("zeroA", zeroA);
    tft.setTextColor(TFT_GREEN); tft.setCursor(10, 155); tft.print("Saved.");
  } else {
    tft.setTextColor(TFT_RED);
    tft.setCursor(10, 155); tft.print("Pin voltage should be about 1.6V!");
    tft.setCursor(10, 170); tft.print("Check the bias resistors (3.3V and GND).");
    tft.setCursor(10, 185); tft.print("Calibration NOT saved.");
  }
  delay(4000);
}

void setup() {
  pinMode(BTN_TIME, INPUT_PULLUP);
  pinMode(BTN_VOLT, INPUT_PULLUP);
  pinMode(BTN_FREEZE, INPUT_PULLUP);
  analogSetPinAttenuation(ANALOG_A, ADC_11db);
  tft.init();
  tft.setRotation(TFT_ROTATION);
  tft.fillScreen(TFT_BLACK);
#if SHOW_ALIGN_TEST
  // Border test: all 4 white edges and the 4 red corner squares must be visible
  tft.drawRect(0, 0, 320, 240, TFT_WHITE);
  tft.drawRect(1, 1, 318, 238, TFT_WHITE);
  tft.fillRect(0, 0, 12, 12, TFT_RED);   tft.fillRect(308, 0, 12, 12, TFT_RED);
  tft.fillRect(0, 228, 12, 12, TFT_RED); tft.fillRect(308, 228, 12, 12, TFT_RED);
  tft.setTextColor(TFT_WHITE); tft.setTextSize(2);
  tft.setCursor(70, 110); tft.print("ELITE BALLS OSCILLOSCOPE");
  delay(2000);
  tft.fillScreen(TFT_BLACK);
#endif
  prefs.begin("scope", false);
  zeroA = prefs.getFloat("zeroA", V_ZERO);
  if (digitalRead(BTN_FREEZE) == LOW) calibrateZero();
  refreshUI();
}

void refreshUI() {
  tft.fillScreen(TFT_BLACK);

  // Header Info in GREEN
  tft.setTextColor(TFT_GREEN);
  tft.setTextSize(1);
  tft.setCursor(10, 8);
  tft.printf("SCALE: %dV/DIV", volt_div_modes[vdiv_idx]);
  tft.setCursor(10, 20);
  tft.printf("DELAY: %dms", time_modes[time_idx]);

  drawGrid();
  x_pos = 45;
  scan_start_time = millis();
  crossingsA = 0;
}

void drawGrid() {
  for (int i = 0; i <= 6; i++) {
    int y = gridY[i];
    // Horizontal grid in Dark Cyan
    tft.drawFastHLine(40, y, 280, 0x03EF);

    // Scale Labels in YELLOW
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    tft.setTextSize(1);
    tft.setCursor(5, y - 3);
    tft.printf("%3dV", (3 - i) * volt_div_modes[vdiv_idx]);
  }
  // Vertical grid and main axes in Cyan
  for (int x = 40; x <= 320; x += 40) tft.drawFastVLine(x, 43, 192, 0x03EF);
  tft.drawFastVLine(40, 43, 192, TFT_CYAN);
  tft.drawFastHLine(40, gridY[3], 280, TFT_CYAN);   // 0V line
}

void loop() {
  // Buttons handling
  if (digitalRead(BTN_TIME) == LOW) { time_idx = (time_idx + 1) % 5; refreshUI(); while(digitalRead(BTN_TIME) == LOW); delay(100); }
  if (digitalRead(BTN_VOLT) == LOW) { vdiv_idx = (vdiv_idx + 1) % 4; refreshUI(); while(digitalRead(BTN_VOLT) == LOW); delay(100); }
  if (digitalRead(BTN_FREEZE) == LOW) { freeze = !freeze; while(digitalRead(BTN_FREEZE) == LOW); delay(100); if(!freeze) refreshUI(); }

  if (!freeze) {
    float pinA = readPinVolts(ANALOG_A);
    float voltA = (pinA - zeroA) * R_RATIO;

    // Frequency calculation (rising zero crossings with hysteresis)
    float hystA = volt_div_modes[vdiv_idx] * 0.1;
    if (voltA > hystA && !above_thresholdA) { crossingsA++; above_thresholdA = true; }
    else if (voltA < -hystA) { above_thresholdA = false; }

    // Min/Max detection for Vpp
    if (voltA > v_maxA) v_maxA = voltA;
    if (voltA < v_minA) v_minA = voltA;

    float halfV = volt_div_modes[vdiv_idx] * 3.0;   // +-3 divisions
    int y_posA = gridY[3] - (int)(voltA / halfV * 96.0);
    if (y_posA < 43)  y_posA = 43;
    if (y_posA > 235) y_posA = 235;

    // Clear the column ahead and redraw grid dots
    tft.drawFastVLine(x_pos + 1, 40, 200, TFT_BLACK);
    if ((x_pos + 1) % 40 == 0) tft.drawFastVLine(x_pos + 1, 43, 192, 0x03EF);
    for (int i = 0; i <= 6; i++) tft.drawPixel(x_pos + 1, gridY[i], 0x03EF);
    tft.drawPixel(x_pos + 1, gridY[3], TFT_CYAN);

    // Draw trace
    if (x_pos > 41) {
      tft.drawLine(x_pos - 1, y_old_A, x_pos, y_posA, TFT_YELLOW);
    }

    y_old_A = y_posA;
    x_pos++;

    if (x_pos >= 319) {
      unsigned long duration = millis() - scan_start_time;
      freqA = (crossingsA * 1000.0) / duration;
      x_pos = 41; crossingsA = 0; scan_start_time = millis();
    }

    // Digital readouts update
    if (millis() - last_volt_update > volt_update_interval) {
      tft.fillRect(100, 0, 220, 42, TFT_BLACK);
      tft.fillRect(0, 30, 100, 12, TFT_BLACK);

      // Wiring sanity check: with the bias network the pin should never sit near 0V or 3.3V at rest
      tft.setTextSize(1); tft.setTextColor(TFT_RED);
      tft.setCursor(10, 32);
      if (pinA < 0.15) tft.print("CHECK BIAS");
      else if (pinA > 3.15) tft.print("PIN AT 3.3V!");

      // Live voltage (Yellow)
      tft.setTextColor(TFT_YELLOW); tft.setTextSize(3);
      tft.setCursor(104, 8);
      tft.printf("%.1fV", voltA);

      // Analysis info (Green)
      tft.setTextColor(TFT_GREEN); tft.setTextSize(2);
      tft.setCursor(220, 4);
      tft.printf("%.1fVpp", (v_maxA - v_minA));
      tft.setCursor(220, 24);
      tft.printf("%.0fHz", freqA);

      v_maxA = -100; v_minA = 100;
      last_volt_update = millis();
    }
    delay(time_modes[time_idx]);
  } else {
    // Freeze Warning
    tft.setTextColor(TFT_WHITE, TFT_RED);
    tft.setTextSize(2);
    tft.setCursor(120, 110);
    tft.print(" FREEZE ");
  }
}
