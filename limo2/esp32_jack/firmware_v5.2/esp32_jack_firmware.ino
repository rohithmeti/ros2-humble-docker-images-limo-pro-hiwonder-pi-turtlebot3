// esp32_jack_firmware.ino (v5) - limo2 screw-jack lift: ESP32 + BTS7960 (IBT-2) + Johnson DC motor
// + two limit switches (top, bottom). 2026-11-15.
// v5 = v2 motor logic + limit switches. The IR sensor (v3/v3.1) and the slot encoder (v4) are gone.
// Moves stop on the switch of their direction; the host's time is only a safety cap.
//
// ---------------- WIRING ----------------
//   BTS7960 RPWM -> GPIO18 (CW  = jack UP)      LPWM -> GPIO19 (CCW = jack DOWN)
//   R_EN -> GPIO2, L_EN -> GPIO4 (low at boot = driver off), VCC -> 3V3, GND -> GND (common ground)
//   B+/B- -> battery through a fuse, M+/M- -> motor (swap if UP lowers the jack)
//   BOTTOM limit switch: COM -> GND, NC -> GPIO27 (D27)
//   TOP    limit switch: COM -> GND, NC -> GPIO25 (D25)
//   Internal pull-ups. NC wiring: not pressed = LOW, pressed = HIGH, BROKEN WIRE = HIGH (= pressed,
//   so the motor never drives blind). LIMPOL 1 switches to NO wiring (pressed = LOW) if needed.
//
// ---------------- PROTOCOL (one line per command, '\n' terminated, case-insensitive) --------
//   PING                     -> PONG
//   CW  <ms> [duty%]         -> OK CW <ms> <duty>  ... DONE CW LIMIT    (top switch reached)
//                                                   or DONE CW TIMEOUT  (cap reached, switch not seen)
//   CCW <ms> [duty%]         -> OK CCW <ms> <duty> ... DONE CCW LIMIT / DONE CCW TIMEOUT
//   UP / DOWN                   aliases;  <ms> = 0 -> until the switch or STOP (capped at MAX_MOVE_MS)
//                               refused with ERR if that direction's switch is already pressed
//   HOME [duty%] [max_ms]    -> = CCW max_ms (default 8000) duty (default 60): drive down to the bottom switch
//   SPEED <duty%>            -> OK SPEED <duty>
//   STOP                     -> DONE STOPPED  (or OK IDLE)
//   STATUS                   -> STATUS <IDLE|CW|CCW> duty=<n> jack=<UNKNOWN|RAISED|LOWERED> remaining_ms=<n>
//                               top=<0|1> bot=<0|1>       (1 = pressed; v5 adds top/bot)
//   LIM                      -> LIM top=<0|1> bot=<0|1> rtop=<raw> rbot=<raw>
//   LIMWATCH <0|1>           -> OK LIMWATCH n; while 1 every switch change prints
//                               LIMCHG top=<0|1> bot=<0|1> t=<ms since move start> motion=<IDLE|CW|CCW>
//   LIMPOL <0|1>             -> OK LIMPOL n   0 = NC wiring (default), 1 = NO wiring
//   errors                   -> ERR <reason>
//   on boot                  -> READY esp32_jack v5.2  (v5.2: TOP=GPIO25, BOT=GPIO27, L_EN=GPIO4)
// jack= : RAISED only after CW stopped on the top switch, LOWERED only after CCW stopped on the bottom
// switch (or the switch is pressed at rest); anything else UNKNOWN.
// DONE CW / DONE CCW prefixes are kept, so jack_serial.py / jack_state.py (v2 hosts) still work.

#include <Arduino.h>

#define PIN_RPWM 18
#define PIN_LPWM 19
#define PIN_REN  2
#define PIN_LEN  4
#define PIN_TOP  25     // 2026-11-25: moved to GPIO25 (D25)
#define PIN_BOT  27     // 2026-11-25: moved to GPIO27 (D27)

#define PWM_FREQ_HZ    20000
#define PWM_BITS       8
#define MAX_MOVE_MS    10000
#define DEFAULT_DUTY   80
#define RAMP_MS        200
#define REVERSE_GAP_MS 150
#define LIM_DEBOUNCE_MS 5      // a switch level must hold this long to count
#define HOME_DEFAULT_MS 8000
#define HOME_DEFAULT_DUTY 60

enum Motion { IDLE, MOVING_CW, MOVING_CCW };
enum JackPos { POS_UNKNOWN, POS_RAISED, POS_LOWERED };

static Motion motion = IDLE;
static JackPos jack = POS_UNKNOWN;
static uint32_t move_start = 0, move_ms = 0, last_stop = 0;
static uint8_t duty_pct = DEFAULT_DUTY;
static String line;

static int lim_pol = 0;                       // 0 = NC (pressed = HIGH), 1 = NO (pressed = LOW)
static bool lim_watch = false;
static bool top_p = false, bot_p = false;     // debounced "pressed"
static int top_raw_last = -1, bot_raw_last = -1;
static uint32_t top_since = 0, bot_since = 0;

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
static void pwm_init() { ledcAttach(PIN_RPWM, PWM_FREQ_HZ, PWM_BITS); ledcAttach(PIN_LPWM, PWM_FREQ_HZ, PWM_BITS); }
static void pwm_write(uint8_t pin, uint32_t duty) { ledcWrite(pin, duty); }
#else
static void pwm_init() {
  ledcSetup(0, PWM_FREQ_HZ, PWM_BITS); ledcAttachPin(PIN_RPWM, 0);
  ledcSetup(1, PWM_FREQ_HZ, PWM_BITS); ledcAttachPin(PIN_LPWM, 1);
}
static void pwm_write(uint8_t pin, uint32_t duty) { ledcWrite(pin == PIN_RPWM ? 0 : 1, duty); }
#endif

static const char* motion_name(Motion m) { return m == MOVING_CW ? "CW" : m == MOVING_CCW ? "CCW" : "IDLE"; }
static const char* jack_name(JackPos p) { return p == POS_RAISED ? "RAISED" : p == POS_LOWERED ? "LOWERED" : "UNKNOWN"; }

static bool raw_pressed(int raw) { return lim_pol == 0 ? raw == HIGH : raw == LOW; }

static void motor_off() {
  pwm_write(PIN_RPWM, 0);
  pwm_write(PIN_LPWM, 0);
  digitalWrite(PIN_REN, LOW);
  digitalWrite(PIN_LEN, LOW);
}

// Debounced switch update; returns true if either switch changed.
static bool lim_update() {
  uint32_t now = millis();
  bool changed = false;
  int rt = digitalRead(PIN_TOP), rb = digitalRead(PIN_BOT);
  if (rt != top_raw_last) { top_raw_last = rt; top_since = now; }
  else if (raw_pressed(rt) != top_p && now - top_since >= LIM_DEBOUNCE_MS) { top_p = raw_pressed(rt); changed = true; }
  if (rb != bot_raw_last) { bot_raw_last = rb; bot_since = now; }
  else if (raw_pressed(rb) != bot_p && now - bot_since >= LIM_DEBOUNCE_MS) { bot_p = raw_pressed(rb); changed = true; }
  return changed;
}

static void lim_init() {
  top_raw_last = digitalRead(PIN_TOP); bot_raw_last = digitalRead(PIN_BOT);
  top_p = raw_pressed(top_raw_last); bot_p = raw_pressed(bot_raw_last);
  top_since = bot_since = millis();
}

static void finish(const char* why, bool at_limit) {
  Motion was = motion;
  motor_off();
  motion = IDLE;
  last_stop = millis();
  if (at_limit) jack = (was == MOVING_CW) ? POS_RAISED : POS_LOWERED;
  else jack = POS_UNKNOWN;
  Serial.print("DONE ");
  if (was != IDLE && strcmp(why, "STOPPED") != 0) { Serial.print(motion_name(was)); Serial.print(' '); }
  Serial.println(why);
}

static void start_move(Motion dir, long ms, long duty) {
  if (motion != IDLE) { Serial.println("ERR busy - send STOP first"); return; }
  if (ms < 0 || ms > MAX_MOVE_MS) { Serial.print("ERR ms must be 0.."); Serial.println(MAX_MOVE_MS); return; }
  if (duty < 1 || duty > 100) { Serial.println("ERR duty must be 1..100"); return; }
  lim_update();
  if (dir == MOVING_CW && top_p)  { jack = POS_RAISED;  Serial.println("ERR top limit pressed - already up (or top switch wire open)"); return; }
  if (dir == MOVING_CCW && bot_p) { jack = POS_LOWERED; Serial.println("ERR bottom limit pressed - already down (or bottom switch wire open)"); return; }
  uint32_t since = millis() - last_stop;
  if (since < REVERSE_GAP_MS) delay(REVERSE_GAP_MS - since);

  duty_pct = (uint8_t)duty;
  move_ms = ms > 0 ? (uint32_t)ms : MAX_MOVE_MS;
  move_start = millis();
  motion = dir;
  digitalWrite(PIN_REN, HIGH);
  digitalWrite(PIN_LEN, HIGH);
  Serial.print("OK "); Serial.print(motion_name(dir)); Serial.print(' ');
  Serial.print(ms); Serial.print(' '); Serial.println(duty);
}

static void print_lim_keys() {
  Serial.print(" top="); Serial.print(top_p ? 1 : 0); Serial.print(" bot="); Serial.print(bot_p ? 1 : 0);
}

static void handle(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  cmd.toUpperCase();
  char verb[10] = {0};
  long a = -1, b = -1;
  int n = sscanf(cmd.c_str(), "%9s %ld %ld", verb, &a, &b);
  String v(verb);

  if (v == "PING") Serial.println("PONG");
  else if (v == "CW" || v == "UP" || v == "CCW" || v == "DOWN") {
    if (n < 2) { Serial.println("ERR usage: CW|CCW <ms> [duty%]  (ms=0: until switch or STOP)"); return; }
    start_move((v == "CW" || v == "UP") ? MOVING_CW : MOVING_CCW, a, n >= 3 ? b : duty_pct);
  }
  else if (v == "HOME") {
    start_move(MOVING_CCW, n >= 3 ? b : HOME_DEFAULT_MS, n >= 2 ? a : HOME_DEFAULT_DUTY);
  }
  else if (v == "SPEED") {
    if (n < 2 || a < 1 || a > 100) { Serial.println("ERR usage: SPEED <1..100>"); return; }
    duty_pct = (uint8_t)a; Serial.print("OK SPEED "); Serial.println(a);
  }
  else if (v == "STOP") {
    if (motion != IDLE) finish("STOPPED", false);
    else { motor_off(); Serial.println("OK IDLE"); }
  }
  else if (v == "STATUS") {
    lim_update();
    if (motion == IDLE) { if (bot_p && !top_p) jack = POS_LOWERED; else if (top_p && !bot_p) jack = POS_RAISED; }
    uint32_t rem = 0;
    if (motion != IDLE) { uint32_t el = millis() - move_start; rem = el < move_ms ? move_ms - el : 0; }
    Serial.print("STATUS "); Serial.print(motion_name(motion));
    Serial.print(" duty="); Serial.print(duty_pct);
    Serial.print(" jack="); Serial.print(jack_name(jack));
    Serial.print(" remaining_ms="); Serial.print(rem);
    print_lim_keys(); Serial.println();
  }
  else if (v == "LIM") {
    lim_update();
    Serial.print("LIM"); print_lim_keys();
    Serial.print(" rtop="); Serial.print(digitalRead(PIN_TOP)); Serial.print(" rbot="); Serial.println(digitalRead(PIN_BOT));
  }
  else if (v == "LIMWATCH") {
    if (n < 2 || (a != 0 && a != 1)) { Serial.println("ERR usage: LIMWATCH <0|1>"); return; }
    lim_watch = (a == 1); Serial.print("OK LIMWATCH "); Serial.println(lim_watch ? 1 : 0);
  }
  else if (v == "LIMPOL") {
    if (n < 2 || (a != 0 && a != 1)) { Serial.println("ERR usage: LIMPOL <0|1>  (0 = NC, 1 = NO)"); return; }
    if (motion != IDLE) { Serial.println("ERR busy"); return; }
    lim_pol = (int)a; lim_init(); Serial.print("OK LIMPOL "); Serial.println(lim_pol);
  }
  else { Serial.print("ERR unknown command: "); Serial.println(cmd); }
}

void setup() {
  pinMode(PIN_REN, OUTPUT);
  pinMode(PIN_LEN, OUTPUT);
  digitalWrite(PIN_REN, LOW);
  digitalWrite(PIN_LEN, LOW);
  pwm_init();
  motor_off();
  pinMode(PIN_TOP, INPUT_PULLUP);
  pinMode(PIN_BOT, INPUT_PULLUP);
  Serial.begin(115200);
  line.reserve(64);
  delay(50);
  lim_init();
  Serial.println("READY esp32_jack v5.2");
}

void loop() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') { handle(line); line = ""; }
    else if (line.length() < 60) line += ch;
  }

  if (lim_update() && lim_watch) {
    Serial.print("LIMCHG"); print_lim_keys();
    Serial.print(" t="); Serial.print(motion != IDLE ? millis() - move_start : 0);
    Serial.print(" motion="); Serial.println(motion_name(motion));
  }

  if (motion != IDLE) {
    // stop on the switch of the current direction FIRST, before anything else
    if (motion == MOVING_CW && top_p)  { finish("LIMIT", true); return; }
    if (motion == MOVING_CCW && bot_p) { finish("LIMIT", true); return; }
    uint32_t el = millis() - move_start;
    if (el >= move_ms) { finish("TIMEOUT", false); return; }
    uint32_t target = (uint32_t)duty_pct * 255 / 100;
    uint32_t duty = el < RAMP_MS ? target * el / RAMP_MS : target;
    if (motion == MOVING_CW) { pwm_write(PIN_LPWM, 0); pwm_write(PIN_RPWM, duty); }
    else                     { pwm_write(PIN_RPWM, 0); pwm_write(PIN_LPWM, duty); }
  }
}
