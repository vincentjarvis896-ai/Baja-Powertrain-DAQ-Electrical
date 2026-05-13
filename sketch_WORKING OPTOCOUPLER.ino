#include "driver/pcnt.h"

// ===== CONFIG =====
const int sensorPin = 27;
const float pulsesPerRev = 2.0;   // keep your /2 logic here

// ===== PCNT SETTINGS =====
#define PCNT_UNIT       PCNT_UNIT_0
#define PCNT_CHANNEL    PCNT_CHANNEL_0

unsigned long lastTime = 0;
int16_t lastCount = 0;

void setup() {
  Serial.begin(115200);

  // Configure PCNT
  pcnt_config_t pcnt_config = {};

  pcnt_config.pulse_gpio_num = sensorPin;
  pcnt_config.ctrl_gpio_num = PCNT_PIN_NOT_USED;
  pcnt_config.unit = PCNT_UNIT;
  pcnt_config.channel = PCNT_CHANNEL;

  // Count only FALLING edges (like your interrupt)
  pcnt_config.pos_mode = PCNT_COUNT_DIS;     // ignore rising
  pcnt_config.neg_mode = PCNT_COUNT_INC;     // count falling

  pcnt_config.lctrl_mode = PCNT_MODE_KEEP;
  pcnt_config.hctrl_mode = PCNT_MODE_KEEP;

  pcnt_config.counter_h_lim = 32767;
  pcnt_config.counter_l_lim = -32768;

  pcnt_unit_config(&pcnt_config);

  // 🔥 Glitch filter (super important)
  // Filters out pulses shorter than ~1 us (adjust if needed)
  pcnt_set_filter_value(PCNT_UNIT, 100);  // 100 APB cycles (~1us)
  pcnt_filter_enable(PCNT_UNIT);

  pcnt_counter_pause(PCNT_UNIT);
  pcnt_counter_clear(PCNT_UNIT);
  pcnt_counter_resume(PCNT_UNIT);

  Serial.println("PCNT RPM measurement started...");
}

void loop() {
  unsigned long currentTime = millis();

  if (currentTime - lastTime >= 1000) {

    int16_t count = 0;
    pcnt_get_counter_value(PCNT_UNIT, &count);

    int16_t deltaCount = count - lastCount;

    float revolutions = deltaCount;
    float rpm = revolutions * 60.0;

    Serial.print("Raw count: ");
    Serial.print(count);
    Serial.print(" | RPM: ");
    Serial.println(rpm);

    lastCount = count;
    lastTime = currentTime;
  }
}