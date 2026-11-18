#pragma once
#include <Arduino.h>
#include <driver/pcnt.h>
#include <esp_timer.h>
#include "config.h"

// Module CLKO defaults to SYSCLK/10. Hardware counting avoids a 2 MHz GPIO ISR.
// 5 ms gate gives 10k/20k pulses at 20/40 MHz SYSCLK, below 16-bit high limit.
inline void measureControllerClock() {
  const int pin = config::CLOCK_MEASURE_PIN;
  if (pin < 0 || pin == config::SCK || pin == config::MISO || pin == config::MOSI ||
      pin == config::CS || pin == config::INT || pin == config::STOP_NC_PIN) {
    Serial.println("CLOCK error: configure an unused input GPIO"); return;
  }
  pcnt_config_t c{};
  c.pulse_gpio_num = pin; c.ctrl_gpio_num = PCNT_PIN_NOT_USED;
  c.lctrl_mode = PCNT_MODE_KEEP; c.hctrl_mode = PCNT_MODE_KEEP;
  c.pos_mode = PCNT_COUNT_INC; c.neg_mode = PCNT_COUNT_DIS;
  c.counter_h_lim = 32767; c.counter_l_lim = -32768;
  c.unit = PCNT_UNIT_0; c.channel = PCNT_CHANNEL_0;
  if (pcnt_unit_config(&c) != ESP_OK) { Serial.println("CLOCK PCNT configuration failed"); return; }
  pinMode(pin, INPUT_PULLDOWN);
  pcnt_counter_pause(PCNT_UNIT_0); pcnt_filter_disable(PCNT_UNIT_0);
  pcnt_counter_clear(PCNT_UNIT_0);
  const int64_t start = esp_timer_get_time();
  pcnt_counter_resume(PCNT_UNIT_0);
  while (esp_timer_get_time()-start < 5000) {} // Bounded 5 ms, only on explicit command.
  pcnt_counter_pause(PCNT_UNIT_0);
  const int64_t elapsed = esp_timer_get_time()-start;
  int16_t pulses=0; pcnt_get_counter_value(PCNT_UNIT_0,&pulses);
  const double hz = elapsed > 0 ? double(pulses)*1000000.0/double(elapsed) : 0;
  Serial.printf("CLOCK GPIO=%d pulses=%d gate_us=%lld CLKO_Hz=%.0f estimated_SYSCLK_MHz=%.3f configured_MHz=%lu\n",
    pin, int(pulses), static_cast<long long>(elapsed), hz, hz*10/1000000,
    static_cast<unsigned long>(config::OSCILLATOR_MHZ));
  Serial.println("CLOCK requires module CLKO -> GPIO4 jumper, common GND, SYSCLK/10 output. Zero/overflow is inconclusive; do not probe crystal pins.");
}
