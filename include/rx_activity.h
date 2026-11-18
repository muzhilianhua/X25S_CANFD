#pragma once
#include <Arduino.h>
#include <driver/pcnt.h>
#include <esp_timer.h>
#include "config.h"

namespace rx_activity_detail {
inline volatile uint32_t wraps = 0;
inline bool serviceInstalled = false;
// Only the high-limit event is enabled. PCNT clears the hardware counter at
// each limit; accumulate wraps so an active input cannot silently roll to zero.
inline void onHighLimit(void *) { ++wraps; }
}

// GPIO4 must be connected to RXCAN/RXD, NOT CLKO, SCK, or CANH/CANL.
// pump() services the caller while counting; the receiver only drains frames,
// whereas the isolated meter deliberately generates known low-speed output.
inline bool measureRxActivity(void (*pump)(), const char *instruction =
    "For startup capture, power motor on NOW.") {
  constexpr pcnt_unit_t unit = PCNT_UNIT_0;
  constexpr int16_t highLimit = 30000;
  constexpr int64_t windowUs = 10000000;
  const int pin = config::CLOCK_MEASURE_PIN;
  if (pin < 0 || pin == config::SCK || pin == config::MISO || pin == config::MOSI ||
      pin == config::CS || pin == config::INT || pin == config::STOP_NC_PIN) {
    Serial.println("RX_ACTIVITY error: configure an unused input GPIO"); return false;
  }
  pcnt_config_t c{};
  c.pulse_gpio_num=pin; c.ctrl_gpio_num=PCNT_PIN_NOT_USED;
  c.lctrl_mode=PCNT_MODE_KEEP; c.hctrl_mode=PCNT_MODE_KEEP;
  c.pos_mode=PCNT_COUNT_INC; c.neg_mode=PCNT_COUNT_DIS;
  c.counter_h_lim=highLimit; c.counter_l_lim=-32768;
  c.unit=unit; c.channel=PCNT_CHANNEL_0;
  if (pcnt_unit_config(&c)!=ESP_OK) { Serial.println("RX_ACTIVITY PCNT config failed"); return false; }
  pcnt_counter_pause(unit); pcnt_intr_disable(unit); pcnt_filter_disable(unit);
  for (auto e : {PCNT_EVT_L_LIM, PCNT_EVT_H_LIM, PCNT_EVT_ZERO, PCNT_EVT_THRES_0, PCNT_EVT_THRES_1})
    pcnt_event_disable(unit,e);
  if (!rx_activity_detail::serviceInstalled) {
    if (pcnt_isr_service_install(0)!=ESP_OK) {
      Serial.println("RX_ACTIVITY interrupt service unavailable; reset before retry"); return false;
    }
    rx_activity_detail::serviceInstalled=true;
  }
  if (pcnt_isr_handler_add(unit,rx_activity_detail::onHighLimit,nullptr)!=ESP_OK) {
    Serial.println("RX_ACTIVITY ISR handler failed"); return false;
  }
  pinMode(pin,INPUT_PULLUP); // RXD normally high; floating/missing wire can still appear quiet.
  rx_activity_detail::wraps=0;
  pcnt_counter_clear(unit);
  if (pcnt_event_enable(unit,PCNT_EVT_H_LIM)!=ESP_OK || pcnt_intr_enable(unit)!=ESP_OK) {
    pcnt_intr_disable(unit); pcnt_event_disable(unit,PCNT_EVT_H_LIM);
    pcnt_isr_handler_remove(unit); Serial.println("RX_ACTIVITY interrupt enable failed"); return false;
  }
  Serial.printf("RX_ACTIVITY counting for 10 s. %s RXCAN/RXD -> GPIO4 only; no CLKO jumper.\n",instruction);
  const int before=digitalRead(pin);
  const int64_t start=esp_timer_get_time(); pcnt_counter_resume(unit);
  while (esp_timer_get_time()-start < windowUs) {
    if (pump) pump();
    delay(1);
  }
  pcnt_counter_pause(unit);
  const int64_t elapsed=esp_timer_get_time()-start;
  const int after=digitalRead(pin);
  delay(2); // Let a pending high-limit event reach the ISR after input is paused.
  pcnt_intr_disable(unit);
  int16_t residual=0; pcnt_get_counter_value(unit,&residual);
  const uint32_t wraps=rx_activity_detail::wraps;
  pcnt_event_disable(unit,PCNT_EVT_H_LIM); pcnt_isr_handler_remove(unit);
  const uint32_t edges=wraps*uint32_t(highLimit)+uint32_t(residual < 0 ? 0 : residual);
  Serial.printf("RX_ACTIVITY GPIO=%d gate_us=%lld rising_edges=%lu wraps=%lu residual=%d level_before=%d level_after=%d\n",
    pin,static_cast<long long>(elapsed),static_cast<unsigned long>(edges),static_cast<unsigned long>(wraps),
    int(residual),before,after);
  Serial.println("RX_ACTIVITY edges are not frames or baud rate. Zero is inconclusive without a verified RXD jumper and an active signal during this window.");
  return true;
}
