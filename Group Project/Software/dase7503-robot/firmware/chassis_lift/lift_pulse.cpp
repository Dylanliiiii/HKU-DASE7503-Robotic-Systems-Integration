#include <Arduino.h>
#include <driver/gpio.h>
#include <driver/rmt_tx.h>
#include "config.h"
#include "lift_config.h"
#include "lift_pulse.h"

static rmt_channel_handle_t channel;
static rmt_encoder_handle_t encoder;
static rmt_symbol_word_t wave[LIFT_FRAMES];
static volatile bool finished;
static bool enabled;
static bool hold_queued;

static bool low() {
  const auto pin = static_cast<gpio_num_t>(PIN_SERVO_LIFT);
  bool ok = gpio_reset_pin(pin) == ESP_OK;
  ok &= gpio_set_level(pin, 0) == ESP_OK;
  ok &= gpio_set_direction(pin, GPIO_MODE_INPUT_OUTPUT) == ESP_OK;
  ok &= gpio_set_pull_mode(pin, GPIO_PULLDOWN_ONLY) == ESP_OK;
  return ok;
}
static bool IRAM_ATTR done(rmt_channel_handle_t, const rmt_tx_done_event_data_t*, void*) {
  finished = true;
  return false;
}
bool lift_pulse_init() { return low(); } // No PWM or automatic centering at boot.

bool lift_pulse_start(uint16_t width_us) {
  if (width_us != LIFT_UP_US && width_us != LIFT_DOWN_US) return false;
  if (hold_queued) {
    // DOWN is accepted only after the finite UP transaction has completed.
    if (width_us != LIFT_DOWN_US || rmt_disable(channel) != ESP_OK) return false;
    enabled = false;
    hold_queued = false;
    if (rmt_tx_wait_all_done(channel, 0) != ESP_OK || rmt_enable(channel) != ESP_OK) return false;
    enabled = true;
  }
  if (!channel) {
    rmt_tx_channel_config_t config = {};
    config.gpio_num = static_cast<gpio_num_t>(PIN_SERVO_LIFT);
    config.clk_src = RMT_CLK_SRC_DEFAULT;
    config.resolution_hz = 1000000;
    config.mem_block_symbols = 64;
    config.trans_queue_depth = 2;
    rmt_copy_encoder_config_t copy = {};
    rmt_tx_event_callbacks_t callbacks = {};
    callbacks.on_trans_done = done;
    if (rmt_new_tx_channel(&config, &channel) != ESP_OK ||
        rmt_new_copy_encoder(&copy, &encoder) != ESP_OK ||
        rmt_tx_register_event_callbacks(channel, &callbacks, nullptr) != ESP_OK ||
        rmt_enable(channel) != ESP_OK) return false;
    enabled = true;
  }
  if (!enabled) return false; // An interrupted channel is not reused before reboot.
  for (auto& symbol : wave) {
    symbol = {};
    symbol.level0 = 1; symbol.duration0 = width_us;
    symbol.level1 = 0; symbol.duration1 = LIFT_PERIOD_US - width_us;
  }
  finished = false;
  rmt_transmit_config_t tx = {};
  tx.flags.eot_level = 0;
  tx.flags.queue_nonblocking = true;
  if (rmt_transmit(channel, encoder, wave, sizeof(wave), &tx) != ESP_OK) return false;
  if (width_us == LIFT_UP_US) {
    // Queue one repeating frame so the driver starts holding as soon as UP finishes.
    tx.loop_count = -1;
    hold_queued = rmt_transmit(channel, encoder, wave, sizeof(wave[0]), &tx) == ESP_OK;
    return hold_queued;
  }
  return true;
}
bool lift_pulse_finished() {
  // UP's completion callback fires for its finite transaction. The hold has no end.
  return finished && (hold_queued || rmt_tx_wait_all_done(channel, 0) == ESP_OK);
}
bool lift_pulse_stop() {
  bool ok = true;
  if (enabled) { ok = rmt_disable(channel) == ESP_OK; enabled = false; }
  hold_queued = false;
  // Release the channel so an interrupted lift can start again after RESET,
  // instead of requiring an ESP32 reboot. A real deletion failure keeps the
  // old fail-closed behaviour (channel non-null, enabled=false).
  if (channel) {
    rmt_tx_wait_all_done(channel, 100);
    if (rmt_del_channel(channel) == ESP_OK) {
      channel = nullptr;
      if (encoder) { rmt_del_encoder(encoder); encoder = nullptr; }
    } else {
      ok = false;
    }
  }
  return low() && ok;
}

