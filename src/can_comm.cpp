#include "can_comm.h"
#include "globals.h"
#include "fuel.h"
#include <driver/gpio.h>
#include <driver/twai.h>
#include <esp_task_wdt.h>
#include <math.h>

// ============================================================================
// ESP32 TWAI (built-in CAN 2.0B controller) + SN65HVD230 transceiver
// ----------------------------------------------------------------------------
// Bit timing: 500 kbps to match the Front MCU (MCP2515 @ 8 MHz, CAN_500KBPS).
// Core affinity: `canRxTask` is pinned to Core 0 and installs the TWAI driver
// there, binding TWAI hardware interrupts to Core 0 (away from Core 1's I2S/DAC
// composite video ISR) and feeding Core 0's `regulatorTask` with zero V-Sync lag.
// ============================================================================

static volatile bool canInstalled = false;
static SemaphoreHandle_t canDriverMutex = NULL;
static TaskHandle_t canRxTaskHandle = NULL;
static volatile bool canRxTaskRunning = false;

static void ensureCanMutex()
{
  if (canDriverMutex == NULL)
  {
    canDriverMutex = xSemaphoreCreateMutex();
  }
}

static bool canBegin()
{
  ensureCanMutex();
  xSemaphoreTake(canDriverMutex, portMAX_DELAY);

  if (canInstalled)
  {
    xSemaphoreGive(canDriverMutex);
    return true;
  }

  twai_general_config_t g_config =
      TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)PIN_CAN_TX, (gpio_num_t)PIN_CAN_RX, TWAI_MODE_NORMAL);
  g_config.rx_queue_len = CAN_RX_QUEUE_LEN;
  g_config.tx_queue_len = CAN_TX_QUEUE_LEN;
  g_config.alerts_enabled = TWAI_ALERT_NONE; // State is polled in checkCanErrors()

  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();

  // Hardware acceptance filter: accept standard IDs 0x000..0x007 only (Front MCU uses 0x02/0x04/0x05/0x06).
  // Single-filter layout for std frames: ID in bits [31:21]; mask bit = 1 -> "don't care".
  // ID bits [10:3] must be 0, bits [2:0] + RTR + data bytes are don't-care.
  twai_filter_config_t f_config;
  f_config.acceptance_code = 0x00000000;
  f_config.acceptance_mask = 0x00FFFFFF;
  f_config.single_filter = true;

  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK)
  {
    xSemaphoreGive(canDriverMutex);
    return false;
  }
  // Keep weak internal pull-up on CRX so an unplugged transceiver never floats or picks up EMI
  gpio_set_pull_mode((gpio_num_t)PIN_CAN_RX, GPIO_PULLUP_ONLY);
  if (twai_start() != ESP_OK)
  {
    twai_driver_uninstall();
    pinMode(PIN_CAN_TX, INPUT_PULLUP);
    xSemaphoreGive(canDriverMutex);
    return false;
  }
  canInstalled = true;
  xSemaphoreGive(canDriverMutex);
  return true;
}

void canEnd()
{
  ensureCanMutex();
  xSemaphoreTake(canDriverMutex, portMAX_DELAY);

  // Park CTX recessive (HIGH) and disconnect it from the TWAI peripheral output matrix
  // BEFORE stopping/uninstalling the driver so disabling the peripheral never glitches CTX low.
  pinMode(PIN_CAN_TX, INPUT_PULLUP);
  pinMode(PIN_CAN_RX, INPUT_PULLUP);

  if (canInstalled)
  {
    twai_stop(); // Transitions RUNNING -> STOPPED (no-op if already STOPPED or BUS_OFF)
    if (twai_driver_uninstall() == ESP_OK)
    {
      canInstalled = false;
    }
  }

  xSemaphoreGive(canDriverMutex);
}

static void checkCanErrors(unsigned long now)
{
  static unsigned long lastResetAttempt = 0;
  static unsigned long canActiveSince = 0;

  if (!canInstalled)
  {
    // Driver install failed earlier -> retry until installed so passive RX is ready
    if (now - lastResetAttempt >= CAN_REINIT_INTERVAL_MS)
    {
      canBegin();
      lastResetAttempt = now;
    }
    return;
  }

  portENTER_CRITICAL(&dataMux);
  SystemState state = currentState;
  unsigned long pktTime = lastPacketTime;
  portEXIT_CRITICAL(&dataMux);

  // Front MCU is unpowered outside POS2 (IGN) and driving modes (SLEEP, STANDBY, ACC),
  // so skip all CAN diagnostics and driver re-initializations completely.
  if (!isCanActiveState(state))
  {
    canActiveSince = 0;
    return;
  }

  if (canActiveSince == 0)
  {
    canActiveSince = (now != 0) ? now : 1;
  }

  bool needsReinit = false;
  twai_status_info_t st;
  if (twai_get_status_info(&st) == ESP_OK)
  {
    if (st.state != TWAI_STATE_RUNNING)
    {
      // BUS_OFF or STOPPED: perform a full peripheral teardown + reinstall rather than
      // twai_initiate_recovery(), avoiding TWAI_STATE_RECOVERING lockups and ESP-IDF v4.4
      // tx_msg_count assertion bugs during bus-off recovery.
      needsReinit = true;
    }
  }
  else
  {
    needsReinit = true;
  }

  // Allow Front MCU CAN_STALE_REINIT_MS after POS2 turns ON to finish booting before
  // diagnosing a missing RX stream as a stale link.
  bool bootGracePassed = ((now - canActiveSince) >= CAN_STALE_REINIT_MS);
  bool staleLink = bootGracePassed && !isCanPacketFresh(now, pktTime, CAN_STALE_REINIT_MS);
  if ((needsReinit && (now - lastResetAttempt >= CAN_REINIT_INTERVAL_MS)) ||
      (staleLink && (now - lastResetAttempt >= CAN_STALE_REINIT_INTERVAL_MS)))
  {
    canEnd();
    canBegin();
    lastResetAttempt = now;
  }
}

void sendCanHealthFrame(unsigned long now)
{
  (void)now;
  // Read the cross-core heartbeat exactly once, then compute a signed age.
  // If core 0 wrote a heartbeat slightly newer than curMs, the age is negative => alive.
  unsigned long curMs = millis();
  uint32_t hb = last_regulator_heartbeat;
  int32_t hb_age_ms = (int32_t)(curMs - hb);
  bool regulator_ok =
      (regulatorTaskHandle != NULL) &&
      (hb != 0) &&
      (hb_age_ms < (int32_t)REGULATOR_HEARTBEAT_TIMEOUT_MS);
  uint8_t health_state = regulator_ok ? 100 : 0;

  if (!canInstalled || canDriverMutex == NULL)
    return;

  // Non-blocking lock: if Core 0 is mid-reinit (~150 us), skip rather than stalling video on Core 1
  if (xSemaphoreTake(canDriverMutex, 0) != pdTRUE)
    return;

  if (canInstalled)
  {
    twai_status_info_t st;
    if (twai_get_status_info(&st) == ESP_OK &&
        st.state == TWAI_STATE_RUNNING &&
        st.msgs_to_tx == 0)
    {
      twai_message_t canMsgTx = {};
      canMsgTx.identifier = 0x03;
      canMsgTx.flags = TWAI_MSG_FLAG_SS; // Standard 11-bit ID, single-shot (no auto-retransmit)
      canMsgTx.data_length_code = 8;
      canMsgTx.data[0] = health_state;
      canMsgTx.data[1] = ecoInjCutActive ? 1 : 0;
      twai_transmit(&canMsgTx, 0); // Non-blocking: hardware TX buffer is known free
    }
  }

  xSemaphoreGive(canDriverMutex);
}

// Calibrated for 2.3kΩ pull-down: 40°C = 437 ADC, 60°C = 636 ADC, 91°C = 846 ADC, 96°C = 871 ADC, 120°C = 990 ADC
static int rawAdcToTempC(uint16_t raw_adc)
{
  int t_c;
  if (raw_adc <= 437)
    t_c = 40;
  else if (raw_adc >= 990)
    t_c = 120;
  else if (raw_adc < 636)
    t_c = map((int)raw_adc, 437, 636, 40, 60);
  else if (raw_adc < 846)
    t_c = map((int)raw_adc, 636, 846, 60, 91);
  else if (raw_adc < 871)
    t_c = map((int)raw_adc, 846, 871, 91, 96);
  else
    t_c = map((int)raw_adc, 871, 990, 96, 120);
  return constrain(t_c, 40, 120);
}

#define INJ_HISTORY_SAMPLES 20       // 20 samples @ 50ms = 1000ms closed-throttle window
#define DFCO_LATCH_SETTLED_MS 250UL  // Settled overrun window (within Front MCU's 400ms DFCO engage delay)
#define DFCO_LATCH_MAX_AGE_MS 600UL  // Fallback max age if settled window had no completed pulse

static float inj_history_net_us[INJ_HISTORY_SAMPLES] = {0};
static float inj_history_map_weighted[INJ_HISTORY_SAMPLES] = {0};
static uint16_t inj_history_pulses[INJ_HISTORY_SAMPLES] = {0};
static uint16_t inj_history_map_pulses[INJ_HISTORY_SAMPLES] = {0};
static unsigned long inj_history_time_ms[INJ_HISTORY_SAMPLES] = {0};
static uint8_t history_idx = 0;
static bool inj_history_has_data = false;

static uint32_t last_rx_inj_time_us = 0;
static uint16_t last_rx_inj_pulses = 0;
static uint16_t last_rx_spd_pulses = 0;

enum CanSeqStatus : uint8_t
{
  CAN_SEQ_SYNC = 0,
  CAN_SEQ_OK = 1,
  CAN_SEQ_DROPPED = 2,
  CAN_SEQ_DUPLICATE = 3
};

struct CanSeqTracker
{
  bool synced;
  uint8_t last_seq;
  unsigned long last_rx_ms;
};

static CanSeqTracker seq02 = {};
static CanSeqTracker seq05 = {};
static CanSeqTracker seq06 = {};
static uint16_t prev_02_rpm = 0;
static uint8_t prev_02_eco_cut = 0;
static uint8_t established_02_frames = 0;
static uint8_t established_06_frames = 0;
static bool front_mcu_established = false;
static unsigned long reset_cand_fast_ms = 0;
static bool reset_cand_fast_sync = false;
static unsigned long reset_cand_06_ms = 0;
static bool reset_cand_06_sync = false;
static unsigned long last_front_reset_detect_ms = 0;
static bool inj_04_synced = false;
static unsigned long last_04_rx_time = 0;
// Time the injector snapshot last advanced. The Front MCU re-sends the previous snapshot
// while an injector is mid-pulse, so at high duty several consecutive 0x04 frames can carry
// delta = 0 and the next delta then spans several 50 ms intervals.
static unsigned long last_inj_change_time = 0;
static float prev_05_map_psi = 0.0f;
static bool prev_05_map_valid = false;
static float map_rate_psi_per_s = 0.0f;
static uint16_t cl_init_learn_samples = 0;
static uint16_t cl_session_learn_samples = 0;
static unsigned long cl_learn_steady_since_ms = 0;

static CanSeqStatus evaluateCanSeq(CanSeqTracker &tracker, uint8_t rx_seq, unsigned long rxNow,
                                   uint32_t timeoutMs, uint8_t &out_delta, uint32_t &out_dropped)
{
  out_delta = 0;
  out_dropped = 0;

  if (!tracker.synced)
  {
    tracker.synced = true;
    tracker.last_seq = rx_seq;
    tracker.last_rx_ms = rxNow;
    return CAN_SEQ_SYNC;
  }

  uint8_t delta = (uint8_t)(rx_seq - tracker.last_seq);
  if (delta == 0)
  {
    return CAN_SEQ_DUPLICATE;
  }

  bool fresh = isCanPacketFresh(rxNow, tracker.last_rx_ms, timeoutMs);
  tracker.last_seq = rx_seq;
  tracker.last_rx_ms = rxNow;

  if (!fresh)
  {
    return CAN_SEQ_SYNC;
  }

  if (delta == 1)
  {
    out_delta = 1;
    return CAN_SEQ_OK;
  }

  if (delta <= CAN_SEQ_MAX_GAP)
  {
    out_delta = delta;
    out_dropped = (uint32_t)(delta - 1U);
    return CAN_SEQ_DROPPED;
  }

  return CAN_SEQ_SYNC;
}

static void checkFrontMcuReset(unsigned long rxNow, bool is06, CanSeqStatus status, uint8_t rx_seq)
{
  if (!isCanActiveState(currentState))
  {
    return;
  }

  if (!front_mcu_established)
  {
    if (is06)
    {
      if (established_06_frames < 2U)
      {
        established_06_frames++;
      }
    }
    else
    {
      if (established_02_frames < 10U)
      {
        established_02_frames++;
      }
    }
    if (established_02_frames >= 10U && established_06_frames >= 2U)
    {
      front_mcu_established = true;
    }
    return;
  }

  if (!((status == CAN_SEQ_SYNC || status == CAN_SEQ_DROPPED) &&
        (is06 ? (rx_seq <= 2U) : (rx_seq <= 5U))))
  {
    return;
  }

  if (is06)
  {
    bool recent = (reset_cand_06_ms != 0) && ((uint32_t)(rxNow - reset_cand_06_ms) <= 500UL);
    reset_cand_06_sync = recent ? (reset_cand_06_sync || (status == CAN_SEQ_SYNC)) : (status == CAN_SEQ_SYNC);
    reset_cand_06_ms = rxNow;
  }
  else
  {
    bool recent = (reset_cand_fast_ms != 0) && ((uint32_t)(rxNow - reset_cand_fast_ms) <= 500UL);
    reset_cand_fast_sync = recent ? (reset_cand_fast_sync || (status == CAN_SEQ_SYNC)) : (status == CAN_SEQ_SYNC);
    reset_cand_fast_ms = rxNow;
  }

  bool fast_recent = (reset_cand_fast_ms != 0) && ((uint32_t)(rxNow - reset_cand_fast_ms) <= 500UL);
  bool env_recent = (reset_cand_06_ms != 0) && ((uint32_t)(rxNow - reset_cand_06_ms) <= 500UL);
  if (fast_recent && env_recent && (reset_cand_fast_sync || reset_cand_06_sync))
  {
    if (last_front_reset_detect_ms == 0 || (uint32_t)(rxNow - last_front_reset_detect_ms) >= 1000UL)
    {
      last_front_reset_detect_ms = rxNow;
      inj_04_synced = false;
      portENTER_CRITICAL(&dataMux);
      front_mcu_reset_count++;
      last_front_mcu_reset_ms = rxNow;
      portEXIT_CRITICAL(&dataMux);
    }
    reset_cand_fast_ms = 0;
    reset_cand_fast_sync = false;
    reset_cand_06_ms = 0;
    reset_cand_06_sync = false;
  }
}

static void clearInjHistory()
{
  for (int k = 0; k < INJ_HISTORY_SAMPLES; k++)
  {
    inj_history_net_us[k] = 0.0f;
    inj_history_map_weighted[k] = 0.0f;
    inj_history_pulses[k] = 0;
    inj_history_map_pulses[k] = 0;
    inj_history_time_ms[k] = 0;
  }
  history_idx = 0;
  inj_history_has_data = false;
}

static bool getLiveMapPsi(unsigned long rxNow, float &out_map_psi)
{
#if MAP_SENSOR_ENABLED
  if (!map_sensor_fault && isBaroValid() &&
      isCanPacketFresh(rxNow, lastVacPacketTime, FRONT_MCU_CAN_TIMEOUT_MS))
  {
    float m = baro_psi - vacuum_psi;
    if (m >= 1.0f && m <= baro_psi)
    {
      out_map_psi = m;
      return true;
    }
  }
#else
  (void)rxNow;
  (void)out_map_psi;
#endif
  return false;
}

// M111 2.0L relative volumetric efficiency curve normalized around 2500 RPM = 1.00
static float getRelativeVE(uint16_t engine_rpm)
{
  struct VEPoint
  {
    uint16_t rpm;
    float ve;
  };
  static constexpr VEPoint ve_table[] = {
      {1200, 0.88f}, {1500, 0.90f}, {2000, 0.96f}, {2500, 1.00f},
      {3200, 1.04f}, {4000, 1.07f}, {4800, 1.02f}, {5500, 0.96f},
  };
  static constexpr int N = sizeof(ve_table) / sizeof(ve_table[0]);

  if (engine_rpm <= ve_table[0].rpm)
    return ve_table[0].ve;
  if (engine_rpm >= ve_table[N - 1].rpm)
    return ve_table[N - 1].ve;

  for (int i = 0; i < N - 1; i++)
  {
    if (engine_rpm >= ve_table[i].rpm && engine_rpm <= ve_table[i + 1].rpm)
    {
      float x0 = (float)ve_table[i].rpm;
      float x1 = (float)ve_table[i + 1].rpm;
      float y0 = ve_table[i].ve;
      float y1 = ve_table[i + 1].ve;
      return y0 + ((float)engine_rpm - x0) * (y1 - y0) / (x1 - x0);
    }
  }
  return 1.00f;
}

static constexpr uint16_t CL_VE_BIN_RPMS[CL_VE_NUM_BINS] = {1500, 2250, 3000, 3800};

static float getLearnedVeTrim(uint16_t engine_rpm, const float trims[CL_VE_NUM_BINS])
{
  if (engine_rpm <= CL_VE_BIN_RPMS[0])
    return trims[0];
  if (engine_rpm >= CL_VE_BIN_RPMS[CL_VE_NUM_BINS - 1])
    return trims[CL_VE_NUM_BINS - 1];
  for (int i = 0; i < CL_VE_NUM_BINS - 1; i++)
  {
    if (engine_rpm >= CL_VE_BIN_RPMS[i] && engine_rpm <= CL_VE_BIN_RPMS[i + 1])
    {
      float t = (float)(engine_rpm - CL_VE_BIN_RPMS[i]) /
                (float)(CL_VE_BIN_RPMS[i + 1] - CL_VE_BIN_RPMS[i]);
      return (1.0f - t) * trims[i] + t * trims[i + 1];
    }
  }
  return 1.0f;
}

static void sumInjHistoryWindow(unsigned long rxNow, uint32_t maxAgeMs,
                                float &out_net_us, uint32_t &out_pulses,
                                float &out_map_weighted, uint32_t &out_map_pulses)
{
  out_net_us = 0.0f;
  out_pulses = 0;
  out_map_weighted = 0.0f;
  out_map_pulses = 0;
  for (int k = 0; k < INJ_HISTORY_SAMPLES; k++)
  {
    unsigned long t = inj_history_time_ms[k];
    if (t != 0 && (uint32_t)(rxNow - t) <= maxAgeMs)
    {
      out_net_us += inj_history_net_us[k];
      out_pulses += inj_history_pulses[k];
      out_map_weighted += inj_history_map_weighted[k];
      out_map_pulses += inj_history_map_pulses[k];
    }
  }
}

static void processCanFrame(const twai_message_t &msg, unsigned long rxNow)
{
  if (rxNow == 0)
    rxNow = 1; // Reserve 0 strictly for "no packet received yet"

  // Front MCU only sends standard 11-bit data frames with DLC 8
  if ((msg.flags & (TWAI_MSG_FLAG_EXTD | TWAI_MSG_FLAG_RTR)) || msg.data_length_code < 8)
    return;

  if (msg.identifier == 0x02)
  {
    uint8_t rx_seq = msg.data[7];
    uint8_t seq_delta = 0;
    uint32_t seq_dropped = 0;
    CanSeqStatus seq_status = evaluateCanSeq(seq02, rx_seq, rxNow, FRONT_MCU_CAN_TIMEOUT_MS,
                                             seq_delta, seq_dropped);
    if (seq_status == CAN_SEQ_DUPLICATE)
    {
      portENTER_CRITICAL(&dataMux);
      can_rx_duplicate_frames++;
      portEXIT_CRITICAL(&dataMux);
      return;
    }
    checkFrontMcuReset(rxNow, false, seq_status, rx_seq);

    uint16_t rx_rpm = (uint16_t)(msg.data[0] | (msg.data[1] << 8));
    uint16_t rx_spd = (uint16_t)(msg.data[2] | (msg.data[3] << 8));
    uint8_t rx_dfco = msg.data[4] ? 1 : 0;
    uint8_t rx_eco_cut = msg.data[5] ? 1 : 0;
    uint8_t new_inj_state = (rx_dfco || rx_eco_cut) ? 1 : 0;
    uint8_t rx_th = msg.data[6] ? 1 : 0;

    // Purge closed-throttle overrun history immediately whenever throttle opens
    if (rx_th == 0 && inj_history_has_data)
    {
      clearInjHistory();
    }

    uint8_t prevDfcoState = dfco_cut_state;

    // Transition 0 -> 1 on DFCO: injDisable just engaged after 400ms of closed-throttle overrun.
    // Latch average closed-throttle net pulse width and matched MAP over the settled pre-cut window.
    bool latch_active_pulse = false;
    float latched_avg_net = 0.0f;
    float latched_avg_map = 0.0f;
    if (prevDfcoState == 0 && rx_dfco == 1)
    {
      float total_net_us = 0.0f;
      uint32_t total_p = 0;
      float total_map_weighted = 0.0f;
      uint32_t total_map_p = 0;

      sumInjHistoryWindow(rxNow, DFCO_LATCH_SETTLED_MS,
                          total_net_us, total_p, total_map_weighted, total_map_p);
      if (total_p == 0)
      {
        sumInjHistoryWindow(rxNow, DFCO_LATCH_MAX_AGE_MS,
                            total_net_us, total_p, total_map_weighted, total_map_p);
      }

      if (total_p > 0 && total_net_us > 0.0f)
      {
        float avg_net = total_net_us / (float)total_p;
        if (avg_net >= 500.0f && avg_net <= 10000.0f)
        {
          latch_active_pulse = true;
          latched_avg_net = avg_net;
          latched_avg_map = (total_map_p > 0) ? (total_map_weighted / (float)total_map_p) : 0.0f;
        }
      }
    }

    // Integrate DFCO and Auto Start-Stop fuel savings at 50 Hz (sequence-paced, bridging dropped frames)
    uint32_t dt_02_ms = 0;
    if (seq_status == CAN_SEQ_OK || seq_status == CAN_SEQ_DROPPED)
    {
      uint32_t seq_dt_ms = (uint32_t)seq_delta * CAN_02_INTERVAL_MS;
      dt_02_ms = (seq_dt_ms <= CAN_02_MAX_INTEGRATION_DT_MS) ? seq_dt_ms : CAN_02_MAX_INTEGRATION_DT_MS;
    }

    float saved_dfco_us = 0.0f;
    uint32_t saved_auto_stop_ms = 0;
    if (dt_02_ms > 0)
    {
      if (rx_dfco == 1 && rx_rpm > 0)
      {
        uint32_t dfco_dt_ms = (prevDfcoState == 0 && seq_status == CAN_SEQ_DROPPED)
                                  ? CAN_02_INTERVAL_MS
                                  : dt_02_ms;
        float base_pulse_us = latch_active_pulse ? latched_avg_net : last_active_inj_pulse_us;
        float base_map_psi = latch_active_pulse ? latched_avg_map : last_active_dfco_map_psi;
        if (base_pulse_us < 500.0f || base_pulse_us > 10000.0f)
        {
          base_pulse_us = 1500.0f;
          base_map_psi = 0.0f;
        }

        // Scale closed-throttle pulse width by live manifold pressure as RPM falls during coasting
        float map_scale = 1.0f;
        float live_map_psi = 0.0f;
        if (rx_th == 1 && base_map_psi >= 1.0f && getLiveMapPsi(rxNow, live_map_psi))
        {
          map_scale = constrain(live_map_psi / base_map_psi, 0.6f, 2.0f);
        }

        float eff_net_pulse_us = base_pulse_us * map_scale;
        float avg_rpm = (prevDfcoState == 1 && prev_02_rpm > 0)
                            ? (0.5f * ((float)prev_02_rpm + (float)rx_rpm))
                            : (float)rx_rpm;
        // 4-stroke sequential: monitored injector fires once per 2 revolutions (RPM / 120 Hz)
        saved_dfco_us = (avg_rpm / 120.0f) * eff_net_pulse_us * ((float)dfco_dt_ms * 0.001f);
      }
      else if (rx_eco_cut == 1 && currentState == STATE_AUTO_STOP)
      {
        saved_auto_stop_ms = (prev_02_eco_cut == 0 && seq_status == CAN_SEQ_DROPPED)
                                 ? CAN_02_INTERVAL_MS
                                 : dt_02_ms;
      }
    }
    prev_02_rpm = rx_rpm;
    prev_02_eco_cut = rx_eco_cut;

    // Publish all fast engine/motion fields atomically (~0.3 us critical section, zero division/loops)
    portENTER_CRITICAL(&dataMux);
    spd_t = rx_spd;
    rpm = rx_rpm;
    if (rx_rpm == 0)
    {
      vacuum_psi = 0.0f;
    }
    th_switch_state = rx_th;
    if (latch_active_pulse)
    {
      last_active_inj_pulse_us = latched_avg_net;
      last_active_dfco_map_psi = latched_avg_map;
    }
    accumulated_dfco_saved_us += saved_dfco_us;
    accumulated_auto_stop_ms += saved_auto_stop_ms;
    dfco_cut_state = rx_dfco;
    eco_cut_state = rx_eco_cut;
    injector_state = new_inj_state;
    can_rx_dropped_frames += seq_dropped;
    lastFastPacketTime = rxNow;
    lastPacketTime = rxNow;
    portEXIT_CRITICAL(&dataMux);
  }
  else if (msg.identifier == 0x04)
  {
    uint32_t rx_inj_time =
        (uint32_t)msg.data[0] | ((uint32_t)msg.data[1] << 8) |
        ((uint32_t)msg.data[2] << 16) | ((uint32_t)msg.data[3] << 24);
    uint16_t rx_inj_pulses =
        (uint16_t)msg.data[4] | ((uint16_t)msg.data[5] << 8);
    uint16_t rx_spd_pulses =
        (uint16_t)msg.data[6] | ((uint16_t)msg.data[7] << 8);

    if (!inj_04_synced || !isCanPacketFresh(rxNow, last_04_rx_time, FRONT_MCU_CAN_TIMEOUT_MS))
    {
      last_rx_inj_time_us = rx_inj_time;
      last_rx_inj_pulses = rx_inj_pulses;
      last_rx_spd_pulses = rx_spd_pulses;
      last_04_rx_time = rxNow;
      last_inj_change_time = rxNow;
      inj_04_synced = true;

      portENTER_CRITICAL(&dataMux);
      lastPacketTime = rxNow;
      portEXIT_CRITICAL(&dataMux);
    }
    else
    {
      uint32_t delta_time_us = (uint32_t)(rx_inj_time - last_rx_inj_time_us);
      uint16_t delta_pulses = (uint16_t)(rx_inj_pulses - last_rx_inj_pulses);
      uint16_t delta_spd = (uint16_t)(rx_spd_pulses - last_rx_spd_pulses);
      uint32_t elapsed_ms = rxNow - last_04_rx_time;
      // Injector delta may span several frames (mid-pulse deferral) -> measure from last change
      uint32_t inj_elapsed_ms = rxNow - last_inj_change_time;
      last_04_rx_time = rxNow;
      last_rx_inj_time_us = rx_inj_time;
      last_rx_inj_pulses = rx_inj_pulses;
      last_rx_spd_pulses = rx_spd_pulses;
      if (delta_time_us != 0 || delta_pulses != 0)
      {
        last_inj_change_time = rxNow;
      }

      // Plausible delta thresholds scaled to elapsed time with 200ms margin (clamped before multiply to avoid 32-bit overflow)
      uint32_t clamped_inj_ms = (inj_elapsed_ms > 4800UL) ? 4800UL : inj_elapsed_ms;
      uint32_t max_plausible_time = (clamped_inj_ms + 200UL) * 1000UL;

      bool add_inj = false;
      bool mark_inj_fresh = false;
      float net_pulse_us = 0.0f;
      float next_live_net_pulse = live_net_pulse_us;
      float next_live_duty = live_inj_duty_cycle;
      float next_live_us_per_psi = live_inj_us_per_psi;
      float next_cl_us_per_psi = cl_inj_us_per_psi;
      bool next_cl_learned = cl_baseline_learned;
      float next_cl_ve[CL_VE_NUM_BINS];
      for (int b = 0; b < CL_VE_NUM_BINS; b++)
      {
        next_cl_ve[b] = cl_ve_trim[b];
      }
      bool update_live_net = false;
      bool update_live_duty = false;
      bool update_live_ratio = false;
      bool update_cl_ratio = false;
      bool update_cl_ve = false;

      if (delta_time_us <= max_plausible_time)
      {
        add_inj = true;
        mark_inj_fresh = true;

        // Subtract dead-time from pulses in this interval to calculate net duty cycle.
        float dead_time_us = getInjectorDeadTime(voltage_filtered);
        net_pulse_us = (float)delta_time_us - ((float)delta_pulses * dead_time_us);
        if (net_pulse_us < 0.0f)
          net_pulse_us = 0.0f;

        uint8_t cur_inj_state = injector_state;
        uint8_t cur_th_state = th_switch_state;
        uint16_t current_rpm = rpm;

        // Record closed-throttle overrun samples (>1000 RPM) for pre-DFCO baseline latching
        if (cur_inj_state == 0 && cur_th_state == 1 && current_rpm >= 1000 && delta_pulses > 0)
        {
          if ((net_pulse_us / (float)delta_pulses) >= 400.0f)
          {
            float sample_map_psi = 0.0f;
            bool map_ok = getLiveMapPsi(rxNow, sample_map_psi);
            inj_history_net_us[history_idx] = net_pulse_us;
            inj_history_pulses[history_idx] = delta_pulses;
            inj_history_map_weighted[history_idx] = map_ok ? (sample_map_psi * (float)delta_pulses) : 0.0f;
            inj_history_map_pulses[history_idx] = map_ok ? delta_pulses : 0;
            inj_history_time_ms[history_idx] = rxNow;
            history_idx = (history_idx + 1) % INJ_HISTORY_SAMPLES;
            inj_history_has_data = true;
          }
        }

        if (delta_pulses > 0 && current_rpm > 0)
        {
          float avg_net_pulse_us = net_pulse_us / (float)delta_pulses;
          if (avg_net_pulse_us >= 400.0f)
          {
            next_live_net_pulse = 0.25f * avg_net_pulse_us + 0.75f * next_live_net_pulse;
            update_live_net = true;

            if (cur_th_state == 1 || current_rpm < ECO_MIN_RPM)
            {
              // Closed throttle / idle or sub-threshold launch RPM: reset live ratio to baseline
              // so idle and anti-stall launch enrichment never pre-bias higher-RPM evaluation
              next_live_us_per_psi = next_cl_us_per_psi;
              update_live_ratio = true;
              cl_learn_steady_since_ms = 0;
            }
            else if (cur_th_state == 0 && cur_inj_state == 0)
            {
              // Update Injector-Opening-to-Effective-MAP ratio (us per PSI of residual- & VE-normalized MAP)
              float sample_map_psi = 0.0f;
              float cur_baro = baro_psi;
              if (getLiveMapPsi(rxNow, sample_map_psi) &&
                  cur_baro >= 8.0f && cur_baro <= 16.5f)
              {
                float eff_map_psi = sample_map_psi - (cur_baro * CL_RESIDUAL_PRESSURE_RATIO);
                if (eff_map_psi >= 2.0f)
                {
                  float eff_ve = getRelativeVE(current_rpm) * getLearnedVeTrim(current_rpm, next_cl_ve);
                  float inst_us_per_psi = avg_net_pulse_us / (eff_map_psi * eff_ve);

                  // Transient guard: hold ratio steady during rapid tip-in MAP-EMA lag;
                  // during rapid tip-out freeze upward spikes only. Normal steady/pulsating
                  // high-load pulls update in both directions without a downward ratchet.
                  if (map_rate_psi_per_s <= ECO_TRANSIENT_MAP_RATE_PSI_S)
                  {
                    float filtered_target = inst_us_per_psi;
                    if (map_rate_psi_per_s < -ECO_TRANSIENT_MAP_RATE_PSI_S &&
                        filtered_target > next_live_us_per_psi)
                    {
                      filtered_target = next_live_us_per_psi;
                    }
                    next_live_us_per_psi = 0.25f * filtered_target + 0.75f * next_live_us_per_psi;
                    update_live_ratio = true;
                  }

                  // Self-learn Closed-Loop (lambda = 1.0) baseline ratio & per-RPM VE trims
                  // during steady warm part-throttle cruise (45-76% load, well below open-loop).
                  float load_ratio = sample_map_psi / cur_baro;
                  bool in_cl_learn_window =
                      (currentState == STATE_RUNNING) &&
                      isCanPacketFresh(rxNow, lastEnvPacketTime, FRONT_MCU_TIMEOUT_MS) &&
                      (temp_out >= CL_LEARN_MIN_TEMP_C) &&
                      (current_rpm >= CL_LEARN_MIN_RPM && current_rpm <= CL_LEARN_MAX_RPM) &&
                      (load_ratio >= CL_LEARN_MIN_LOAD_RATIO &&
                       load_ratio <= CL_LEARN_MAX_LOAD_RATIO) &&
                      (fabsf(map_rate_psi_per_s) <= CL_LEARN_MAX_MAP_RATE_PSI_S) &&
                      (lastEngineStartTime == 0 ||
                       ((int32_t)(rxNow - lastEngineStartTime) >= (int32_t)CL_LEARN_POST_START_MS)) &&
                      (inst_us_per_psi >= CL_INJ_US_PER_PSI_MIN &&
                       inst_us_per_psi <= CL_INJ_US_PER_PSI_MAX);

                  if (!in_cl_learn_window)
                  {
                    cl_learn_steady_since_ms = 0;
                  }
                  else
                  {
                    if (cl_learn_steady_since_ms == 0)
                    {
                      cl_learn_steady_since_ms = (rxNow != 0) ? rxNow : 1;
                    }
                    if ((uint32_t)(rxNow - cl_learn_steady_since_ms) >= CL_LEARN_STEADY_HOLD_MS)
                    {
                      if (!next_cl_learned)
                      {
                        if (cl_init_learn_samples == 0)
                        {
                          next_cl_us_per_psi = inst_us_per_psi;
                        }
                        else
                        {
                          next_cl_us_per_psi = 0.10f * inst_us_per_psi + 0.90f * next_cl_us_per_psi;
                        }
                        cl_init_learn_samples++;
                        if (cl_init_learn_samples >= CL_LEARN_MIN_SAMPLES)
                        {
                          next_cl_learned = true;
                        }
                      }
                      else
                      {
                        float low_bound = next_cl_us_per_psi * (1.0f - CL_LEARN_OUTLIER_CLAMP);
                        float high_bound = next_cl_us_per_psi * (1.0f + CL_LEARN_OUTLIER_CLAMP);
                        float clamped_sample = constrain(inst_us_per_psi, low_bound, high_bound);
                        float alpha_base = (cl_session_learn_samples < CL_SESSION_FAST_SAMPLES)
                                               ? 0.025f
                                               : 0.004f;
                        next_cl_us_per_psi = constrain(
                            alpha_base * clamped_sample + (1.0f - alpha_base) * next_cl_us_per_psi,
                            CL_INJ_US_PER_PSI_MIN, CL_INJ_US_PER_PSI_MAX);

                        if (cl_session_learn_samples < CL_SESSION_FAST_SAMPLES)
                        {
                          cl_session_learn_samples++;
                        }
                        else
                        {
                          int idx0 = 0;
                          int idx1 = 0;
                          float w0 = 1.0f;
                          float w1 = 0.0f;
                          if (current_rpm <= CL_VE_BIN_RPMS[0])
                          {
                            idx0 = idx1 = 0;
                          }
                          else if (current_rpm >= CL_VE_BIN_RPMS[CL_VE_NUM_BINS - 1])
                          {
                            idx0 = idx1 = CL_VE_NUM_BINS - 1;
                          }
                          else
                          {
                            for (int b = 0; b < CL_VE_NUM_BINS - 1; b++)
                            {
                              if (current_rpm >= CL_VE_BIN_RPMS[b] &&
                                  current_rpm <= CL_VE_BIN_RPMS[b + 1])
                              {
                                idx0 = b;
                                idx1 = b + 1;
                                w1 = (float)(current_rpm - CL_VE_BIN_RPMS[b]) /
                                     (float)(CL_VE_BIN_RPMS[b + 1] - CL_VE_BIN_RPMS[b]);
                                w0 = 1.0f - w1;
                                break;
                              }
                            }
                          }

                          float err_delta = (clamped_sample / next_cl_us_per_psi) - 1.0f;
                          constexpr float alpha_ve = 0.005f;
                          next_cl_ve[idx0] = constrain(
                              next_cl_ve[idx0] * (1.0f + alpha_ve * w0 * err_delta),
                              CL_VE_TRIM_MIN, CL_VE_TRIM_MAX);
                          if (idx1 != idx0)
                          {
                            next_cl_ve[idx1] = constrain(
                                next_cl_ve[idx1] * (1.0f + alpha_ve * w1 * err_delta),
                                CL_VE_TRIM_MIN, CL_VE_TRIM_MAX);
                          }

                          float trim_sum = 0.0f;
                          for (int b = 0; b < CL_VE_NUM_BINS; b++)
                          {
                            trim_sum += next_cl_ve[b];
                          }
                          float mean_trim = trim_sum / (float)CL_VE_NUM_BINS;
                          if (fabsf(mean_trim - 1.0f) > 0.002f)
                          {
                            float recentered_base = next_cl_us_per_psi * mean_trim;
                            if (recentered_base >= CL_INJ_US_PER_PSI_MIN &&
                                recentered_base <= CL_INJ_US_PER_PSI_MAX)
                            {
                              next_cl_us_per_psi = recentered_base;
                              next_live_us_per_psi *= mean_trim;
                              update_live_ratio = true;
                              for (int b = 0; b < CL_VE_NUM_BINS; b++)
                              {
                                next_cl_ve[b] = constrain(next_cl_ve[b] / mean_trim,
                                                          CL_VE_TRIM_MIN, CL_VE_TRIM_MAX);
                              }
                            }
                          }
                          update_cl_ve = true;
                        }
                      }
                      update_cl_ratio = true;
                    }
                  }
                }
                else
                {
                  cl_learn_steady_since_ms = 0;
                }
              }
              else
              {
                cl_learn_steady_since_ms = 0;
              }
            }
            else
            {
              cl_learn_steady_since_ms = 0;
            }
          }
          else
          {
            cl_learn_steady_since_ms = 0;
          }
          // Engine cycle period for 1 injector (4-stroke: 1 injection per 2 revs = 120,000,000 / RPM us)
          float cycle_period_us = 120000000.0f / (float)current_rpm;
          float raw_duty = (avg_net_pulse_us / cycle_period_us) * 100.0f;
          raw_duty = constrain(raw_duty, 0.0f, 100.0f);
          next_live_duty = 0.25f * raw_duty + 0.75f * next_live_duty;
          update_live_duty = true;
        }
        else if (current_rpm == 0 || cur_inj_state == 1 ||
                 (rxNow - last_inj_change_time) > 500)
        {
          // Engine stopped, fuel cut active, or no pulses for > 500 ms: injectors genuinely closed
          next_live_net_pulse = 2000.0f;
          update_live_net = true;
          next_live_duty *= 0.75f;
          update_live_duty = true;
          next_live_us_per_psi = next_cl_us_per_psi;
          update_live_ratio = true;
          cl_learn_steady_since_ms = 0;
        }
        // else: no completed pulse inside this 50 ms frame (normal below ~1200 RPM, or the
        // Front MCU deferred a mid-pulse snapshot) -> hold the last value instead of feeding 0%.
      }

      uint32_t clamped_spd_ms = (elapsed_ms > 6400UL) ? 6400UL : elapsed_ms;
      uint32_t max_plausible_spd_delta = (uint32_t)((clamped_spd_ms + 200UL) * 1.5f);
      if (max_plausible_spd_delta > 10000UL)
        max_plausible_spd_delta = 10000UL;
      bool add_spd = (delta_spd <= max_plausible_spd_delta);

      // Atomically accumulate counters so Core 1's 1 Hz fetch-and-zero never drops a pulse
      portENTER_CRITICAL(&dataMux);
      if (add_inj)
      {
        accumulated_inj_time_us += delta_time_us;
        accumulated_inj_pulses += delta_pulses;
        if (isEcoRestart && currentState == STATE_CRANKING)
        {
          accumulated_eco_crank_net_us += net_pulse_us;
        }
      }
      if (update_live_net)
      {
        live_net_pulse_us = next_live_net_pulse;
      }
      if (update_live_duty)
      {
        live_inj_duty_cycle = next_live_duty;
      }
      if (update_live_ratio)
      {
        live_inj_us_per_psi = next_live_us_per_psi;
      }
      if (update_cl_ratio)
      {
        cl_inj_us_per_psi = next_cl_us_per_psi;
        cl_baseline_learned = next_cl_learned;
      }
      if (update_cl_ve)
      {
        for (int b = 0; b < CL_VE_NUM_BINS; b++)
        {
          cl_ve_trim[b] = next_cl_ve[b];
        }
      }
      if (mark_inj_fresh)
      {
        lastInjPacketTime = rxNow;
      }
      if (add_spd)
      {
        spd_delta_pulses += delta_spd;
      }
      lastPacketTime = rxNow;
      portEXIT_CRITICAL(&dataMux);
    }
  }
  else if (msg.identifier == 0x05)
  {
    uint8_t rx_seq = msg.data[7];
    uint8_t seq_delta = 0;
    uint32_t seq_dropped = 0;
    CanSeqStatus seq_status = evaluateCanSeq(seq05, rx_seq, rxNow, FRONT_MCU_CAN_TIMEOUT_MS,
                                             seq_delta, seq_dropped);
    if (seq_status == CAN_SEQ_DUPLICATE)
    {
      portENTER_CRITICAL(&dataMux);
      can_rx_duplicate_frames++;
      portEXIT_CRITICAL(&dataMux);
      return;
    }
    checkFrontMcuReset(rxNow, false, seq_status, rx_seq);
    if (seq_status == CAN_SEQ_SYNC)
    {
      prev_05_map_valid = false;
      map_rate_psi_per_s = 0.0f;
    }

    uint16_t raw_vac_x100 = (uint16_t)(msg.data[0] | (msg.data[1] << 8));
    uint16_t raw_baro_x100 = (uint16_t)(msg.data[2] | (msg.data[3] << 8));
    uint16_t rx_map_adc = (uint16_t)(msg.data[4] | (msg.data[5] << 8));
    bool rx_map_fault = (msg.data[6] != 0);

    float parsed_vac = (float)raw_vac_x100 / 100.0f;
    if (parsed_vac > 15.0f)
      parsed_vac = 15.0f;
    float parsed_baro = (float)raw_baro_x100 / 100.0f;
    bool baro_in_range = (!rx_map_fault && parsed_baro >= 8.0f && parsed_baro <= 16.5f);

    float eff_baro = baro_in_range ? parsed_baro
                                   : (isBaroValid(baro_psi) ? baro_psi : DEFAULT_BARO_PSI);
    uint16_t cur_rpm = rpm;
    if (!rx_map_fault && cur_rpm > 0 && eff_baro >= 8.0f && eff_baro <= 16.5f)
    {
      float cur_map = eff_baro - parsed_vac;
      if (prev_05_map_valid && (seq_status == CAN_SEQ_OK || seq_status == CAN_SEQ_DROPPED))
      {
        uint32_t dt_ms = (uint32_t)seq_delta * CAN_05_INTERVAL_MS;
        if (dt_ms <= CAN_05_MAX_RATE_DT_MS)
        {
          float inst_rate = (cur_map - prev_05_map_psi) / ((float)dt_ms * 0.001f);
          float alpha = (seq_delta == 1) ? 0.25f : (1.0f - powf(0.75f, (float)seq_delta));
          map_rate_psi_per_s = alpha * inst_rate + (1.0f - alpha) * map_rate_psi_per_s;
        }
        else
        {
          map_rate_psi_per_s = 0.0f;
        }
      }
      prev_05_map_psi = cur_map;
      prev_05_map_valid = true;
    }
    else
    {
      prev_05_map_valid = false;
      prev_05_map_psi = 0.0f;
      map_rate_psi_per_s = 0.0f;
    }

    if (fabsf(map_rate_psi_per_s) > CL_LEARN_MAX_MAP_RATE_PSI_S)
    {
      cl_learn_steady_since_ms = 0;
    }

    portENTER_CRITICAL(&dataMux);
    map_sensor_fault = rx_map_fault;
    front_map_adc = rx_map_adc;
    vacuum_psi = (!rx_map_fault && rpm > 0) ? parsed_vac : 0.0f;
    if (baro_in_range)
    {
      baro_psi = parsed_baro;
    }
    else if (!rx_map_fault && !isBaroValid(baro_psi))
    {
      baro_psi = DEFAULT_BARO_PSI;
    }
    can_rx_dropped_frames += seq_dropped;
    lastVacPacketTime = rxNow;
    lastPacketTime = rxNow;
    portEXIT_CRITICAL(&dataMux);
  }
  else if (msg.identifier == 0x06)
  {
    uint8_t rx_seq = msg.data[7];
    uint8_t seq_delta = 0;
    uint32_t seq_dropped = 0;
    CanSeqStatus seq_status = evaluateCanSeq(seq06, rx_seq, rxNow, FRONT_MCU_TIMEOUT_MS,
                                             seq_delta, seq_dropped);
    if (seq_status == CAN_SEQ_DUPLICATE)
    {
      portENTER_CRITICAL(&dataMux);
      can_rx_duplicate_frames++;
      portEXIT_CRITICAL(&dataMux);
      return;
    }
    checkFrontMcuReset(rxNow, true, seq_status, rx_seq);

    uint16_t rx_raw2 = (uint16_t)(msg.data[0] | (msg.data[1] << 8));
    int16_t rx_temp = (int16_t)rawAdcToTempC(rx_raw2);
    uint8_t rx_oil = msg.data[2] ? 1 : 0;
    uint8_t rx_ac = msg.data[3] ? 1 : 0;
    uint8_t rx_fan_duty = msg.data[4];

    portENTER_CRITICAL(&dataMux);
    temp_out = rx_temp;
    front_temp_adc = rx_raw2;
    oil_level_t = rx_oil;
    ac_switch_state = rx_ac;
    front_fan_duty = rx_fan_duty;
    can_rx_dropped_frames += seq_dropped;
    lastEnvPacketTime = rxNow;
    lastPacketTime = rxNow;
    portEXIT_CRITICAL(&dataMux);
  }
}

static void canRxTask(void *pvParameters)
{
  (void)pvParameters;
  esp_task_wdt_add(NULL);

  // Install TWAI driver FROM Core 0 so esp_intr_alloc binds TWAI hardware interrupts to Core 0
  // (completely isolated from Core 1's composite video DMA/DAC scanline interrupts).
  if (!canBegin())
  {
    Serial.println("[CAN] TWAI driver start failed - will retry in CanRxTask");
  }

  bool wasCanActive = false;
  twai_message_t rxMsg;
  for (;;)
  {
    if (!canRxTaskRunning)
    {
      esp_task_wdt_delete(NULL);
      portENTER_CRITICAL(&dataMux);
      canRxTaskHandle = NULL;
      portEXIT_CRITICAL(&dataMux);
      vTaskDelete(NULL);
    }

    if (canInstalled)
    {
      // Block up to 20 ms waiting on TWAI RX queue: 0% CPU while idle, wakes within
      // microseconds of frame arrival so Core 0's regulatorTask always sees fresh telemetry.
      if (twai_receive(&rxMsg, pdMS_TO_TICKS(20)) == ESP_OK)
      {
        int drained = 1;
        processCanFrame(rxMsg, millis());
        for (int i = 1; i < CAN_RX_DRAIN_MAX; i++)
        {
          if (!canRxTaskRunning || twai_receive(&rxMsg, 0) != ESP_OK)
            break;
          processCanFrame(rxMsg, millis());
          drained++;
        }
        if (drained >= CAN_RX_DRAIN_MAX)
        {
          // Yield briefly under CAN flood so regulatorTask on Core 0 is never starved
          vTaskDelay(1);
        }
      }
    }
    else
    {
      vTaskDelay(pdMS_TO_TICKS(20));
    }

    unsigned long nowMs = millis();

    // Clear Front MCU live telemetry immediately when leaving POS2/driving (Front MCU loses
    // Terminal 15 power in SLEEP/STANDBY/ACC) and zero fast motion/injector states on CAN timeout.
    bool fastTimedOut = false;
    bool vacTimedOut = false;
    portENTER_CRITICAL(&dataMux);
    bool canActive = isCanActiveState(currentState);
    if (wasCanActive && !canActive)
    {
      lastPacketTime = 0;
      lastFastPacketTime = 0;
      lastVacPacketTime = 0;
      lastEnvPacketTime = 0;
      lastInjPacketTime = 0;
      temp_out = 40;
      front_temp_adc = 0;
      rpm = 0;
      spd_t = 0;
      oil_level_t = 0;
      ac_switch_state = 0;
      front_fan_duty = 0;
      th_switch_state = 1;
      map_sensor_fault = false;
      front_map_adc = 0;
      vacuum_psi = 0.0f;
      injector_state = 0;
      dfco_cut_state = 0;
      eco_cut_state = 0;
      live_inj_duty_cycle = 0.0f;
      live_net_pulse_us = 2000.0f;
      live_inj_us_per_psi = cl_inj_us_per_psi;
    }
    else
    {
      if (!isCanPacketFresh(nowMs, lastFastPacketTime, FRONT_MCU_CAN_TIMEOUT_MS))
      {
        rpm = 0;
        spd_t = 0;
        injector_state = 0;
        dfco_cut_state = 0;
        eco_cut_state = 0;
        live_inj_duty_cycle = 0.0f;
        live_net_pulse_us = 2000.0f;
        live_inj_us_per_psi = cl_inj_us_per_psi;
        fastTimedOut = true;
      }
      if (!isCanPacketFresh(nowMs, lastInjPacketTime, FRONT_MCU_CAN_TIMEOUT_MS))
      {
        live_inj_duty_cycle = 0.0f;
        live_net_pulse_us = 2000.0f;
        live_inj_us_per_psi = cl_inj_us_per_psi;
      }
      if (!isCanPacketFresh(nowMs, lastVacPacketTime, FRONT_MCU_CAN_TIMEOUT_MS))
      {
        vacuum_psi = 0.0f;
        front_map_adc = 0;
        live_inj_us_per_psi = cl_inj_us_per_psi;
        vacTimedOut = true;
      }
      if (!isCanPacketFresh(nowMs, lastEnvPacketTime, FRONT_MCU_TIMEOUT_MS))
      {
        temp_out = 40;
        front_temp_adc = 0;
        oil_level_t = 0;
        ac_switch_state = 0;
        front_fan_duty = 0;
      }
    }
    portEXIT_CRITICAL(&dataMux);

    if (wasCanActive && !canActive)
    {
      // Reset counter sync so the Front MCU's next power-up in POS2 syncs cleanly from frame #1
      seq02 = {};
      seq05 = {};
      seq06 = {};
      prev_02_rpm = 0;
      prev_02_eco_cut = 0;
      established_02_frames = 0;
      established_06_frames = 0;
      front_mcu_established = false;
      reset_cand_fast_ms = 0;
      reset_cand_fast_sync = false;
      reset_cand_06_ms = 0;
      reset_cand_06_sync = false;
      inj_04_synced = false;
      prev_05_map_psi = 0.0f;
      prev_05_map_valid = false;
      map_rate_psi_per_s = 0.0f;
      cl_session_learn_samples = 0;
      cl_learn_steady_since_ms = 0;
      if (!cl_baseline_learned)
      {
        cl_init_learn_samples = 0;
      }
      clearInjHistory();
    }
    else
    {
      if (fastTimedOut)
      {
        prev_02_rpm = 0;
        prev_02_eco_cut = 0;
      }
      if (vacTimedOut)
      {
        prev_05_map_valid = false;
        prev_05_map_psi = 0.0f;
        map_rate_psi_per_s = 0.0f;
      }
    }
    wasCanActive = canActive;

    checkCanErrors(nowMs);
    esp_task_wdt_reset();
  }
}

void startCanRxTask()
{
  ensureCanMutex();
  if (canRxTaskHandle != NULL)
    return;

  canRxTaskRunning = true;
  xTaskCreatePinnedToCore(
      canRxTask,
      "CanRxTask",
      3072,
      nullptr,
      configMAX_PRIORITIES - 2, // Equal to RegulatorTask; yields under flood so Core 0 never starves
      &canRxTaskHandle,
      0); // Pin to Core 0 alongside RegulatorTask
}

void stopCanRxTask()
{
  if (canRxTaskHandle != NULL)
  {
    canRxTaskRunning = false;
    for (int timeout = 0; timeout < 100; timeout++)
    {
      esp_task_wdt_reset();
      taskYIELD();
      vTaskDelay(pdMS_TO_TICKS(5));
      if (canRxTaskHandle == NULL)
        break;
    }
    portENTER_CRITICAL(&dataMux);
    TaskHandle_t h = canRxTaskHandle;
    canRxTaskHandle = NULL;
    portEXIT_CRITICAL(&dataMux);
    if (h != NULL)
    {
      esp_task_wdt_delete(h);
      vTaskDelete(h);
    }
  }
}
