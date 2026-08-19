/*
 * Copyright 2012-2019, 2022-2023 NXP
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
#include <sys/stat.h>

#include <atomic>
#include <bitset>
#include <format>
#include <limits>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <cutils/properties.h>

#include "phNxpConfig.h"
#include "phNxpLog.h"
#include "phNxpUciHal.h"
#include "phNxpUciHal_ext.h"
#include "phNxpUciHal_utils.h"
#include "phTmlUwb.h"
#include "phUwbCommon.h"
#include "sessionTrack.h"

/* Timeout value to wait for response from DEVICE_TYPE_SR1xx */
#define MAX_COMMAND_RETRY_COUNT           5
#define HAL_EXTNS_WRITE_RSP_TIMEOUT_MS    100
#define HAL_HW_RESET_NTF_TIMEOUT          10000 /* 10 sec wait */
#define HAL_EXTNS_WRITE_RSP_TIMEOUT_DELTA_MS 10

/******************* Global variables *****************************************/
extern phNxpUciHal_Control_t nxpucihal_ctrl;

static std::vector<uint8_t> gtx_power;

/************** HAL extension functions ***************************************/
static bool phNxpUciHal_is_retry_not_required(uint8_t uci_octet0);
static void phNxpUciHal_clear_thermal_error_status();
static void phNxpUciHal_hw_reset_ntf_timeout_cb(uint32_t timerId,
                                                void *pContext);

/******************************************************************************
 * Function         phNxpUciHal_process_ext_cmd_rsp
 *
 * Description      This function process the extension command response. It
 *                  also checks the received response to expected response.
 *
 * Returns          returns UWBSTATUS_SUCCESS if response is as expected else
 *                  returns failure.
 *
 ******************************************************************************/
tHAL_UWB_STATUS phNxpUciHal_process_ext_cmd_rsp(size_t cmd_len,
                                                const uint8_t *p_cmd) {
  if (cmd_len > UCI_MAX_DATA_LEN) {
    NXPLOG_UCIHAL_E("Packet size is too big to send: %zu.", cmd_len);
    return UWBSTATUS_FAILED;
  }
  if (cmd_len < 1) {
    return UWBSTATUS_FAILED;
  }

  // PBF=1 or DATA packet: don't check RSP
  // upper-layer should handle the case of UWBSTATUS_COMMAND_RETRANSMIT && isRetryNotRequired
  if (phNxpUciHal_is_retry_not_required(p_cmd[0]) ||
      cmd_len < UCI_MSG_HDR_SIZE) {

    return phTmlUwb_Write(p_cmd, cmd_len);
  }

  const uint8_t mt = (p_cmd[0] & UCI_MT_MASK) >> UCI_MT_SHIFT;
  uint8_t gid = p_cmd[0] & UCI_GID_MASK;
  uint8_t oid = p_cmd[1] & UCI_OID_MASK;

  tHAL_UWB_STATUS status = UWBSTATUS_FAILED;
  int nr_retries = 0;
  int nr_timedout = 0;
  if (mt == UCI_MT_DATA) {
    nxpucihal_ctrl.isLastDataMsgSnd = true;
    gid = UCI_GID_SESSION_CONTROL;
    oid = UCI_MSG_SESSION_DATA_CREDIT_NTF;
  }
  while(nr_retries < MAX_COMMAND_RETRY_COUNT) {
    nxpucihal_ctrl.cmdrsp.StartCmd(gid, oid);
    status = phTmlUwb_Write(p_cmd, cmd_len);

    if (status != UWBSTATUS_SUCCESS) {
      NXPLOG_UCIHAL_D("phNxpUciHal_write failed for hal ext");
      nxpucihal_ctrl.cmdrsp.Cancel();
      return status;
    }

    // Wait for rsp
    status = nxpucihal_ctrl.cmdrsp.Wait(
      HAL_EXTNS_WRITE_RSP_TIMEOUT_MS +
      nr_retries * HAL_EXTNS_WRITE_RSP_TIMEOUT_DELTA_MS
    );

    if (status == UWBSTATUS_RESPONSE_TIMEOUT) {
      nr_timedout++;
      nr_retries++;
    } else if (status == UWBSTATUS_COMMAND_RETRANSMIT) {
      nr_retries++;
    } else {
      break;
    }
  }

  if (nr_retries >= MAX_COMMAND_RETRY_COUNT) {
    NXPLOG_UCIHAL_E("Failed to process cmd/rsp 0x%x", status);
    phNxpUciHal_send_dev_error_status_ntf();
    return UWBSTATUS_FAILED;
  }

  if (nr_timedout > 0) {
    NXPLOG_UCIHAL_E("Warning: CMD/RSP retried %d times (timeout:%d)\n",
                    nr_retries, nr_timedout);
  }

  return status;
}

/******************************************************************************
 * Function         phNxpUciHal_send_ext_cmd
 *
 * Description      This function send the extension command to UWBC. No
 *                  response is checked by this function but it waits for
 *                  the response to come.
 *
 * Returns          Returns UWBSTATUS_SUCCESS if sending cmd is successful and
 *                  response is received.
 *
 ******************************************************************************/
tHAL_UWB_STATUS phNxpUciHal_send_ext_cmd(size_t cmd_len, const uint8_t* p_cmd) {
  if (cmd_len >= UCI_MAX_DATA_LEN) {
    return UWBSTATUS_FAILED;
  }

  HAL_ENABLE_EXT();
  tHAL_UWB_STATUS status = phNxpUciHal_process_ext_cmd_rsp(cmd_len, p_cmd);
  HAL_DISABLE_EXT();

  return status;
}

/******************************************************************************
 * Function         phNxpUciHal_set_board_config
 *
 * Description      This function is called to set the board varaint config
 * Returns          return 0 on success and -1 on fail, On success
 *                  update the acutual state of operation in arg pointer
 *
 ******************************************************************************/
tHAL_UWB_STATUS phNxpUciHal_set_board_config() {
  uint8_t buffer[6] = {0x2E,0x00,0x00,0x02,0x01,0x01};

  uint8_t boardConfig = NxpConfig_GetNum<uint8_t>(NAME_UWB_BOARD_VARIANT_CONFIG).value_or(0);
  uint8_t boardVersion = NxpConfig_GetNum<uint8_t>(NAME_UWB_BOARD_VARIANT_VERSION).value_or(0);

  NXPLOG_UCIHAL_D("Board variant config: config=0x%x, version=0x%x", boardConfig, boardVersion);

  buffer[4] = boardConfig;
  buffer[5] = boardVersion;

  return phNxpUciHal_send_ext_cmd(sizeof(buffer), buffer);
}

/******************************************************************************
 * Function         phNxpUciHal_control_low_power
 *
 * Description      Turn on/off FIRA DevConf LOW_POWER_MODE(0x1)
 *
 * Returns          UWBSTATUS_SUCCESS if success
 *
 ******************************************************************************/
tHAL_UWB_STATUS phNxpUciHal_control_low_power(bool enabled)
{
  // Disables LOW_POWER_MODE at hw-init stage.
  // This should be re-enabled at the end of this function.
  uint8_t buffer[] = {0x20, 0x04, 0x00, 0x04, 0x01, 0x01, 0x01, static_cast<uint8_t>(enabled ? 0x01 : 0x00)};
  return phNxpUciHal_send_ext_cmd(sizeof(buffer), buffer);
}

/*******************************************************************************
**
** Function         phNxpUciHal_process_ext_rsp
**
** Description      Process extension function response
**
** Returns          UWBSTATUS_SUCCESS if success
**
*******************************************************************************/
tHAL_UWB_STATUS phNxpUciHal_process_ext_rsp(size_t rsp_len, uint8_t* p_buff){
  tHAL_UWB_STATUS status;
  int NumOfTlv, index;
  uint8_t paramId, extParamId, IdStatus;
  index = UCI_NTF_PAYLOAD_OFFSET; // index for payload start
  status = p_buff[index++];
  if(status  == UCI_STATUS_OK){
    NXPLOG_UCIHAL_D("%s: status success %d", __func__, status);
    return UWBSTATUS_SUCCESS;
  }
  NumOfTlv = p_buff[index++];
  while (index < rsp_len) {
      paramId = p_buff[index++];
      if(paramId == EXTENDED_DEVICE_CONFIG_ID) {
        extParamId = p_buff[index++];
        IdStatus = p_buff[index++];

        switch(extParamId) {
          case UCI_EXT_PARAM_DELAY_CALIBRATION_VALUE:
          case UCI_EXT_PARAM_AOA_CALIBRATION_CTRL:
          case UCI_EXT_PARAM_DPD_WAKEUP_SRC:
          case UCI_EXT_PARAM_WTX_COUNT_CONFIG:
          case UCI_EXT_PARAM_DPD_ENTRY_TIMEOUT:
          case UCI_EXT_PARAM_WIFI_COEX_FEATURE:
          case UCI_EXT_PARAM_TX_BASE_BAND_CONFIG:
          case UCI_EXT_PARAM_DDFS_TONE_CONFIG:
          case UCI_EXT_PARAM_TX_PULSE_SHAPE_CONFIG:
          case UCI_EXT_PARAM_CLK_CONFIG_CTRL:
            if(IdStatus == UCI_STATUS_FEATURE_NOT_SUPPORTED){
              NXPLOG_UCIHAL_E("%s: Vendor config param: %x %x is Not Supported", __func__, paramId, extParamId);
              status = UWBSTATUS_SUCCESS;
            } else {
              status = UWBSTATUS_FAILED;
              return status;
            }
            break;
          default:
            NXPLOG_UCIHAL_D("%s: Vendor param ID: %x", __func__, extParamId);
            break;
        }
      } else {
        IdStatus = p_buff[index++];
        switch(paramId) {
          case UCI_PARAM_ID_LOW_POWER_MODE:
            if(IdStatus == UCI_STATUS_FEATURE_NOT_SUPPORTED){
              NXPLOG_UCIHAL_E("%s: Generic config param: %x is Not Supported", __func__, paramId);
              status = UWBSTATUS_SUCCESS;
            } else {
              status = UWBSTATUS_FAILED;
              return status;
            }
            break;
          default:
            NXPLOG_UCIHAL_D("%s: Generic param ID: %x", __func__, paramId);
            break;
        }
      }
    }
 NXPLOG_UCIHAL_D("%s: exit %d", __func__, status);
 return status;
}

/*******************************************************************************
 * Function      phNxpUciHal_resetRuntimeSettings
 *
 * Description   reset per-country code settigs to default
 *
 *******************************************************************************/
static void phNxpUciHal_resetRuntimeSettings(void)
{
  phNxpUciHal_Runtime_Settings_t *rt_set = &nxpucihal_ctrl.rt_settings;
  rt_set->uwb_enable = true;
  rt_set->restricted_channel_mask = 0;
  rt_set->tx_power_offset = 0;

  // Invalidate cached DevCaps
  nxpucihal_ctrl.isDevCapsCached = false;
}

/*******************************************************************************
 * Function      phNxpUciHal_applyCountryCaps
 *
 * Description   Update runtime settings with given COUNTRY_CODE_CAPS byte array
 *
 * Returns       void
 *
 *******************************************************************************/
static void phNxpUciHal_applyCountryCaps(const char country_code[2],
    const uint8_t *cc_resp, uint32_t cc_resp_len)
{
  phNxpUciHal_Runtime_Settings_t *rt_set = &nxpucihal_ctrl.rt_settings;

  uint16_t idx = 1; // first byte = number countries
  bool country_code_found = false;

  while (idx < cc_resp_len) {
    uint8_t tag = cc_resp[idx++];
    uint8_t len = cc_resp[idx++];

    if (country_code_found) {
      switch (tag) {
      case UWB_ENABLE_TAG:
        if (len == 1) {
          rt_set->uwb_enable = cc_resp[idx];
          NXPLOG_UCIHAL_D("CountryCaps uwb_enable = %u", cc_resp[idx]);
        }
        break;
      case CHANNEL_5_TAG:
        if (len == 1 && !cc_resp[idx]) {
          rt_set->restricted_channel_mask |= 1<< 5;
          NXPLOG_UCIHAL_D("CountryCaps channel 5 support = %u", cc_resp[idx]);
        }
        break;
      case CHANNEL_9_TAG:
        if (len == 1 && !cc_resp[idx]) {
          rt_set->restricted_channel_mask |= 1<< 9;
          NXPLOG_UCIHAL_D("CountryCaps channel 9 support = %u", cc_resp[idx]);
        }
        break;
      case TX_POWER_TAG:
        if (len == 2) {
          rt_set->tx_power_offset = (short)((cc_resp[idx + 0]) | (((cc_resp[idx + 1]) << RMS_TX_POWER_SHIFT) & 0xFF00));
          NXPLOG_UCIHAL_D("CountryCaps tx_power_offset = %d", rt_set->tx_power_offset);
        }
        break;
      default:
        break;
      }
    }
    if (tag == COUNTRY_CODE_TAG) {
      country_code_found = (cc_resp[idx + 0] == country_code[0]) && (cc_resp[idx + 1] == country_code[1]);
    }
    idx += len;
  }
}

/*******************************************************************************
 * Function      phNxpUciHal_is_retry_not_required
 *
 * Description   UCI command retry check
 *
 * Returns       true/false
 *
 *******************************************************************************/
static bool phNxpUciHal_is_retry_not_required(uint8_t uci_octet0) {
  bool isRetryNotRequired = false, isChained_cmd = false;
  isChained_cmd = (bool)((uci_octet0 & UCI_PBF_ST_CONT) >> UCI_PBF_SHIFT);
  isRetryNotRequired = isChained_cmd;
  return isRetryNotRequired;
}

// TODO: remove this out
/******************************************************************************
 * Function         CountryCodeCapsGenTxPowerPacket
 *
 * Description      Saves the received calibration command from upper-layer
 *                  to gtx_power[] and applies tx_power_offset to it.
 *
 * Returns          true if packet has been updated
 *
 ******************************************************************************/
static void CountryCodeCapsGenTxPowerPacket(const uint8_t* p_data, size_t data_len)
{
  phNxpUciHal_Runtime_Settings_t *rt_set = &nxpucihal_ctrl.rt_settings;

  if (rt_set->tx_power_offset == 0)
    return;

  // Remembers the calibration command sent by upper-layer.
  gtx_power = std::move(std::vector<uint8_t> {p_data, p_data + data_len});
  size_t gtx_power_len = gtx_power.size();
  uint8_t index = UCI_MSG_HDR_SIZE + 2;  // channel + Tag

  // Length
  if (index > gtx_power_len) {
    NXPLOG_UCIHAL_E("Upper-layer calibration command for tx_power is invalid.");
    gtx_power.clear();
    return;
  }
  if (!gtx_power[index] || (gtx_power[index] + index) > gtx_power_len) {
    NXPLOG_UCIHAL_E("Upper-layer calibration command for tx_power is invalid.");
    gtx_power.clear();
    return;
  }
  index++;

  // Value[0] = Number of antennas
  uint8_t num_of_antennas = gtx_power[index++];

  while (num_of_antennas--) {
    // each entry = { antenna-id(1) + peak_tx(2) + id_rms(2) }
    if ((index + 5) < gtx_power_len) {
      NXPLOG_UCIHAL_E("Upper-layer calibration command for tx_power is invalid.");
      gtx_power.clear();
      return;
    }

    index += 3; // antenna Id(1) + Peak Tx(2)

    // Adjust id_rms part
    long tx_power_long = gtx_power[index]  | ((gtx_power[index + 1] << RMS_TX_POWER_SHIFT) & 0xFF00);
    tx_power_long += rt_set->tx_power_offset;

    if (tx_power_long < 0)
      tx_power_long = 0;

    uint16_t tx_power_u16 = (uint16_t)tx_power_long;
    gtx_power[index++] = tx_power_u16 & 0xff;
    gtx_power[index++] = tx_power_u16 >> RMS_TX_POWER_SHIFT;
  }
  NXPLOG_UCIHAL_D("Vendor specific calibration command received and patched.");
}

// TODO: remove this out
/*******************************************************************************
 * Function     phNxpUciHal_handle_set_calibration
 *
 * Description  Remembers SET_VENDOR_SET_CALIBRATION_CMD packet
 *
 * Returns      void
 *
 *******************************************************************************/
void phNxpUciHal_handle_set_calibration(const uint8_t *p_data, size_t data_len)
{
  // Only saves the SET_CALIBRATION_CMD from upper-layer
  if (nxpucihal_ctrl.hal_ext_enabled) {
    return;
  }

  // SET_DEVICE_CALIBRATION_CMD Packet format: Channel(1) + TLV
  if (data_len < 6) {
    return;
  }
  const uint8_t channel = p_data[UCI_MSG_HDR_SIZE + 0];
  const uint8_t tag = p_data[UCI_MSG_HDR_SIZE + 1];
  if (tag != NXP_PARAM_ID_TX_POWER_PER_ANTENNA) {
    return;
  }

  phNxpUciHal_Runtime_Settings_t *rt_set = &nxpucihal_ctrl.rt_settings;

  // RMS Tx power -> Octet [4, 5] in calib data
  NXPLOG_UCIHAL_D("phNxpUciHal_handle_set_calibration channel=%u tx_power_offset=%d", channel, rt_set->tx_power_offset);

  // Saves the received calibration packet and patches it with
  // tx_power_offset provided by COUNTRY_CODE_CAPS.
  CountryCodeCapsGenTxPowerPacket(p_data, data_len);
}

/******************************************************************************
 * Function         CountryCodeCapsApplyTxPower
 *
 * Description      This function sets the TX power from COUNTRY_CODE_CAPS
 *
 * Returns          false if no tx_power_offset or no Upper-layer Calibration cmd was given
 *                  true if it was successfully applied.
 *
 ******************************************************************************/
static bool CountryCodeCapsApplyTxPower(void)
{
  if (gtx_power.empty())
    return false;

  tHAL_UWB_STATUS status = phNxpUciHal_send_ext_cmd(gtx_power.size(), gtx_power.data());
  if (status != UWBSTATUS_SUCCESS) {
      NXPLOG_UCIHAL_D("%s: send failed", __func__);
  }

  gtx_power.clear();

  return true;
}

static void extcal_do_xtal(void)
{
  // RF_CLK_ACCURACY_CALIB (otp supported)
  // parameters: cal.otp.xtal=0|1, cal.xtal=X
  constexpr std::string_view kConfKeyOtp = "cal.otp.xtal";  // as-if, safe to use data() for c-string.
  constexpr std::string_view kConfKeyXtal = "cal.xtal";

  uint8_t xtal_data[32];
  size_t xtal_data_len = 0;
  bool xtal_otp_provided = false;

  // Reads xtal calibration from OTP.
  bool use_otp_xtal = NxpConfig_GetBool(kConfKeyOtp).value_or(false);
  if (use_otp_xtal) {
    tHAL_UWB_STATUS status = nxpucihal_ctrl.uwb_chip->read_otp(
      EXTCAL_PARAM_CLK_ACCURACY, xtal_data, sizeof(xtal_data), &xtal_data_len);
    xtal_otp_provided = status == UWBSTATUS_SUCCESS && xtal_data_len > 0;
  }

  // Reads xtal calibration from configuration file.
  if (!xtal_otp_provided) {
    if (use_otp_xtal) {
      NXPLOG_UCIHAL_W("%s is set but cannot read it from otp, fallback to config.", kConfKeyOtp.data());
    }
    size_t retlen = 0;
    auto res = NxpConfig_GetByteArray(kConfKeyXtal);
    if (!res.has_value()) {
      NXPLOG_UCIHAL_E("Failed to get clock calibration data: %s is not provided.", kConfKeyXtal.data());
      return;
    }
    std::span<const uint8_t> data = *res;
    if (data.empty() || data.size() > sizeof(xtal_data)) {
      NXPLOG_UCIHAL_E("Failed to get clock calibration data: cannot parse %s", kConfKeyXtal.data());
      return;
    }
    memcpy(xtal_data, data.data(), data.size());
    xtal_data_len = data.size();
  }

  NXPLOG_UCIHAL_D("Apply CLK_ACCURARY (len=%zu, from-otp=%c)", xtal_data_len, xtal_otp_provided ? 'y' : 'n');

  tHAL_UWB_STATUS ret =
    nxpucihal_ctrl.uwb_chip->apply_calibration(
      EXTCAL_PARAM_CLK_ACCURACY, 0, xtal_data, xtal_data_len);
  if (ret != UWBSTATUS_SUCCESS) {
    NXPLOG_UCIHAL_E("Failed to apply CLK_ACCURACY.");
  }
}

// Returns a pair of limit values <lower limit, upper limit>
static std::pair<uint16_t, uint16_t> extcal_get_ant_delay_limits(uint8_t ant_id, uint8_t ch)
{
  constexpr uint16_t def_lower_limit = std::numeric_limits<uint16_t>::min();
  constexpr uint16_t def_upper_limit = std::numeric_limits<uint16_t>::max();

  const std::string key_lower_limit = std::format("cal.ant{}.ch{}.ant_delay.lower_limit", ant_id, ch);
  const std::string key_upper_limit = std::format("cal.ant{}.ch{}.ant_delay.upper_limit", ant_id, ch);

  uint16_t lower_limit = NxpConfig_GetNum<uint16_t>(
    key_lower_limit, /*include_factory=*/false).value_or(def_lower_limit);
  uint16_t upper_limit = NxpConfig_GetNum<uint16_t>(
    key_upper_limit, /*include_factory=*/false).value_or(def_upper_limit);

  return std::make_pair(lower_limit, upper_limit);
}

static void extcal_do_ant_delay_ch(const std::bitset<8> rx_antenna_mask, uint8_t ch)
{
  std::vector<uint8_t> entries;
  uint8_t n_entries = 0;

  for (auto i = 0; i < rx_antenna_mask.size(); i++) {
    if (!rx_antenna_mask.test(i)) { continue; }

    const uint8_t ant_id = i + 1;

    const std::string key_ant_delay = std::format("cal.ant{}.ch{}.ant_delay", ant_id, ch);
    const std::string key_force_version = key_ant_delay + ".force_version";

    std::optional<uint16_t> delay_value;

    // 1) try cal.ant{N}.ch{N}.ant_delay.force_value.{N}
    std::optional<uint16_t> force_version = NxpConfig_GetNum<uint16_t>(key_force_version);
    if (force_version.has_value()) {
      const std::string key_force_value = key_ant_delay + std::format(".force_value.{}", *force_version);
      delay_value = NxpConfig_GetNum<uint16_t>(key_force_value);
      if (delay_value.has_value()) {
        NXPLOG_UCIHAL_D("Apply RX_ANT_DELAY_CALIB %s = %u", key_force_value.c_str(), *delay_value);
      }
    }

    // 2) try cal.ant{N}.ch{N}.ant_delay
    if (!delay_value.has_value()) {
      delay_value = NxpConfig_GetNum<uint16_t>(key_ant_delay);
      if (delay_value.has_value()) {
        NXPLOG_UCIHAL_D("Apply RX_ANT_DELAY_CALIB: %s = %u", key_ant_delay.c_str(), *delay_value);
      }
    }

    if (!delay_value.has_value()) {
      NXPLOG_UCIHAL_V("%s was not provided from configuration files.", key_ant_delay.c_str());
      return;
    }

    // clamping
    uint16_t clamped_delay = *delay_value;
    std::pair<uint16_t, uint16_t> limits = extcal_get_ant_delay_limits(ant_id, ch);
    if (clamped_delay < limits.first) { clamped_delay = limits.first; }
    if (clamped_delay > limits.second) { clamped_delay = limits.second; }

    if (clamped_delay != delay_value) {
      NXPLOG_UCIHAL_W("Clamping %s to %u", key_ant_delay.c_str(), clamped_delay);
    }

    entries.push_back(ant_id);
    // Little Endian
    entries.push_back(clamped_delay & 0xff);
    entries.push_back(clamped_delay >> 8);
    n_entries++;
  }

  if (!n_entries) { return; }

  entries.insert(entries.begin(), n_entries);
  tHAL_UWB_STATUS ret = nxpucihal_ctrl.uwb_chip->apply_calibration(EXTCAL_PARAM_RX_ANT_DELAY, ch, entries.data(), entries.size());
  if (ret != UWBSTATUS_SUCCESS) {
    // TODO: halt the chip when this failed.
    NXPLOG_UCIHAL_E("Failed to apply RX_ANT_DELAY for channel %u", ch);
  }
}

static void extcal_do_ant_delay(void)
{
  const std::bitset<8> rx_antenna_mask(nxpucihal_ctrl.cal_rx_antenna_mask);
  if (rx_antenna_mask.none()) {
    NXPLOG_UCIHAL_E("No rx_antenna_mask defined by configuration file. Please check your configurations files (and HAL codes).")
    return;
  }

  const uint8_t *cal_channels = NULL;
  uint8_t nr_cal_channels = 0;
  nxpucihal_ctrl.uwb_chip->get_supported_channels(&cal_channels, &nr_cal_channels);

  // RX_ANT_DELAY_CALIB
  // parameter: cal.ant<N>.ch<N>.ant_delay=X
  // N(1) + N * {AntennaID(1), Rxdelay(Q14.2)}
  for (int i = 0; i < nr_cal_channels; i++) {
    extcal_do_ant_delay_ch(rx_antenna_mask, cal_channels[i]);
  }
}

static void extcal_do_tx_power(void)
{
  std::bitset<8> tx_antenna_mask(nxpucihal_ctrl.cal_tx_antenna_mask);
  const uint8_t n_tx_antennas = tx_antenna_mask.size();

  const uint8_t *cal_channels = NULL;
  uint8_t nr_cal_channels = 0;
  nxpucihal_ctrl.uwb_chip->get_supported_channels(&cal_channels, &nr_cal_channels);

  // TX_POWER
  // parameter: cal.ant<N>.ch<N>.tx_power={...}
  if (n_tx_antennas) {
    for (int i = 0; i < nr_cal_channels; i++) {
      uint8_t ch = cal_channels[i];
      std::vector<uint8_t> entries;
      uint8_t n_entries = 0;

      for (auto i = 0; i < n_tx_antennas; i++) {
        if (!tx_antenna_mask[i])
          continue;

        const uint8_t ant_id = i + 1;

        std::string key = std::format("cal.ant{}.ch{}.tx_power", ant_id, ch);
        std::optional<std::span<const uint8_t>> res = NxpConfig_GetByteArray(key);
        if (!res.has_value()) {
          continue;
        }
        std::span<const uint8_t> pkt = *res;
        NXPLOG_UCIHAL_D("Apply TX_POWER: %s = { %zu bytes }", key.c_str(), (*res).size());
        entries.push_back(ant_id);
        entries.insert(entries.end(), pkt.begin(), pkt.end());
        n_entries++;
      }

      if (!n_entries)
        continue;

      entries.insert(entries.begin(), n_entries);
      tHAL_UWB_STATUS ret = nxpucihal_ctrl.uwb_chip->apply_calibration(EXTCAL_PARAM_TX_POWER, ch, entries.data(), entries.size());
      if (ret != UWBSTATUS_SUCCESS) {
        NXPLOG_UCIHAL_E("Failed to apply TX_POWER for channel %u", ch);
      }
    }
  }
}

static void extcal_do_tx_pulse_shape(void)
{
  std::optional<std::span<const uint8_t>> res = NxpConfig_GetByteArray("cal.tx_pulse_shape");
  if (res.has_value()) {
      NXPLOG_UCIHAL_D("Apply TX_PULSE_SHAPE: data = { %zu bytes }", (*res).size());

      tHAL_UWB_STATUS ret = nxpucihal_ctrl.uwb_chip->apply_calibration(
        EXTCAL_PARAM_TX_PULSE_SHAPE, /*ch=*/0, (*res).data(), (*res).size());
      if (ret != UWBSTATUS_SUCCESS) {
        NXPLOG_UCIHAL_E("Failed to apply TX_PULSE_SHAPE.");
      }
  }
}

static void extcal_do_tx_base_band(void)
{
  // TX_BASE_BAND_CONTROL, DDFS_TONE_CONFIG
  // parameters: cal.ddfs_enable=1|0, cal.dc_suppress=1|0, ddfs_tone_config={...}
  bool ddfs_enable = NxpConfig_GetBool("cal.ddfs_enable").value_or(false);
  bool dc_suppress = NxpConfig_GetBool("cal.dc_suppress").value_or(false);

  // DDFS_TONE_CONFIG
  if (ddfs_enable) {
    std::optional<std::span<const uint8_t>> ddfs_tone = NxpConfig_GetByteArray("cal.ddfs_tone_config");
    if (!ddfs_tone.has_value()) {
      NXPLOG_UCIHAL_E("cal.ddfs_tone_config is not supplied while cal.ddfs_enable=1, ddfs was not enabled.");
      ddfs_enable = 0;
    } else {
      NXPLOG_UCIHAL_D("Apply DDFS_TONE_CONFIG: ddfs_tone_config = { %zu bytes }", (*ddfs_tone).size());

      tHAL_UWB_STATUS ret = nxpucihal_ctrl.uwb_chip->apply_calibration(EXTCAL_PARAM_DDFS_TONE_CONFIG,
        /*ch=*/0, (*ddfs_tone).data(), (*ddfs_tone).size());
      if (ret != UWBSTATUS_SUCCESS) {
        NXPLOG_UCIHAL_E("Failed to apply DDFS_TONE_CONFIG, ddfs was not enabled.");
        ddfs_enable = 0;
      }
    }
  }

  // TX_BASE_BAND_CONTROL
  uint8_t flag = 0;
  if (ddfs_enable) { flag |= 0x01; }
  if (dc_suppress) { flag |= 0x02; }
  tHAL_UWB_STATUS ret = nxpucihal_ctrl.uwb_chip->apply_calibration(EXTCAL_PARAM_TX_BASE_BAND_CONTROL,
    /*ch=*/0, &flag, 1);
  if (ret) {
    NXPLOG_UCIHAL_E("Failed to apply TX_BASE_BAND_CONTROL");
  }
}

/******************************************************************************
 * Function         phNxpUciHal_extcal_handle_coreinit
 *
 * Description      Apply additional core device settings
 *
 * Returns          void.
 *
 ******************************************************************************/
void phNxpUciHal_extcal_handle_coreinit(void)
{
  // read rx_aantenna_mask, tx_antenna_mask
  auto res = NxpConfig_GetNum<uint8_t>("cal.rx_antenna_mask");
  if (!res.has_value()) {
    NXPLOG_UCIHAL_W("cal.tx_antenna_mask is not specified, use default value.");
  }
  nxpucihal_ctrl.cal_rx_antenna_mask = res.value_or(0x01);

  res = NxpConfig_GetNum<uint8_t>("cal.tx_antenna_mask");
  if (!res.has_value()) {
      NXPLOG_UCIHAL_W("cal.tx_antenna_mask is not specified, use default value.");
  }
  nxpucihal_ctrl.cal_tx_antenna_mask = res.value_or(0x01);

  NXPLOG_UCIHAL_D("tx_antenna_mask=0x%x, rx_antenna_mask=0x%x",
    nxpucihal_ctrl.cal_tx_antenna_mask, nxpucihal_ctrl.cal_rx_antenna_mask);

  extcal_do_xtal();
  extcal_do_ant_delay();
}

void apply_per_country_calibrations(void)
{
  // TX-POWER can be provided by
  // 1) COUNTRY_CODE_CAPS with offset values.
  // 2) Extra calibration files with absolute tx power values
  // only one should be applied if both were provided by platform
  if (!CountryCodeCapsApplyTxPower()) {
    extcal_do_tx_power();
  }

  // These are only available from extra calibration files
  extcal_do_tx_pulse_shape();
  extcal_do_tx_base_band();

}

/******************************************************************************
 * Function         phNxpUciHal_handle_set_country_code
 *
 * Description      Apply per-country settings
 *
 * Returns          void.
 *
 ******************************************************************************/
void phNxpUciHal_handle_set_country_code(const char country_code[2])
{
  NXPLOG_UCIHAL_D("Apply country code %c%c", country_code[0], country_code[1]);

  phNxpUciHal_Runtime_Settings_t *rt_set = &nxpucihal_ctrl.rt_settings;

  if (!is_valid_country_code(country_code)) {
    NXPLOG_UCIHAL_D("Country code %c%c is invalid, UWB should be disabled", country_code[0], country_code[1]);
    phNxpUciHal_resetRuntimeSettings();
    rt_set->uwb_enable = false;
  } else if (!(nxpucihal_ctrl.country_code[0] == country_code[0] &&
               nxpucihal_ctrl.country_code[1] == country_code[1])) {

    nxpucihal_ctrl.country_code[0] = country_code[0];
    nxpucihal_ctrl.country_code[1] = country_code[1];
    NxpConfig_SetCountryCode(country_code);
    phNxpUciHal_resetRuntimeSettings();

    // Load ExtraCal restrictions
    uint16_t mask = NxpConfig_GetNum<uint16_t>("cal.restricted_channels").value_or(0);
    if (mask != 0) {
      NXPLOG_UCIHAL_D("Restriction flag, restricted channel mask=0x%x", mask);
      rt_set->restricted_channel_mask = mask;
    }

    if (NxpConfig_GetBool("cal.uwb_disable").value_or(false)) {
      NXPLOG_UCIHAL_D("Restriction flag, uwb_disable set");
      rt_set->uwb_enable = 0;
    }

    // Apply COUNTRY_CODE_CAPS
    std::optional<std::span<const uint8_t>> cc_caps =
      NxpConfig_GetByteArray(NAME_NXP_UWB_COUNTRY_CODE_CAPS);
    if (cc_caps.has_value()) {
      NXPLOG_UCIHAL_D("COUNTRY_CODE_CAPS is provided.");
      phNxpUciHal_applyCountryCaps(country_code, (*cc_caps).data(), (*cc_caps).size());
    }

    // Check country code validity
    if (!is_valid_country_code(country_code) && rt_set->uwb_enable) {
      NXPLOG_UCIHAL_E("UWB is not disabled by configuration files with invalid country code %c%c,"
                      " forcing it disabled", country_code[0], country_code[1]);
      rt_set->uwb_enable = false;
    }

    // Apply per-country calibration, it's handled by SessionTrack
    SessionTrack_onCountryCodeChanged();
  } else {
    NXPLOG_UCIHAL_D("Country code %c%c: not changed, keep same configuration.",
                    country_code[0], country_code[1]);
  }

  // send country code response to upper layer
  if (rt_set->uwb_enable) {
    constexpr uint8_t rsp_data[5] = {
      0x4c, 0x01, 0x00, 0x01, UWBSTATUS_SUCCESS };
    phNxpUciHal_print_packet(NXP_TML_UCI_RSP_NTF_UWBS_2_AP, rsp_data, sizeof(rsp_data));
    report_uci_message(rsp_data, sizeof(rsp_data));
  } else {
    constexpr uint8_t rsp_data[5] = {
      0x4c, 0x01, 0x00, 0x01, UCI_STATUS_CODE_ANDROID_REGULATION_UWB_OFF };
    phNxpUciHal_print_packet(NXP_TML_UCI_RSP_NTF_UWBS_2_AP, rsp_data, sizeof(rsp_data));
    report_uci_message(rsp_data, sizeof(rsp_data));
  }
}

// TODO: support fragmented packets
/*************************************************************************************
 * Function         phNxpUciHal_handle_set_app_config
 *
 * Description      Handle SESSION_SET_APP_CONFIG_CMD packet,
 *                  remove unsupported parameters
 *
 * Returns          true  : SESSION_SET_APP_CONFIG_CMD/RSP was handled by this function
 *                  false : This packet should go to chip
 *
 *************************************************************************************/
bool phNxpUciHal_handle_set_app_config(size_t packet_len, const uint8_t* packet)
{
  const phNxpUciHal_Runtime_Settings_t *rt_set = &nxpucihal_ctrl.rt_settings;

  // check basic validity
  size_t payload_len = (packet[UCI_CMD_LENGTH_PARAM_BYTE1] & 0xFF) |
                         ((packet[UCI_CMD_LENGTH_PARAM_BYTE2] & 0xFF) << 8);
  if (payload_len != (packet_len - UCI_MSG_HDR_SIZE)) {
    NXPLOG_UCIHAL_E("SESSION_SET_APP_CONFIG_CMD: payload length mismatch");
    return false;
  }
  if (!packet[UCI_CMD_NUM_CONFIG_PARAM_BYTE]) {
    return false;
  }

  const uint32_t session_handle =
    le_bytes_to_cpu<uint32_t>(&packet[UCI_MSG_SESSION_SET_APP_CONFIG_HANDLE_OFFSET]);
  SessionAppConfig config;

  // 9 = Header 4 + SessionID 4 + NumOfConfigs 1
  uint8_t i = 9;

  while (i < packet_len) {
    if ( (i + 2) >= packet_len) {
      NXPLOG_UCIHAL_E("SESSION_SET_APP_CONFIG_CMD parse error at %u", i);
      return false;
    }

    // All parameters should have 1 byte tag
    const uint8_t tlv_tag = packet[i + 0];
    const uint8_t tlv_len = packet[i + 1];
    const uint8_t param_len = 2 + tlv_len;
    const uint8_t* value_ptr = &packet[i + 2];

    if ((i + param_len) > packet_len) {
      NXPLOG_UCIHAL_E("SESSION_SET_APP_CONFIG_CMD parse error at %u", i);
    }

    // check restricted channel
    if (tlv_tag == UCI_PARAM_ID_CHANNEL_NUMBER &&
        tlv_len == UCI_PARAM_ID_CHANNEL_NUMBER_LENGTH) {
      static_assert(sizeof(uint8_t) == UCI_PARAM_ID_CHANNEL_NUMBER_LENGTH);
      uint8_t ch = *value_ptr;
      config.channel = ch;

      if (((ch == CHANNEL_NUM_5) && (rt_set->restricted_channel_mask & (1 << 5))) ||
          ((ch == CHANNEL_NUM_9) && (rt_set->restricted_channel_mask & (1 << 9)))) {

        phNxpUciHal_print_packet(NXP_TML_UCI_CMD_AP_2_UWBS, packet, packet_len);
        NXPLOG_UCIHAL_D("Country code blocked channel %u", ch);

        // send setAppConfig response with UCI_STATUS_CODE_ANDROID_REGULATION_UWB_OFF response
        uint8_t rsp_data[] = { 0x41, 0x03, 0x04, 0x04,
          UCI_STATUS_FAILED, 0x01, tlv_tag, UCI_STATUS_CODE_ANDROID_REGULATION_UWB_OFF
        };
        phNxpUciHal_print_packet(NXP_TML_UCI_RSP_NTF_UWBS_2_AP, rsp_data, sizeof(rsp_data));
        report_uci_message(rsp_data, sizeof(rsp_data));
        return true;
      }
    } else if (tlv_tag == UCI_PARAM_ID_MAX_RR_RETRY &&
               tlv_len == UCI_PARAM_ID_MAX_RR_RETRY_LENGTH) {
      static_assert(sizeof(uint16_t) == UCI_PARAM_ID_MAX_RR_RETRY_LENGTH);
      config.max_rr_retry = le_bytes_to_cpu<uint16_t>(value_ptr);
    } else if (tlv_tag == UCI_PARAM_ID_MAX_NUMBER_OF_MEASUREMENT &&
               tlv_len == UCI_PARAM_ID_MAX_NUMBER_OF_MEASUREMENT_LENGTH) {
      static_assert(sizeof(uint16_t) == UCI_PARAM_ID_MAX_NUMBER_OF_MEASUREMENT_LENGTH);
      config.max_measurements = le_bytes_to_cpu<uint16_t>(value_ptr);
    } else if (tlv_tag == UCI_PARAM_ID_UWB_INIT_TIME &&
               tlv_len == UCI_PARAM_ID_UWB_INIT_TIME_LENGTH) {
      static_assert(sizeof(uint64_t) == UCI_PARAM_ID_UWB_INIT_TIME_LENGTH);
      config.uwb_init_time = le_bytes_to_cpu<uint64_t>(value_ptr);
    }
    i += param_len;
  }

  SessionTrack_onAppConfig(session_handle, config);

  return false;
}

bool phNxpUciHal_handle_get_caps_info(size_t data_len, const uint8_t *p_data)
{
  if (data_len < UCI_MSG_CORE_GET_CAPS_INFO_NR_OFFSET)
    return false;

  uint8_t status = p_data[UCI_RESPONSE_STATUS_OFFSET];
  uint8_t nr = p_data[UCI_MSG_CORE_GET_CAPS_INFO_NR_OFFSET];
  if (status != UWBSTATUS_SUCCESS || nr < 1)
    return false;

  auto tlvs = decodeTlvBytes({0xe0, 0xe1, 0xe2, 0xe3}, &p_data[UCI_MSG_CORE_GET_CAPS_INFO_TLV_OFFSET], data_len - UCI_MSG_CORE_GET_CAPS_INFO_TLV_OFFSET);
  if (tlvs.size() != nr) {
    NXPLOG_UCIHAL_E("Failed to parse DevCaps %zu != %u", tlvs.size(), nr);
  }

  // Remove all NXP vendor specific parameters
  for (auto it = tlvs.begin(); it != tlvs.end();) {
    if (it->first > 0xff)
      it = tlvs.erase(it);
    else
      it++;
  }

  // Override AOA_SUPPORT_TAG_ID
  auto it = tlvs.find(AOA_SUPPORT_TAG_ID);
  if (it != tlvs.end()) {
    if (nxpucihal_ctrl.numberOfAntennaPairs == 1) {
      it->second = std::vector<uint8_t>{0x01};
    } else if (nxpucihal_ctrl.numberOfAntennaPairs > 1) {
      it->second = std::vector<uint8_t>{0x05};
    } else {
      it->second = std::vector<uint8_t>{0x00};
    }
  }

  // Byteorder of CCC_SUPPORTED_PROTOCOL_VERSIONS_ID
  // Only reverse the order when NXP Vendor UCI version is 2.x.
  if (nxpucihal_ctrl.vuci_version.major_version < 3) {
    it = tlvs.find(CCC_SUPPORTED_PROTOCOL_VERSIONS_ID);
    if (it != tlvs.end() && it->second.size() == 2) {
      std::swap(it->second[0], it->second[1]);
    }
  }

  // Append UWB_VENDOR_CAPABILITY from configuration files
  std::optional<std::span<const uint8_t>> vcaps =
    NxpConfig_GetByteArray(NAME_UWB_VENDOR_CAPABILITY);
  if (vcaps.has_value()) {
    auto vendorTlvs = decodeTlvBytes(/*ext_ids=*/{}, (*vcaps).data(), (*vcaps).size());
    for (auto const& [key, val] : vendorTlvs) {
      tlvs[key] = val;
    }
  }

  // Apply restrictions
  const phNxpUciHal_Runtime_Settings_t *rt_set = &nxpucihal_ctrl.rt_settings;

  uint8_t fira_channels = 0xff;
  if (rt_set->restricted_channel_mask & (1 << 5))
    fira_channels &= CHANNEL_5_MASK;
  if (rt_set->restricted_channel_mask & (1 << 9))
    fira_channels &= CHANNEL_9_MASK;

  uint8_t ccc_channels = 0;
  if (!(rt_set->restricted_channel_mask & (1 << 5)))
    ccc_channels |= 0x01;
  if (!(rt_set->restricted_channel_mask & (1 << 9)))
    ccc_channels |= 0x02;

  tlvs[UWB_CHANNELS] = std::vector{fira_channels};
  tlvs[CCC_UWB_CHANNELS] = std::vector{ccc_channels};

  // Convert it back to raw packet bytes
  uint8_t packet[256];

  // header
  memcpy(packet, p_data, UCI_MSG_HDR_SIZE);
  // status
  packet[UCI_RESPONSE_STATUS_OFFSET] = UWBSTATUS_SUCCESS;
  // nr
  packet[UCI_MSG_CORE_GET_CAPS_INFO_NR_OFFSET] = tlvs.size();

  // tlvs
  auto tlv_bytes = encodeTlvBytes(tlvs);
  if ((tlv_bytes.size() + UCI_MSG_CORE_GET_CAPS_INFO_TLV_OFFSET) > sizeof(packet)) {
    NXPLOG_UCIHAL_E("DevCaps overflow!");
    return false;
  } else {
    uint8_t packet_len = UCI_MSG_CORE_GET_CAPS_INFO_TLV_OFFSET + tlv_bytes.size();
    packet[UCI_PAYLOAD_LENGTH_OFFSET] = packet_len - UCI_MSG_HDR_SIZE;
    memcpy(&packet[UCI_MSG_CORE_GET_CAPS_INFO_TLV_OFFSET], tlv_bytes.data(), tlv_bytes.size());

    phNxpUciHal_print_packet(NXP_TML_UCI_RSP_NTF_UWBS_2_AP, packet, packet_len);

    memcpy(nxpucihal_ctrl.dev_caps_resp, packet, packet_len);
    nxpucihal_ctrl.dev_caps_resp_len = packet_len;
    nxpucihal_ctrl.isDevCapsCached = true;
    NXPLOG_UCIHAL_D("Device Capabilities cached.");

    if (!nxpucihal_ctrl.hal_ext_enabled) {
      report_uci_message(packet, packet_len);
    }
    // skip the incoming packet as we have send the modified response
    // already
    return true;
  }
}