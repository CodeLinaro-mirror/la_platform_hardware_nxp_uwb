#include <atomic>
#include <bit>
#include <chrono>
#include <cinttypes>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <span>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "phNxpConfig.h"
#include "phNxpUciHal.h"
#include "phNxpUciHal_ext.h"
#include "phNxpUciHal_utils.h"
#include "sessionTrack.h"
#include "timeSync.h"

extern phNxpUciHal_Control_t nxpucihal_ctrl;

//
// SessionTrack
//
// Keeps track of device/session state.
//
// 1. Per-country calibrations
//
// When the country code is switching from A to B,
// a. Active Sessions restricted by B country should be stopped.
// b. Per-country device calibrations should be delayed to where
//    device stays in IDLE.
//
// 2. Issue URSK_DELETE_CMD on SESSION_DEINIT_RSP (optional/experimental)
//
// Calls URSK_DELETE_CMD for every aliro or CCC session closing,
// for the cases where aliro or CCC session ID was created but not started.
// This behavior is controlled via configuration flags:
// - DELETE_URSK_FOR_CCC_SESSION=1
// - DELETE_URSK_FOR_ALIRO_SESSION=1
// If enabled, the command will be issued accordingly.
//
// 3. Call suspend to kernel driver on idle (optional/experimental)
//
// (This is only activated when AUTO_SUSPEND_ENABLED=1 is set from config)
// Tracks the each session's status and automatically requests suspend
// to kernel driver when it's idle for a given duration,
// and resumes the device before sending any commands.
// SessionTracks detects UWBS is in idle when there's no session created.
//
// 4. For CCC Session, in case `OVERRIDE_STS_INDEX_FOR_CCC_SESSION` is set,
//
// 1) Set STS Index as as non Zero in case new ranging session
// 2) Set STS Index to Last CCC STS Index + 1 in case of restarting a session.
//
// 5. Lazy session cleanups.
//
// For the session those who got REJECTED from SESSION_STOP or SESSION_DEINIT
// due to UWBS' internal auto-termination job.
// See SessionInfo::RequireDelayedDeinit() for the conditions.
// This is only activated when kSessionDeinitRejected bit provided from
// configuration files.

class SessionTrack {
private:
  // Session
  struct SessionInfo {
    uint32_t  session_id_;
    uint32_t  session_handle_;
    uint8_t   session_type_;
    uint8_t   session_state_;

    // App Configuration Parameters
    SessionAppConfig config;

    bool      ranging_started_;
    bool      deinit_delayed_;

    SessionInfo(uint32_t session_id, uint32_t session_handle, uint8_t session_type) :
      session_id_(session_id),
      session_handle_(session_handle),
      session_type_(session_type),
      session_state_(UCI_MSG_SESSION_STATE_UNDEFINED),
      ranging_started_(false),
      deinit_delayed_(false) {
    }

    bool RequireDelayedDeinit() {
      return ranging_started_ &&
             (config.get_max_measurements() > 0 || config.get_max_rr_retry() > 0);
    }
  };

  enum class SessionTrackWorkType {
    IDLE = 0,
    REFRESH_IDLE,
    ACTIVATE,
    IDLE_TIMER_FIRED,
    DELETE_URSK,
    SESSION_DEINIT,
    STOP,
  };

  enum class PowerState {
    SUSPEND = 0,
    IDLE,
    ACTIVE,
  };

  struct SessionTrackMsg {
    SessionTrackWorkType type_;
    std::shared_ptr<SessionInfo> session_info_;
    bool sync_;
    bool cond_flag;
    std::condition_variable cond_;

    SessionTrackMsg(SessionTrackWorkType type, bool sync)
        : type_(type), session_info_(nullptr), sync_(sync), cond_flag(false) {}

    // Per-session work item
    SessionTrackMsg(SessionTrackWorkType type,
                    std::shared_ptr<SessionInfo> session_info, bool sync)
        : type_(type), session_info_(session_info), sync_(sync),
          cond_flag(false) {}
  };

  static constexpr unsigned long kAutoSuspendTimeoutDefaultMs_ = (30 * 1000);
  static constexpr unsigned long kCccInjectUwbInitTimeLatencyMs = 300;
  static constexpr long kQueueTimeoutMs = 2000;
  static constexpr long kUrskDeleteNtfTimeoutMs = 500;

  // used when unregistered session handle is processed.
  static constexpr uint32_t kUnknownSessionId = 0xFFFFFFFF;
  static constexpr uint8_t kUnknownSessionType = 0xFF;

private:
  std::shared_ptr<phNxpUciHal_RxHandler> rx_handler_session_status_ntf_;
  std::unordered_map<uint32_t, std::shared_ptr<SessionInfo>> sessions_;
  std::mutex sessions_lock_;

  // configuration parameters
  bool auto_suspend_enabled_;
  uint32_t idle_timeout_ms_;
  bool delete_ursk_ccc_enabled_;
  bool delete_ursk_aliro_enabled_;
  bool override_sts_index_for_ccc_;
  bool ccc_inject_uwb_init_time_enabled_;
  uint64_t ccc_inject_uwb_init_time_latency_us_;

  bool calibration_delayed_;

  std::atomic<PowerState> power_state_;
  bool idle_timer_started_;

  std::thread worker_thread_;
  std::mutex sync_mutex_;
  uint32_t idle_timer_;
  std::unique_ptr<MessageQueue<SessionTrackMsg>> msgq_;

public:
  SessionTrack() :
      calibration_delayed_(false),
      power_state_(PowerState::IDLE),
      idle_timer_started_(false)  {
    sessions_.clear();

    msgq_ = std::make_unique<MessageQueue<SessionTrackMsg>>("SessionTrack");
    worker_thread_ = std::thread(&SessionTrack::PowerManagerWorker, this);

    delete_ursk_ccc_enabled_ =
        NxpConfig_GetBool(NAME_DELETE_URSK_FOR_CCC_SESSION).value_or(false);

    delete_ursk_aliro_enabled_ =
        NxpConfig_GetBool(NAME_DELETE_URSK_FOR_ALIRO_SESSION).value_or(false);

    ccc_inject_uwb_init_time_enabled_ =
        NxpConfig_GetBool(NAME_CCC_INJECT_UWB_INIT_TIME).value_or(false);

    if (ccc_inject_uwb_init_time_enabled_) {
      ccc_inject_uwb_init_time_latency_us_ = NxpConfig_GetNum<uint64_t>(
        NAME_CCC_INJECT_UWB_INIT_TIME_LATENCY_MS).value_or(kCccInjectUwbInitTimeLatencyMs);
      ccc_inject_uwb_init_time_latency_us_ *= 1000;
    }

    // Default on
    override_sts_index_for_ccc_ =
      NxpConfig_GetBool(NAME_OVERRIDE_STS_INDEX_FOR_CCC_SESSION).value_or(true);

    auto_suspend_enabled_ =
      NxpConfig_GetBool(NAME_AUTO_SUSPEND_ENABLE).value_or(false);

    if (auto_suspend_enabled_) {
      idle_timeout_ms_ = NxpConfig_GetNum<uint32_t>(
        NAME_AUTO_SUSPEND_TIMEOUT_MS).value_or(kAutoSuspendTimeoutDefaultMs_);

      // Idle timer is only activated when AUTO_SUSPEND_ENABLED=1
      // device suspend won't be triggered when it's not activated.
      idle_timer_ = phOsalUwb_Timer_Create();
      RefreshIdle();
    }

    // register SESSION_STATUS_NTF rx handler
    rx_handler_session_status_ntf_ = phNxpUciHal_rx_handler_add(
      UCI_MT_NTF, UCI_GID_SESSION_MANAGE, UCI_MSG_SESSION_STATUS_NTF,
      false,
      std::bind(&SessionTrack::OnSessionStatusNtf, this, std::placeholders::_1, std::placeholders::_2));
  }

  virtual ~SessionTrack() {
    phNxpUciHal_rx_handler_del(rx_handler_session_status_ntf_);

    if (auto_suspend_enabled_) {
      phOsalUwb_Timer_Delete(idle_timer_);
    }
    QueueSessionTrackWork(SessionTrackWorkType::STOP);
    worker_thread_.join();
  }

  // Called upon upper-layer's SESSION_INIT_CMD
  void OnSessionInit(size_t packet_len, const uint8_t *packet)
  {
    if (packet_len != UCI_MSG_SESSION_STATE_INIT_CMD_LEN)
      return;

    uint32_t session_id = le_bytes_to_cpu<uint32_t>(&packet[UCI_MSG_SESSION_STATE_INIT_CMD_ID_OFFSET]);
    uint8_t session_type = packet[UCI_MSG_SESSION_STATE_INIT_CMD_TYPE_OFFSET];

    // Check SESSION_INIT_RSP for SessionID - Handle matching
    auto session_init_rsp_cb =
      [this, session_id, session_type](size_t packet_len, const uint8_t *packet) -> bool
    {
      if (packet_len != UCI_MSG_SESSION_STATE_INIT_RSP_LEN) {
        NXPLOG_UCIHAL_E("Unrecognized SessionInitRsp");
        return false;
      }

      uint8_t status = packet[UCI_MSG_SESSION_STATE_INIT_RSP_STATUS_OFFSET];
      if (status != UWBSTATUS_SUCCESS)
        return false;

      uint32_t handle = le_bytes_to_cpu<uint32_t>(&packet[UCI_MSG_SESSION_STATE_INIT_RSP_HANDLE_OFFSET]);
      AddNewSession(handle, session_id, session_type);
      return false;
    };

    // XXX: This rx handler can be called multiple times on
    // UCI_STATUS_COMMAND_RETRY(0xA) from SESSION_INIT_CMD
    phNxpUciHal_rx_handler_add(UCI_MT_RSP, UCI_GID_SESSION_MANAGE,
      UCI_MSG_SESSION_STATE_INIT, true, session_init_rsp_cb);
  }

  // Called by upper-layer's SetAppConfig command handler
  void OnSetAppConfig(uint32_t session_handle, const SessionAppConfig& config) {
    // Update channel info
    auto pSessionInfo = GetSessionInfo(session_handle);
    if (!pSessionInfo) {
      NXPLOG_UCIHAL_E("Unrecognized session app config detected, handle=0x%x", session_handle);
      pSessionInfo = AddNewSession(session_handle, kUnknownSessionId, kUnknownSessionType);
    }

    pSessionInfo->config.Append(config);
    NXPLOG_UCIHAL_D("SessionTrack: handle=0x%x, channel=%u, max_retry=%d, max_meas=%d",
                    session_handle, pSessionInfo->config.get_channel(),
                    pSessionInfo->config.get_max_rr_retry(),
                    pSessionInfo->config.get_max_measurements());
  }

  // Called by upper-layer's SetCountryCode command handler,
  // Check whether per-country calibration can be executed.
  // phNxpUciHal_Runtime_Settings_t should've been updated.
  void OnCountryCodeChanged() {
    phNxpUciHal_Runtime_Settings_t *rt_set = &nxpucihal_ctrl.rt_settings;
    NXPLOG_UCIHAL_D("SessionTrack: OnCountryCodeChanged");

    calibration_delayed_ = false;
    std::vector<uint32_t> blocked_session_handles;
    {
      std::lock_guard<std::mutex> lock(sessions_lock_);
      for (const auto& elem : sessions_) {
        auto session_handle = elem.first;
        auto pSessionInfo = elem.second;

        if(pSessionInfo->session_state_ != UCI_MSG_SESSION_STATE_ACTIVE)
          continue;
        // there's active sessions existed, delay per-country calibrations
        calibration_delayed_ = true;
        if (!rt_set->uwb_enable ||
            rt_set->restricted_channel_mask & (1 << pSessionInfo->config.get_channel())) {
          blocked_session_handles.push_back(session_handle);
        }
      }
    }

    if (rt_set->uwb_enable && !calibration_delayed_) {
      NXPLOG_UCIHAL_D("SessionTrack: no active sessions, execute per-country cal now.")
      apply_per_country_calibrations();
    } else {
      NXPLOG_UCIHAL_D("SessionTrack: device is in active state, delay per-country cal.")
      // stop all sessions affected by new country code's restrictions
      for (auto session_handle : blocked_session_handles) {
        NXPLOG_UCIHAL_D("SessionTrack: stop session (handle=0x%08x) due to country code restrictions", session_handle);
        // Can issue an UCI command. This function is only called from upper-layer thread.
        StopRanging(session_handle);
      }
    }
  }

  void RefreshIdle() {
    QueueSessionTrackWork(SessionTrackWorkType::REFRESH_IDLE);
  }

  void OverrideCccStsIndex(std::shared_ptr<SessionInfo> pSessionInfo) {
    if (!override_sts_index_for_ccc_) {
      return; /* Not needed / used... */
    }

    // Patches STS_INDEX only for CCC session.
    if (pSessionInfo->session_type_ != kSessionType_CCCRanging) {
      return;
    }

    const uint32_t session_handle = pSessionInfo->session_handle_;

    auto result = QueryStsIndex(session_handle);
    if (!result.first) {
      NXPLOG_UCIHAL_E("SessionTrack: failed to query sts index, session_handle=0x%x", session_handle);
      return;
    }

    // When it's resuming session, FW gives 0xFFFFFFFF when STS_INDEX was not set (SR100 D50.21)
    if (result.second != 0 && result.second != 0xFFFFFFFF) {
      NXPLOG_UCIHAL_D("SessionTrack: sts_index0 already set, skip fetching it");
      return;
    }

    if (!pSessionInfo->ranging_started_) {
      // first ranging
      NXPLOG_UCIHAL_D("SessionTrack: session handle 0x%x has zero sts_index0, inject a random value", session_handle);
      uint32_t new_sts_index = PickRandomStsIndex();
      SetStsIndex(session_handle, new_sts_index);
    } else {
      // resuming ranging, sts_index0 should be incremented
      NXPLOG_UCIHAL_D("SessionTrack: session handle 0x%x doesn't have valid sts_index0, increment it", session_handle);

      result = QueryLastStsIndexUsed(session_handle);
      if (!result.first) {
        NXPLOG_UCIHAL_E("SessionTrack: failed to query last sts index used, session_handle=0x%x", session_handle);
        return;
      }
      // increment it from last sts_index (just +1)
      uint32_t new_sts_index = (result.second + 1) & ((1 << 30) - 1);
      SetStsIndex(session_handle, new_sts_index);
    }
  }

  void OverrideCccUwbTime0(std::shared_ptr<SessionInfo> pSessionInfo) {
    if (!ccc_inject_uwb_init_time_enabled_)
      return;

    // Patches UWB_INITIATION_TIME only for CCC session.
    if (pSessionInfo->session_type_ != kSessionType_CCCRanging)
      return;

    // Upper-layer specified the UWB_TIME_0.
    if (pSessionInfo->config.get_uwb_init_time() != 0) {
      NXPLOG_UCIHAL_D("This session already has non-zero UWB_TIME_0 %" PRIu64,
        pSessionInfo->config.get_uwb_init_time());
      return;
    }

    uint64_t system_time_0 = GetSystemTime();

    std::optional<uint64_t> uwb_time = GetUwbsTimeStamp();

    uint64_t system_time_1 = GetSystemTime();

    if (!uwb_time.has_value())
      return;

    const uint64_t elapsed = system_time_1 - system_time_0;

    const uint64_t timestamp = uwb_time.value() + elapsed + ccc_inject_uwb_init_time_latency_us_;

    NXPLOG_UCIHAL_D("Inject CCC UWB_TIME_0 %" PRIu64 "(%" PRIu64 " + %" PRIu64 " + %" PRIu64 ")",
      timestamp, uwb_time.value(), ccc_inject_uwb_init_time_latency_us_, elapsed);

    if (!SetUwbInitTime(pSessionInfo->session_handle_, timestamp)) {
      NXPLOG_UCIHAL_E("Failed to inject UWB_TIME_0.");
    }
  }

  void OnSessionStart(size_t packet_len, const uint8_t *packet) {
    if (packet_len != UCI_MSG_SESSION_START_CMD_LENGTH)
      return;

    uint32_t session_handle = le_bytes_to_cpu<uint32_t>(&packet[UCI_MSG_SESSION_START_HANDLE_OFFSET]);
    std::shared_ptr<SessionInfo> pSessionInfo = GetSessionInfo(session_handle);

    // Check STS_INDEX and fetch if it was not set by upper-layer
    if (!pSessionInfo) {
      NXPLOG_UCIHAL_E("Unrecognized session start detected, handle=0x%x", session_handle);
      pSessionInfo = AddNewSession(session_handle, kUnknownSessionId, kUnknownSessionType);
    }

    NXPLOG_UCIHAL_D("SessionTrack: session start, handle=0x%x "
      "channel=%u max_rr=%d max_meas=%d init_time=%" PRIu64,
      session_handle, pSessionInfo->config.get_channel(),
      pSessionInfo->config.get_max_rr_retry(),
      pSessionInfo->config.get_max_measurements(),
      pSessionInfo->config.get_uwb_init_time());

    pSessionInfo->deinit_delayed_ = false;

    OverrideCccStsIndex(pSessionInfo);

    OverrideCccUwbTime0(pSessionInfo);
  }

  // Called by upper-layer's SESSION_STOP_CMD handler
  void OnSessionStop(size_t packet_len, const uint8_t* packet){
    if (!nxpucihal_ctrl.HasQuirk(Quirks::kSessionDeinitRejected))
      return;

    if (packet_len != UCI_MSG_SESSION_STOP_CMD_LENGTH)
      return;

    uint32_t session_handle =
      le_bytes_to_cpu<uint32_t>(&packet[UCI_MSG_SESSION_STOP_CMD_HANDLE_OFFSET]);

    auto session_info = GetSessionInfo(session_handle);
    if (session_info == nullptr) {
      NXPLOG_UCIHAL_W("Unregistered session handle 0x%x in SESSION_STOP_CMD",
                      session_handle);
      return;
    }

    if (!session_info->RequireDelayedDeinit())
      return;

    auto session_stop_rsp_cb =
      [this, session_info](size_t packet_len, const uint8_t *packet) -> bool
    {
      if (packet_len != UCI_MSG_SESSION_STOP_RSP_LENGTH) {
        NXPLOG_UCIHAL_E("Unrecognized SESSION_STOP_RSP");
        return false;
      }

      uint8_t status = packet[UCI_MSG_SESSION_STOP_STATUS_OFFSET];
      if (status != UCI_STATUS_REJECTED) {
        return false;
      }

      // Sends patched RSP packet to upper layer.
      NXPLOG_UCIHAL_W("SessionTrack: Quirk: SESSION_STOP_RSP patched.");
      uint8_t rsp[UCI_MSG_SESSION_STOP_RSP_LENGTH];
      memcpy(rsp, packet, packet_len);
      rsp[UCI_MSG_SESSION_STOP_STATUS_OFFSET] = UCI_STATUS_OK;
      phNxpUciHal_print_packet(NXP_TML_UCI_RSP_NTF_UWBS_2_AP, rsp, sizeof(rsp));
      report_uci_message(rsp, sizeof(rsp));
      return true;
    };

    phNxpUciHal_rx_handler_add(
      UCI_MT_RSP, UCI_GID_SESSION_CONTROL, UCI_MSG_SESSION_STOP,
      /*run_once=*/true, session_stop_rsp_cb);
  }

  // Called by upper-layer's SESSION_DEINIT_CMD handler.
  void OnSessionDeinit(size_t packet_len, const uint8_t* packet){
    if (!nxpucihal_ctrl.HasQuirk(Quirks::kSessionDeinitRejected))
      return;

    if (packet_len != UCI_MSG_SESSION_DEINIT_CMD_LENGTH)
      return;

    uint32_t session_handle =
      le_bytes_to_cpu<uint32_t>(&packet[UCI_MSG_SESSION_DEINIT_CMD_HANDLE_OFFSET]);

    auto session_info = GetSessionInfo(session_handle);
    if (session_info == nullptr) {
      NXPLOG_UCIHAL_W("Unregistered session handle 0x%x in SESSION_DEINIT_CMD",
                      session_handle);
      return;
    }

    if (!session_info->RequireDelayedDeinit())
      return;

    auto session_deinit_rsp_cb =
      [this, session_info](size_t packet_len, const uint8_t *packet) -> bool
    {
      if (packet_len != UCI_MSG_SESSION_DEINIT_RSP_LENGTH) {
        NXPLOG_UCIHAL_E("Unrecognized SESSION_DEINIT_RSP");
        return false;
      }

      uint8_t status = packet[UCI_MSG_SESSION_DEINIT_STATUS_OFFSET];
      if (status == UCI_STATUS_OK) {
        return false;
      }

      if (status != UCI_STATUS_REJECTED)
        return false;

      NXPLOG_UCIHAL_W("SessionTrack: Quirk: SESSION_DEINIT_RSP rejected");

      // Marks this session as delayed deinit,
      // SessionTrack thread will execute session deinit
      // from session status notification with IDLE.
      session_info->deinit_delayed_ = true;

      if (session_info->session_state_ != UCI_MSG_SESSION_STATE_ACTIVE) {
        // This session already entered IDLE.
        // We won't get session status notification in this case.
        NXPLOG_UCIHAL_W("SessionTrack: Quirk: SESSION_DEINIT_RSP rejected in 0x%x, possible session leak!",
                        session_info->session_state_);
        return false;
      }

      // Sends patched RSP packet to upper layer.
      NXPLOG_UCIHAL_W("SessionTrack: Quirk: SESSION_DEINIT_RSP patched, SESSION_DEINIT delayed.");

      uint8_t rsp[UCI_MSG_SESSION_DEINIT_RSP_LENGTH];
      memcpy(rsp, packet, packet_len);
      rsp[UCI_MSG_SESSION_STOP_STATUS_OFFSET] = UCI_STATUS_OK;
      phNxpUciHal_print_packet(NXP_TML_UCI_RSP_NTF_UWBS_2_AP, rsp, sizeof(rsp));
      report_uci_message(rsp, sizeof(rsp));
      return true;
    };

    phNxpUciHal_rx_handler_add(
      UCI_MT_RSP, UCI_GID_SESSION_MANAGE, UCI_MSG_SESSION_DEINIT,
      /*run_once=*/true, session_deinit_rsp_cb);
  }

private:
  // Send SESSION_STOP_CMD
  void StopRanging(uint32_t session_handle) {
    uint8_t session_handle_bytes[4];
    cpu_to_le_bytes(session_handle_bytes, session_handle);

    std::vector<uint8_t> packet{(UCI_MT_CMD << UCI_MT_SHIFT) | UCI_GID_SESSION_CONTROL, UCI_MSG_SESSION_STOP, 0, 0};
    packet.insert(packet.end(), std::begin(session_handle_bytes), std::end(session_handle_bytes));
    packet[UCI_PAYLOAD_LENGTH_OFFSET] = packet.size() - UCI_MSG_HDR_SIZE;

    auto ret = phNxpUciHal_send_ext_cmd(packet.size(), packet.data());
    if (ret != UWBSTATUS_SUCCESS) {
      NXPLOG_UCIHAL_E("SessionTrack: Failed to stop session handle 0x%08x", session_handle);
    }
  }

  // Send URSK_DELETE_CMD
  void DeleteUrsk(std::shared_ptr<SessionInfo> session_info) {
    if (!session_info)
      return;

    phNxpUciHal_Sem_t urskDeleteNtfWait;
    phNxpUciHal_init_cb_data(&urskDeleteNtfWait);

    phNxpUciHal_rx_handler_add(UCI_MT_RSP, UCI_GID_PROPRIETARY_0X0F,
      UCI_MSG_URSK_DELETE, true,
      [](size_t packet_len, const uint8_t *packet) -> bool {
        if (packet_len < 5)
          return true;
        if (packet[4] != UWBSTATUS_SUCCESS) {
          NXPLOG_UCIHAL_E("SessionTrack: URSK_DELETE failed, rsp status=0x%x", packet[4]);
        }
        return true;
      }
    );
    phNxpUciHal_rx_handler_add(UCI_MT_NTF, UCI_GID_PROPRIETARY_0X0F,
      UCI_MSG_URSK_DELETE, true,
      [&urskDeleteNtfWait](size_t packet_len, const uint8_t *packet) -> bool {
        if (packet_len < 6)
          return true;
        uint8_t status = packet[4];
        uint8_t nr = packet[5];

        // We always issue URSK_DELETE_CMD with one Session ID and wait for it,
        // Number of entries should be 1.
        if (nr != 1 || packet_len != (6 + 5 * nr)) {
          NXPLOG_UCIHAL_E("SessionTrack: unrecognized packet type of URSK_DELETE_NTF");
          urskDeleteNtfWait.status = UWB_DEVICE_ERROR;
        } else {
          if (status != UWBSTATUS_SUCCESS) {
            NXPLOG_UCIHAL_E("SessionTrack: URSK_DELETE failed, ntf status=0x%x", status);
            urskDeleteNtfWait.status = status;
          } else {
            uint32_t session_id = le_bytes_to_cpu<uint32_t>(&packet[6]);
            uint8_t del_status = packet[10];
            NXPLOG_UCIHAL_D("SessionTrack: URSK_DELETE done, deletion_status=%u", del_status);

            // 0: RDS removed successfully
            // 1: RDS not found
            // 2: Interface error encountered
            if (del_status == 0 || del_status == 1) {
              urskDeleteNtfWait.status = status;
            } else {
              urskDeleteNtfWait.status = UWB_DEVICE_ERROR;
            }
          }
        }
        SEM_POST(&urskDeleteNtfWait);
        return true;
      }
    );

    NXPLOG_UCIHAL_D("SessionTrack: URSK_DELETE for session ID 0x%x", session_info->session_id_);
    uint8_t session_id_bytes[4];
    cpu_to_le_bytes(session_id_bytes, session_info->session_id_);

    std::vector<uint8_t> packet{(UCI_MT_CMD << UCI_MT_SHIFT) | UCI_GID_PROPRIETARY_0X0F,
      UCI_MSG_URSK_DELETE, 0, 0};

    packet.push_back(1);  // Num of Session IDs = 1
    packet.insert(packet.end(), std::begin(session_id_bytes), std::end(session_id_bytes));
    packet[UCI_PAYLOAD_LENGTH_OFFSET] = packet.size() - UCI_MSG_HDR_SIZE;

    auto ret = phNxpUciHal_send_ext_cmd(packet.size(), packet.data());
    if (ret != UWBSTATUS_SUCCESS) {
      NXPLOG_UCIHAL_E("SessionTrack: Failed to delete URSK for session id 0x%08x",
        session_info->session_id_);
    }

    if (phNxpUciHal_sem_timed_wait_msec(&urskDeleteNtfWait, kUrskDeleteNtfTimeoutMs)) {
      NXPLOG_UCIHAL_E("SessionTrack: Failed(timeout) to delete URSK for session id 0x%08x",
        session_info->session_id_);
    }

    phNxpUciHal_cleanup_cb_data(&urskDeleteNtfWait);
  }

  std::pair<bool, uint32_t> GetAppConfLe32(uint32_t session_handle, uint8_t tag)
  {
    uint32_t val = 0;
    bool result = false;

    phNxpUciHal_rx_handler_add(UCI_MT_RSP, UCI_GID_SESSION_MANAGE,
      UCI_MSG_SESSION_GET_APP_CONFIG, true,
      [&val, &result, tag](size_t packet_len, const uint8_t *packet) -> bool {
        if (packet_len != 12)
          return true;

        if (packet[4] != UWBSTATUS_SUCCESS) {
          NXPLOG_UCIHAL_E("SessionTrack: GetAppConfig failed, status=0x%02x", packet[4]);
          return true;
        }
        if (packet[5] != 1) {
          NXPLOG_UCIHAL_E("SessionTrack: GetAppConfig failed, nr=%u", packet[5]);
          return true;
        }
        if (packet[6] != tag) {
          NXPLOG_UCIHAL_E("SessionTrack: GetAppConfig failed, tag=0x%02x, expected=0x%02x", packet[6], tag);
          return true;
        }
        if (packet[7] != 4) {
          NXPLOG_UCIHAL_E("SessionTrack: GetAppConfig failed, len=%u", packet[7]);
          return true;
        }
        val = le_bytes_to_cpu<uint32_t>(&packet[8]);
        result = true;
        return true;
      }
    );

    std::vector<uint8_t> packet{(UCI_MT_CMD << UCI_MT_SHIFT) | UCI_GID_SESSION_MANAGE,
      UCI_MSG_SESSION_GET_APP_CONFIG, 0,  0};

    uint8_t session_handle_bytes[4];
    cpu_to_le_bytes(session_handle_bytes, session_handle);

    packet.insert(packet.end(), std::begin(session_handle_bytes), std::end(session_handle_bytes));
    packet.push_back(1);  // Num of Prameters
    packet.push_back(tag);  // The parameter. STS Index
    packet[UCI_PAYLOAD_LENGTH_OFFSET] = packet.size() - UCI_MSG_HDR_SIZE;

    auto ret = phNxpUciHal_send_ext_cmd(packet.size(), packet.data());
    if (ret != UWBSTATUS_SUCCESS) {
      return std::pair(false, 0);
    } else {
      return std::pair(result, val);
    }
  }

  void SessionDeinit(std::shared_ptr<SessionInfo> session_info) {
    if (!session_info)
      return;

    phNxpUciHal_rx_handler_add(UCI_MT_RSP, UCI_GID_SESSION_MANAGE,
                               UCI_MSG_SESSION_DEINIT, /*run_once=*/true,
      [](size_t packet_len, const uint8_t *packet) -> bool {
        if (packet_len < 5)
          return true;
        if (packet[4] != UWBSTATUS_SUCCESS) {
          NXPLOG_UCIHAL_E("SessionTrack: SESSION_DEINIT failed, possible session leak! rsp status=0x%x",
                          packet[4]);
        } else {
          NXPLOG_UCIHAL_D("SessionTrack: delayed SESSION_DEINIT executed successfully.");
        }
        return true;
      }
    );
    std::vector<uint8_t> packet{
      (UCI_MT_CMD << UCI_MT_SHIFT) | UCI_GID_SESSION_MANAGE,
      UCI_MSG_SESSION_DEINIT,
      0x00,
      0x00
    };
    uint8_t session_handle_bytes[4];
    cpu_to_le_bytes(session_handle_bytes, session_info->session_handle_);
    packet.insert(packet.end(), std::begin(session_handle_bytes), std::end(session_handle_bytes));
    packet[UCI_PAYLOAD_LENGTH_OFFSET] = packet.size() - UCI_MSG_HDR_SIZE;

    phNxpUciHal_send_ext_cmd(packet.size(), packet.data());
  }

  std::pair<bool, uint32_t> QueryStsIndex(uint32_t session_handle)
  {
    return GetAppConfLe32(session_handle, UCI_APP_CONFIG_FIRA_STS_INDEX);
  }

  std::pair<bool, uint32_t> QueryLastStsIndexUsed(uint32_t session_handle)
  {
    return GetAppConfLe32(session_handle, UCI_APP_CONFIG_CCC_LAST_STS_INDEX_USED);
  }

  bool SetStsIndex(uint32_t session_handle, uint32_t sts_index)
  {
    NXPLOG_UCIHAL_D("SessionTrack: SetStsIndex 0x%x for session handle 0x%x", sts_index, session_handle);

    uint8_t session_handle_bytes[4];
    uint8_t sts_index_bytes[4];

    cpu_to_le_bytes(session_handle_bytes, session_handle);
    cpu_to_le_bytes(sts_index_bytes, sts_index);

    std::vector<uint8_t> packet{(UCI_MT_CMD << UCI_MT_SHIFT) | UCI_GID_SESSION_MANAGE,
      UCI_MSG_SESSION_SET_APP_CONFIG, 0,  0};

    packet.insert(packet.end(), std::begin(session_handle_bytes), std::end(session_handle_bytes));
    packet.push_back(1);  // Num of Prameters
    packet.push_back(UCI_APP_CONFIG_FIRA_STS_INDEX);  // The parameter. STS Index
    packet.push_back(4);  // Sts Index Size...
    packet.insert(packet.end(), std::begin(sts_index_bytes), std::end(sts_index_bytes));
    packet[UCI_PAYLOAD_LENGTH_OFFSET] = packet.size() - UCI_MSG_HDR_SIZE;

    auto ret = phNxpUciHal_send_ext_cmd(packet.size(), packet.data());
    if (ret != UWBSTATUS_SUCCESS) {
      NXPLOG_UCIHAL_E("SessionTrack: Failed to SetStsIndex");
      return false;
    }
    return true;
  }

  bool SetUwbInitTime(uint32_t session_handle, uint64_t timestamp)
  {
    uint8_t session_handle_bytes[4];
    uint8_t timestamp_bytes[8];

    static_assert(sizeof(timestamp_bytes) == UCI_PARAM_ID_UWB_INIT_TIME_LENGTH);

    cpu_to_le_bytes(session_handle_bytes, session_handle);
    cpu_to_le_bytes(timestamp_bytes, timestamp);

    std::vector<uint8_t> packet{(UCI_MT_CMD << UCI_MT_SHIFT) | UCI_GID_SESSION_MANAGE,
      UCI_MSG_SESSION_SET_APP_CONFIG, 0,  0};

    packet.insert(packet.end(), std::begin(session_handle_bytes), std::end(session_handle_bytes));
    packet.push_back(1);  // Num of Prameters
    packet.push_back(UCI_PARAM_ID_UWB_INIT_TIME);  // The parameter. STS Index
    packet.push_back(UCI_PARAM_ID_UWB_INIT_TIME_LENGTH);  // Sts Index Size...
    packet.insert(packet.end(), std::begin(timestamp_bytes), std::end(timestamp_bytes));
    packet[UCI_PAYLOAD_LENGTH_OFFSET] = packet.size() - UCI_MSG_HDR_SIZE;

    auto ret = phNxpUciHal_send_ext_cmd(packet.size(), packet.data());
    if (ret != UWBSTATUS_SUCCESS) {
      NXPLOG_UCIHAL_E("SessionTrack: Failed to inject UWB_INIT_TIME.");
      return false;
    }
    return true;
  }

  uint32_t PickRandomStsIndex()
  {
    std::random_device rdev;
    std::mt19937 rng(rdev());

    // valid range is [1, 2~30), but use half of it to prevent roll over
    std::uniform_int_distribution<std::mt19937::result_type> sts_index(1, (1 << 16) - 1);
    return sts_index(rng);
  }

  // UCI_MSG_SESSION_STATUS_NTF rx handler
  bool OnSessionStatusNtf(size_t packet_len, const uint8_t* packet) {
    if (packet_len != UCI_MSG_SESSION_STATUS_NTF_LENGTH) {
      NXPLOG_UCIHAL_E("SessionTrack: SESSION_STATUS_NTF packet parse error");
      return false;
    }

    uint32_t session_handle = le_bytes_to_cpu<uint32_t>(&packet[UCI_MSG_SESSION_STATUS_NTF_HANDLE_OFFSET]);
    uint8_t session_state = packet[UCI_MSG_SESSION_STATUS_NTF_STATE_OFFSET];

    auto pSessionInfo = GetSessionInfo(session_handle);
    if (pSessionInfo == nullptr) {
      NXPLOG_UCIHAL_E("SessionTrack: Unrecognized session status received, handle=0x%x", session_handle);
      AddNewSession(session_handle, kUnknownSessionId, kUnknownSessionType);
      pSessionInfo = GetSessionInfo(session_handle);
    }

    NXPLOG_UCIHAL_D("SessionTrack: update session handle 0x%08x state %u", session_handle, session_state);
    pSessionInfo->session_state_ = session_state;

    switch (session_state) {
      case UCI_MSG_SESSION_STATE_IDLE:
        if (pSessionInfo->deinit_delayed_) {
          QueueSessionDeinit(pSessionInfo);
        }
        break;
      case UCI_MSG_SESSION_STATE_DEINIT:
        if ((delete_ursk_ccc_enabled_ && pSessionInfo->session_type_ == kSessionType_CCCRanging) ||
            (delete_ursk_aliro_enabled_ && pSessionInfo->session_type_ == kSessionType_AliroRanging)) {
          // If CCC or Aliro ranging session, issue DELETE_URSK_CMD for this
          // session. This is executed on client thread, we shouldn't block the
          // execution of this thread.
          QueueDeleteUrsk(pSessionInfo);
        }
        RemoveSession(session_handle);
        break;
      case UCI_MSG_SESSION_STATE_ACTIVE:
        // mark this session has been started.
        pSessionInfo->ranging_started_ = true;
        break;
      default:
        break;
    }

    return false;
  }

  static void IdleTimerCallback(uint32_t TimerId, void* pContext) {
    SessionTrack *mgr = static_cast<SessionTrack*>(pContext);
    mgr->QueueSessionTrackWork(SessionTrackWorkType::IDLE_TIMER_FIRED);
  }

  void PowerIdleTimerStop() {
    if (!auto_suspend_enabled_)
      return;

    NXPLOG_UCIHAL_D("SessionTrack: stop idle timer");
    if (idle_timer_started_) {
      if (phOsalUwb_Timer_Stop(idle_timer_) != UWBSTATUS_SUCCESS) {
        NXPLOG_UCIHAL_E("SessionTrack: idle timer stop failed");
      }
      idle_timer_started_ = false;
    }
  }
  void PowerIdleTimerRefresh() {
    if (!auto_suspend_enabled_)
      return;

    NXPLOG_UCIHAL_D("SessionTrack: refresh idle timer, %ums", idle_timeout_ms_);
    if (idle_timer_started_) {
      if (phOsalUwb_Timer_Stop(idle_timer_) != UWBSTATUS_SUCCESS) {
        NXPLOG_UCIHAL_E("SessionTrack: idle timer stop failed");
      }
    }
    if (phOsalUwb_Timer_Start(idle_timer_, idle_timeout_ms_, IdleTimerCallback, this) != UWBSTATUS_SUCCESS) {
      NXPLOG_UCIHAL_E("SessionTrack: idle timer start failed");
    }
    idle_timer_started_ = true;
  }

  // Worker thread for auto suspend
  void PowerManagerWorker() {
    NXPLOG_UCIHAL_D("SessionTrack: worker thread started.")

    bool stop_thread = false;
    while (!stop_thread) {
      auto msg = msgq_->recv();
      if (!msg) {
        NXPLOG_UCIHAL_E("Power State: CRITICAL: worker thread received a bad message!, stop the queue");
        break;
      }
      NXPLOG_UCIHAL_D("SessionTrack: work %d state %d",
        static_cast<int>(msg->type_), static_cast<int>(power_state_.load()));

      switch (msg->type_) {
      case SessionTrackWorkType::IDLE:
        if (calibration_delayed_) {
          NXPLOG_UCIHAL_D("SessionTrack: No active session, execute per-country calibrations");
          CONCURRENCY_LOCK();
          apply_per_country_calibrations();
          CONCURRENCY_UNLOCK();
          calibration_delayed_ = false;
        }
        power_state_ = PowerState::IDLE;
        PowerIdleTimerRefresh();
        break;
      case SessionTrackWorkType::REFRESH_IDLE:
        if (power_state_ == PowerState::SUSPEND) {
          NXPLOG_UCIHAL_D("SessionTrack: resume");
          phNxpUciHal_hw_resume();
          power_state_ = PowerState::IDLE;
        }
        if (power_state_ == PowerState::IDLE) {
          PowerIdleTimerRefresh();
        }
        break;
      case SessionTrackWorkType::ACTIVATE:
        if (power_state_ == PowerState::SUSPEND) {
          NXPLOG_UCIHAL_E("SessionTrack: activated while in suspend!");
          phNxpUciHal_hw_resume();
        }
        PowerIdleTimerStop();
        power_state_ = PowerState::ACTIVE;
        break;
      case SessionTrackWorkType::IDLE_TIMER_FIRED:
        if (power_state_ == PowerState::IDLE) {
          NXPLOG_UCIHAL_D("SessionTrack: idle timer expired, go suspend");
          power_state_ = PowerState::SUSPEND;
          phNxpUciHal_hw_suspend();
        } else {
          NXPLOG_UCIHAL_E("SessionTrack: idle timer expired while in %d",
            static_cast<int>(power_state_.load()));
        }
        break;
      case SessionTrackWorkType::DELETE_URSK:
        CONCURRENCY_LOCK();
        DeleteUrsk(msg->session_info_);
        CONCURRENCY_UNLOCK();
        break;
      case SessionTrackWorkType::SESSION_DEINIT:
        CONCURRENCY_LOCK();
        SessionDeinit(msg->session_info_);
        CONCURRENCY_UNLOCK();
        break;
      case SessionTrackWorkType::STOP:
        stop_thread = true;
        break;
      default:
        NXPLOG_UCIHAL_E("SessionTrack: worker thread received a bad message!");
        break;
      }
      if (msg->sync_) {
        std::lock_guard<std::mutex> lock(sync_mutex_);
        msg->cond_flag = true;
        msg->cond_.notify_one();
      }
    }
    if (idle_timer_started_) {
      PowerIdleTimerStop();
    }

    NXPLOG_UCIHAL_D("SessionTrack: worker thread exit.");
  }

  void QueueSessionTrackWork(std::shared_ptr<SessionTrackMsg> msg) {
    msgq_->send(msg);

    if (msg->sync_) {
      std::unique_lock<std::mutex> lock(sync_mutex_);
      if (!msg->cond_.wait_for(lock, std::chrono::milliseconds(kQueueTimeoutMs),
                               [&msg] { return msg->cond_flag; })) {
        NXPLOG_UCIHAL_E("SessionTrack: timeout to process %d", static_cast<int>(msg->type_));
      }
    }
  }

  void QueueSessionTrackWork(SessionTrackWorkType work) {
    // When sync is true, the job shouldn't trigger another transaction.
    // TODO: strict checking of each job is not executing UCI transactions.
    bool sync = (work == SessionTrackWorkType::STOP ||
                 work == SessionTrackWorkType::REFRESH_IDLE);
    auto msg = std::make_shared<SessionTrackMsg>(work, sync);
    QueueSessionTrackWork(msg);
  }

  void QueueDeleteUrsk(std::shared_ptr<SessionInfo> pSessionInfo) {
    // This job will execute another UCI transaction.
    auto msg = std::make_shared<SessionTrackMsg>(
      SessionTrackWorkType::DELETE_URSK, pSessionInfo, false);
    QueueSessionTrackWork(msg);
  }

  void QueueSessionDeinit(std::shared_ptr<SessionInfo> pSessionInfo) {
    // This job will execute another UCI transaction.
    auto msg = std::make_shared<SessionTrackMsg>(
      SessionTrackWorkType::SESSION_DEINIT, pSessionInfo, false);
    QueueSessionTrackWork(msg);
  }

  // Adds a new session info and transition to ACTIVE when it was in idle.
  std::shared_ptr<SessionInfo> AddNewSession(uint32_t session_handle,
                                             uint32_t session_id,
                                             uint8_t session_type) {
    std::lock_guard<std::mutex> lock(sessions_lock_);

    bool was_idle = IsDeviceIdle();

    std::shared_ptr<SessionInfo> info =
      std::make_shared<SessionInfo>(session_id, session_handle, session_type);
    sessions_.emplace(std::make_pair(session_handle, info));

    NXPLOG_UCIHAL_D("SessionTrack: added session 0x%08x/0x%08x (%zu sessions)",
      session_id, session_handle, sessions_.size());

    if (was_idle) {
      NXPLOG_UCIHAL_D("Queue Active");
      QueueSessionTrackWork(SessionTrackWorkType::ACTIVATE);
    }
    return info;
  }

  // Removes a session and transition to IDLE when it's IDLE.
  // Called by SessionStatusNtf::DEINIT
  void RemoveSession(uint32_t session_handle) {
    std::lock_guard<std::mutex> lock(sessions_lock_);

    auto it = sessions_.find(session_handle);
    if (it == sessions_.end()) {
      NXPLOG_UCIHAL_W("Unregistered session handle 0x%x in removing.", session_handle);
    } else {
      std::shared_ptr<SessionInfo> info = it->second;
      uint32_t session_id = info->session_id_;
      sessions_.erase(session_handle);
      NXPLOG_UCIHAL_D("SessionTrack: removed session 0x%08x/0x%08x (%zu sessions)",
        session_id, session_handle, sessions_.size());
    }

    if (IsDeviceIdle()) {
      NXPLOG_UCIHAL_D("Queue Idle");
      QueueSessionTrackWork(SessionTrackWorkType::IDLE);
    }
  }

  std::shared_ptr<SessionInfo> GetSessionInfo(uint32_t session_handle) {
    std::lock_guard<std::mutex> lock(sessions_lock_);

    auto it = sessions_.find(session_handle);
    if (it == sessions_.end()) {
      NXPLOG_UCIHAL_E("SessionTrack: Session handle 0x%08x not registered", session_handle);
      return nullptr;
    }
    return it->second;
  }

  bool IsDeviceIdle() {
    return sessions_.size() == 0;
  }
};

static std::unique_ptr<SessionTrack> gSessionTrack;

void SessionTrack_init()
{
  gSessionTrack = std::make_unique<SessionTrack>();
}

void SessionTrack_deinit()
{
  gSessionTrack.reset();
}

void SessionTrack_onCountryCodeChanged()
{
  if (gSessionTrack)
    gSessionTrack->OnCountryCodeChanged();
}

void SessionTrack_onAppConfig(uint32_t session_handle, const SessionAppConfig& config)
{
  if (gSessionTrack)
    gSessionTrack->OnSetAppConfig(session_handle, config);
}

void SessionTrack_keepAlive()
{
  if (gSessionTrack)
    gSessionTrack->RefreshIdle();
}

void SessionTrack_onSessionInit(size_t packet_len, const uint8_t *packet)
{
  if (gSessionTrack)
    gSessionTrack->OnSessionInit(packet_len, packet);
}

void SessionTrack_onSessionStart(size_t packet_len, const uint8_t *packet)
{
  if (gSessionTrack)
    gSessionTrack->OnSessionStart(packet_len, packet);
}

void SessionTrack_onSessionDeinit(size_t packet_len, const uint8_t* packet)
{
  if (gSessionTrack)
    gSessionTrack->OnSessionDeinit(packet_len, packet);
}

void SessionTrack_onSessionStop(size_t packet_len, const uint8_t* packet)
{
  if (gSessionTrack)
    gSessionTrack->OnSessionStop(packet_len, packet);
}
