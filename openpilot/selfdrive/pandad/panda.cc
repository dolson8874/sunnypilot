#include "selfdrive/pandad/panda.h"

#include <unistd.h>

#include <cassert>
#include <stdexcept>
#include <vector>

#include "openpilot/cereal/messaging/messaging.h"
#include "common/hardware/hw.h"
#include "common/swaglog.h"
#include "common/util.h"

const bool PANDAD_MAXOUT = getenv("PANDAD_MAXOUT") != nullptr;

Panda::Panda(std::string serial, bool external_red) {
  if (Hardware::get_device_type() == cereal::InitData::DeviceType::TICI) {
    handle = std::make_unique<PandaUsbHandle>(serial, external_red);
    hw_type = get_hw_type();
    if (external_red) {
      if (hw_type != cereal::PandaState::PandaType::RED_PANDA || !up_to_date()) {
        throw std::runtime_error("Expected an external Red Panda with matching H7 firmware");
      }
      if (!set_safety_model(cereal::CarParams::SafetyModel::NO_OUTPUT)) {
        throw std::runtime_error("Unable to initialize the external Red Panda with no output");
      }
    } else if (hw_type != cereal::PandaState::PandaType::DOS) {
      throw std::runtime_error("Expected a DOS Panda on the internal C3 USB port");
    }
    LOGW("connected to %s over USB", serial.c_str());
  } else {
    if (external_red) throw std::runtime_error("External Red Panda mode requires C3");
    handle = std::make_unique<PandaSpiHandle>(serial);
    hw_type = get_hw_type();
    LOGW("connected to %s over SPI", serial.c_str());
  }
  can_reset_communications();
}

std::string Panda::hw_serial() {
  return handle->hw_serial;
}

std::vector<std::string> Panda::list() {
  if (Hardware::get_device_type() == cereal::InitData::DeviceType::TICI) {
    return PandaUsbHandle::list();
  }
  return PandaSpiHandle::list();
}

bool Panda::set_safety_model(cereal::CarParams::SafetyModel safety_model, uint16_t safety_param) {
  return handle->control_write(0xdc, (uint16_t)safety_model, safety_param) == 0;
}

bool Panda::set_alternative_experience(uint16_t alternative_experience, uint16_t safety_param_sp) {
  return handle->control_write(0xdf, alternative_experience, safety_param_sp) == 0;
}

std::string Panda::serial_read(int port_number) {
  std::string ret;
  char buffer[USBPACKET_MAX_SIZE] = {};

  // A noisy MCU must not hold pandad's main loop indefinitely. Only the C3
  // DOS path changes; unread bytes remain in the existing MCU debug ring.
  const size_t limit = hw_type == cereal::PandaState::PandaType::DOS ? PandaDebugLog::CHUNK_BYTES : SIZE_MAX;
  while (ret.size() < limit) {
    const size_t capacity = std::min(size_t(USBPACKET_MAX_SIZE), limit - ret.size());
    int bytes_read = handle->control_read(0xb6, port_number, 0, (unsigned char *)buffer, capacity);
    if (bytes_read > int(capacity)) {
      LOGE_100("Panda debug response invalid: received=%d expected_max=%zu", bytes_read, capacity);
      break;
    }
    if (bytes_read <= 0) {
      break;
    }
    ret.append(buffer, bytes_read);
  }

  return ret;
}


void Panda::forward_debug_logs(uint64_t now, bool onroad, bool logger_running, const std::string &log) {
  if (hw_type != cereal::PandaState::PandaType::DOS) return;
  debug_log.append(log, now, [this](uint32_t irq) { can_irq_diagnostics.observe_debug_irq(irq); },
    [this](const can_irq_snapshot_t &record, uint64_t stamp) {
      return can_irq_diagnostics.observe_debug_record(record, stamp, [](const std::string &line) { LOGW("%s", line.c_str()); });
    },
    [this](uint8_t slot, uint32_t irq, const can_irq_context_t &context, uint64_t stamp) {
      return can_irq_diagnostics.observe_debug_context(slot, irq, context, stamp, [](const std::string &line) { LOGW("%s", line.c_str()); });
    });
  debug_log.poll(now, onroad, logger_running, [](const std::string &line) { LOGW("%s", line.c_str()); });
}

void Panda::finish_debug_logs(uint64_t now) {
  if (hw_type == cereal::PandaState::PandaType::DOS) {
    debug_log.finish(now, [](const std::string &line) { LOGW("%s", line.c_str()); });
  }
}


cereal::PandaState::PandaType Panda::get_hw_type() {
  unsigned char hw_query[1] = {0};

  handle->control_read(0xc1, 0, 0, hw_query, 1);
  return (cereal::PandaState::PandaType)(hw_query[0]);
}

void Panda::set_fan_speed(uint16_t fan_speed) {
  handle->control_write(0xb1, fan_speed, 0);
}

uint16_t Panda::get_fan_speed() {
  uint16_t fan_speed_rpm = 0;
  handle->control_read(0xb2, 0, 0, (unsigned char*)&fan_speed_rpm, sizeof(fan_speed_rpm));
  return fan_speed_rpm;
}

void Panda::set_ir_pwr(uint16_t ir_pwr) {
  handle->control_write(0xb0, ir_pwr, 0);
}

std::optional<health_t> Panda::get_state() {
  health_t health{};
  int err = handle->control_read(0xd2, 0, 0, (unsigned char*)&health, sizeof(health));
  if (err == sizeof(health)) {
    raw_ignition_ns = nanos_since_boot();
    raw_ignition = (health.flags_pkt & (HEALTH_FLAG_IGNITION_LINE | HEALTH_FLAG_IGNITION_CAN)) != 0U;
    if (hw_type == cereal::PandaState::PandaType::DOS) {
      debug_log.observe_uptime(health.uptime_pkt);
      can_irq_diagnostics.observe_health(health.uptime_pkt, health.faults_pkt,
        (health.flags_pkt & (HEALTH_FLAG_IGNITION_LINE | HEALTH_FLAG_IGNITION_CAN)) != 0U);
    }
  } else {
    raw_ignition.reset();
    can_irq_diagnostics.invalidate_health();
    LOGE_100("Panda health response invalid: request=0xd2 expected=%zu received=%d", sizeof(health), err);
  }
  return err == sizeof(health) ? std::make_optional(health) : std::nullopt;
}

std::optional<bool> Panda::diagnostic_ignition(uint64_t now) const {
  // Regular health is 10 Hz. A stalled loop must not reuse an old OFF sample.
  if (!raw_ignition.has_value() || now < raw_ignition_ns || now - raw_ignition_ns >= 500000000ULL) return std::nullopt;
  return raw_ignition;
}

void Panda::poll_can_irq_diagnostics(uint64_t now, bool onroad, std::optional<bool> ignition) {
  if (hw_type != cereal::PandaState::PandaType::DOS) return;
  can_irq_diagnostics.observe_onroad(onroad);
  const auto physical_ignition = diagnostic_ignition(now);
  const bool known_idle = ignition.has_value() && !*ignition && physical_ignition.has_value() &&
                          !*physical_ignition && connected();
  can_irq_diagnostics.poll(now, known_idle,
    [this](uint16_t index, uint8_t *data, uint16_t length) { return handle->can_irq_diagnostic_read(index, data, length); },
    [](const std::string &line) { LOGW("%s", line.c_str()); });
}

std::optional<can_health_t> Panda::get_can_state(uint16_t can_number) {
  can_health_t can_health{};
  int err = handle->control_read(0xc2, can_number, 0, (unsigned char*)&can_health, sizeof(can_health));
  if (err != sizeof(can_health)) LOGE_100("Panda CAN health response invalid: request=0xc2 controller=%u expected=%zu received=%d",
                                      unsigned(can_number), sizeof(can_health), err);
  return err == sizeof(can_health) ? std::make_optional(can_health) : std::nullopt;
}

void Panda::set_loopback(bool loopback) {
  handle->control_write(0xe5, loopback, 0);
}

std::optional<std::vector<uint8_t>> Panda::get_firmware_version() {
  std::vector<uint8_t> fw_sig_buf(128);
  int read_1 = handle->control_read(0xd3, 0, 0, &fw_sig_buf[0], 64);
  int read_2 = handle->control_read(0xd4, 0, 0, &fw_sig_buf[64], 64);
  return ((read_1 == 64) && (read_2 == 64)) ? std::make_optional(fw_sig_buf) : std::nullopt;
}


bool Panda::up_to_date() {

  const auto fw_sig = get_firmware_version();
  if (!fw_sig) return false;

  const char *filename = hw_type == cereal::PandaState::PandaType::DOS ? "panda.bin.signed" : "panda_h7.bin.signed";
  const auto content = util::read_file(std::string("../../../panda/board/obj/") + filename);
  return content.size() >= fw_sig->size() &&
         memcmp(content.data() + content.size() - fw_sig->size(), fw_sig->data(), fw_sig->size()) == 0;
}

void Panda::set_power_saving(bool power_saving) {
  handle->control_write(0xe7, power_saving, 0);
}


void Panda::send_heartbeat(bool engaged, bool engaged_mads) {
  handle->control_write(0xf3, engaged, engaged_mads);
}


void Panda::set_can_fd_auto(uint16_t bus, bool enabled) {
  handle->control_write(0xe8, bus, enabled);
}


static uint8_t len_to_dlc(uint8_t len) {
  if (len <= 8) {
    return len;
  }
  if (len <= 24) {
    return 8 + ((len - 8) / 4) + ((len % 4) ? 1 : 0);
  } else {
    return 11 + (len / 16) + ((len % 16) ? 1 : 0);
  }
}

void Panda::pack_can_buffer(const capnp::List<cereal::CanData>::Reader &can_data_list,
                            std::function<void(uint8_t *, size_t)> write_func) {
  int32_t pos = 0;
  uint8_t send_buf[2 * USB_TX_SOFT_LIMIT];

  for (const auto &cmsg : can_data_list) {
    // check if the message is intended for this panda
    uint8_t bus = cmsg.getSrc();
    if (bus >= PANDA_BUS_OFFSET) {
      continue;
    }
    auto can_data = cmsg.getDat();
    uint8_t data_len_code = len_to_dlc(can_data.size());
    assert(can_data.size() <= 64);
    assert(can_data.size() == dlc_to_len[data_len_code]);

    can_header header = {};
    header.addr = cmsg.getAddress();
    header.extended = (cmsg.getAddress() >= 0x800) ? 1 : 0;
    header.data_len_code = data_len_code;
    header.bus = bus;
    header.checksum = 0;

    memcpy(&send_buf[pos], (uint8_t *)&header, sizeof(can_header));
    memcpy(&send_buf[pos + sizeof(can_header)], (uint8_t *)can_data.begin(), can_data.size());
    uint32_t msg_size = sizeof(can_header) + can_data.size();

    // set checksum
    ((can_header *) &send_buf[pos])->checksum = calculate_checksum(&send_buf[pos], msg_size);

    pos += msg_size;

    if (pos >= USB_TX_SOFT_LIMIT) {
      write_func(send_buf, pos);
      pos = 0;
    }
  }

  // send remaining packets
  if (pos > 0) write_func(send_buf, pos);
}

void Panda::can_send(const capnp::List<cereal::CanData>::Reader &can_data_list) {
  pack_can_buffer(can_data_list, [=](uint8_t* data, size_t size) {
    handle->bulk_write(3, data, size);
  });
}

bool Panda::can_receive(std::vector<can_frame>& out_vec) {
  // Check if enough space left in buffer to store RECV_SIZE data
  assert(receive_buffer_size + RECV_SIZE <= sizeof(receive_buffer));

  int recv = handle->bulk_read(0x81, &receive_buffer[receive_buffer_size], RECV_SIZE);

  if (PANDAD_MAXOUT) {
    static uint8_t junk[RECV_SIZE];
    handle->bulk_read(0xab, junk, RECV_SIZE - recv);
  }

  bool ret = true;
  if (recv > 0) {
    receive_buffer_size += recv;
    ret = unpack_can_buffer(receive_buffer, receive_buffer_size, out_vec);
  }
  return ret;
}

void Panda::can_reset_communications() {
  handle->control_write(0xc0, 0, 0);
}

bool Panda::unpack_can_buffer(uint8_t *data, uint32_t &size, std::vector<can_frame> &out_vec) {
  int pos = 0;

  while (pos + sizeof(can_header) <= size) {
    can_header header;
    memcpy(&header, &data[pos], sizeof(can_header));

    const uint8_t data_len = dlc_to_len[header.data_len_code];
    if (pos + sizeof(can_header) + data_len > size) {
      // we don't have all the data for this message yet
      break;
    }

    if (calculate_checksum(&data[pos], sizeof(can_header) + data_len) != 0) {
      LOGE("Panda CAN checksum failed");
      size = 0;
      can_reset_communications();
      return false;
    }

    can_frame &canData = out_vec.emplace_back();
    canData.address = header.addr;
    canData.src = header.bus;
    if (header.rejected) {
      canData.src += CAN_REJECTED_BUS_OFFSET;
    }
    if (header.returned) {
      canData.src += CAN_RETURNED_BUS_OFFSET;
    }

    canData.dat.assign((char *)&data[pos + sizeof(can_header)], data_len);

    pos += sizeof(can_header) + data_len;
  }

  // move the overflowing data to the beginning of the buffer for the next round
  memmove(data, &data[pos], size - pos);
  size -= pos;

  return true;
}

uint8_t Panda::calculate_checksum(uint8_t *data, uint32_t len) {
  uint8_t checksum = 0U;
  for (uint32_t i = 0U; i < len; i++) {
    checksum ^= data[i];
  }
  return checksum;
}

bool Panda::connected() { return handle->connected; }
bool Panda::comms_healthy() { return handle->comms_healthy; }
