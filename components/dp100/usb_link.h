#pragma once

#include "esphome/core/defines.h"

#ifdef USE_DP100_USB

#include <atomic>

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include "esphome/components/usb_host/usb_host.h"

#include "protocol.h"

namespace esphome::dp100 {

class DP100;

/// Carries reports between the driver and the HID interface of a DP100. The interface has one interrupt endpoint in
/// each direction and the reports have no IDs, so nothing else of HID is needed.
class UsbLink final : public usb_host::USBClient {
 public:
  using usb_host::USBClient::USBClient;

  void setup() override;
  void loop() override;
  void set_supply(DP100 *supply) { this->supply_ = supply; }
  bool send(const Report &report);

 protected:
  struct Received {
    uint8_t size;
    Report report;
  };

  void on_connected() override;
  void on_disconnected() override;
  bool find_endpoints_();
  void listen_();

  DP100 *supply_{nullptr};
  QueueHandle_t received_{nullptr};
  uint8_t interface_{0};
  uint8_t in_endpoint_{0};
  uint8_t out_endpoint_{0};
  bool claimed_{false};
  // Shared with the USB task
  std::atomic<bool> active_{false};
  std::atomic<bool> listening_{false};
  std::atomic<bool> sending_{false};
  std::atomic<bool> in_failed_{false};
  std::atomic<bool> out_failed_{false};
  uint32_t failed_at_{0};
};

}  // namespace esphome::dp100

#endif  // USE_DP100_USB
