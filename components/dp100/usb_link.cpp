#include "usb_link.h"

#ifdef USE_DP100_USB

#include "esphome/core/application.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

#include "dp100.h"

namespace esphome::dp100 {

ESPHOME_LOG_TAG(TAG, "dp100.usb");

static constexpr UBaseType_t QUEUE_LENGTH = 4;
static constexpr uint32_t RECOVER_INTERVAL_MS = 100;

void UsbLink::setup() {
  this->received_ = xQueueCreate(QUEUE_LENGTH, sizeof(Received));
  if (this->received_ == nullptr) {
    this->mark_failed(LOG_STR("Out of memory"));
    return;
  }
  USBClient::setup();
}

void UsbLink::loop() {
  this->process_usb_events_();

  Received received;
  while (xQueueReceive(this->received_, &received, 0) == pdTRUE) {
    if (this->active_)
      this->supply_->on_usb_report(received.report.data(), received.size);
  }

  if (!this->active_)
    return;
  if ((this->in_failed_ || this->out_failed_) && millis() - this->failed_at_ >= RECOVER_INTERVAL_MS) {
    // An endpoint stays halted after an error until told otherwise
    this->failed_at_ = millis();
    for (const uint8_t endpoint : {this->in_endpoint_, this->out_endpoint_}) {
      std::atomic<bool> &failed = endpoint == this->in_endpoint_ ? this->in_failed_ : this->out_failed_;
      if (failed.exchange(false)) {
        usb_host_endpoint_flush(this->device_handle_, endpoint);
        usb_host_endpoint_clear(this->device_handle_, endpoint);
      }
    }
  }
  if (!this->listening_ && !this->in_failed_)
    this->listen_();
}

bool UsbLink::find_endpoints_() {
  const usb_config_desc_t *config;
  if (usb_host_get_active_config_descriptor(this->device_handle_, &config) != ESP_OK)
    return false;
  for (uint8_t number = 0; number < config->bNumInterfaces; number++) {
    int offset = 0;
    const usb_intf_desc_t *interface = usb_parse_interface_descriptor(config, number, 0, &offset);
    if (interface == nullptr || interface->bInterfaceClass != USB_CLASS_HID)
      continue;
    this->in_endpoint_ = this->out_endpoint_ = 0;
    for (uint8_t i = 0; i < interface->bNumEndpoints; i++) {
      int endpoint_offset = offset;
      const usb_ep_desc_t *endpoint =
          usb_parse_endpoint_descriptor_by_index(interface, i, config->wTotalLength, &endpoint_offset);
      if (endpoint == nullptr || USB_EP_DESC_GET_XFERTYPE(endpoint) != USB_TRANSFER_TYPE_INTR)
        continue;
      if (USB_EP_DESC_GET_EP_DIR(endpoint) != 0) {
        this->in_endpoint_ = endpoint->bEndpointAddress;
      } else {
        this->out_endpoint_ = endpoint->bEndpointAddress;
      }
    }
    if (this->in_endpoint_ != 0 && this->out_endpoint_ != 0) {
      this->interface_ = number;
      return true;
    }
  }
  return false;
}

void UsbLink::on_connected() {
  if (!this->find_endpoints_()) {
    ESP_LOGE(TAG, "This DP100 has no usable HID interface");
    this->disconnect();
    return;
  }
  const esp_err_t err = usb_host_interface_claim(this->handle_, this->device_handle_, this->interface_, 0);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Claiming the interface failed: %s", esp_err_to_name(err));
    this->disconnect();
    return;
  }
  this->claimed_ = true;
  xQueueReset(this->received_);
  this->listening_ = this->sending_ = this->in_failed_ = this->out_failed_ = false;
  this->active_ = true;
  this->listen_();
  this->supply_->on_usb_connected();
}

void UsbLink::on_disconnected() {
  this->active_ = false;
  if (this->claimed_) {
    this->claimed_ = false;
    for (const uint8_t endpoint : {this->in_endpoint_, this->out_endpoint_}) {
      usb_host_endpoint_halt(this->device_handle_, endpoint);
      usb_host_endpoint_flush(this->device_handle_, endpoint);
    }
    usb_host_interface_release(this->handle_, this->device_handle_, this->interface_);
    this->supply_->on_usb_disconnected();
  }
  USBClient::on_disconnected();
}

void UsbLink::listen_() {
  this->listening_ = true;
  // CALLBACK CONTEXT: USB task
  const auto callback = [this](const usb_host::TransferStatus &status) {
    if (status.success) {
      Received received;
      received.size = std::min(status.data_len, REPORT_SIZE);
      memcpy(received.report.data(), status.data, received.size);
      // If it is full, the driver asks again
      xQueueSend(this->received_, &received, 0);
    } else if (this->active_) {
      ESP_LOGD(TAG, "Receiving failed: %u", status.error_code);
      this->in_failed_ = true;
    }
    if (status.success && this->active_) {
      this->listen_();
    } else {
      this->listening_ = false;
    }
    App.wake_loop_threadsafe();
  };
  if (!this->transfer_in(this->in_endpoint_, callback, REPORT_SIZE))
    this->listening_ = false;
}

bool UsbLink::send(const Report &report) {
  if (!this->active_ || this->sending_ || this->out_failed_)
    return false;
  this->sending_ = true;
  // CALLBACK CONTEXT: USB task
  const auto callback = [this](const usb_host::TransferStatus &status) {
    if (!status.success && this->active_) {
      ESP_LOGD(TAG, "Sending failed: %u", status.error_code);
      this->out_failed_ = true;
    }
    this->sending_ = false;
  };
  if (!this->transfer_out(this->out_endpoint_, callback, report.data(), report.size())) {
    this->sending_ = false;
    return false;
  }
  return true;
}

}  // namespace esphome::dp100

#endif  // USE_DP100_USB
