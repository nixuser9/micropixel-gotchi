#include "platform/bluetooth/ble_advertiser.hpp"

#include "sdkconfig.h"

#if CONFIG_BT_NIMBLE_ENABLED
#include <cstdio>
#include <cstring>

#include "esp_log.h"
#include "esp_mac.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#endif

namespace micropixel::platform::bluetooth {

#if CONFIG_BT_NIMBLE_ENABLED

namespace {

constexpr char kTag[] = "ble";
// NimBLE's host callbacks carry no context, so the one advertiser registers itself here.
BleAdvertiser* active_advertiser{};

}  // namespace

esp_err_t BleAdvertiser::Start(const char* name_prefix) {
    if (name_prefix == nullptr || active_advertiser != nullptr || started_.exchange(true)) {
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t mac[6]{};
    if (esp_read_mac(mac, ESP_MAC_BT) != ESP_OK) {
        (void)esp_read_mac(mac, ESP_MAC_BASE);
    }
    (void)std::snprintf(name_.data(), name_.size(), "%s-%02X%02X", name_prefix, mac[4], mac[5]);

    esp_err_t status = nimble_port_init();
    if (status != ESP_OK) {
        ESP_LOGE(kTag, "NimBLE init failed: %s", esp_err_to_name(status));
        started_.store(false);
        return status;
    }
    active_advertiser = this;
    ble_hs_cfg.sync_cb = OnSync;
    ble_hs_cfg.reset_cb = OnReset;
    ble_svc_gap_init();
    ble_svc_gatt_init();
    if (ble_svc_gap_device_name_set(name_.data()) != 0) {
        ESP_LOGW(kTag, "could not set GAP device name");
    }
    nimble_port_freertos_init(HostTask);
    ESP_LOGI(kTag, "Bluetooth LE started as %s", name_.data());
    return ESP_OK;
}

esp_err_t BleAdvertiser::Stop() {
    if (!started_.load(std::memory_order_acquire)) {
        return ESP_OK;
    }
    // Stops the host task (it returns from nimble_port_run and deletes itself),
    // then frees the host and the controller.
    const int rc = nimble_port_stop();
    if (rc != 0) {
        ESP_LOGE(kTag, "NimBLE stop failed: rc=%d", rc);
        return ESP_FAIL;
    }
    const esp_err_t status = nimble_port_deinit();
    if (status != ESP_OK) {
        ESP_LOGE(kTag, "NimBLE deinit failed: %s", esp_err_to_name(status));
        return status;
    }
    active_advertiser = nullptr;
    advertising_.store(false, std::memory_order_release);
    connected_.store(false, std::memory_order_release);
    started_.store(false, std::memory_order_release);
    ESP_LOGI(kTag, "Bluetooth LE stopped");
    return ESP_OK;
}

void BleAdvertiser::HostTask(void*) {
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void BleAdvertiser::OnReset(int reason) {
    ESP_LOGW(kTag, "NimBLE host reset: reason=%d", reason);
    if (active_advertiser != nullptr) {
        active_advertiser->advertising_.store(false, std::memory_order_release);
        active_advertiser->connected_.store(false, std::memory_order_release);
    }
}

void BleAdvertiser::OnSync() {
    if (active_advertiser == nullptr) {
        return;
    }
    int rc = ble_hs_util_ensure_addr(0);
    if (rc == 0) {
        rc = ble_hs_id_infer_auto(0, &active_advertiser->own_address_type_);
    }
    if (rc != 0) {
        ESP_LOGE(kTag, "no usable Bluetooth address: rc=%d", rc);
        return;
    }
    uint8_t address[6]{};
    if (ble_hs_id_copy_addr(active_advertiser->own_address_type_, address, nullptr) == 0) {
        ESP_LOGI(kTag, "address %02x:%02x:%02x:%02x:%02x:%02x", address[5], address[4], address[3], address[2],
                 address[1], address[0]);
    }
    active_advertiser->Advertise();
}

void BleAdvertiser::Advertise() {
    ble_hs_adv_fields fields{};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.tx_pwr_lvl_is_present = 1;
    fields.tx_pwr_lvl = BLE_HS_ADV_TX_PWR_LVL_AUTO;
    fields.name = reinterpret_cast<const uint8_t*>(name_.data());
    fields.name_len = static_cast<uint8_t>(std::strlen(name_.data()));
    fields.name_is_complete = 1;
    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(kTag, "set advertising data failed: rc=%d", rc);
        return;
    }
    ble_gap_adv_params params{};
    params.conn_mode = BLE_GAP_CONN_MODE_UND;
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    rc = ble_gap_adv_start(own_address_type_, nullptr, BLE_HS_FOREVER, &params, OnGapEvent, this);
    if (rc != 0) {
        ESP_LOGE(kTag, "start advertising failed: rc=%d", rc);
        return;
    }
    advertising_.store(true, std::memory_order_release);
    ESP_LOGI(kTag, "advertising as %s", name_.data());
}

int BleAdvertiser::OnGapEvent(ble_gap_event* event, void* context) {
    auto* advertiser = static_cast<BleAdvertiser*>(context);
    if (event == nullptr || advertiser == nullptr) {
        return 0;
    }
    switch (event->type) {
        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status == 0) {
                advertiser->advertising_.store(false, std::memory_order_release);
                advertiser->connected_.store(true, std::memory_order_release);
                ESP_LOGI(kTag, "central connected: handle=%u", event->connect.conn_handle);
            } else {
                advertiser->Advertise();
            }
            break;
        case BLE_GAP_EVENT_DISCONNECT:
            advertiser->connected_.store(false, std::memory_order_release);
            ESP_LOGI(kTag, "central disconnected: reason=%d", event->disconnect.reason);
            advertiser->Advertise();
            break;
        case BLE_GAP_EVENT_ADV_COMPLETE:
            advertiser->Advertise();
            break;
        default:
            break;
    }
    return 0;
}

#else

esp_err_t BleAdvertiser::Start(const char*) { return ESP_ERR_NOT_SUPPORTED; }
esp_err_t BleAdvertiser::Stop() { return ESP_OK; }

#endif

}  // namespace micropixel::platform::bluetooth
