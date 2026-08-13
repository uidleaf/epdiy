#pragma once
#include <stdbool.h>
#include <esp_err.h>

#ifdef __cplusplus
extern "C" {
#endif

// Initialize the provisioning manager and check if provisioned.
// If not provisioned, it starts the SoftAP web provisioning service.
void wifi_prov_start(void);

// Returns true if the device is provisioned.
bool wifi_prov_is_provisioned(void);

// Returns the current status string (e.g., "未配网", "配网中...", "已连接 IP: x.x.x.x")
void wifi_prov_get_status_text(char* buf, int max_len);

// Returns the QR code payload URL if not provisioned.
// Returns empty string if already provisioned.
void wifi_prov_get_qr_payload(char* buf, int max_len);

// Reset provisioning (for testing/clearing)
void wifi_prov_reset(void);

// Poll for custom Web UI submission
bool wifi_prov_check_custom_web(void);

#ifdef __cplusplus
}
#endif
