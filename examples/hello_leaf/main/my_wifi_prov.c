#include "my_wifi_prov.h"
#include <stdio.h>
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/event_groups.h>
#include <esp_log.h>
#include <esp_wifi.h>
#include <esp_event.h>
#include <nvs_flash.h>
#include <esp_http_server.h>
#include <network_provisioning/manager.h>
#include <network_provisioning/scheme_softap.h>

static const char *TAG = "my_wifi_prov";

static bool is_provisioned = false;
static char current_status[64] = "未配网";
static char qr_payload[200] = {0};
static bool is_deinit_called = false;

bool custom_web_prov_triggered = false;
wifi_config_t custom_web_wifi_config = {0};

static esp_err_t root_get_handler(httpd_req_t *req) {
    const char* html = "<!DOCTYPE html><html lang='en'><head><meta charset='UTF-8'><meta name='viewport' content='width=device-width, initial-scale=1.0'><title>Hello Leaf - Wi-Fi Setup</title><style>body{font-family:'Segoe UI',Tahoma,Geneva,Verdana,sans-serif;background:#0f172a;color:#f8fafc;display:flex;justify-content:center;align-items:center;height:100vh;margin:0;}.card{background:#1e293b;padding:2rem;border-radius:1rem;box-shadow:0 10px 15px -3px rgba(0,0,0,0.5);text-align:center;max-width:400px;width:90%;}h1{margin-bottom:0.5rem;color:#38bdf8;}p{color:#94a3b8;margin-bottom:2rem;}input,select{width:100%;padding:0.75rem;margin-bottom:1rem;border-radius:0.5rem;border:1px solid #334155;background:#0f172a;color:#f8fafc;box-sizing:border-box;outline:none;transition:border 0.3s;}input:focus,select:focus{border:1px solid #38bdf8;}button{background:#38bdf8;color:#0f172a;border:none;padding:0.75rem 2rem;border-radius:0.5rem;font-weight:bold;cursor:pointer;transition:background 0.3s;width:100%;}button:hover{background:#0ea5e9;}.alert{display:none;padding:1rem;border-radius:0.5rem;background:#10b981;color:#fff;margin-top:1rem;}</style></head><body><div class='card'><h1>Hello Leaf</h1><p>Connect to your Wi-Fi network</p><form id='wifi-form'><select id='ssid-select'><option value=''>Scanning Wi-Fi...</option></select><input type='text' id='ssid' placeholder='Wi-Fi Name (SSID)' style='display:none;'><input type='password' id='pass' placeholder='Password'><button type='submit'>Connect</button></form><div id='alert' class='alert'>Connecting... Please check the E-ink display!</div></div><script>document.getElementById('ssid-select').addEventListener('change',function(e){if(e.target.value==='__manual__'){document.getElementById('ssid').style.display='block';document.getElementById('ssid').required=true;}else{document.getElementById('ssid').style.display='none';document.getElementById('ssid').required=false;}});fetch('/scan').then(r=>r.json()).then(data=>{let sel=document.getElementById('ssid-select');sel.innerHTML='';if(data.length===0){sel.innerHTML='<option value=\"__manual__\">No networks found. Enter manually.</option>';document.getElementById('ssid').style.display='block';}else{data.forEach(net=>{let opt=document.createElement('option');opt.value=net.ssid;opt.textContent=net.ssid+' ('+net.rssi+' dBm)';sel.appendChild(opt);});let opt=document.createElement('option');opt.value='__manual__';opt.textContent='Enter manually...';sel.appendChild(opt);}}).catch(()=>{let sel=document.getElementById('ssid-select');sel.innerHTML='<option value=\"__manual__\">Scan failed. Enter manually.</option>';document.getElementById('ssid').style.display='block';});document.getElementById('wifi-form').addEventListener('submit', function(e){e.preventDefault();let ssid=document.getElementById('ssid-select').value;if(ssid==='__manual__') ssid=document.getElementById('ssid').value;const pass=document.getElementById('pass').value;document.getElementById('wifi-form').style.display='none';document.getElementById('alert').style.display='block';fetch('/setup',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:'ssid='+encodeURIComponent(ssid)+'&pass='+encodeURIComponent(pass)});});</script></body></html>";
    httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static esp_err_t setup_post_handler(httpd_req_t *req) {
    char buf[128];
    int ret, remaining = req->content_len;
    if (remaining >= sizeof(buf)) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    if ((ret = httpd_req_recv(req, buf, remaining)) <= 0) {
        if (ret == HTTPD_SOCK_ERR_TIMEOUT) {
            httpd_resp_send_408(req);
        }
        return ESP_FAIL;
    }
    buf[ret] = '\0';
    
    char ssid[64] = {0};
    char pass[64] = {0};
    httpd_query_key_value(buf, "ssid", ssid, sizeof(ssid));
    httpd_query_key_value(buf, "pass", pass, sizeof(pass));
    
    ESP_LOGI(TAG, "Web UI Setup POST: ssid=%s, pass=%s", ssid, pass);
    
    memset(&custom_web_wifi_config, 0, sizeof(wifi_config_t));
    strcpy((char*)custom_web_wifi_config.sta.ssid, ssid);
    strcpy((char*)custom_web_wifi_config.sta.password, pass);
    custom_web_prov_triggered = true;
    
    strcpy(current_status, "正在连接...");
    httpd_resp_send(req, "OK", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static esp_err_t scan_get_handler(httpd_req_t *req) {
    wifi_scan_config_t scan_config = { 0 };
    esp_wifi_scan_start(&scan_config, true); // blocking scan
    
    uint16_t ap_count = 0;
    esp_wifi_scan_get_ap_num(&ap_count);
    
    wifi_ap_record_t *ap_records = malloc(sizeof(wifi_ap_record_t) * ap_count);
    if (!ap_records) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    esp_wifi_scan_get_ap_records(&ap_count, ap_records);
    
    if (ap_count > 30) ap_count = 30; // limit buffer size
    
    char *json_buf = malloc(2048);
    if (!json_buf) {
        free(ap_records);
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    
    int offset = 0;
    offset += snprintf(json_buf + offset, 2048 - offset, "[");
    for (int i = 0; i < ap_count; i++) {
        if (i > 0) offset += snprintf(json_buf + offset, 2048 - offset, ",");
        offset += snprintf(json_buf + offset, 2048 - offset, "{\"ssid\":\"%s\",\"rssi\":%d}", (char *)ap_records[i].ssid, ap_records[i].rssi);
    }
    offset += snprintf(json_buf + offset, 2048 - offset, "]");
    
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json_buf, offset);
    
    free(ap_records);
    free(json_buf);
    return ESP_OK;
}

static void event_handler(void *arg, esp_event_base_t event_base,
                          int32_t event_id, void *event_data)
{
    if (event_base == NETWORK_PROV_EVENT) {
        switch (event_id) {
        case NETWORK_PROV_START:
            ESP_LOGI(TAG, "Provisioning started");
            strcpy(current_status, "配网中...");
            break;
        case NETWORK_PROV_WIFI_CRED_RECV:
            ESP_LOGI(TAG, "Received Wi-Fi credentials");
            strcpy(current_status, "正在连接...");
            break;
        case NETWORK_PROV_WIFI_CRED_FAIL:
            ESP_LOGE(TAG, "Provisioning failed!");
            strcpy(current_status, "连接失败");
            network_prov_mgr_reset_wifi_sm_state_on_failure();
            break;
        case NETWORK_PROV_WIFI_CRED_SUCCESS:
            ESP_LOGI(TAG, "Provisioning successful");
            strcpy(current_status, "连接成功");
            is_provisioned = true;
            break;
        case NETWORK_PROV_END:
            if (!is_deinit_called) {
                is_deinit_called = true;
                network_prov_mgr_deinit();
            }
            break;
        default:
            break;
        }
    } else if (event_base == WIFI_EVENT) {
        switch (event_id) {
        case WIFI_EVENT_STA_START:
            esp_wifi_connect();
            break;
        case WIFI_EVENT_STA_DISCONNECTED:
            ESP_LOGI(TAG, "Disconnected. Connecting to the AP again...");
            esp_wifi_connect();
            if (is_provisioned) {
                strcpy(current_status, "已断开, 重连中...");
            }
            break;
        default:
            break;
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *) event_data;
        ESP_LOGI(TAG, "Connected with IP Address:" IPSTR, IP2STR(&event->ip_info.ip));
        snprintf(current_status, sizeof(current_status), "已配网 IP: " IPSTR, IP2STR(&event->ip_info.ip));
        is_provisioned = true;
    }
}

static void get_device_service_name(char *service_name, size_t max)
{
    uint8_t eth_mac[6];
    esp_wifi_get_mac(WIFI_IF_STA, eth_mac);
    snprintf(service_name, max, "PROV_%02X%02X%02X", eth_mac[3], eth_mac[4], eth_mac[5]);
}

void wifi_prov_start(void)
{
    is_deinit_called = false;
    /* Initialize NVS partition */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    ESP_ERROR_CHECK(esp_event_handler_register(NETWORK_PROV_EVENT, ESP_EVENT_ANY_ID, &event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &event_handler, NULL));

    esp_netif_create_default_wifi_sta();
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    network_prov_mgr_config_t config = {
        .scheme = network_prov_scheme_softap,
        .scheme_event_handler = NETWORK_PROV_EVENT_HANDLER_NONE
    };

    ESP_ERROR_CHECK(network_prov_mgr_init(config));

    ESP_ERROR_CHECK(network_prov_mgr_is_wifi_provisioned(&is_provisioned));

    if (!is_provisioned) {
        ESP_LOGI(TAG, "Starting provisioning");
        char service_name[12];
        get_device_service_name(service_name, sizeof(service_name));

        network_prov_security_t security = NETWORK_PROV_SECURITY_0;
        
        // Start our own HTTP server so we can add the Web UI
        static httpd_handle_t server = NULL;
        httpd_config_t http_config = HTTPD_DEFAULT_CONFIG();
        http_config.max_uri_handlers = 10;
        http_config.uri_match_fn = httpd_uri_match_wildcard;
        
        if (httpd_start(&server, &http_config) == ESP_OK) {
            httpd_uri_t root = { .uri = "/", .method = HTTP_GET, .handler = root_get_handler, .user_ctx = NULL };
            httpd_register_uri_handler(server, &root);
            
            httpd_uri_t scan = { .uri = "/scan", .method = HTTP_GET, .handler = scan_get_handler, .user_ctx = NULL };
            httpd_register_uri_handler(server, &scan);
            
            httpd_uri_t setup = { .uri = "/setup", .method = HTTP_POST, .handler = setup_post_handler, .user_ctx = NULL };
            httpd_register_uri_handler(server, &setup);
            
            // Register an automatic redirect for Captive Portal (iOS/Android)
            httpd_uri_t captive = { .uri = "/*", .method = HTTP_GET, .handler = root_get_handler, .user_ctx = NULL };
            httpd_register_uri_handler(server, &captive);
            
            network_prov_scheme_softap_set_httpd_handle(server);
        }
        
        ESP_ERROR_CHECK(network_prov_mgr_start_provisioning(security, NULL, service_name, NULL));

        // Generate QR Code Payload for Web Provisioning
        snprintf(qr_payload, sizeof(qr_payload), "{\"ver\":\"v1\",\"name\":\"%s\",\"transport\":\"softap\",\"network\":\"wifi\"}", service_name);
        
        strcpy(current_status, "未配网");
    } else {
        ESP_LOGI(TAG, "Already provisioned, starting Wi-Fi STA");
        ESP_ERROR_CHECK(network_prov_mgr_deinit());
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        ESP_ERROR_CHECK(esp_wifi_start());
        strcpy(current_status, "已配网, 连接中...");
    }
}

bool wifi_prov_is_provisioned(void)
{
    return is_provisioned;
}

void wifi_prov_get_status_text(char* buf, int max_len)
{
    strncpy(buf, current_status, max_len);
}

void wifi_prov_get_qr_payload(char* buf, int max_len)
{
    strncpy(buf, qr_payload, max_len);
}

void wifi_prov_reset(void)
{
    esp_wifi_restore();
    network_prov_mgr_reset_wifi_provisioning();
    esp_restart();
}

bool wifi_prov_check_custom_web(void)
{
    if (custom_web_prov_triggered) {
        custom_web_prov_triggered = false; // Reset trigger
        if (!is_deinit_called) {
            is_deinit_called = true;
            network_prov_mgr_deinit();
        }
        
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &custom_web_wifi_config));
        ESP_ERROR_CHECK(esp_wifi_start());
        ESP_ERROR_CHECK(esp_wifi_connect());
        
        return true;
    }
    return false;
}
