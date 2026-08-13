#include "network_task.h"
#include "rle_decoder.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <esp_log.h>
#include <esp_http_client.h>
#include <esp_wifi.h>
#include <mdns.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

static const char *TAG = "net_task";

// Global queues, mutexes, server info — defined in main.c, declared extern in network_task.h
// Framebuffers fb/prev_fb — defined in main.c, declared extern in driver.h
extern uint8_t *fb;
extern uint8_t *prev_fb;

#define FB_SIZE 96000

// ── Prefetch cache (in PSRAM if available) ────────────────
#define PREFETCH_COUNT 2
static uint8_t *prefetch_cache[PREFETCH_COUNT] = {NULL, NULL};
static int prefetch_page_nums[PREFETCH_COUNT] = {-1, -1};
static int prefetch_book_id = -1;

// ── HTTP buffer (reusable, allocated once) ────────────────
#define HTTP_BUF_SIZE (FB_SIZE * 4)  // worst-case RLE (random data ~300%)
static uint8_t *http_buf = NULL;

// ═══════════════════════════════════════════════════════════
// Helpers
// ═══════════════════════════════════════════════════════════

static char server_url[256];
static void build_url(const char *path) {
    // Cap host at 64 chars so the URL can never overflow 256 even with the
    // longest 128-byte path. Server addresses are IPs / short hostnames.
    snprintf(server_url, sizeof(server_url), "http://%.64s:%d%s",
             g_server.host, g_server.port, path);
}

static esp_err_t http_get_binary(const char *url, uint8_t **out_data, int *out_len) {
    esp_http_client_config_t config = {
        .url = url,
        .method = HTTP_METHOD_GET,
        .timeout_ms = 10000,
        .buffer_size = 4096,
        .user_agent = "LeafReader-ESP32/1.0",
    };
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (!client) return ESP_FAIL;

    esp_err_t err = esp_http_client_open(client, 0);
    if (err != ESP_OK) {
        esp_http_client_cleanup(client);
        return err;
    }

    int content_len = esp_http_client_fetch_headers(client);
    if (content_len < 0) {
        esp_http_client_cleanup(client);
        return ESP_FAIL;
    }

    // Read into reusable buffer
    int total_read = 0;
    int read_len;
    do {
        read_len = esp_http_client_read(client, (char *)http_buf + total_read,
                                        HTTP_BUF_SIZE - total_read);
        if (read_len > 0) total_read += read_len;
    } while (read_len > 0 && total_read < HTTP_BUF_SIZE);

    esp_http_client_close(client);
    esp_http_client_cleanup(client);

    if (total_read <= 0) return ESP_FAIL;

    *out_data = http_buf;
    *out_len = total_read;
    return ESP_OK;
}

static void send_response(net_response_t *rsp) {
    if (net_rsp_queue) {
        xQueueSend(net_rsp_queue, rsp, pdMS_TO_TICKS(100));
    }
}

// ═══════════════════════════════════════════════════════════
// mDNS Discovery
// ═══════════════════════════════════════════════════════════

static void handle_discover_servers(void) {
    ESP_LOGI(TAG, "Starting mDNS query for _leafreader._tcp...");

    mdns_result_t *results = NULL;
    esp_err_t err = mdns_query_ptr("_leafreader", "_tcp", 3000, MAX_SERVERS, &results);

    net_response_t rsp = { .type = NET_RSP_SERVERS_FOUND };

    if (err == ESP_OK && results) {
        int count = 0;
        mdns_result_t *r = results;
        char *json = malloc(2048);
        if (json) {
            int off = snprintf(json, 2048, "[");
            while (r && count < MAX_SERVERS) {
                if (r->addr && r->addr->addr.type == ESP_IPADDR_TYPE_V4) {
                    if (off > 1) off += snprintf(json + off, 2048 - off, ",");
                    off += snprintf(json + off, 2048 - off,
                                    "{\"host\":\"" IPSTR "\",\"port\":%d,\"name\":\"%s\"}",
                                    IP2STR(&r->addr->addr.u_addr.ip4),
                                    r->port, r->instance_name ? r->instance_name : "");
                    count++;
                }
                r = r->next;
            }
            off += snprintf(json + off, 2048 - off, "]");
            rsp.data_ptr = json;
        }
        mdns_query_results_free(results);
        rsp.message[0] = '\0';
        snprintf(rsp.message, sizeof(rsp.message), "Found %d server(s)", count);
    } else {
        rsp.data_ptr = NULL;
        snprintf(rsp.message, sizeof(rsp.message), "No servers found");
    }

    send_response(&rsp);
}

// ═══════════════════════════════════════════════════════════
// Server Connection
// ═══════════════════════════════════════════════════════════

static void handle_connect_server(const char *host, int port) {
    strncpy(g_server.host, host, sizeof(g_server.host) - 1);
    g_server.port = port;
    g_server.host[sizeof(g_server.host) - 1] = '\0';

    build_url("/api/discover");
    uint8_t *data;
    int len;
    esp_err_t err = http_get_binary(server_url, &data, &len);

    net_response_t rsp = { .type = NET_RSP_SERVER_CONNECTED };
    if (err == ESP_OK && len > 0) {
        g_server_connected = true;
        snprintf(rsp.message, sizeof(rsp.message), "Connected to %.64s:%d", host, port);
        ESP_LOGI(TAG, "%s", rsp.message);
    } else {
        g_server_connected = false;
        rsp.type = NET_RSP_SERVER_FAILED;
        snprintf(rsp.message, sizeof(rsp.message), "Failed to connect to %.64s:%d", host, port);
    }
    send_response(&rsp);
}

// ═══════════════════════════════════════════════════════════
// Book List
// ═══════════════════════════════════════════════════════════

static void handle_fetch_book_list(void) {
    build_url("/api/books");
    uint8_t *data;
    int len;
    esp_err_t err = http_get_binary(server_url, &data, &len);

    net_response_t rsp = { .type = NET_RSP_BOOK_LIST };
    if (err == ESP_OK && len > 0) {
        rsp.data_ptr = malloc(len + 1);
        if (rsp.data_ptr) {
            memcpy(rsp.data_ptr, data, len);
            rsp.data_ptr[len] = '\0';
        }
    } else {
        snprintf(rsp.message, sizeof(rsp.message), "Failed to fetch book list");
    }
    send_response(&rsp);
}

// ═══════════════════════════════════════════════════════════
// Page Fetch (Critical Path)
// ═══════════════════════════════════════════════════════════

static void handle_fetch_page(int book_id, int page_number, bool is_prefetch) {
    char path[128];
    snprintf(path, sizeof(path), "/api/books/%d/pages/%d", book_id, page_number);
    build_url(path);

    uint8_t *data;
    int len;
    esp_err_t err = http_get_binary(server_url, &data, &len);

    if (err != ESP_OK || len <= 8) {
        if (!is_prefetch) {
            net_response_t rsp = { .type = NET_RSP_PAGE_FAILED, .book_id = book_id, .page_number = page_number };
            snprintf(rsp.message, sizeof(rsp.message), "HTTP fetch failed");
            send_response(&rsp);
        }
        return;
    }

    if (is_prefetch) {
        // Store in prefetch cache
        int slot = -1;
        for (int i = 0; i < PREFETCH_COUNT; i++) {
            if (prefetch_page_nums[i] == page_number && prefetch_book_id == book_id) {
                slot = i; break;  // already cached
            }
        }
        if (slot < 0) {
            // Find empty or LRU slot
            for (int i = 0; i < PREFETCH_COUNT; i++) {
                if (prefetch_page_nums[i] < 0) { slot = i; break; }
            }
            if (slot < 0) slot = 0;  // overwrite oldest
        }
        if (prefetch_cache[slot] == NULL) {
            prefetch_cache[slot] = heap_caps_malloc(FB_SIZE, MALLOC_CAP_SPIRAM);
        }
        if (prefetch_cache[slot]) {
            // Decode into cache
            memset(prefetch_cache[slot], 0, FB_SIZE);
            rle_decode_to_fb(data, len, prefetch_cache[slot], FB_SIZE);
            prefetch_page_nums[slot] = page_number;
            prefetch_book_id = book_id;
            ESP_LOGI(TAG, "Prefetched page %d into slot %d (%d bytes RLE)", page_number, slot, len);
        }
    } else {
        // Check prefetch cache first
        bool from_cache = false;
        for (int i = 0; i < PREFETCH_COUNT; i++) {
            if (prefetch_page_nums[i] == page_number && prefetch_book_id == book_id && prefetch_cache[i]) {
                // Copy from cache to fb
                if (xSemaphoreTake(fb_mutex, pdMS_TO_TICKS(500)) == pdTRUE) {
                    memcpy(fb, prefetch_cache[i], FB_SIZE);
                    if (prev_fb) memcpy(prev_fb, prefetch_cache[i], FB_SIZE);
                    xSemaphoreGive(fb_mutex);
                }
                prefetch_page_nums[i] = -1;  // invalidate cache slot
                from_cache = true;
                ESP_LOGI(TAG, "Page %d served from prefetch cache", page_number);
                break;
            }
        }

        if (!from_cache) {
            // Decode directly into fb
            if (xSemaphoreTake(fb_mutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
                rle_decode_to_fb(data, len, fb, FB_SIZE);
                // Update prev_fb to match (avoid spurious diff on first display)
                if (prev_fb) memcpy(prev_fb, fb, FB_SIZE);
                xSemaphoreGive(fb_mutex);
            }
        }

        net_response_t rsp = { .type = NET_RSP_PAGE_READY, .book_id = book_id, .page_number = page_number };
        send_response(&rsp);
    }
}

// ═══════════════════════════════════════════════════════════
// Progress
// ═══════════════════════════════════════════════════════════

static void handle_post_progress(int book_id, int page_number) {
    char path[128];
    // Get device MAC
    uint8_t mac[6];
    esp_wifi_get_mac(WIFI_IF_STA, mac);
    snprintf(path, sizeof(path), "/api/devices/%02X:%02X:%02X:%02X:%02X:%02X/progress",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    build_url(path);

    // POST JSON body
    char body[64];
    snprintf(body, sizeof(body), "{\"book_id\":%d,\"current_page\":%d}", book_id, page_number);

    esp_http_client_config_t config = {
        .url = server_url,
        .method = HTTP_METHOD_POST,
        .timeout_ms = 5000,
        .user_agent = "LeafReader-ESP32/1.0",
    };
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (client) {
        esp_http_client_set_header(client, "Content-Type", "application/json");
        esp_http_client_set_post_field(client, body, strlen(body));
        esp_http_client_perform(client);
        esp_http_client_cleanup(client);
    }
    // Best-effort; no response to UI needed
}

// ═══════════════════════════════════════════════════════════
// Album
// ═══════════════════════════════════════════════════════════

static void handle_fetch_album_list(void) {
    build_url("/api/albums");
    uint8_t *data;
    int len;
    esp_err_t err = http_get_binary(server_url, &data, &len);

    net_response_t rsp = { .type = NET_RSP_ALBUM_LIST };
    if (err == ESP_OK && len > 0) {
        rsp.data_ptr = malloc(len + 1);
        if (rsp.data_ptr) {
            memcpy(rsp.data_ptr, data, len);
            rsp.data_ptr[len] = '\0';
        }
    }
    send_response(&rsp);
}

static void handle_fetch_album_image(int album_id) {
    char path[64];
    snprintf(path, sizeof(path), "/api/albums/%d/image", album_id);
    build_url(path);

    uint8_t *data;
    int len;
    esp_err_t err = http_get_binary(server_url, &data, &len);

    net_response_t rsp = { .type = NET_RSP_ALBUM_IMAGE_READY, .album_id = album_id };
    if (err == ESP_OK && len > 8) {
        if (xSemaphoreTake(fb_mutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
            rle_decode_to_fb(data, len, fb, FB_SIZE);
            if (prev_fb) memcpy(prev_fb, fb, FB_SIZE);
            xSemaphoreGive(fb_mutex);
        }
    } else {
        rsp.type = NET_RSP_ERROR;
        snprintf(rsp.message, sizeof(rsp.message), "Failed to fetch album image");
    }
    send_response(&rsp);
}

// ═══════════════════════════════════════════════════════════
// Task Entry
// ═══════════════════════════════════════════════════════════

void network_task(void *pvParameters) {
    ESP_LOGI(TAG, "Network task started");

    // Allocate reusable HTTP buffer (PSRAM if available)
    http_buf = heap_caps_malloc(HTTP_BUF_SIZE, MALLOC_CAP_SPIRAM);
    if (!http_buf) {
        http_buf = heap_caps_malloc(HTTP_BUF_SIZE, MALLOC_CAP_8BIT);
    }
    if (!http_buf) {
        ESP_LOGE(TAG, "Failed to allocate HTTP buffer!");
        vTaskDelete(NULL);
        return;
    }

    // Allocate prefetch cache slots
    for (int i = 0; i < PREFETCH_COUNT; i++) {
        prefetch_cache[i] = heap_caps_malloc(FB_SIZE, MALLOC_CAP_SPIRAM);
        prefetch_page_nums[i] = -1;
    }

    net_command_t cmd;
    net_response_t rsp;

    while (1) {
        // Block waiting for command from UI task
        if (xQueueReceive(net_cmd_queue, &cmd, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        memset(&rsp, 0, sizeof(rsp));

        switch (cmd.type) {
        case NET_CMD_DISCOVER_SERVERS:
            handle_discover_servers();
            break;

        case NET_CMD_CONNECT_SERVER:
            handle_connect_server(cmd.server_host, cmd.server_port);
            break;

        case NET_CMD_FETCH_BOOK_LIST:
            handle_fetch_book_list();
            break;

        case NET_CMD_FETCH_PAGE:
            handle_fetch_page(cmd.book_id, cmd.page_number, false);
            break;

        case NET_CMD_FETCH_PREFETCH:
            handle_fetch_page(cmd.book_id, cmd.page_number, true);
            break;

        case NET_CMD_POST_PROGRESS:
            handle_post_progress(cmd.book_id, cmd.page_number);
            break;

        case NET_CMD_FETCH_ALBUM_LIST:
            handle_fetch_album_list();
            break;

        case NET_CMD_FETCH_ALBUM_IMAGE:
            handle_fetch_album_image(cmd.album_id);
            break;

        default:
            ESP_LOGW(TAG, "Unknown command type: %d", cmd.type);
            break;
        }
    }
}
