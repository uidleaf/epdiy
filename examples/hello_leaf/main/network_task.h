#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#ifdef __cplusplus
extern "C" {
#endif

// ── Command types from UI task to Network task ───────────────
typedef enum {
    NET_CMD_DISCOVER_SERVERS = 0,  // mDNS scan for _leafreader._tcp
    NET_CMD_CONNECT_SERVER,        // set server host/IP + verify
    NET_CMD_FETCH_BOOK_LIST,       // GET /api/books
    NET_CMD_FETCH_PAGE,            // GET /api/books/{book_id}/pages/{n}
    NET_CMD_FETCH_PREFETCH,        // background prefetch next 2 pages
    NET_CMD_POST_PROGRESS,         // POST reading progress
    NET_CMD_FETCH_ALBUM_LIST,      // GET /api/albums
    NET_CMD_FETCH_ALBUM_IMAGE,     // GET /api/albums/{id}/image
} net_cmd_type_t;

// ── Command structure ───────────────────────────────────────
typedef struct {
    net_cmd_type_t type;
    int book_id;
    int page_number;
    int album_id;
    char server_host[128];       // for CONNECT_SERVER
    int server_port;
} net_command_t;

// ── Response types from Network task to UI task ─────────────
typedef enum {
    NET_RSP_SERVERS_FOUND = 0,   // mDNS results
    NET_RSP_SERVER_CONNECTED,    // server verified
    NET_RSP_SERVER_FAILED,       // connection failed
    NET_RSP_BOOK_LIST,           // book list data (pointer to allocated string)
    NET_RSP_PAGE_READY,          // page decoded into fb, ready to display
    NET_RSP_PAGE_FAILED,         // page fetch/decode failed
    NET_RSP_PREFETCH_DONE,       // prefetch complete (silent)
    NET_RSP_PROGRESS_OK,         // progress synced
    NET_RSP_ALBUM_LIST,          // album list data
    NET_RSP_ALBUM_IMAGE_READY,   // album image decoded into fb
    NET_RSP_ERROR,               // generic error
} net_rsp_type_t;

// ── Response structure ──────────────────────────────────────
typedef struct {
    net_rsp_type_t type;
    int book_id;
    int page_number;
    int total_pages;             // from server X-Total-Pages header
    int album_id;
    char *data_ptr;              // heap-allocated string for lists (caller must free)
    char message[128];           // error or status message
} net_response_t;

// ── Server info (discovered or manual) ──────────────────────
typedef struct {
    char host[128];
    int port;
    char name[64];
} server_info_t;

#define MAX_SERVERS 8

// ── Global queues (created by main, used by tasks) ──────────
extern QueueHandle_t net_cmd_queue;
extern QueueHandle_t net_rsp_queue;
extern SemaphoreHandle_t fb_mutex;
extern SemaphoreHandle_t display_mutex;

// Current connected server
extern server_info_t g_server;
extern bool g_server_connected;

// ── Network task entry point ────────────────────────────────
void network_task(void *pvParameters);

#ifdef __cplusplus
}
#endif
