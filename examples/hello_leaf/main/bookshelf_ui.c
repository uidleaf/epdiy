/* ============================================================
 * Bookshelf UI — two-button E-ink bookshelf.
 * Draws into the shared 2-bit framebuffer (fb, defined in main.c).
 * ============================================================ */
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include "bookshelf_ui.h"
#include "bookshelf_glyphs.h"

#define BS_W 768
#define BS_H 1024
#define BS_SRC_OFFSET 212   /* (1448 - 1024) / 2 */
#define BS_GATE_OFFSET 152  /* (1072 - 768) / 2 */
#define BS_SRC_PIXELS 1448
#define BS_BYTES_PER_LINE (BS_SRC_PIXELS / 4)
#define BS_GATE_LINES 1072
#define BS_FB_SIZE (BS_SRC_PIXELS * BS_GATE_LINES / 4)
#define BS_BLACK 1
#define BS_WHITE 2

extern uint8_t *fb;

/* ---------------- books ---------------- */
typedef struct {
    const char *title;
    const char *author;
    uint8_t pct; /* 0..100 */
} bs_book_t;

static const bs_book_t bs_books[] = {
    {"三体", "刘慈欣", 68},
    {"活着", "余华", 100},
    {"百年孤独", "加西亚·马尔克斯", 42},
    {"人类简史", "尤瓦尔·赫拉利", 85},
    {"小王子", "圣埃克苏佩里", 0},
    {"围城", "钱钟书", 55},
};
#define BS_N_BOOKS (sizeof(bs_books) / sizeof(bs_books[0]))

/* ---------------- menu ---------------- */
typedef enum { BS_M_HOME = 0, BS_M_FILTER } bs_menu_kind_t;

typedef struct {
    const char *label;
    bs_menu_kind_t kind;
    uint8_t min_pct; /* filter range, inclusive */
    uint8_t max_pct;
} bs_menu_item_t;

static const bs_menu_item_t bs_menu[] = {
    {"返回主页", BS_M_HOME, 0, 100},
    {"显示全部", BS_M_FILTER, 0, 100},
    {"只看在读", BS_M_FILTER, 1, 99},
    {"只看未读", BS_M_FILTER, 0, 0},
    {"只看已读完", BS_M_FILTER, 100, 100},
};
#define BS_MENU_COUNT (sizeof(bs_menu) / sizeof(bs_menu[0]))

/* ---------------- state ---------------- */
static int bs_visible[8];
static int bs_vis_count = 0;
static int bs_focus = 0;      /* index into bs_visible */
static int bs_menu_focus = 0; /* index into bs_menu */
static int bs_open_index = 0; /* index into bs_books for the reader */

/* ============================================================
 * Framebuffer primitives (self-contained mirror of main.c)
 * ============================================================ */
static inline void bs_set_pixel(int x, int y, uint8_t color) {
    if (x < 0 || x >= BS_W || y < 0 || y >= BS_H) return;
    int source = BS_SRC_OFFSET + y;
    int gate = BS_GATE_OFFSET + (BS_W - 1) - x;
    int byte_idx = gate * BS_BYTES_PER_LINE + source / 4;
    int bit_shift = (3 - (source % 4)) * 2;
    uint8_t val = (fb[byte_idx] >> bit_shift) & 0x03;
    if (color == 1) val = 1;
    else if (color == 2) val = 2;
    else if (color == 3) {
        if (val == 1) val = 2;
        else if (val == 2) val = 1;
    }
    fb[byte_idx] &= ~(0x03 << bit_shift);
    fb[byte_idx] |= (val << bit_shift);
}

static void bs_fill_rect(int x, int y, int w, int h, uint8_t color) {
    for (int yy = y; yy < y + h; yy++) {
        for (int xx = x; xx < x + w; xx++) bs_set_pixel(xx, yy, color);
    }
}

static void bs_hline(int x, int y, int w, uint8_t color) {
    for (int i = 0; i < w; i++) bs_set_pixel(x + i, y, color);
}

static void bs_vline(int x, int y, int h, uint8_t color) {
    for (int i = 0; i < h; i++) bs_set_pixel(x, y + i, color);
}

static void bs_rect(int x, int y, int w, int h, uint8_t color) {
    bs_hline(x, y, w, color);
    bs_hline(x, y + h - 1, w, color);
    bs_vline(x, y, h, color);
    bs_vline(x + w - 1, y, h, color);
}

// Fill the whole framebuffer white (drive code 2). MUST run before drawing a
// view, otherwise previously-black focused rows stay black forever.
static void bs_clear_white(void) {
    memset(fb, 0xAA, BS_FB_SIZE);
}

/* ============================================================
 * UTF-8 + glyph rendering
 * ============================================================ */
static uint32_t bs_utf8_next(const char **s) {
    const uint8_t *p = (const uint8_t *)*s;
    uint8_t c = p[0];
    if (c < 0x80) {
        *s = (const char *)(p + 1);
        return c;
    }
    int n;
    uint32_t cp;
    if ((c & 0xE0) == 0xC0) { n = 1; cp = c & 0x1F; }
    else if ((c & 0xF0) == 0xE0) { n = 2; cp = c & 0x0F; }
    else if ((c & 0xF8) == 0xF0) { n = 3; cp = c & 0x07; }
    else {
        *s = (const char *)(p + 1);
        return 0xFFFD;
    }
    for (int i = 1; i <= n; i++) cp = (cp << 6) | (p[i] & 0x3F);
    *s = (const char *)(p + n + 1);
    return cp;
}

static int bs_glyph_index(uint32_t cp) {
    for (int i = 0; i < BS_GLYPH_COUNT; i++) {
        if (bs_codepoints[i] == cp) return i;
    }
    return -1;
}

static void bs_blit_glyph(int idx, int x, int y, int size, uint8_t color) {
    const uint8_t *px = (size == 32) ? (bs_pixels32 + idx * 128)
                                     : (bs_pixels24 + idx * 72);
    int wb = size / 8;
    for (int r = 0; r < size; r++) {
        for (int g = 0; g < wb; g++) {
            uint8_t b = px[r * wb + g];
            for (int bit = 0; bit < 8; bit++) {
                if (b & (0x80 >> bit)) bs_set_pixel(x + g * 8 + bit, y + r, color);
            }
        }
    }
}

static int bs_advance(int size) { return (size == 32) ? 36 : 27; }

static void bs_draw_text(int x, int y, const char *s, int size, uint8_t color) {
    while (*s) {
        uint32_t cp = bs_utf8_next(&s);
        int idx = bs_glyph_index(cp);
        if (idx >= 0) bs_blit_glyph(idx, x, y, size, color);
        x += bs_advance(size);
    }
}

static int bs_text_width(const char *s, int size) {
    int n = 0;
    while (*s) {
        bs_utf8_next(&s);
        n++;
    }
    return n * bs_advance(size);
}

static void bs_pct_text(int x, int y, int pct, uint8_t color) {
    char buf[8];
    snprintf(buf, sizeof(buf), "%d%%", pct);
    bs_draw_text(x, y, buf, 24, color);
}

static void bs_progress(int x, int y, int w, int pct, uint8_t ink) {
    bs_rect(x, y, w, 8, ink);
    int fw = ((w - 2) * pct) / 100;
    if (fw > 0) bs_fill_rect(x + 1, y + 1, fw, 6, ink);
}

/* ============================================================
 * Views
 * ============================================================ */
void bookshelf_draw_shelf(void) {
    bs_clear_white(); // erase stale black rows before redrawing
    /* header */
    bs_draw_text(20, 14, "书架", 32, BS_BLACK);
    char buf[12];
    snprintf(buf, sizeof(buf), "%d本", bs_vis_count);
    bs_draw_text(BS_W - 20 - bs_text_width(buf, 32), 14, buf, 32, BS_BLACK);
    bs_hline(12, 56, BS_W - 24, BS_BLACK);

    /* rows */
    int y = 64;
    const int rh = 120;
    for (int i = 0; i < bs_vis_count; i++) {
        const bs_book_t *b = &bs_books[bs_visible[i]];
        int focused = (i == bs_focus);
        uint8_t ink = focused ? BS_WHITE : BS_BLACK;
        if (focused) bs_fill_rect(12, y + 2, BS_W - 24, rh - 4, BS_BLACK);

        /* cover: bordered box with the first character */
        bs_rect(18, y + 20, 46, 64, ink);
        const char *t = b->title;
        uint32_t cp = bs_utf8_next(&t);
        int idx = bs_glyph_index(cp);
        if (idx >= 0) bs_blit_glyph(idx, 18 + 7, y + 20 + 16, 32, ink);

        bs_draw_text(78, y + 14, b->title, 32, ink);
        bs_draw_text(78, y + 54, b->author, 24, ink);
        bs_progress(78, y + 88, 500, b->pct, ink);
        bs_pct_text(78 + 500 + 12, y + 82, b->pct, ink);
        y += rh;
    }

    /* footer legend */
    bs_hline(12, 940, BS_W - 24, BS_BLACK);
    bs_draw_text(20, 950, "短按上下移动焦点", 24, BS_BLACK);
    bs_draw_text(20, 976, "长按上呼出菜单 长按下打开", 24, BS_BLACK);
}

void bookshelf_draw_menu(void) {
    bs_clear_white(); // erase stale focused item backgrounds
    const int px = 120, py = 340, pw = 528;
    int ph = 56 + (int)BS_MENU_COUNT * 56;
    bs_rect(px, py, pw, ph, BS_BLACK);
    bs_draw_text(px + 16, py + 10, "菜单", 32, BS_BLACK);
    bs_hline(px + 8, py + 56, pw - 16, BS_BLACK);

    int iy = py + 56;
    for (int i = 0; i < (int)BS_MENU_COUNT; i++) {
        int focused = (i == bs_menu_focus);
        uint8_t ink = focused ? BS_WHITE : BS_BLACK;
        if (focused) bs_fill_rect(px + 2, iy + 2, pw - 4, 52, BS_BLACK);
        bs_draw_text(px + 16, iy + 12, bs_menu[i].label, 32, ink);
        if (i < (int)BS_MENU_COUNT - 1) bs_hline(px + 10, iy + 54, pw - 20, BS_BLACK);
        iy += 56;
    }
    bs_draw_text(20, 700, "短按选择 长按关闭 长按确认", 24, BS_BLACK);
}

void bookshelf_draw_reader(void) {
    bs_clear_white(); // erase the shelf behind the reader page
    const bs_book_t *b = &bs_books[bs_open_index];

    bs_rect(30, 60, 64, 88, BS_BLACK);
    const char *t = b->title;
    uint32_t cp = bs_utf8_next(&t);
    int idx = bs_glyph_index(cp);
    if (idx >= 0) bs_blit_glyph(idx, 30 + 16, 60 + 28, 32, BS_BLACK);

    bs_draw_text(110, 66, b->title, 32, BS_BLACK);
    bs_draw_text(110, 106, b->author, 24, BS_BLACK);
    bs_progress(30, 168, 520, b->pct, BS_BLACK);
    bs_pct_text(562, 162, b->pct, BS_BLACK);

    bs_hline(30, 210, BS_W - 60, BS_BLACK);
    bs_draw_text(30, 230, "这里是阅读页占位正文", 24, BS_BLACK);
    bs_draw_text(30, 260, "原型演示两键交互", 24, BS_BLACK);

    bs_hline(30, 940, BS_W - 60, BS_BLACK);
    bs_draw_text(30, 954, "长按上返回书架", 24, BS_BLACK);
}

/* ============================================================
 * Interaction API
 * ============================================================ */
void bookshelf_enter(void) {
    bs_vis_count = 0;
    for (int i = 0; i < (int)BS_N_BOOKS; i++) bs_visible[bs_vis_count++] = i;
    bs_focus = 0;
    bs_menu_focus = 0;
    bs_open_index = 0;
}

void bookshelf_move(int delta) {
    if (bs_vis_count == 0) return;
    bs_focus = ((bs_focus + delta) % bs_vis_count + bs_vis_count) % bs_vis_count;
}

void bookshelf_open_menu(void) {
    bs_menu_focus = 0;
}

void bookshelf_menu_move(int delta) {
    bs_menu_focus = ((bs_menu_focus + delta) % (int)BS_MENU_COUNT +
                     (int)BS_MENU_COUNT) % (int)BS_MENU_COUNT;
}

void bookshelf_open_book(void) {
    if (bs_vis_count > 0) bs_open_index = bs_visible[bs_focus];
}

int bookshelf_menu_confirm(void) {
    const bs_menu_item_t *m = &bs_menu[bs_menu_focus];
    if (m->kind == BS_M_HOME) return 1;
    bs_vis_count = 0;
    for (int i = 0; i < (int)BS_N_BOOKS; i++) {
        const bs_book_t *b = &bs_books[i];
        if (b->pct >= m->min_pct && b->pct <= m->max_pct) {
            bs_visible[bs_vis_count++] = i;
        }
    }
    bs_focus = 0;
    return 0;
}
