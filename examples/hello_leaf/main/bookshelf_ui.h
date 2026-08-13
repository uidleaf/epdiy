#pragma once
#ifdef __cplusplus
extern "C" {
#endif

/* Two-button E-ink bookshelf UI.
 * Short up/down: move focus (vertical list, wraps around).
 * Long up: open menu (shelf) / back (menu, reader).
 * Long down: open book (shelf) / confirm (menu).
 * All draw functions render into the shared 2-bit framebuffer (fb).
 */

void bookshelf_enter(void);
void bookshelf_draw_shelf(void);
void bookshelf_draw_menu(void);
void bookshelf_draw_reader(void);
void bookshelf_move(int delta);
void bookshelf_open_book(void);
void bookshelf_open_menu(void);
void bookshelf_menu_move(int delta);
/* Returns 1 if the confirmed action returns to the homepage, 0 otherwise. */
int bookshelf_menu_confirm(void);

#ifdef __cplusplus
}
#endif
