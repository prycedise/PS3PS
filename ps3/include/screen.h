/* A plain text screen. */
#ifndef SCREEN_H
#define SCREEN_H

#define SCREEN_ROWS     12
#define SCREEN_COLUMNS  52

/* Returns 0 if the display could not be set up. */
int screen_start(void);
void screen_stop(void);

/* Sets one row's text; shown from the next flip on. */
void screen_print(int row, const char *format, ...) __attribute__((format(printf, 2, 3)));

/* Waits for the display to be ready, then shows the current text. Call this continuously:
 * the system draws its own menus on top of our flips. */
void screen_flip(void);

#endif
