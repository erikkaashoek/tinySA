/*
 * Loadable decoders and emulators ("apps") from the SD card, see app.h. Included from ui.c
 *
 * This is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 3, or (at your option)
 * any later version.
 *
 * The software is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * The app decodes with the packet hardware of the Si4468: FSK packets with their sync word, or OOK as a continuous
 * stream of samples through the FIFO. The normal tuning code of the sweep (perform()) brings the signal to the Si4468,
 * then the app loads its own modem settings. A reset of the Si4468 ends all that, and the saved settings return.
 *
 * An app with APP_CALLS (the survey) can run the others: with the radio, or with a signal that it recorded.
 */
#include "app.h"
#include "si446x_cmd.h"
#include "si446x.h"

#define APP_HEADER    ((app_header_t *)0x10000000)    // ram4 of the linker script, over the code of fw_update.c: app_run()
#define APP_MAX_SIZE  0x2000                          // puts that back
#define APP_MAX_DATA  0x0C00                          // more in the file: with a last block of 1 KB it still fits in the work RAM
#define APP_LIST_Y    20
#define APP_LINE_H    15
#define APP_BUTTON_H  30
#define APP_LINES     ((LCD_HEIGHT - APP_BUTTON_H - APP_LIST_Y) / APP_LINE_H)
#define APP_TRACES    "APPS/traces.tmp"

extern uint8_t __heap_base__[], __heap_end__[];       // free RAM: the saved settings, the rest is for the app
#define APP_SAVED     ((setting_t *)__heap_base__)

enum { APP_START, APP_STOP, APP_FREQ, APP_PATH, APP_CLEAR, APP_OTHER };  // what ended the app, from APP_STOP in the order of the buttons
enum { APP_AUTO, APP_DIRECT, APP_MIXER };             // input path

volatile bool app_running;                            // or requested: the sweep loop starts it
static char    app_file[64];                          // path of the app, in the browser of the folder
static freq_t  app_freq;
static uint8_t app_action, app_path, app_band, app_line;
static bool    app_console;                           // started from the console: the lines go there too
static uint8_t app_flags, app_key;                    // of the app that the user started, and what was touched
static app_call_t *app_call, *app_sub;                // asked for, and running: another app in its place
static uint32_t app_end;                              // when that one ends, ms
static uint16_t app_text;                             // bytes in app_sub->text

//------------------------------------------- services for the app ------------------------------------------------------

static int app_api(void *cmd, uint8_t len, void *reply, uint8_t reply_len)
{
  return SI4463_do_api(cmd, len, reply_len ? reply : NULL, reply_len);
}

static uint32_t app_get(const uint8_t *r, int n)      // big endian
{
  uint32_t v = 0;
  while (n--) v = v << 8 | *r++;
  return v;
}

static void app_put(uint8_t *r, int n, uint32_t v)
{
  while (n--) { r[n] = v; v >>= 8; }
}

// The modem settings of an app are calculated for the 868 MHz band. Those that depend on the output divider are adapted
// here, and the bits of FSK are inverted when the mixer mirrors the spectrum
static void app_config(const uint8_t *t)
{
  static const uint8_t divider[] = {4, 10, 8, 12, 12, 24};
  const int od = divider[SI4463_band];
  for (; *t; t += *t + 1) {
    uint8_t cmd[16];
    memcpy(cmd, t + 1, *t);
    if (cmd[0] == SI446X_CMD_ID_SET_PROPERTY && cmd[1] == 0x20) {   // MODEM group
      uint8_t *r = cmd + 4 - cmd[3];                  // r[index of the property]
      const int first = cmd[3], end = first + cmd[2];
#define HAS(a, n) (first <= (a) && end >= (a) + (n))
      if (HAS(0x00, 2) && signal_path != PATH_DIRECT && !S_STATE(setting.below_IF) && (r[0x00] & 7) != 1)
        r[0x01] |= 0x60;                              // MODEM_MAP_CONTROL: invert, not for OOK
      if (HAS(0x0A, 3))                               // MODEM_FREQ_DEV
        app_put(r + 0x0A, 3, app_get(r + 0x0A, 3) * od / 4);
      if (HAS(0x1B, 3))                               // MODEM_IF_FREQ
        app_put(r + 0x1B, 3, 0x40000 - od * 0x1000);
      if (HAS(0x2E, 2)) {                             // MODEM_AFC_GAIN, the 3 high bits are flags
        const uint32_t v = app_get(r + 0x2E, 2);
        app_put(r + 0x2E, 2, (v & 0xE000) | (v & 0x1FFF) * od / 4);
      }
      if (HAS(0x51, 1))                               // MODEM_CLKGEN_BAND
        r[0x51] = 0x08 + SI4463_band;
    }
    SI4463_do_api(cmd, *t, NULL, 0);
  }
}

static int app_fifo_info(int i)
{
  uint8_t d[2] = {SI446X_CMD_ID_FIFO_INFO, 0};
  SI4463_do_api(d, 2, d, 2);
  return d[i];
}
static int app_fifo_rx(void) { return app_fifo_info(0); }
static int app_fifo_tx(void) { return app_fifo_info(1); }

static void app_rx(uint16_t len)
{
  uint8_t ready[] = {SI446X_CMD_ID_CHANGE_STATE, SI446X_STATE_READY};
  uint8_t clear[] = {SI446X_CMD_ID_FIFO_INFO, 3};
  uint8_t rx[] = {SI446X_CMD_ID_START_RX, 0, 0, len >> 8, len, 0, SI446X_STATE_RX, SI446X_STATE_RX};   // on with the next
  SI4463_do_api(ready, sizeof ready, NULL, 0);
  SI4463_do_api(clear, sizeof clear, NULL, 0);
  SI4463_do_api(rx, sizeof rx, NULL, 0);
}

static void app_tx(uint16_t len, uint8_t repeat)
{
  uint8_t tx[] = {SI446X_CMD_ID_START_TX, 0, SI446X_STATE_READY << 4, len >> 8, len, 0, repeat};
  SI4463_do_api(tx, sizeof tx, NULL, 0);
}

static int app_rssi(void)
{
  uint8_t d[4] = {SI446X_CMD_ID_GET_MODEM_STATUS, 0xFF};
  SI4463_do_api(d, 2, d, 4);
  return (d[3] ? d[3] : d[2]) / 2 - 150;              // latched or current, with the LNA
}

static uint32_t app_ms(void) { return chVTGetSystemTimeX() / (CH_CFG_ST_FREQUENCY / 1000); }   // ST2MS() overflows after 7 minutes
static void app_sleep(uint32_t ms) { chThdSleepMilliseconds(ms); }

static void app_clear(void)
{
  ili9341_set_background(LCD_BG_COLOR);
  ili9341_fill(0, APP_LIST_Y, LCD_WIDTH, LCD_HEIGHT - APP_BUTTON_H - APP_LIST_Y);
  app_line = 0;
}

static void app_show(int row, int x, const char *text, int fg, int bg)
{
  if (row >= 0) {
    const int y = APP_LIST_Y + row * APP_LINE_H;
    ili9341_set_foreground(fg);
    ili9341_set_background(bg);
    ili9341_fill(x, y, LCD_WIDTH - x, APP_LINE_H);
    x += 4;
    int end = x;
    for (const char *t = text; *t; t++)
      end += bFONT_GET_WIDTH(*t);
    if (end <= LCD_WIDTH)
      ili9341_drawstring_7x13(text, x, y);
    else
      ili9341_drawstring(text, x, y + 2);             // a long line fits in the small font
  } else if (app_console) {
    shell_write(text);
    shell_write("\r\n");
  }
}

// A line on the screen, with the time when something is received. It starts with a space when it belongs to the line before.
// After the last line it goes on at the top, an empty line follows the newest
static void app_print(const char *text)
{
  if (app_sub) {                                      // for the app that called this one
    const int n = strlen(text) + 1;
    if (app_text + n < app_sub->text_size) {
      memcpy(app_sub->text + app_text, text, n);
      app_sub->text[app_text += n] = 0;
    }
    return;
  }
  int x = 0;
  if (*text != ' ' && !(app_flags & APP_TX)) {
    char time[8];
    const uint32_t tr = rtc_get_tr_bin();
    plot_printf(time, sizeof time, "%02d:%02d", tr >> 16, (tr >> 8) & 0xFF);
    app_show(app_line, 0, time, LCD_TRACE_2_COLOR, LCD_BG_COLOR);
    x = 5 * bFONT_WIDTH + 1;
  }
  app_show(app_line, x, text, LCD_FG_COLOR, LCD_BG_COLOR);
  if (++app_line >= APP_LINES)
    app_line = 0;
  else
    app_show(app_line, 0, "", LCD_FG_COLOR, LCD_BG_COLOR);
  app_show(-1, 0, text, 0, 0);
}

static bool app_stop(void)
{
  if (operation_requested & OP_CONSOLE) {
    shell_run_pending(true);                          // a capture runs here, any other command ends the app
    if (operation_requested & OP_CONSOLE)
      app_action = APP_STOP;
  }
  chSysLock();
  const uint8_t op = operation_requested;
  operation_requested &= ~(OP_LEVER | OP_TOUCH);
  chSysUnlock();
  if ((op & OP_LEVER) && (btn_check() & EVT_BUTTON_SINGLE_CLICK))
    app_action = APP_STOP;
  if (op & OP_TOUCH) {
    if (touch_check() != EVT_TOUCH_NONE) {
      int x, y;
      touch_position(&x, &y);
      touch_wait_release();
      if (y >= LCD_HEIGHT - APP_BUTTON_H) {
        const int button = APP_STOP + x / (LCD_WIDTH / 4);
        if ((app_flags & APP_CALLS) && button != APP_STOP)
          app_key = button - APP_STOP;
        else if (button == APP_CLEAR)
          app_clear();
        else if (button != APP_PATH || !(APP_HEADER->flags & APP_TX))
          app_action = button;
      } else
        app_key = 4 + (y < APP_LIST_Y ? 0 : (y - APP_LIST_Y) / APP_LINE_H);
    }
  }
  touch_start_watchdog();                             // always: the keypad stops it, too
  return app_action != APP_START || (app_sub && !app_sub->rec && (app_key || (int32_t)(app_ms() - app_end) > 0));
}

static int app_get_key(void)
{
  const int key = app_key;
  app_key = 0;
  return key;
}

static void app_do_call(app_call_t *call) { app_call = call; }
static uint32_t app_get_freq(void) { return app_freq; }

// Reads or writes a whole file of the SD card, or adds to it (2): the number of bytes. The card uses DMA: buf is not in the CCM RAM
static int app_card(const char *file, void *buf, int size, int write)
{
  UINT n = 0;
  if (f_mount(fs_volume, "", 1) == FR_OK && f_open(fs_file, file, write > 1 ? FA_OPEN_APPEND | FA_WRITE : write ? FA_CREATE_ALWAYS | FA_WRITE : FA_READ) == FR_OK) {
    if (write)
      f_write(fs_file, buf, size, &n);
    else
      f_read(fs_file, buf, size, &n);
    f_close(fs_file);
  }
  return n;
}

static const app_host_t app_host = {
  app_api, app_config, app_rx, app_fifo_rx, SI4463_fifo_read, app_tx, app_fifo_tx, SI4463_fifo_write, app_rssi,
  app_ms, app_stop, app_sleep, app_print, plot_printf, APP_SAVED + 1, __heap_end__,
  measured, measured + 1, app_do_call, app_show, app_get_key, app_card, rtc_get_FAT,
  app_get_freq
};

//------------------------------------------- a recording in the place of the radio -------------------------------------
// The time is that of the recording, with some silence before and behind it: the app waits for nothing and misses nothing

#define REC_LEAD  10                                  // ms before it
#define REC_TAIL  60                                  // and behind it
static uint32_t rec_us;                               // the time
static uint32_t rec_at;                               // the next byte for the app

// Where sample s of the app is in the recording, less than 0: not in it
static int rec_place(int s)
{
  s -= app_sub->app_rate * REC_LEAD / 10;
  if (s < 0)
    return s;
  s = s * app_sub->rate / app_sub->app_rate;
  return s < app_sub->size * 8 ? s : -1;
}

static uint32_t rec_now(void) { return rec_us * app_sub->app_rate / 80000; }      // the byte that the radio would write
static void rec_rx(uint16_t len) { (void)len; rec_at = rec_now(); }
static void rec_sleep(uint32_t ms) { rec_us += ms * 1000; }
static uint32_t rec_ms(void) { return 100000 + rec_us / 1000; }                   // not 0: nothing happened a second ago
static void rec_config(const uint8_t *t) { (void)t; }

static int rec_fifo_rx(void)
{
  rec_us += 20;
  const int n = rec_now() - rec_at;
  return n > 64 ? 64 : n;
}

static void rec_fifo_read(void *buf, uint8_t n)
{
  for (uint8_t *b = buf; n--; rec_at++, b++)
    for (int i = 0; i < 8; i++) {
      const int s = rec_place(rec_at * 8 + i);
      *b = *b << 1 | (s >= 0 && (app_sub->rec[s >> 3] >> (~s & 7) & 1));
    }
}

static int rec_rssi(void)
{
  const int s = rec_place(rec_at * 8);
  return app_sub->level[s < 0 ? 0 : s / (8 * APP_LEVEL)];
}

static int rec_api(void *cmd, uint8_t len, void *reply, uint8_t reply_len)
{
  (void)cmd; (void)len;
  memset(reply, 0, reply_len);
  return 0;
}

static bool rec_stop(void)
{
  return app_stop() || rec_us > (REC_LEAD + REC_TAIL) * 1000 + app_sub->size * 80000u / app_sub->rate;
}

static const app_host_t rec_host = {
  .api = rec_api, .config = rec_config, .rx = rec_rx, .fifo_rx = rec_fifo_rx, .fifo_read = rec_fifo_read, .rssi = rec_rssi,
  .ms = rec_ms, .stop = rec_stop, .sleep = rec_sleep, .print = app_print, .format = plot_printf,
  .work = APP_SAVED + 1, .work_end = __heap_end__,
  .keep = measured, .keep_end = measured + 1, .card = app_card, .clock = rtc_get_FAT, .freq = app_get_freq    // for Survey save
};

//------------------------------------------- load, tune and run -------------------------------------------------------

// Every start loads the file: a run changes the variables of the app. Through spi_buffer, the SD card reads with DMA.
// What follows the program goes to the start of the work RAM
static const char *app_load(const char *file)
{
  app_header_t *h = APP_HEADER, *first = (app_header_t *)spi_buffer;
  uint32_t n = 0, size = 0, crc = 0, c = ~0;
  UINT count;
  if (f_mount(fs_volume, "", 1) != FR_OK || f_open(fs_file, file, FA_READ) != FR_OK)
    return "File not found";
  while (n < size + APP_MAX_DATA && f_read(fs_file, spi_buffer, 1024, &count) == FR_OK && count) {
    if (n == 0) {
      size = first->size;
      if (first->magic != APP_MAGIC || size > APP_MAX_SIZE || first->end > (uint32_t)h + APP_MAX_SIZE)
        break;
      crc = first->crc;
      first->crc = 0;
    }
    for (uint8_t *b = (uint8_t *)spi_buffer; count--; n++) {
      c ^= *b;
      *(n < size ? (uint8_t *)h + n : (uint8_t *)(APP_SAVED + 1) + n - size) = *b++;
      for (int i = 0; i < 8; i++)
        c = c >> 1 ^ (c & 1 ? 0xEDB88320 : 0);
    }
  }
  f_close(fs_file);
  if (n < sizeof(app_header_t) || n < size || ~c != crc)
    return "Not an app, or damaged";
  if (h->abi > APP_ABI)
    return "Needs newer firmware";
  if (setting.mode != (h->flags & APP_TX ? M_GENLOW : M_LOW))
    return h->flags & APP_TX ? "Needs the mode LOW OUTPUT" : "Needs the mode LOW INPUT";
  for (uint8_t *p = (uint8_t *)h + size; p < (uint8_t *)h->end; )
    *p++ = 0;
  return NULL;
}

// A new start: an emulator at the frequency of the generator, a decoder at the marker when that is in one of its bands.
// Within one point of the sweep the marker can mean the frequency of the band itself
static void app_first_frequency(void)
{
  const app_header_t *h = APP_HEADER;
  app_band = 0;
  if (app_freq)                                       // from the console
    return;
  app_freq = h->flags & APP_TX ? get_sweep_frequency(ST_CENTER) : h->band[0].freq;
  if (h->flags & APP_TX || active_marker == MARKER_INVALID || !markers[active_marker].enabled)
    return;
  const freq_t f = markers[active_marker].frequency;
  for (int i = 0; i < APP_BANDS; i++)
    if (f && f >= h->band[i].min && f <= h->band[i].max) {
      const freq_t own = h->band[i].freq;
      app_band = i;
      app_freq = (f > own ? f - own : own - f) > setting.frequency_step ? f : own;
    }
}

// The next frequency of the app, after the last one the keypad
static void app_next_frequency(void)
{
  const app_header_t *h = APP_HEADER;
  if (++app_band < APP_BANDS && h->band[app_band].freq) {
    app_freq = h->band[app_band].freq;
    return;
  }
  app_band = -1;
  ui_mode_keypad(KM_APP_FREQ);
  ui_mode = UI_BROWSER;
}

// Bring the signal to the Si4468, or its signal to the output
static void app_tune(void)
{
  if (app_path == APP_DIRECT && !SI4463_set_freq(app_freq))
    app_path = APP_MIXER;                             // the Si4468 has no such frequency
  setting.trigger = T_AUTO;
  setting.spur_removal = S_OFF;
  setting.modulation = MO_NONE;
  setting.level_sweep = 0;
  memset(setting.average, AV_OFF, sizeof setting.average);     // AV_TABLE writes to the memory of the traces
  setting.mute = false;
  setting.mixer_output = true;                        // never the output of the LO chip
  setting.frequency_step = 0;                         // a wide sweep tunes in sub-steps: that would leave it off frequency
  setting.step_delay_mode = SD_NORMAL;                // SD_FAST tunes with the offset register
  setting.rbw_x10 = 10;                               // with a wide one the LO may be some kHz off, see LO_IF_correction()
  if (setting.mode == M_LOW) {
    setting.extra_lna = true;
    setting.attenuate_x2 = 0;
    setting.agc = S_AUTO_ON;
    setting.lna = S_AUTO_OFF;
  }
  config.direct = app_path != APP_MIXER;
  config.direct_start = app_path == APP_DIRECT ? 0 : 822000000;
  config.direct_stop = app_path == APP_DIRECT ? ~(freq_t)0 : 1130000000;
  dirty = true;
  perform(false, 0, app_freq, false);
}

static void app_draw(void)
{
  static const char * const path[] = {"PATH: AUTO", "PATH: DIRECT", "PATH: MIXER"};
  const app_header_t *h = APP_HEADER;
  const bool tx = h->flags & APP_TX;
  const bool calls = app_flags & APP_CALLS;
  const char *text[] = {"STOP", calls ? "VIEW" : "FREQ", calls ? "PAGE" : tx ? "" : path[app_path], calls ? "START" : "CLEAR"};
  ui_button_t b = {.bg = LCD_MENU_COLOR, .fg = LCD_MENU_TEXT_COLOR, .border = BUTTON_BORDER_RISE | 2};
  for (int i = 0, x = 0; i < 4; i++, x += LCD_WIDTH / 4) {
    draw_button(x, LCD_HEIGHT - APP_BUTTON_H, LCD_WIDTH / 4, APP_BUTTON_H, &b);
    ili9341_drawstring_7x13(text[i], x + (LCD_WIDTH / 4 - bFONT_WIDTH * (int)strlen(text[i])) / 2,
                            LCD_HEIGHT - (APP_BUTTON_H + bFONT_STR_HEIGHT) / 2);
  }
  char line[80];
  int n = plot_printf(line, sizeof line, "%s  %.6QHz  ", h->name, app_freq);
  if (tx)
    plot_printf(line + n, sizeof line - n, "%.1fdBm, use a cable!", setting.level + setting.external_gain);
  else
    strcpy(line + n, signal_path == PATH_DIRECT ? "DIRECT" : "MIXER");
  ili9341_set_foreground(LCD_TRACE_1_COLOR);
  ili9341_set_background(LCD_BG_COLOR);
  ili9341_fill(0, 0, LCD_WIDTH, APP_LIST_Y);
  ili9341_drawstring_7x13(line, 4, 3);
  if (app_console)
    shell_printf("%s\r\n", line);
}

// Request from the browser or the console, freq 0: automatic
static void app_request(freq_t freq, bool console)
{
  app_freq = freq;
  app_console = console;
  app_running = true;
}

void app_console_start(const char *name, freq_t freq)
{
  plot_printf(app_file, sizeof app_file, "APPS/%s.app", name);
  app_request(freq, true);
}

// The app of the user ran, and may want others to run. Each time it starts again behind them. NULL, or an error
static const char *app_calls(void)
{
  const char *error = NULL;
  while (app_call && !error) {
    app_call_t *c = app_call;
    app_call = NULL;
    if (c->freq)
      app_freq = c->freq;
    if (!c->ms && !c->rec && c->file[0]) {            // it takes over
      strcpy(app_file, c->file);
      app_action = APP_OTHER;
      break;
    }
    if (c->freq)
      app_tune();
    if (c->file[0]) {
      c->text[0] = app_text = rec_us = 0;
      if (app_load(c->file) == NULL) {
        if (c->freq)
          app_draw();
        app_sub = c;
        app_end = app_ms() + c->ms;
        __DSB();
        __ISB();
        APP_HEADER->run(c->rec ? &rec_host : &app_host);
        app_sub = NULL;
      }
      error = app_load(app_file);
    } else
      app_draw();
    if (!error) {
      __DSB();
      __ISB();
      APP_HEADER->run(&app_host);
    }
  }
  return error;
}

// Called from the sweep loop
void app_run(void)
{
  const freq_t direct_start = config.direct_start, direct_stop = config.direct_stop;
  const uint8_t direct = config.direct;
  const char *error;
  bool kept = false;
  *APP_SAVED = setting;
  ui_mode = UI_BROWSER;                               // full screen: the tuning code draws nothing
  app_action = APP_START;
  app_path = APP_AUTO;
  while ((error = app_load(app_file)) == NULL) {
    app_flags = APP_HEADER->flags;
    if (app_flags & APP_CALLS) {                      // the memory of the traces is for the app
      kept = true;
      app_card(APP_TRACES, measured, sizeof measured, true);
      memset(measured, 0, sizeof measured);
    }
    if (app_action == APP_START || app_action == APP_OTHER)
      app_first_frequency();
    else if (app_action == APP_FREQ)
      app_next_frequency();
    else if (++app_path > APP_MIXER)
      app_path = APP_AUTO;
    if (app_action != APP_PATH)
      app_clear();
    app_action = APP_START;
    app_tune();
    app_draw();
    __DSB();
    __ISB();
    APP_HEADER->run(&app_host);
    if ((error = app_calls()) != NULL)
      break;
    while (!app_stop())                               // it ended by itself: its text stays
      app_sleep(20);
    if (app_action == APP_STOP)
      break;
  }
  if (error) {
    if (app_console)
      shell_printf("%s\r\n", error);
    else
      drawMessageBox(strrchr(app_file, '/') + 1, (char *)error, 2000);
  }
#ifdef __SD_FIRMWARE_UPDATE__
  fwu_load_code();
#endif
  setting = *APP_SAVED;
  if (kept && app_card(APP_TRACES, measured, sizeof measured, false) != sizeof measured)
    memset(setting.stored, 0, sizeof setting.stored);
  config.direct = direct;
  config.direct_start = direct_start;
  config.direct_stop = direct_stop;
  SI4463_init_rx();                                   // a reset. The first sweep sets up the rest, also a generator
  dirty = true;
  app_running = false;
  redraw_frame();
  if (current_menu_is_form())
    ui_mode_menu();                                   // the menu of the output mode
  else
    ui_mode_normal();
}
