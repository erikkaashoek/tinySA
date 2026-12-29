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
 */
#include "app.h"
#include "si446x_cmd.h"
#include "si446x.h"

#define APP_HEADER    ((app_header_t *)0x10000000)    // ram4 of the linker script, over the code of fw_update.c: app_run()
#define APP_MAX_SIZE  0x2000                          // puts that back
#define APP_LIST_Y    20
#define APP_LINE_H    15
#define APP_BUTTON_H  30
#define APP_LINES     ((LCD_HEIGHT - APP_BUTTON_H - APP_LIST_Y) / APP_LINE_H)

extern uint8_t __heap_base__[], __heap_end__[];       // free RAM: the saved settings, the rest is for the app
#define APP_SAVED     ((setting_t *)__heap_base__)

enum { APP_START, APP_STOP, APP_FREQ, APP_PATH, APP_CLEAR };  // what ended the app, from APP_STOP in the order of the buttons
enum { APP_AUTO, APP_DIRECT, APP_MIXER };             // input path

volatile bool app_running;                            // or requested: the sweep loop starts it
static char    app_file[64];                          // path of the app, in the browser of the folder
static freq_t  app_freq;
static uint8_t app_action, app_path, app_band, app_line;
static bool    app_console;                           // started from the console: the lines go there too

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

static uint32_t app_ms(void) { return ST2MS(chVTGetSystemTimeX()); }
static void app_sleep(uint32_t ms) { chThdSleepMilliseconds(ms); }

static void app_clear(void)
{
  ili9341_set_background(LCD_BG_COLOR);
  ili9341_fill(0, APP_LIST_Y, LCD_WIDTH, LCD_HEIGHT - APP_BUTTON_H - APP_LIST_Y);
  app_line = 0;
}

// A line on the screen. After the last line it goes on at the top, an empty line follows the newest
static void app_print(const char *text)
{
  const int y = APP_LIST_Y + app_line * APP_LINE_H;
  if (++app_line >= APP_LINES)
    app_line = 0;
  ili9341_set_foreground(LCD_FG_COLOR);
  ili9341_set_background(LCD_BG_COLOR);
  ili9341_fill(0, y, LCD_WIDTH, app_line ? 2 * APP_LINE_H : APP_LINE_H);
  ili9341_drawstring_7x13(text, 4, y);
  if (app_console) {
    shell_write(text);
    shell_write("\r\n");
  }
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
        if (button == APP_CLEAR)
          app_clear();
        else if (button != APP_PATH || !(APP_HEADER->flags & APP_TX))
          app_action = button;
      }
    }
    touch_start_watchdog();
  }
  return app_action != APP_START;
}

static const app_host_t app_host = {
  app_api, app_config, app_rx, app_fifo_rx, SI4463_fifo_read, app_tx, app_fifo_tx, SI4463_fifo_write, app_rssi,
  app_ms, app_stop, app_sleep, app_print, plot_printf, APP_SAVED + 1, __heap_end__
};

//------------------------------------------- load, tune and run -------------------------------------------------------

// Every start loads the file: a run changes the variables of the app. Through spi_buffer, the SD card reads with DMA
static const char *app_load(void)
{
  app_header_t *h = APP_HEADER;
  uint8_t *p = (uint8_t *)h;
  UINT size;
  if (f_mount(fs_volume, "", 1) != FR_OK || f_open(fs_file, app_file, FA_READ) != FR_OK)
    return "File not found";
  h->magic = 0;                                       // an empty file does not run the previous app
  while (p <(uint8_t *)h + APP_MAX_SIZE && f_read(fs_file, spi_buffer, 1024, &size) == FR_OK && size) {
    memcpy(p, spi_buffer, size);
    p += size;
  }
  f_close(fs_file);
  uint32_t crc = h->crc, c = crc;                     // no app: ~c is never crc
  h->crc = 0;
  if (h->magic == APP_MAGIC && h->size == (uint32_t)(p - (uint8_t *)h) && h->end <= (uint32_t)h + APP_MAX_SIZE)
  {
    c = ~0;
    for (uint8_t *b = (uint8_t *)h; b < p; b++) {
      c ^= *b;
      for (int i = 0; i < 8; i++)
        c = c >> 1 ^ (c & 1 ? 0xEDB88320 : 0);
    }
  }
  if (~c != crc)
    return "Not an app, or damaged";
  if (h->abi > APP_ABI)
    return "Needs newer firmware";
  if (setting.mode != (h->flags & APP_TX ? M_GENLOW : M_LOW))
    return h->flags & APP_TX ? "Needs the mode LOW OUTPUT" : "Needs the mode LOW INPUT";
  while (p < (uint8_t *)h->end)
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
  const char *text[] = {"STOP", "FREQ", tx ? "" : path[app_path], "CLEAR"};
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

// Called from the sweep loop
void app_run(void)
{
  const freq_t direct_start = config.direct_start, direct_stop = config.direct_stop;
  const uint8_t direct = config.direct;
  const char *error;
  *APP_SAVED = setting;
  ui_mode = UI_BROWSER;                               // full screen: the tuning code draws nothing
  app_action = APP_START;
  app_path = APP_AUTO;
  while ((error = app_load()) == NULL) {
    if (app_action == APP_START)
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
    while (!app_stop())                               // it ended by itself: its text stays
      app_sleep(20);
    if (app_action != APP_FREQ && app_action != APP_PATH)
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
