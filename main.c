/*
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
 * You should have received a copy of the GNU General Public License
 * along with GNU Radio; see the file COPYING.  If not, write to
 * the Free Software Foundation, Inc., 51 Franklin Street,
 * Boston, MA 02110-1301, USA.
 */
#include "ch.h"
#include "hal.h"

#include "usbcfg.h"
#include "nanovna.h"

#include <chprintf.h>
#include <string.h>
#include <math.h>

freq_t frequencyStart;
freq_t frequencyStop;
int32_t frequencyExtra;

/*
 *  Shell settings
 */
// If need run shell as thread (use more amount of memory fore stack), after
// enable this need reduce spi_buffer size, by default shell run in main thread
#ifdef TINYSA4
#define VNA_SHELL_THREAD
#endif

static BaseSequentialStream *shell_stream;
threads_queue_t shell_thread;
#ifdef __USE_USB_MSC__
volatile bool shell_direct_cmd = false;  // Shell thread executes a command itself (not in the sweep thread)
#endif

// Shell new line
#define VNA_SHELL_NEWLINE_STR    "\r\n"
// Shell command promt
#define VNA_SHELL_PROMPT_STR     "ch> "
// Shell max arguments
#define VNA_SHELL_MAX_ARGUMENTS   4
// Shell max command line size
#define VNA_SHELL_MAX_LENGTH     48

// Shell command functions prototypes
typedef void (*vna_shellcmd_t)(int argc, char *argv[]);
#define VNA_SHELL_FUNCTION(command_name) \
      static void command_name(int argc, char *argv[])

// Shell command line buffer, args, nargs, and function ptr
char shell_line[VNA_SHELL_MAX_LENGTH];
char *shell_args[VNA_SHELL_MAX_ARGUMENTS + 1];
uint16_t shell_nargs;
static volatile vna_shellcmd_t  shell_function = 0;
static volatile uint8_t shell_function_flags; // CMD_xxx of shell_function: CMD_RUN_IN_UI also runs it in a UI wait loop

// Some commands can executed only in sweep thread, not in main cycle
#define CMD_WAIT_MUTEX  1
#define CMD_RUN_IN_LOAD 2
#define CMD_RUN_IN_UI   4
#ifdef __USE_USB_MSC__
#define CMD_DISK_OK     8     // allowed in USB DISK mode, does not use SPI1 or spi_buffer
#else
#define CMD_DISK_OK     0
#endif
#ifdef __UI_OFF__
#define CMD_UI_ON       16    // needs the user at the tinySA: ui on before it runs (with CMD_WAIT_MUTEX)
#define CMD_BINARY      32    // binary reply: no "ui on" notice in front of it
#else
#define CMD_UI_ON       0
#define CMD_BINARY      0
#endif

//#define ENABLED_DUMP
// Allow get threads debug info
#define ENABLE_THREADS_COMMAND
// Enable vbat_offset command, allow change battery voltage correction in config
#define ENABLE_VBAT_OFFSET_COMMAND
// Info about NanoVNA, need fore soft
#define ENABLE_INFO_COMMAND
// Enable color command, allow change config color for traces, grid, menu
#define ENABLE_COLOR_COMMAND
#ifdef __USE_SERIAL_CONSOLE__
#define ENABLE_USART_COMMAND
#endif

#ifdef __USE_SD_CARD__
#ifdef __DISABLE_HOT_INSERT__
uint16_t sd_card_inserted_at_boot = false;
#endif
// Enable SD card console command
#define ENABLE_SD_CARD_CMD
#endif

void update_frequencies(void);
static void set_frequencies(freq_t start, freq_t stop, uint16_t points);
static bool sweep(bool break_on_operation);
static long_t my_atoi(const char *p);
static bool shell_check_connect(void);
#ifdef __SD_FILE_BROWSER__
static void script_run(void);
// The sweep thread while it runs a line of a command file from the SD card: no output to the console. Do not set
// shell_stream to NULL for this, the console reads from it: anything a PC sent then crashed the tinySA.
static thread_t *script_thread = NULL;
#define IN_SCRIPT   (script_thread == chThdGetSelfX())
#else
#define IN_SCRIPT   false
#endif

uint8_t sweep_mode = SWEEP_ENABLE;
uint16_t sweep_once_count = 1;
uint16_t redraw_request = 0; // contains REDRAW_XXX flags
volatile uint8_t settings_changed = false;
// Version text, displayed in Config->Version menu, also send by info command
const char * const info_about[]={
  BOARD_NAME,
  "2019-2026 Copyright @Erik Kaashoek",
  "2016-2020 Copyright @edy555",
  "SW licensed under GPL. See: https://github.com/erikkaashoek/tinySA",
  "Version: " VERSION,
  "Build Time: " __DATE__ " - " __TIME__,
  "Kernel: " CH_KERNEL_VERSION,
  "Compiler: " PORT_COMPILER_NAME,
  "Architecture: " PORT_ARCHITECTURE_NAME " Core Variant: " PORT_CORE_VARIANT_NAME,
  "Port Info: " PORT_INFO,
  "Platform: " PLATFORM_NAME,
  0 // sentinel
};

bool dirty = true;
int32_t scan_after_dirty = 0;
uint8_t completed = false;
uint8_t enable_after_complete = 0;

#ifdef TINYSA4
freq_t ULTRA_MAX_FREQ;           // Start of harmonic mode
freq_t MAX_LO_FREQ;
freq_t MAX_ABOVE_IF_FREQ;           // Range to use for below IF
freq_t MIN_BELOW_IF_FREQ;          // Range to use for below IF
freq_t MAX_ABOVE_IF_FREQ_CAL;       // The earlier boundaries: level structure, LEVEL CAL, generator
freq_t MIN_BELOW_IF_FREQ_CAL;
freq_t ULTRA_THRESHOLD;
freq_t NORMAL_MAX_FREQ;
int max2871;
#endif

void clear_backup(void) {
  uint32_t *f = &backup;     // Clear backup when no valid config data
  int i = USED_BACKUP_SIZE;
  while (i--)
    *f++ = 0;
}

#ifdef __USE_SD_CARD__
systime_t last_auto_save = 0;
#endif

#ifdef TINYSA4
static THD_WORKING_AREA(waThread1, 1224);
systime_t restart_set_time = 0;
systime_t restart_interval = 0;
#else
static THD_WORKING_AREA(waThread1, 768);
bool has_esd = false;
#endif
// Run the console command the shell thread handed over. Always in the sweep thread, so a command
// never uses the LCD at the same time as the screen (two threads on the SPI DMA hang the tinySA).
// ui_wait: called from a loop that waits for the user (keypad, version screen, "touch to continue"),
// there only a CMD_RUN_IN_UI command (capture, text) runs, the others wait for the sweep loop.
void shell_run_pending(bool ui_wait)
{
  chSysLock();
  vna_shellcmd_t local_func = shell_function;
  uint8_t local_flags = shell_function_flags;
  if (ui_wait && !(local_flags & CMD_RUN_IN_UI))
    local_func = 0;
  else {
    shell_function = 0;
    shell_function_flags = 0;
    // The shell sets OP_CONSOLE together with shell_function, a request without a
    // command (direct command, timed out command) has done its job: the sweep stopped
    operation_requested &= ~OP_CONSOLE;
  }
  chSysUnlock();

  if (local_func) {
#ifdef __SD_FILE_BROWSER__
    thread_t *in_script = script_thread; // a keypad opened by a command file: this command is from the PC
    script_thread = NULL;
#endif
    if (!ui_wait)                  // a UI wait loop keeps a pending touch or lever event
      operation_requested = OP_NONE; // otherwise commands will be aborted
#ifdef __UI_OFF__
    if (local_flags & CMD_UI_ON)   // the command needs the user at the tinySA
      set_ui(true);
#endif
    local_func(shell_nargs - 1, &shell_args[1]);

    if (ui_wait || operation_requested == OP_NONE) // Don't prompt if aborted
      shell_printf(VNA_SHELL_PROMPT_STR);
#ifdef __SD_FILE_BROWSER__
    script_thread = in_script;
#endif

    // Resume shell thread
    if (!abort_enabled) {
      chSysLock();
      osalThreadDequeueNextI(&shell_thread, MSG_OK);
      chSysUnlock();
    }

    if (dirty)
      settings_changed = true;
  }
  if (settings_changed && !ui_wait) {       // not over the screen that waits
    settings_changed = false;
    if (MODE_OUTPUT(setting.mode))
      draw_menu();                          // the output mode screen is a menu
    else
      redraw_request |= REDRAW_CAL_STATUS | REDRAW_AREA | REDRAW_FREQUENCY;
  }
}

static THD_FUNCTION(Thread1, arg)
{
  (void)arg;
  chRegSetThreadName("sweep");
  // Init UI and plot grid
  area_height = AREA_HEIGHT_NORMAL;
  ui_init();
  //Initialize graph plotting
  plot_init();

#ifdef __SD_CARD_LOAD__
  sd_card_load_config("autoload.ini");
#endif
#ifdef TINYSA4
  // The stored level calibration lacks a part: never done, or done before the IF filter curve (V1.4339) or the image
  // calibration (V1.4363). A LEVEL CAL that fails is not saved, so the stored one is always a complete run.
  if (!config.input_is_calibrated || !bpf_curve_valid() || !(config.ircal_amp & IRCAL_VALID)) {
    drawMessageBox("The device requires calibration", "for best performance", 5000);
    redraw_request |= REDRAW_AREA;
  }
#endif

//#ifndef TINYSA4
//  ui_process();
//#endif

  while (1) {
//  START_PROFILE
    if ((sweep_mode&(SWEEP_ENABLE|SWEEP_ONCE))
#ifdef __PULSE_CAL__
        && !pulse_cal_hold()                    // the PULSE CAL result is shown
#endif
       ) {
      /* Initialize the reserved byte covered by the checksum too. */
      backup_t b = {0};
      b.data.frequency0 = setting.frequency0;
      b.data.frequency1 = setting.frequency1;
      if (setting.auto_attenuation)
        b.data.attenuation = 0;
      else
        b.data.attenuation = setting.attenuate_x2+1;
      b.data.external_gain = setting.external_gain*2;
      if (setting.auto_reflevel || setting.unit != U_DBM)
        b.data.reflevel = 0;
      else
      b.data.reflevel = setting.reflevel + 140;
      if (setting.rbw_x10 == 0)
        b.data.RBW = 0;
      else {
#ifdef TINYSA4
        b.data.RBW = SI4463_rbw_selected+1;
#else
        b.data.RBW = SI4432_rbw_selected+1;
#endif
      }
#ifdef TINYSA4
        b.data.harmonic = setting.harmonic;
#endif
      b.data.mode = setting.mode;
      b.data.checksum = 0;
      uint8_t *c = (uint8_t *)&b;
      int ci = sizeof(backup_t)-1;  // Exclude checksum
      uint8_t checksum = 0x55;
      while (ci--) {
        checksum ^= *c++;
      }
      b.data.checksum = checksum;
      uint32_t *f = (uint32_t *)&b;
      uint32_t *t = &backup;
      int i = USED_BACKUP_SIZE;
      while (i--)
        *t++ = *f++;

#ifdef __LISTEN__
      if (setting.listen && markers[active_marker].enabled == M_ENABLED) {
        perform(false, 0, getFrequency(markers[active_marker].index), false);
        SI4432_Listen(MODE_SELECT(setting.mode));
      } else
#endif
      {
        completed = sweep(true);
#ifdef __USE_SD_CARD__
        if (setting.trigger_auto_save && (last_auto_save == 0 ||  chVTGetSystemTimeX() - last_auto_save > S2ST(30)) ) { // once every 30 seconds max
          uint16_t old_mode = config._mode;
          config._mode |= _MODE_AUTO_FILENAME;
          save_csv(1+(2<<0));      // frequencies + trace 1
          last_auto_save = chVTGetSystemTimeX();
          config._mode = old_mode;
        }
#endif
#ifdef __USE_RTC__
        if (restart_set_time) {
          if ( chVTGetSystemTimeX() - restart_set_time > restart_interval) {
               chThdSleepMilliseconds(200);
               NVIC_SystemReset();
          }
        }
#endif


        if (sweep_once_count>1) {
          sweep_once_count--;
        } else
          sweep_mode&=~SWEEP_ONCE;
      }
    } else if (sweep_mode & SWEEP_SELFTEST) {
      // call from lowest level to save stack space
      selftest(setting.test);
      completed = true;
//      sweep_mode = SWEEP_ENABLE;
#ifdef __SINGLE_LETTER__
      } else if (sweep_mode & SWEEP_REMOTE) {
      sweep_remote();
#endif
#ifdef __CALIBRATE__
      } else if (sweep_mode & SWEEP_CALIBRATE) {
      // call from lowest level to save stack space
        calibrate();
        sweep_mode = SWEEP_ENABLE;
#endif
#ifdef TINYSA4
      } else if (sweep_mode & SWEEP_CALIBRATE_HARMONIC) {
      // call from lowest level to save stack space
        calibrate_harmonic();
        sweep_mode = SWEEP_ENABLE;
#endif
#ifdef __PULSE_CAL__
      } else if (sweep_mode & SWEEP_PULSE_CAL) {
        sweep_mode = SWEEP_ENABLE;              // sweeping again when the APPLY menu is left
        pulse_cal_run();
#endif
      } else if (dirty && MODE_OUTPUT(setting.mode)) {
        perform(false, 0, getFrequency(0), false);  // a paused generator: no sweep, no modulation, but output off works
      } else {
//      if (setting.mode != -1)
        __WFI();
    }
//  STOP_PROFILE
    shell_run_pending(false);
#ifdef __USE_USB_MSC__
    // "usbdisk on" from the shell
    if (msc_enter_request) {
      msc_enter_request = false;
      operation_requested = OP_NONE;
      usb_disk_mode();
    }
#endif
#ifdef __UI_OFF__
    // An unplugged tinySA must not stay blind. The USB suspend also stops the endless sweep of
    // an output mode (usbcfg.c), else this would only run after the next touch or command.
    if (ui_off && !shell_check_connect()) {
      set_ui(true);
      ui_on_notice = false;                 // no PC to tell
    }
#endif
//    START_PROFILE
    // Process UI inputs
    if (!(sweep_mode & SWEEP_SELFTEST))
      ui_process();
#ifdef __APPS__
    // From the file browser or the shell. Called from lowest level to save stack space
    if (app_running)
      app_run();
#endif
    // Process collected data, calculate trace coordinates and plot only if scan
    // completed
    if (completed) {
      // Enable traces at sweep complete for redraw
      if (enable_after_complete){
        TRACE_ENABLE(enable_after_complete);
        enable_after_complete = 0;
      }
//      START_PROFILE;
      // Prepare draw graphics, cache all lines, mark screen cells for redraw
      plot_into_index(measured);
      redraw_request |= REDRAW_CELLS | REDRAW_BATTERY;
//      STOP_PROFILE;
      if (uistat.marker_tracking) {
        int i = marker_search_max(active_marker);
        if (i != -1 && active_marker != MARKER_INVALID) {
          set_marker_index(active_marker, i);
          redraw_request |= REDRAW_MARKER;
        }
      }
    }

#ifdef __USE_RTC__
    static uint32_t minutes;
    const uint32_t tr = rtc_get_tr_bin();
    const uint32_t now = RTC_TR_MIN(tr);

    if (minutes != now) {
      minutes = now;
      redraw_request |= REDRAW_CAL_STATUS;
    }
#endif // __USE_RTC__

#ifdef __LIMITS__
    if (dirty && (sweep_mode & SWEEP_ENABLE))
      limits_update();                      // a TABLE trace follows a new frequency range at once, not after the sweep
#endif
    // plot trace and other indications as raster
    draw_all(completed);  // flush markmap only if scan completed to prevent
                          // remaining traces
#ifdef __SD_FILE_BROWSER__
    script_run();
#endif
#ifdef __WATCHDOG__
    wdgReset(&WDGD1);
#endif
//    STOP_PROFILE
  }

}

#pragma GCC push_options
#pragma GCC optimize ("Os")

void enableTracesAtComplete(uint8_t mask){
  // Disable this traces
  TRACE_DISABLE(mask);
  enable_after_complete|=mask;
  redraw_request|=REDRAW_AREA;
}

int
is_paused(void)
{
  return !(sweep_mode & (SWEEP_ENABLE|SWEEP_ONCE));
}

static inline void
pause_sweep(void)
{
  sweep_mode &= ~SWEEP_ENABLE;
}

static inline void
resume_sweep(void)
{
  sweep_mode |= SWEEP_ENABLE;
}

void
resume_once(uint16_t c)
{
  sweep_once_count = c;
  sweep_mode |= SWEEP_ONCE;
}

void
toggle_sweep(void)
{
  sweep_mode ^= SWEEP_ENABLE;
}

// Shell commands output
int shell_printf(const char *fmt, ...)
{
  if (shell_stream == NULL || IN_SCRIPT) return 0;
  va_list ap;
  int formatted_bytes = 0;
  va_start(ap, fmt);
  formatted_bytes = chvprintf(shell_stream, fmt, ap);
  va_end(ap);
  return formatted_bytes;
}

#ifdef __APPS__
// Output that does not wait for a PC that has stopped reading: that costs 100 ms once, then the text is dropped at once
// until the PC reads again. Not with chnWriteTimeout(): the USB driver has no functions with a time-out, they are NULL
void shell_write(const char *text)
{
  static systime_t wait = MS2ST(100);
  const size_t n = strlen(text);
  if (shell_stream != (BaseSequentialStream *)&SDU1)
    streamWrite(shell_stream, (const uint8_t *)text, n);
  else if (shell_check_connect())
    wait = obqWriteTimeout(&SDU1.obqueue, (const uint8_t *)text, n, wait) == n ? MS2ST(100) : TIME_IMMEDIATE;
}
#endif

// Shell commands output
int usage_printf(const char *fmt, ...)
{
  if (shell_stream == NULL || IN_SCRIPT) return 0;
  va_list ap;
  int formatted_bytes = 0;
  va_start(ap, fmt);
  shell_printf("usage: ");
  formatted_bytes += chvprintf(shell_stream, fmt, ap);
  va_end(ap);
  return formatted_bytes;
}

#ifdef __USE_SERIAL_CONSOLE__
// Serial Shell commands output
int shell_serial_printf(const char *fmt, ...)
{
  va_list ap;
  int formatted_bytes;
  va_start(ap, fmt);
  formatted_bytes = chvprintf((BaseSequentialStream *)&SD1, fmt, ap);
  va_end(ap);
  return formatted_bytes;
}
#endif

//
// Function used for search substring v in list
// Example need search parameter "center" in "start|stop|center|span|cw" getStringIndex return 2
// If not found return -1
// Used for easy parse command arguments
static int get_str_index(const char *v, const char *list)
{
  int i = 0;
  while (1) {
    const char *p = v;
    while (1) {
      char c = *list;
      if (c == '|') c = 0;
      if (c == *p++) {
        // Found, return index
        if (c == 0) return i;
        list++;    // Compare next symbol
        continue;
      }
      break;  // Not equal, break
    }
    // Set new substring ptr
    while (1) {
      // End of string, not found
      if (*list == 0) return -1;
      if (*list++ == '|') break;
    }
    i++;
  }
  return -1;
}

#ifdef __USE_RTC__
VNA_SHELL_FUNCTION(cmd_restart)
{
  (void)argc;
  (void)argv;
  if (argc == 1) {
    restart_interval = S2ST(my_atoi(argv[0]));
    if (restart_interval) {
      restart_set_time =  chVTGetSystemTimeX();
      if (restart_set_time == 0)
        restart_set_time = 1;
    } else
      restart_set_time = 0;
  }
}
#endif


VNA_SHELL_FUNCTION(cmd_pause)
{
  (void)argc;
  (void)argv;
  pause_sweep();
  draw_cal_status();
}

VNA_SHELL_FUNCTION(cmd_status)
{
  (void)argc;
  (void)argv;
  if (is_paused())
    shell_printf("Paused\r\n");
  else
    shell_printf("Resumed\r\n");
}

VNA_SHELL_FUNCTION(cmd_resume)
{
  (void)argc;
  (void)argv;
  uint16_t c = 0;
  // restore frequencies array and cal
  // if (dirty)
    update_frequencies();
  if (argc == 1) {
    c = my_atoi(argv[0]);
    resume_once(c) ;
  } else
    resume_sweep();
}

#ifdef __SD_FILE_BROWSER__
// The command file of LOAD CMD, see script_run()
static char            script_file[FF_LFN_BUF + 1];     // empty: no file
static uint32_t        script_pos;                      // start of the next line
static virtual_timer_t script_timer;                    // runs during "wait {seconds}" in the file

static void script_timeout(void *arg)
{
  (void)arg;
  operation_requested |= OP_CONSOLE;                    // ends the sweep, as the next command of a PC does
}
#endif

// Wait for a number of sweeps
static void wait_scans(uint16_t count)
{
  pause_sweep();
  resume_once(count);
#ifdef __SD_FILE_BROWSER__
  if (IN_SCRIPT)                                        // this is the thread that sweeps, script_run() waits
    return;
#endif
  break_execute = false;
  while (!is_paused() && !break_execute) {
    chThdSleepMilliseconds(100);
  }
  redraw_request|= REDRAW_AREA|REDRAW_FREQUENCY;
//  draw_all(true);  // causes stack overflow
}

VNA_SHELL_FUNCTION(cmd_wait)
{
  if (argc == 0) {
    wait_scans(1);
    return;
  }
  if (argv[0][0] == '?') {
    usage_printf("wait {seconds}\r\n");
    return;
  }
  uint32_t t = my_atoi(argv[0]);
#ifdef __SD_FILE_BROWSER__
  if (IN_SCRIPT) {
    if (t)
      chVTSet(&script_timer, S2ST(t), script_timeout, NULL);
    return;
  }
#endif
  break_execute = false;
  while (t > 0 && !break_execute) {
    chThdSleepMilliseconds(1000);
    t -= 1;
  }
  redraw_request|= REDRAW_AREA|REDRAW_FREQUENCY;
}

VNA_SHELL_FUNCTION(cmd_waitscan)
{
  if (argc == 1 && argv[0][0] == '?') {
    usage_printf("waitscan [{scans}]\r\n");
    return;
  }
  wait_scans(argc == 1 ? my_atoi(argv[0]) : 1);
}

VNA_SHELL_FUNCTION(cmd_repeat)
{
  (void)argc;
  (void)argv;
  uint16_t c = 0;
  if (argc == 1) {
    c = my_atoi(argv[0]);
    set_repeat(c);
  } else
    set_repeat(1);
}

VNA_SHELL_FUNCTION(cmd_reset)
{
  (void)argc;
  (void)argv;
  if (argc == 1) {
    if (get_str_index(argv[0], "dfu") == 0) {
      shell_printf("Performing reset to DFU mode\r\n");
      chThdSleepMilliseconds(100);        // let USB send the text
      enter_dfu();
      return;
    }
  }
  shell_printf("Performing reset\r\n");
  rccEnableWWDG(FALSE);
  WWDG->CFR = 0x60;
  WWDG->CR = 0xff;

  /* wait forever */
  while (1)
    ;
}

// Use macro, std isdigit more big
#define _isdigit(c) (c >= '0' && c <= '9')
// Rewrite universal standart str to value functions to more compact
//
// Convert string to int32
static long_t my_atoi(const char *p)
{
  long_t value = 0;
  uint32_t c;
  bool neg = false;

  if (*p == '-') {neg = true; p++;}
  if (*p == '+') p++;
  while ((c = *p++ - '0') < 10)
    value = value * 10 + c;
  switch (*(--p)) {
  case 'k': value *= 1000; break;
  case 'M': value *= 1000000; break;
  case 'G': value *= 1000000000; break;
  }
  return neg ? -value : value;
}

// Convert string to uint32
//  0x - for hex radix
//  0o - for oct radix
//  0b - for bin radix
//  default dec radix
freq_t my_atoui(const char *p)
{
  int d = 1;
  freq_t value = 0, radix = 10, c;
  if (*p == '+') p++;
  if (*p == '0') {
    switch (p[1]) {
      case 'x': radix = 16; break;
      case 'o': radix =  8; break;
      case 'b': radix =  2; break;
      default:  goto calculate;
    }
    p+=2;
  }
calculate:
  while (1) {
    c = *p++;
    if (c == '.') { d = 0; continue; }
    c = c - '0';
    if (c >= 'A' - '0') c = (c&(~0x20)) - ('A' - '0') + 10;
    if (c >= radix) break;
    if (value < (~(freq_t)0)/radix) {
      if (d<=0) d--;
      value = value * radix + c;
    }
  }
  if (d == 1)
    d = 0;
  switch (*(--p)) {
  case 'k': d += 3; break;
  case 'M': d += 6; break;
  case 'G': d += 9; break;
  }
  while (d < 0) {
    value /= radix;
    d++;
  }
  while (d-->0)
    value *= radix;
  return value;
}

float
my_atof(const char *p)
{
  int neg = FALSE;
  if (*p == '-')
    neg = TRUE;
  if (*p == '-' || *p == '+')
    p++;
  float x = my_atoi(p);
  while (_isdigit((int)*p))
    p++;
  if (*p == 'k' || *p == 'M' || *p == 'G')
    p++;
  if (*p == '.' || *p == ',') {
    float d = 1.0;
    p++;
    while (_isdigit((int)*p)) {
      d /= 10;
      x += d * (*p - '0');
      p++;
    }
  }
  if (*p == 'e' || *p == 'E') {
    p++;
    int exp = my_atoi(p);
    while (exp > 0) {
      x *= 10;
      exp--;
    }
    while (exp < 0) {
      x /= 10;
      exp++;
    }
  }
  switch (*p) {
  case 'k': x *= 1e+3; break;
  case 'M': x *= 1e+6; break;
  case 'G': x *= 1e+9; break;
  case 'm': x /= 1e+3; break;
  case 'u': x /= 1e+6; break;
  case 'n': x /= 1e+9; break;
  case 'p': x /= 1e+12; break;
  }

  if (neg)
    x = -x;
  return x;
}

VNA_SHELL_FUNCTION(cmd_freq)
{
  if (argc != 1 || argv[0][0] == '?') {
    usage_printf("freq {frequency(Hz)}\r\n");
    return;
  }
  set_sweep_frequency(ST_CW, my_atoui(argv[0]));   // same as sweep cw
}

#ifdef __USE_RTC__
VNA_SHELL_FUNCTION(cmd_time)
{
  (void)argc;
  (void)argv;
  uint32_t  dt_buf[2];
  dt_buf[0] = rtc_get_tr_bcd(); // TR should be read first for sync
  dt_buf[1] = rtc_get_dr_bcd(); // DR should be read second
  static const uint8_t idx_to_time[] = {6,5,4,2,  1,  0};
  static const char       time_cmd[] = "y|m|d|h|min|sec";
  //            0    1   2       4      5     6
  // time[] ={sec, min, hr, 0, day, month, year, 0}
  uint8_t   *time = (uint8_t*)dt_buf;
  if (argc == 3 &&  get_str_index(argv[0], "b") == 0){
    rtc_set_time(my_atoui(argv[1]), my_atoui(argv[2]));
    return;
  }
  if (argc!=2 || argv[0][0] == '?') goto usage;
  int idx = get_str_index(argv[0], time_cmd);
  uint32_t val = my_atoui(argv[1]);
  if (idx < 0 || val > 99)
    goto usage;
  // Write byte value in struct
  time[idx_to_time[idx]] = ((val/10)<<4)|(val%10); // value in bcd format
  rtc_set_time(dt_buf[1], dt_buf[0]);
  return;
usage:
  usage_printf("time {[%s] 0-99} or {b 0xYYMMDD 0xHHMMSS}\r\n"\
               "20%02x/%02x/%02x %02x:%02x:%02x\r\n", time_cmd, time[6], time[5], time[4], time[2], time[1], time[0]);
}
#endif

VNA_SHELL_FUNCTION(cmd_dac)
{
  uint32_t value;
  if (argc != 1 || argv[0][0] == '?') {
    usage_printf("dac {value(0-4095)}\r\n"\
                 "current value: %d\r\n", config.dac_value);
    return;
  }
  value = my_atoui(argv[0]) & 0xFFF;
  config.dac_value = value;
  DAC->DHR12R2 = value;
}

VNA_SHELL_FUNCTION(cmd_saveconfig)
{
  (void)argc;
  (void)argv;
  config_save();
  shell_printf("Config saved.\r\n");
}

VNA_SHELL_FUNCTION(cmd_clearconfig)
{
  if (argc != 1 || argv[0][0] == '?') {
    usage_printf("clearconfig {protection key}\r\n");
    return;
  }

  if (get_str_index(argv[0], "1234") != 0) {
    shell_printf("Key unmatched.\r\n");
    return;
  }

  clear_all_config_prop_data();
  shell_printf("Config and all cal data cleared.\r\n"\
               "Do reset manually to take effect. Then do touch cal and save.\r\n");
}

#ifdef __AUDIO__
static struct {
  int16_t rms[2];
  int16_t ave[2];
  int callback_count;

#if 1
  int32_t last_counter_value;
  int32_t interval_cycles;
  int32_t busy_cycles;
#endif
} stat;
int16_t rx_buffer[AUDIO_BUFFER_LEN * 2];

#ifdef ENABLED_DUMP
int16_t dump_buffer[AUDIO_BUFFER_LEN];
int16_t dump_selection = 0;
#endif
volatile uint8_t wait_count = 0;
volatile uint8_t accumerate_count = 0;
#endif

#ifdef __VNA__
const int8_t bandwidth_accumerate_count[] = {
  1, // 1kHz
  3, // 300Hz
  10, // 100Hz
  33, // 30Hz
  100 // 10Hz
};

float measured[2][POINTS_COUNT][2];
#endif
measurement_t measured;
#ifdef __AUDIO__
#ifdef ENABLED_DUMP
static void
duplicate_buffer_to_dump(int16_t *p)
{
  if (dump_selection == 1)
    p = samp_buf;
  else if (dump_selection == 2)
    p = ref_buf;
  memcpy(dump_buffer, p, sizeof dump_buffer);
}
#endif
#ifdef __AUDIO__
void i2s_end_callback(I2SDriver *i2sp, size_t offset, size_t n)
{
#if PORT_SUPPORTS_RT
  int32_t cnt_s = port_rt_get_counter_value();
  int32_t cnt_e;
#endif
  int16_t *p = &rx_buffer[offset];
  (void)i2sp;
  (void)n;

  if (wait_count > 1) {
    --wait_count;
  } else if (wait_count > 0) {
    if (accumerate_count > 0) {
#ifndef TINYSA4
	//     dsp_process(p, n);
#endif
      accumerate_count--;
    }
#ifdef ENABLED_DUMP
    duplicate_buffer_to_dump(p);
#endif
  }

#if PORT_SUPPORTS_RT
  cnt_e = port_rt_get_counter_value();
  stat.interval_cycles = cnt_s - stat.last_counter_value;
  stat.busy_cycles = cnt_e - cnt_s;
  stat.last_counter_value = cnt_s;
#endif
  stat.callback_count++;
}

static const I2SConfig i2sconfig = {
  NULL, // TX Buffer
  rx_buffer, // RX Buffer
  AUDIO_BUFFER_LEN * 2,
  NULL, // tx callback
  i2s_end_callback, // rx callback
  0, // i2scfgr
  2 // i2spr
};
#endif
#endif

#define MAX_DATA    2
VNA_SHELL_FUNCTION(cmd_data)
{
  int i;
  int sel = 0;
  if (argc != 1 || argv[0][0] == '?')
    goto usage;
  sel = my_atoi(argv[0]);

  if (sel >= 0 && sel <= MAX_DATA) {
    static const uint8_t sel_conv[]={TRACE_TEMP, TRACE_STORED, TRACE_ACTUAL};
    float *data = measured[sel_conv[sel]];
    for (i = 0; i < sweep_points; i++)
      shell_printf("%e\r\n", value(data[i]));
    return;
  }
usage:
  usage_printf("data [0-2]\r\n");
}

#ifdef ENABLED_DUMP
VNA_SHELL_FUNCTION(cmd_dump)
{
  int i, j;
  int len;

  if (argc == 1)
    dump_selection = my_atoi(argv[0]);

  wait_dsp(3);

  len = AUDIO_BUFFER_LEN;
  if (dump_selection == 1 || dump_selection == 2)
    len /= 2;
  for (i = 0; i < len; ) {
    for (j = 0; j < 16; j++, i++) {
      shell_printf("%04x ", 0xffff & (int)dump_buffer[i]);
    }
    shell_printf("\r\n");
  }
}
#endif

uint8_t in_menu_command;
uint8_t menu_keypad;                // set by ui.c: the menu command selected a keypad, for the next text command

VNA_SHELL_FUNCTION(cmd_menu)
{
  ui_mode_normal();
  menu_current_level = 0;
  menu_keypad = false;
  if (argc == 0) {
    return;
  }
  in_menu_command = true;
  if (argc >= 1)
    menu_invoke(my_atoi(argv[0])-1);
  if (argc >= 2)
    menu_invoke(my_atoi(argv[1])-1);
  if (argc >= 3)
    menu_invoke(my_atoi(argv[2])-1);
  if (argc >= 4)
    menu_invoke(my_atoi(argv[3])-1);
  in_menu_command = false;
}

uint8_t remote_text = false;
uint8_t keypad_open = false;        // set by ui.c while the sweep thread waits for keypad input
VNA_SHELL_FUNCTION(cmd_text)
{
  if (argc != 1 || !(keypad_open || menu_keypad)) {     // keypad_mode is still the last keypad that was used
    usage_printf("text {value} for the open keypad\r\n");
    return;
  }
  menu_keypad = false;
  ui_set_keypad_text(argv[0]);
  uistat.value = my_atof(kp_buf);
  uistat.freq_value = my_atoui(kp_buf);
  set_numeric_value();
  remote_text = keypad_open;            // close the open keypad, not the next one
  ui_mode_normal();
}

VNA_SHELL_FUNCTION(cmd_remark)
{
  (void) argc;
  (void) argv;
}

#ifdef __REMOTE_DESKTOP__
uint8_t remote_mouse_down = false;
uint8_t auto_capture = false;
#ifdef __REFRESH_RLE__
uint8_t remote_hold = false;
static bool send_region_rle8(remote_region_t *rd, const pixel_t *px);
#endif

void send_region(remote_region_t *rd, uint8_t * buf, uint16_t size)
{
#ifdef __REFRESH_RLE__
  if (remote_hold) return;
#endif
  if (SDU1.config->usbp->state == USB_ACTIVE) {
#ifdef __REFRESH_RLE__
    if (auto_capture == 2 && rd->new_str[0] == 'b' && send_region_rle8(rd, (const pixel_t *)buf))
      return;
#endif
    streamWrite(shell_stream, (void*) rd, sizeof(remote_region_t));
    streamWrite(shell_stream, (void*) buf, size);
    streamWrite(shell_stream, (void*)"ch> ", 4);
  }
  else
    auto_capture = false;
}

VNA_SHELL_FUNCTION(cmd_refresh)
{
// read pixel count at one time (PART*2 bytes required for read buffer)
#ifdef __REFRESH_RLE__
  int m = generic_option_cmd("refresh", "off|on|rle", argc, argv[0]);
#else
  int m = generic_option_cmd("refresh", "off|on", argc, argv[0]);
#endif
  if (m>=0) {
    auto_capture = m;
  }
}
VNA_SHELL_FUNCTION(cmd_touch)
{
  if (argc != 2) return;
  touch_set(my_atoi(argv[0]), my_atoi(argv[1]));
  remote_mouse_down = 1;
  handle_touch_interrupt();
}

VNA_SHELL_FUNCTION(cmd_release)
{
  if (argc == 2)
    touch_set(my_atoi(argv[0]), my_atoi(argv[1]));
  remote_mouse_down = 2;
  handle_touch_interrupt();
}

#endif

#ifdef __UI_OFF__
VNA_SHELL_FUNCTION(cmd_ui)
{
  if (argc == 0) {
    shell_printf("ui %s" VNA_SHELL_NEWLINE_STR, ui_off ? "off" : "on");
    return;
  }
  int m = get_str_index(argv[0], "off|on");
  if (m < 0 || argc > 2 || (argc == 2 && m)) {
    usage_printf("ui [off [\"text\"]|on]" VNA_SHELL_NEWLINE_STR);
    return;
  }
  if (argc == 2)
    set_ui_text(argv[1]);           // a line under the message, e.g. "Tracking generator"
  else
    set_ui(m);
  ui_on_notice = false;             // the PC asked for it
}
#endif

#ifdef TINYSA4
// Row y of the screen for a capture, y counting up from 0: the screen is read as one DMA stream,
// the next row into the other half of buf (2 * LCD_WIDTH pixels) while the caller uses row y.
// A caller leaving before the last row ends the stream with ili9341_read_memory_end().
static uint16_t *capture_read_row(uint16_t *buf, int y)
{
  if (y == 0) {
    ili9341_read_memory_start(0, 0, LCD_WIDTH, LCD_HEIGHT);
    ili9341_read_memory_next(buf, LCD_WIDTH);
  }
  if (y + 1 < LCD_HEIGHT)
    ili9341_read_memory_next(&buf[((y + 1) & 1) * LCD_WIDTH], LCD_WIDTH);
  else
    ili9341_read_memory_end();
  return &buf[(y & 1) * LCD_WIDTH];
}
#endif

#ifdef __CAPTURE_RLE8__
/*
 * Screen capture in the NanoVNA-D (DiSlord) RLE8 format, sent by "capture" with any argument:
 *   "BM", u16 width, u16 height, u8 8 (bits per pixel), u8 1 (compression),
 *   u16 palette size in bytes, palette (pixels as read from the LCD),
 *   then for every row u16 size + the PackBits packed palette indices of the row
 * The palette holds all colours the tinySA draws (see plot_capture_colors()), so the screen is read once.
 * Other content (image viewer, display test) sets capture_verify: the screen is read twice to add its colours.
 */
#define CAPTURE_PALETTE_SIZE  256
bool capture_verify = false;
static uint16_t capture_palette[CAPTURE_PALETTE_SIZE];    // sorted
static uint16_t capture_colors;

// Position of colour c in the sorted palette, or where it has to be inserted
static int capture_palette_find(uint16_t c)
{
  int lo = 0, hi = capture_colors;
  while (lo < hi) {
    int mid = (lo + hi) / 2;
    if (capture_palette[mid] < c) lo = mid + 1;
    else hi = mid;
  }
  return lo;
}

// Returns false if the palette is full
bool capture_palette_add(uint16_t c)
{
  int i = capture_palette_find(c);
  if (i < capture_colors && capture_palette[i] == c)
    return true;
  if (capture_colors >= CAPTURE_PALETTE_SIZE)
    return false;
  memmove(&capture_palette[i + 1], &capture_palette[i], (capture_colors - i) * sizeof(uint16_t));
  capture_palette[i] = c;
  capture_colors++;
  return true;
}

// PackBits (DiSlord, NanoVNA-D common.c), returns the packed size, at most size + size / 128 + 1
static int packbits(const uint8_t *source, uint8_t *dest, int size)
{
  int i = 0, rle, l, pk = 0, sz = -1;
  while (i < size) {
    l = size - i;
    if (l > 128) l = 128;                               // limit a run to 128 bytes
    uint8_t c = source[i++];
    for (rle = 0; --l && c == source[i + rle];) rle++;  // run of rle + 1 bytes
    if (sz >= 0 && rle < 2) rle = 0;                    // keep runs shorter than 3 in the literal block
    else if (sz < 0 || rle > 0) sz = pk++;              // start a new block
    dest[pk++] = c;
    if (rle > 0) {i += rle; dest[sz] = -rle;}           // run block done
    else if ((dest[sz] = pk - sz - 2) < 127)            // extend the literal block up to 128 bytes
      continue;
    sz = -1;
  }
  return pk;
}

// Returns false, with nothing sent, if the screen has too many colours
static bool capture_rle8(void)
{
#if SPI_BUFFER_SIZE < (256 + 2*LCD_WIDTH)
#error "Low size of spi_buffer for capture_rle8"
#endif
#ifdef __USE_SD_CARD__
  _Static_assert((256 + 2*LCD_WIDTH) * sizeof(pixel_t) <= SPI_BUFFER_SIZE * sizeof(pixel_t) - sizeof(FATFS) - sizeof(FIL),
                 "capture_rle8 buffers overlap the FatFs objects at the end of spi_buffer");
#endif
  static const struct {uint16_t header, width, height; uint8_t bit_per_pixel, compression;}
    rle8_header = {0x4D42, LCD_WIDTH, LCD_HEIGHT, 8, 1};
  // spi_buffer: u16 size + packed row (at most 2 + LCD_WIDTH + LCD_WIDTH/128 + 1 bytes), then the
  // two row buffers of capture_read_row(). A row is replaced by its indices in place.
  uint16_t *packed = spi_buffer;
  uint16_t *rows   = &spi_buffer[256];
  capture_colors = 0;
  for (int i = 0; i < MAX_PALETTE; i++)
    capture_palette_add(GET_PALTETTE_COLOR(i));
  plot_capture_colors();
  // With other content on the screen first add the colours on it (pass 0), then send (pass 1)
  for (int pass = capture_verify ? 0 : 1; pass < 2; pass++) {
    uint16_t colors = capture_colors, c = capture_palette[0];
    int i = 0;
    if (pass == 1) {
      uint16_t size = capture_colors * sizeof(uint16_t);
      streamWrite(shell_stream, (void *)&rle8_header, sizeof(rle8_header));
      streamWrite(shell_stream, (void *)&size, sizeof(size));
      streamWrite(shell_stream, (void *)capture_palette, size);
    }
    for (int y = 0; y < LCD_HEIGHT; y++) {
      uint16_t *row = capture_read_row(rows, y);
      if (pass == 0) {
        for (int x = 0; x < LCD_WIDTH; x++)
          if (row[x] != c && !capture_palette_add(c = row[x])) {
            if (y + 1 < LCD_HEIGHT)
              ili9341_read_memory_end();
            return false;
          }
        continue;
      }
      uint8_t *index = (uint8_t *)row;
      for (int x = 0; x < LCD_WIDTH; x++) {
        if (row[x] != c) {
          c = row[x];
          i = capture_palette_find(c);
          if (i >= capture_colors || capture_palette[i] != c) {
            i = 0;                      // not in the palette: the next capture reads the screen twice
            capture_verify = true;
          }
        }
        index[x] = i;
      }
      packed[0] = packbits(index, (uint8_t *)&packed[1], LCD_WIDTH);
      streamWrite(shell_stream, (void *)packed, packed[0] + sizeof(uint16_t));
    }
    if (pass == 0 && capture_colors == colors)  // nothing new, the other content is gone
      capture_verify = false;
  }
  return true;
}

#ifdef __REFRESH_RLE__
/*
 * "refresh rle": a bulk push of 256 pixels or more is sent RLE8 packed with its own palette:
 *   "rle8\r\n", x, y, w, h, u16 palette size in bytes, palette, then the palette indices of all
 *   w * h pixels as one PackBits stream without lengths (the receiver unpacks until it has w * h),
 *   so runs of background continue over the rows. Smaller pushes fit the USB queue and stay "bulk",
 *   as do regions with too many colours to get smaller.
 */
static uint16_t rle8_buf[32 + LCD_WIDTH / 2];          // packed part, its indices from byte 64
static bool send_region_rle8(remote_region_t *rd, const pixel_t *px)
{
  int n = rd->w * rd->h, i = 0, k, m, x;
  pixel_t c = ~px[0];
  if (n < 256)
    return false;
  capture_colors = 0;
  for (x = 0; x < n; x++)                              // the palette of the region
    if (px[x] != c && !capture_palette_add(c = px[x]))
      return false;
  if (2 * capture_colors + n / 64 + 2 > n)             // packed it could be larger than raw
    return false;
  uint16_t size = capture_colors * sizeof(pixel_t);
  memcpy(rd->new_str, "rle8\r\n", sizeof(rd->new_str));
  streamWrite(shell_stream, (void *)rd, sizeof(remote_region_t));
  streamWrite(shell_stream, (void *)&size, sizeof(size));
  streamWrite(shell_stream, (void *)capture_palette, size);
  uint8_t *index = (uint8_t *)&rle8_buf[32];
  for (k = 0, c = ~px[0]; k < n; k += m) {             // LCD_WIDTH indices at a time, packed in place
    m = n - k < LCD_WIDTH ? n - k : LCD_WIDTH;
    for (x = 0; x < m; x++, px++) {
      if (*px != c)
        i = capture_palette_find(c = *px);
      index[x] = i;
    }
    streamWrite(shell_stream, (void *)rle8_buf, packbits(index, (uint8_t *)rle8_buf, m));
  }
  streamWrite(shell_stream, (void *)"ch> ", 4);
  return true;
}
#endif
#endif

VNA_SHELL_FUNCTION(cmd_capture)
{
  // read pixel count at one time (PART*2 bytes required for read buffer)
  (void)argc;
  (void)argv;
#ifdef __CAPTURE_RLE8__
  if (argc > 0 && capture_rle8())       // any argument as in NanoVNA-D, raw if the screen has too many colours
    return;
#endif
  int y;
#ifdef TINYSA4
#if SPI_BUFFER_SIZE < (2*LCD_WIDTH)
#error "Low size of spi_buffer for cmd_capture"
#endif
  // DMA reads the next row while USB sends this one
  for (y = 0; y < LCD_HEIGHT; y++)
    streamWrite(shell_stream, (void*)capture_read_row(spi_buffer, y), LCD_WIDTH * sizeof(uint16_t));
#else
#if SPI_BUFFER_SIZE < (3*LCD_WIDTH + 1)
#error "Low size of spi_buffer for cmd_capture"
#endif
  // read 2 row pixel time (read buffer limit by 2/3 + 1 from spi_buffer size)
  for (y = 0; y < LCD_HEIGHT; y += 2) {
    // use uint16_t spi_buffer[2048] (defined in ili9341) for read buffer
    uint8_t *buf = (uint8_t *)spi_buffer;
    ili9341_read_memory(0, y, LCD_WIDTH, 2, spi_buffer);
    streamWrite(shell_stream, (void*)buf, 2 * LCD_WIDTH * sizeof(uint16_t));
  }
#endif
}

#ifdef ENABLE_SD_CARD_CMD
#ifndef __USE_SD_CARD__
#error "Need enable SD card support __USE_SD_CARD__ in nanovna.h, for use ENABLE_SD_CARD_CMD"
#endif

static FRESULT cmd_sd_card_mount(void){
  const FRESULT res = f_mount(fs_volume, "", 1);
  if (res != FR_OK)
    shell_printf("err: (%d) no card\r\n",res);
  return res;
}

VNA_SHELL_FUNCTION(cmd_sd_list)
{
  (void)argc;
  (void)argv;

  DIR dj;
  FILINFO fno;
  FRESULT res;
  if (cmd_sd_card_mount() != FR_OK)
    return;
  char *search;
  switch (argc){
    case 0: search =   "*.*";break;
    case 1: search = argv[0];break;
    default: usage_printf("sd_list {pattern}\r\n"); return;
  }
//  shell_printf("sd_list:\r\n");
  res = f_findfirst(&dj, &fno, "", search);
  while (res == FR_OK && fno.fname[0])
  {
    shell_printf("%s %u\r\n", fno.fname, fno.fsize);
    res = f_findnext(&dj, &fno);
  }
  if (res != FR_OK)
    shell_printf("err: (%d)\r\n",res);
  f_closedir(&dj);
}

VNA_SHELL_FUNCTION(cmd_sd_read)
{
//  DIR dj;
//  FILINFO fno;
  FRESULT res;
  char *buf = (char *)spi_buffer;
  if (argc != 1 || argv[0][0] == '?')
  {
     usage_printf("sd_read {filename}\r\n");
     return;
  }
  const char *filename = argv[0];
  if (cmd_sd_card_mount() != FR_OK)
    return;

 // res = f_findfirst(&dj, &fno, "", filename);
 // if (res != FR_OK || fno.fname[0] == 0)
 //   goto error;

  if ((res = f_open(fs_file, filename, FA_OPEN_EXISTING | FA_READ)) != FR_OK){
//error:
    shell_printf("err: (%d) no file\r\n", res);
    return;
  }
  // number of bytes to follow (file size)
  uint32_t filesize = f_size(fs_file);
  streamWrite(shell_stream, (void *)&filesize, 4);
  UINT size = 0;
  // file data (send all data from file)
  while ((res=f_read(fs_file, buf, 512, &size)) == FR_OK && size > 0)
    streamWrite(shell_stream, (void *)buf, size);
//  if (res != FR_OK)
//    goto error;
  f_close(fs_file);
  return;
}

VNA_SHELL_FUNCTION(cmd_sd_delete)
{
  DIR dj;
  FILINFO fno;
  FRESULT res;
  if (argc != 1 || argv[0][0] == '?') {
     usage_printf("sd_delete {filename}\r\n");
     return;
  }
  if (cmd_sd_card_mount() != FR_OK)
    return;
  res = f_findfirst(&dj, &fno, "", argv[0]);
  while (res == FR_OK && fno.fname[0])
  {
    res = f_unlink(fno.fname);
    shell_printf("delete: %s %s\r\n", fno.fname, res == FR_OK ? "OK" : "err");
    res = f_findnext(&dj, &fno);
  }

  return;
}
#endif

#ifdef __USE_USB_MSC__
// USB DISK mode: SD card as USB mass storage, runs in the sweep thread until "usbdisk off"
VNA_SHELL_FUNCTION(cmd_usbdisk)
{
  if (argc == 0) {
    shell_printf("%s\r\n", msc_disk_mode ? "on" : "off");
    return;
  }
  int m = generic_option_cmd("usbdisk", "off|on", argc, argv[0]);
  if (m == 1 && !msc_disk_mode) {
    chSysLock();
    msc_enter_request = true;
    operation_requested|=OP_CONSOLE;      // abort the current sweep
    chSysUnlock();
  } else if (m == 0 && msc_disk_mode)
    msc_exit_request = true;
}
#endif

#ifdef __APPS__
// Run a decoder or emulator of the folder APPS on the SD card (app.c): its lines come after the prompt, until the next
// command. Without a file it only ends the running one, as every command
VNA_SHELL_FUNCTION(cmd_decode)
{
  if (argc)
    app_console_start(argv[0], argc > 1 ? my_atoui(argv[1]) : 0);
}
#endif

#ifdef __SD_FIRMWARE_UPDATE__
// Firmware update from the SD card (fw_update.c), runs in the sweep thread
//   fwupdate                   version, size and CRC32 of the running firmware
//   fwupdate {file}            check the file and read it as the update would, nothing is changed
//   fwupdate {file} flash      install the file and restart
VNA_SHELL_FUNCTION(cmd_fwupdate)
{
  if (argc == 0) {
    shell_printf("%s size %u crc32 %08x" VNA_SHELL_NEWLINE_STR,
                 fw_header.version, fw_header.image_size, fwu_running_crc());
    return;
  }
  if (argc > 2 || argv[0][0] == '?' || (argc == 2 && strcmp(argv[1], "flash") != 0)) {
    usage_printf("fwupdate [{file} [flash]]" VNA_SHELL_NEWLINE_STR);
    return;
  }
  fw_header_t hdr;
  int err = fwu_begin();
  if (err == FWU_OK)
    err = fwu_read_header(argv[0], &hdr);
  if (err == FWU_OK) {
    shell_printf("file %s size %u" VNA_SHELL_NEWLINE_STR, hdr.version, hdr.image_size);
    err = fwu_prepare(argv[0], &hdr);
  }
  if (err == FWU_OK) {
    shell_printf("crc32 %08x, %u sector run(s), %s card: OK" VNA_SHELL_NEWLINE_STR,
                 fwu_image_crc(), fwu_extent_count(), fwu_card_byte_addressing() ? "SDSC" : "SDHC/SDXC");
    if (argc == 2) {
      shell_printf("updating, the tinySA restarts when done" VNA_SHELL_NEWLINE_STR);
      chThdSleepMilliseconds(100);      // let USB send the text
      fwu_draw_screen(&hdr);
      fwu_start();
    }
  } else
    shell_printf("error: %s" VNA_SHELL_NEWLINE_STR, fwu_error_text(err));
  fwu_end();
}
#endif

config_t config = {
  .magic =             CONFIG_MAGIC,
  .dac_value =         1922,
//  .touch_cal =         { 693, 605, 124, 171 },  // 2.4 inch LCD panel
#ifdef TINYSA3
  .touch_cal =          { 534, 741, 3458, 3434 }, // 2.8 inch LCD panel
#endif
#ifdef TINYSA4
  .touch_cal =          { 444, 715, 3552, 3499 }, // 4 inch panel
#endif
  ._mode     = _MODE_USB | _MODE_MHZ_CSV,
  ._serial_speed = SERIAL_DEFAULT_BITRATE,
  .lcd_palette = LCD_DEFAULT_PALETTE,
#ifdef TINYSA3
  .vbat_offset = 500,
  .low_level_offset =       0,    // Uncalibrated
  .high_level_offset =      0,    // Uncalibrated
  .correction_frequency =
  {
   { 10000, 100000, 200000, 500000, 30000000, 140000000, 200000000, 300000000, 330000000, 349000000 },
   { 241000000, 280000000, 300000000, 400000000, 500000000, 600000000, 700000000, 800000000, 900000000, 958000000 },
   { 10000, 100000, 200000, 500000, 30000000, 140000000, 200000000, 300000000, 330000000, 349000000 },
   { 241000000, 280000000, 300000000, 400000000, 500000000, 600000000, 700000000, 800000000, 900000000, 958000000 }
  },
#ifdef __ULTRA__
  .correction_value =
  {
   { +6.0, +2.8, +1.6, -0.4, 0.0, -0.4, +0.4, +0.4, +0.4, +0.4 },
   { 0, 0, 0, 0, 0.0, 0, 0, 0, 0, 0 },
   { +6.0, +2.8, +1.6, -0.4, 0.0, -0.4, +0.4, +0.4, +0.4, +0.4 },
   { +5.0, +3.5, +2.5, +1.0, +0.5, -1.0, -2.0, -3.0, -3.5, -4.0 } },     // Leak path of the high output: loss above the 29dB of SWITCH_ATTENUATION
#else
  .correction_value =
  {
   { +6.0, +2.8, +1.6, -0.4, 0.0, -0.4, +0.4, +3.0, +4.0, +8.1 },
   { 0, 0, 0, 0, 0.0, 0, 0, 0, 0, 0 },
   { +6.0, +2.8, +1.6, -0.4, 0.0, -0.4, +0.4, +3.0, +4.0, +8.1 },
   { +5.0, +3.5, +2.5, +1.0, +0.5, -1.0, -2.0, -3.0, -3.5, -4.0 } },     // Leak path of the high output: loss above the 29dB of SWITCH_ATTENUATION
#endif
  .setting_frequency_10mhz = 10000000,
  .cor_am = 0,// -10,
  .cor_wfm = 0, //-18,
  .cor_nfm = 0, //-18,
  .ext_zero_level = 128,
#ifdef __ULTRA
  .ultra_start = 350000000,
  .ultra = false,
#endif
#endif
#ifdef TINYSA4
  ._brightness  = DEFAULT_BRIGHTNESS,
  .vbat_offset = 300,
  .frequency_IF1 = DEFAULT_IF,
  .frequency_IF2 = 0,
  .ultra_start = ULTRA_AUTO,
  .low_level_offset =       0,    // Uncalibrated
  .high_level_offset =      0,      // Uncalibrated
  .lna_level_offset = 0,
  .low_level_output_offset =   0,    // Uncalibrated
  .high_level_output_offset =  0,    // Uncalibrated, but checking code is not yet present
  .harmonic_level_offset = 0, // 10.5, should be in correction table now
  .harmonic_lna_level_offset = 0, // 10.5, should be in correction table now
  .shift3_level_offset = 0,
  .drive1_level_offset = 0,
  .drive2_level_offset = -1.5,
  .drive3_level_offset = -0.5,
  .direct_level_offset =       0.0,    // Uncalibrated
  .ultra_level_offset =        0.0,    // Uncalibrated
  .direct_lna_level_offset = 0,
  .ultra_lna_level_offset = 0,
  .adf_level_offset = 0,
  .correction_frequency =
  {
   /* low */   {   10000,  50000,  200000,     400000,     900000,     20000000,   30000000,   100000000,  160000000,  230000000,  290000000,  400000000,  520000000,  600000000,  660000000,  740000000,  790000000,  810000000,  820000000,  830000000},
   /* low lna */   {   10000,  30000,  80000,  300000,     400000,     800000,     1000000,    10000000,   60000000,   120000000,  270000000,  420000000,  550000000,  600000000,  680000000,  750000000,  770000000,  800000000,  820000000,  830000000},
   /* ultra */ {   30000000,   700000000,  980000000,  1440000000,     1590000000,     1900000000,     2810000000,     3340000000,     3390000000,     3930000000,     4230000000,     4300000000,     4340000000,     4810000000,     5070000000,     5110000000,     5300000000,     5510000000,     5850000000,     6000000000},
   /* ultra lna */ {   30000000,   700000000,  770000000,  990000000,  1230000000,     2390000000,     2800000000,     2810000000,     3150000000,     3210000000,     3810000000,     4060000000,     4180000000,     4230000000,     4300000000,     4400000000,     4490000000,     4960000000,     5070000000,     6000000000},
   /* direct */    {   140000000,  150000000,  160000000,  180000000,  280000000,  300000000,  380000000,  390000000,  410000000,  430000000,  490000000,  520000000,  560000000,  830000000,  840000000,  860000000,  870000000,  960000000,  1040000000,     1130000000},
   /* direct lna */    {   140000000,  150000000,  170000000,  180000000,  280000000,  300000000,  340000000,  360000000,  500000000,  560000000,  830000000,  840000000,  860000000,  870000000,  950000000,  1010000000,     1030000000,     1040000000,     1050000000,     1130000000,     },
   /* harm */  {   30000000,   4000000000,     4601336303,     5095768374,     5296213808,     5496659243,     5804008909,     6298440980,     6806236080,     7193763920,     7501113586,     7701559020,     7995545657,     8302895323,     8797327394,     9104677060,     9305122494,     9505567929,     9799554566,     10000000000,    },
   /* harm lna */  {   30000000,   4000000000,     4093541203,     4200445434,     4293986637,     4400890869,     4601336303,     5296213808,     5897550111,     6405345212,     6498886414,     6806236080,     7100222717,     7594654788,     7795100223,     8102449889,     8503340757,     8997772829,     9599109131,     10000000000,    },
   /* out */   {   30000,  100000,     200000,     600000,     5000000,    10000000,   110000000,  120000000,  240000000,  300000000,  400000000,  490000000,  650000000,  690000000,  750000000,  780000000,  800000000,  810000000,  823000000,  830000000,  },
   /* direct */    {   500000000,  823000000,  830000000,  850000000,  860000000,  870000000,  880000000,  890000000,  900000000,  910000000,  920000000,  930000000,  1030000000,     1040000000,     1050000000,     1060000000,     1080000000,     1100000000,     1120000000,     1130000000,     },
   /* adf */   {   500000000,  1130000000,     1240000000,     1400000000,     1500000000,     1560000000,     1610000000,     1850000000,     1970000000,     2210000000,     2350000000,     2600000000,     2800000000,     2810000000,     2940000000,     3000000000,     3250000000,     3480000000,     3830000000,     4400000000,     },
   /* ultra */ {   823000000,  1130000000,     1390000000,     1580000000,     1950000000,     2210000000,     2800000000,     2810000000,     2980000000,     3100000000,     3200000000,     3360000000,     3380000000,     3600000000,     3720000000,     3820000000,     3990000000,     4220000000,     5010000000,     5400000000,     },
  },
  .correction_value =
  {
   /* low */   {   12.2,   7.57,   4.46,   2.17,   0.36,   -0.36,  0,  -0.84,  -0.39,  0.5,    0.25,   1,  0.08,   0.48,   0.37,   1.53,   2.98,   4.74,   6.25,   8.73,   },
     /* low lna */   {   11,     8.54,   6.32,   4.46,   3.18,   1.02,   0.69,   0.2,    -0.43,  -0.41,  0.58,   0.66,   -0.08,  0.58,   0.77,   1.7,    1.77,   3.55,   5.51,   7.99,   },
   /* ultra */ {   0,  0.58,   1.7,    4.53,   4.46,   3.23,   4.64,   6.29,   5.67,   7.03,   8.78,   7.04,   8.25,   11.42,  11.63,  13.29,  12.38,  12.58,  15.75,  15.93,  },
   /* ultra lna */ {   0,  0.49,   0.52,   1.26,   3.13,   2.68,   2.68,   3.45,   4.7,    6.2,    8.49,   11.54,  13.51,  15.82,  15.82,  18.66,  19.41,  22.6,   22.8,   28.1,   },
   /* direct */    {   35.12,  34.22,  32.41,  30,     21.7,   20.41,  16.45,  15.91,  14.86,  14.34,  11.63,  10.71,  8.88,   1.25,   0.629999999999999,  1.45,   0.59,   2.2,    3.79,   6.28,   },
   /* direct lna */    {   34.3,   33.31,  31.69,  30,     19.85,  18.3,   16.13,  15.16,  9.05,   6.72,   -0.699999999999999,     -0.969999999999999,     -0.800000000000001,     -1.32,  -0.350000000000001,     0.75,   1.81,   1.61,   1.98,   4.15,   },
   /* harm */  {   2,  18.69,  21.69,  21.69,  20.69,  20.69,  23.1,   25.19,  29.7,   26.69,  26.19,  27.69,  33.69,  37.19,  40.69,  45.69,  48.19,  49.48,  47.7,   48.7,   },
   /* harm lna */  {   2.8,    22.25,  23.25,  25.75,  29.75,  32.25,  34.25,  33.25,  36.25,  42.75,  43.75,  44.7,   42.7,   42.25,  43.75,  50.25,  55.75,  61.25,  65.25,  72.75,  },
   /* out */   {   4.67,   1.06,   -0.8,   -2.53,  -4.01,  -4.16,  -4.57,  -4.67,  -3.57,  -3.42,  -2.95,  -3.52,  -3.4,   -2.96,  -2.11,  -1.1,   0.02,   0.96,   2.86,   4.87,   },
   /* direct */    {   -7.4,   -3.63,  -3.52,  -3.35,  -3.22,  -3.1,   -2.99,  -2.9,   -2.79,  -2.62,  -2.51,  -2.47,  -1.14,  -1.02,  -0.87,  -0.77,  -0.38,  -0.22,  0.04,   0.22,   },
   /* adf */   {   -1.05,  -0.3,   2.28,   6.72,   8.44,   8.97,   8.96,   8.5,    8.02,   7.74,   8.48,   7.73,   6.22,   5.33,   3.38,   3.11,   3.12,   5.15,   9.5,    11.12,  },
   /* ultra */ {   -3.49,  -1.82,  0.74,   0.69,   -2.16,  -2.23,  0.81,   0.06,   -0.1,   0.82,   0.65,   1.89,   1.64,   2.24,   1.32,   1.62,   0.76,   1.77,   7.57,   7.35,   },
  },
  .setting_frequency_30mhz = 30000000ULL * FREQ_MULTIPLIER,
  .gridlines = 6,
  .cor_am = 0,
  .cor_wfm = 0,
  .cor_nfm = 0,
  .ultra = false,
  .input_is_calibrated = false,
  .output_is_calibrated = false,
#ifndef __NEW_SWITCHES__
  .high_out_adf4350 = true,
#endif
  .ext_zero_level = 174,
  .receive_switch_offset = 0.0,
#ifdef TINYSA4
  .out_switch_offset = 0.0,
#endif
#ifdef __NOISE_FIGURE__
  .noise_figure = 5.0,
#endif
#endif
  .sweep_voltage = 3.3,
  .switch_offset = 0.0,
#ifdef TINYSA4
  .direct_start = 965000000UL,
  .direct_stop  = 985000000UL,
  .overclock = 0,
  .hide_21MHz = false,
  .wfm_1khz_harmonic = 0,  // Disabled by default; 0=off, 1-100=amplitude percentage for ~1kHz harmonic
#endif
#ifdef __USE_SD_CARD__
  .sd_icon_save = SDIS_DEFAULT,
#endif // __USE_SD_CARD__
};


// const int to_calibrate[6] = {9,10,11,12,13,14};

//properties_t current_props;
//properties_t *active_props = &current_props;
#ifdef TINYSA4
const freq_t v5_2_correction_frequency[CORRECTION_SIZE][CORRECTION_POINTS]=
{
 /* low */   {   10000,  20000,  60000,  200000,     400000,     600000,     700000,     1000000,    3000000,    30000000,   80000000,   190000000,  240000000,  440000000,  610000000,  640000000,  770000000,  850000000,  880000000,  900000000},
 /* low lna */   {   10000,  20000,  40000,  100000,     200000,     400000,     600000,     700000,     1000000,    4000000,    10000000,   30000000,   90000000,   130000000,  220000000,  310000000,  590000000,  700000000,  840000000,  900000000},
 /* ultra */ {   30000000,   700000000,  1030000000,     1560000000,     2250000000,     3590000000,     4070000000,     4340000000,     4630000000,     4830000000,     4870000000,     5370000000,     5670000000,     6220000000,     6430000000,     6550000000,     6600000000,     6800000000,     7200000000,     7350000000},
 /* ultra lna */ {   30000000,   700000000,  1090000000,     1540000000,     1870000000,     2690000000,     3110000000,     3520000000,     4000000000,     4170000000,     4360000000,     4810000000,     5360000000,     5620000000,     5970000000,     6220000000,     6440000000,     6710000000,     7010000000,     7350000000},
 /* direct */    {   140000000,  150000000,  160000000,  180000000,  280000000,  330000000,  410000000,  500000000,  540000000,  560000000,  830000000,  840000000,  880000000,  910000000,  950000000,  970000000,  990000000,  1050000000,     1110000000,     1130000000},
 /* direct lna */    {   140000000,  160000000,  180000000,  280000000,  370000000,  390000000,  430000000,  460000000,  510000000,  530000000,  560000000,  830000000,  840000000,  860000000,  900000000,  940000000,  1000000000,     1050000000,     1070000000,     1130000000},
 /* harm */  {   30000000,   5000000000,     5200000000,     5540000000,     6570000000,     7200000000,     7740000000,     8110000000,     8350000000,     8460000000,     8590000000,     8910000000,     9010000000,     9300000000,     9740000000,     9800000000,     9970000000,     10560000000,    10910000000,    11000000000},
 /* harm lna */  {   30000000,   5000000000,     5200000000,     5360000000,     5560000000,     5800000000,     6190000000,     6460000000,     6720000000,     7440000000,     7880000000,     8490000000,     8750000000,     9150000000,     9240000000,     10110000000,    10210000000,    10510000000,    10910000000,    11000000000},
 /* out */   {   10000,  20000,  60000,  200000,     400000,     600000,     2000000,    5000000,    30000000,   120000000,  200000000,  320000000,  400000000,  450000000,  500000000,  570000000,  700000000,  780000000,  870000000,  900000000},
 /* direct */    {   823000000,  930000000,  940000000,  950000000,  1070000000,     1140000000,     1140000000,     1140000000,     1140000000,     1140000000,     1140000000,     1140000000,     1140000000,     1140000000,     1140000000,     1140000000,     1140000000,     1140000000,     1140000000,     1140000000},
 /* adf */   {   740000000,  770000000,  820000000,  880000000,  940000000,  1020000000,     1070000000,     1100000000,     1140000000,     1210000000,     1230000000,     1310000000,     1340000000,     1460000000,     1620000000,     1660000000,     1700000000,     1750000000,     1780000000,     2000000000},
 /* ultra */ {   10000,  30000,  80000,  200000,     400000,     2000000,    5000000,    260000000,  700000000,  1050000000,     1580000000,     2800000000,     2810000000,     3880000000,     4980000000,     5630000000,     6480000000,     6750000000,     7000000000,     7500000000}
};

const float  v5_2_correction_value[CORRECTION_SIZE][CORRECTION_POINTS]=
{
 /* low */   {   19.61,  16.55,  12.96,  10.22,  10.86,  7.67,   3.13,   1.63,   0.44,   0.00001,    0.06,   1.46,   1.76,   0.66,   0.2,    0.64,   0.87,   1.95,   2.46,   3.63},
 /* low lna */   {   23.82,  16.13,  13.04,  10.6,   9.61,   10.61,  7.5,    3.57,   2.09,   0.38,   0.12,   0.00001,    0.73,   1.95,   1.68,   2.08,   1.12,   1.11,   1.97,   4.08},
 /* ultra */ {   0.00001,    0.13,   1.41,   1.31,   2.52,   6.04,   6.36,   7.21,   9.03,   9.57,   10.08,  9.18,   9.19,   12.3,   12.31,  12.88,  13.29,  15.67,  22.99,  24.23},
 /* ultra lna */ {   0.000001,   1.39,   1.22,   1.63,   2.85,   3.49,   5.74,   6.07,   7.87,   7.31,   3.22,   12.26,  12.7,   11.24,  12.81,  11.81,  13.31,  17.77,  20.25,  26.37},
 /* direct */    {   55.3,   52.08,  51.43,  47.73,  35.53,  30.88,  24.63,  18.21,  15.87,  15.65,  2.63,   2.63,   1.42,   0.77,   0.79,   0.33,   0.26,   0.00001,    0.3,    0.66},
 /* direct lna */    {   55.46,  51.53,  48.25,  35.96,  27.69,  26.58,  23.27,  21.52,  17.61,  16.3,   15.38,  2.61,   2.61,   1.7,    1.25,   0.27,   0.02,   0.00001,    0.4,    0.74},
 /* harm */  {   0.00001,    14.37,  13.24,  12.6,   16.02,  23.87,  23.67,  26.52,  28.25,  29.67,  31.11,  38.42,  39.13,  37.82,  39.74,  40.43,  42.3,   55.01,  51.96,  52.42},
 /* harm lna */  {   0.00001,    21.18,  21.2,   20.68,  17.77,  16.5,   15.35,  18.34,  23.3,   29.41,  28.82,  34.25,  37.63,  47.03,  48.12,  52.68,  54.27,  63.74,  57.34,  57.58},
 /* out */   {   8.37,   5.53,   2.3,    -1.37,  -3.14,  -3.43,  -5.06,  -5.59,  -5.95,  -5.59,  -4.55,  -5.06,  -5.06,  -5.59,  -5.35,  -5.78,  -5.12,  -5.17,  -3.81,  -2.37},
 /* direct */    {   -3.9,   -2.73,  -2.55,  -2.5,   -1.04,  -0.03,  -0.03,  -0.03,  -0.03,  -0.03,  -0.03,  -0.03,  -0.03,  -0.03,  -0.03,  -0.03,  -0.03,  -0.03,  -0.03,  -0.03},
 /* adf */   {   -3.25,  -2.51,  -1.77,  -1.34,  -0.16,  2.8,    5.37,   5.23,   3.76,   -0.93,  -1.98,  -4.71,  -5.41,  -7.41,  -8.63,  -8.53,  -8.28,  -7.66,  -7.56,  -5.78},
 /* ultra */ {   8.24,   4.14,   1.31,   -1.56,  -3.29,  -5.09,  -5.59,  -4.86,  -5.78,  -4.61,  -4.67,  -2.02,  -2.93,  -0.36,  2.78,   1.84,   4.97,   8.07,   10.8,   22.47},
};

const float v5_2_harmonic_lna_level_offset = 0; // should be in correction table now -7;        // Depends on where the transition to harmonic is done!!!!!! TODO find best frequency to transition to harmonic
const float v5_2_harmonic_level_offset = 0; // should be in correction table now -7;        // Depends on where the transition to harmonic is done!!!!!! TODO find best frequency to transition to harmonic
const float v5_2_lna_level_offset = 7;

const freq_t v4_6_correction_frequency[CORRECTION_SIZE][CORRECTION_POINTS]=
{
 /* low */   {   10000,  20000,  90000,  200000,     800000,     4000000,    30000000,   100000000,  180000000,  300000000,  400000000,  550000000,  680000000,  700000000,  720000000,  730000000,  740000000,  790000000,  860000000,  900000000},
 /* low lna */   {   10000,  30000,  80000,  500000,     800000,     3000000,    15000000,   30000000,   80000000,   120000000,  310000000,  600000000,  650000000,  690000000,  700000000,  720000000,  800000000,  840000000,  880000000,  900000000},
 /* ultra */ {   30000000,   700000000,  890000000,  930000000,  980000000,  1580000000,     1710000000,     2000000000,     2400000000,     2410000000,     2440000000,     2760000000,     2960000000,     3090000000,     4010000000,     4380000000,     4900000000,     5010000000,     5160000000,     5400000000},
 /* ultra lna */ {   30000000,   700000000,  1300000000,     1820000000,     1980000000,     2160000000,     2420000000,     2430000000,     2790000000,     2820000000,     3010000000,     3060000000,     3530000000,     3880000000,     3980000000,     4310000000,     4480000000,     5010000000,     5350000000,     5400000000},
 /* direct */    {   140000000,  160000000,  180000000,  280000000,  340000000,  380000000,  520000000,  540000000,  560000000,  830000000,  840000000,  850000000,  860000000,  910000000,  980000000,  1000000000,     1040000000,     1060000000,     1100000000,     1130000000},
 /* direct lna */    {   140000000,  160000000,  180000000,  280000000,  350000000,  440000000,  500000000,  560000000,  830000000,  840000000,  850000000,  860000000,  870000000,  900000000,  980000000,  990000000,  1020000000,     1060000000,     1080000000,     1130000000},
 /* harm */  {   30000000,   5000000000,     5400000000,     5770000000,     6020000000,     6230000000,     6380000000,     6770000000,     7220000000,     7470000000,     7910000000,     8070000000,     8300000000,     8450000000,     8710000000,     9200000000,     9380000000,     10350000000,    10800000000,    11000000000},
 /* harm lna */  {   30000000,   5000000000,     5390000000,     5680000000,     6020000000,     6630000000,     7260000000,     7620000000,     7940000000,     8100000000,     8290000000,     8480000000,     8660000000,     9000000000,     9400000000,     9540000000,     10000000000,    10410000000,    10790000000,    11000000000},
 /* out */   {   10000,  20000,  40000,  100000,     200000,     300000,     500000,     2000000,    5000000,    50000000,   120000000,  190000000,  400000000,  480000000,  550000000,  650000000,  760000000,  840000000,  870000000,  900000000},
 /* direct */    {   823000000,  850000000,  860000000,  880000000,  890000000,  910000000,  920000000,  950000000,  980000000,  990000000,  1000000000,     1030000000,     1050000000,     1060000000,     1070000000,     1080000000,     1100000000,     1120000000,     1130000000,     1140000000},
 /* adf */   {   740000000,  900000000,  920000000,  1090000000,     1120000000,     1400000000,     1420000000,     1530000000,     1660000000,     2000000000,     2200000000,     2210000000,     2420000000,     2800000000,     2830000000,     3080000000,     3610000000,     3790000000,     4250000000,     4450000000},
 /* ultra */ {   10000,  20000,  50000,  100000,     200000,     300000,     1000000,    2000000,    4000000,    30000000,   170000000,  690000000,  1060000000,     1670000000,     2200000000,     2800000000,     2810000000,     4370000000,     4940000000,     5480000000}
};

const float  v4_6_correction_value[CORRECTION_SIZE][CORRECTION_POINTS]=
{
 /* low */   {   14.1,   12.14,  8.12,   6.01,   2.64,   0.11,   0,  -0.09,  1.58,   1.53,   1.43,   0.26,   1.08,   1.63,   1.04,   1.71,   1.05,   1.04,   2.26,   4.55},
 /* low lna */   {   12.19,  9.19,   6.74,   3.43,   2.18,   0.11,   -0.37,  0,  0.03,   0.61,   1.63,   0.2,    0.64,   0.67,   1.63,   1.13,   1.03,   1.53,   2.29,   3.63},
 /* ultra */ {   0,  0.54,   0.68,   1.23,   1.36,   1.41,   2.01,   2.13,   2.93,   2.9,    3.89,   4.11,   5.43,   4.67,   6.73,   6.45,   9.5,    9.07,   9.45,   8.31},
 /* ultra lna */ {   0,  0.64,   1.29,   1.14,   1.68,   1.18,   1.07,   2.35,   3.21,   4.04,   5.3,    4.58,   8.22,   9.01,   10.17,  15.78,  17.71,  18.09,  21.04,  20.91},
 /* direct */    {   54.66,  50.54,  47.16,  34.75,  29.22,  26.08,  15.78,  14.78,  14.33,  1.37,   1.12,   1.11,   0.52,   0.23,   0.2,    0,  0.11,   0.46,   0.48,   0.75},
 /* direct lna */    {   54.36,  50.7,   47.47,  34.91,  28.42,  21.43,  17.33,  14.01,  1.35,   1.35,   0.84,   0.71,   0.25,   -0.04, 0,  -0.19,  0.24,   0.21,   0.67,   0.99},
 /* harm */  {   0,  14.79,  12.45,  15.87,  15.04,  15.34,  15.9,   18.94,  17.22,  17.41,  22.64,  25.72,  31.44,  31.72,  33.08,  33.04,  33.74,  43.39,  49.22,  51.29},
 /* harm lna */  {   0.0001,     28.48,  29.12,  32.11,  31.65,  36.6,   33.62,  35.5,   38.58,  41.76,  47,     49.14,  52.04,  52.12,  55.02,  56.14,  64.84,  67.08,  71.58,  72.25},
 /* out */   {   6.01,   3.81,   2.1,    -0.39,  -2.39,  -3.3,   -3.69,  -5.56,  -6.05,  -6.35,  -5.95,  -4.84,  -5.21,  -5.91,  -6.05,  -5.57,  -5.49,  -4.59,  -3.74,  -1.96},
 /* direct */    {   -3.79,  -3.51,  -3.38,  -3.18,  -3.03,  -2.9,   -2.69,  -2.38,  -2,     -1.91,  -1.74,  -1.41,  -1.16,  -1.06,  -0.81,  -0.81,  -0.47,  -0.29,  -0.1,   0.04},
 /* adf */   {   2.24,   2.32,   2.93,   1.53,   0.82,   -0.68,  -0.25,  0.4,    -0.21,  -0.07,  1.58,   2.3,    2.36,   1.24,   0.03,   0.28,   -2.55,  -2.72,  -1.28,  0.73},
 /* ultra */ {   5.86,   3.66,   1.3,    -0.79,  -2.65,  -3.54,  -4.79,  -5.66,  -6.05,  -6.33,  -5.31,  -5.96,  -4.87,  -4.76,  -4.17,  -1.98,  -2.79,  -0.66,  2.09,   1.84},
};

const float v4_6_harmonic_lna_level_offset = 0; // should be in correction table now -7;        // Depends on where the transition to harmonic is done!!!!!! TODO find best frequency to transition to harmonic
const float v4_6_harmonic_level_offset = 0; // should be in correction table now -7;        // Depends on where the transition to harmonic is done!!!!!! TODO find best frequency to transition to harmonic
const float v4_6_lna_level_offset = 7;

#endif

static const marker_t def_markers[MARKERS_MAX] = {
    {M_TRACKING, M_ENABLED,               0, TRACE_ACTUAL, 30, 0 },
    {M_NORMAL,   M_DISABLED,              0, TRACE_ACTUAL, 40, 0 },
    {M_NORMAL,   M_DISABLED,              0, TRACE_ACTUAL, 60, 0 },
    {M_NORMAL,   M_DISABLED,              0, TRACE_ACTUAL, 80, 0 }
};

// Load propeties default settings
void load_LCD_properties(void)
{
//Magic add on caldata_save
//setting.magic = SETTING_MAGIC;
  setting._sweep_points = POINTS_COUNT;
  setting.trace_scale = 10.0;
  setting.trace_refpos = 0;
  setting.waterfall = W_OFF;
  setting.level_meter = false;
  setting._traces = TRACE_ACTUAL_FLAG;
#ifdef __TRIGGER_TRACE__
  setting.trigger_trace = 255;
#endif
  memcpy(setting._markers, def_markers, sizeof(def_markers));
#ifdef __LIMITS__
  memset(setting.limits, 0, sizeof(setting.limits));
#endif
  setting._active_marker   = 0;
  reset_settings(M_LOW);
//Checksum add on caldata_save
//setting.checksum = 0;
}

#include "sa_core.c"
#ifdef __AUDIO__
#define DSP_START(delay) wait_count = delay;
#define DSP_WAIT_READY   while (wait_count) __WFI();
#endif

void set_sweep_points(uint16_t points){
  if (points == sweep_points)
    return;
  if (points > POINTS_COUNT)
    points = POINTS_COUNT;
  if (points < 20)
    points = 20;

  sweep_points = points;
  update_frequencies();
}

VNA_SHELL_FUNCTION(cmd_scan)
{
  freq_t start, stop;
  uint32_t old_points = sweep_points;
  uint32_t i;
  int repeat = 1;
#ifdef __BANDS__
  uint8_t old_multi_band = setting.multi_band;
#endif
  if (argc == 0)
    goto do_scan;
  if (argc == 1) {
    repeat = my_atoi(argv[0]);
    goto do_scan;
  }
  if (argc < 2 || argc > 4) {
    usage_printf("scan {start(Hz)} {stop(Hz)} [points] [outmask]\r\n");
    return;
  }

  start = my_atoui(argv[0]);
  stop = my_atoui(argv[1]);
  if (start > stop) {
      shell_printf("frequency range is invalid\r\n");
      return;
  }
  if (argc >= 3) {
    int points = my_atoi(argv[2]);
    if (points < 2 || points > POINTS_COUNT) {
      shell_printf("sweep points exceeds range "define_to_STR(POINTS_COUNT)"\r\n");
      return;
    }
    sweep_points = points;
  }
#ifdef __BANDS__
  setting.multi_band = false;   // scan start..stop, not the bands
#endif
  set_frequencies(start, stop, sweep_points);
do_scan:
  pause_sweep();
  setting.sweep = true;         // prevent abort
  sweep(true);
  setting.sweep = false;
  repeat -= 1;
  if (repeat > 0)
    goto do_scan;
  // Output data after if set (faster data recive)
  if (argc == 4 && !operation_requested) {
    uint16_t mask = my_atoui(argv[3]);
    if (mask) {
      for (i = 0; i < sweep_points; i++) {
        if (mask & 1) shell_printf("%U ", getFrequency(i));
        if (mask & 2) shell_printf("%e %f ", value(measured[TRACE_ACTUAL][i]), 0.0);
        if (mask & 4) shell_printf("%e %f ", value(measured[TRACE_STORED][i]), 0.0);
        if (mask & 8) shell_printf("%e %f ", value(measured[TRACE_TEMP][i]), 0.0);
        shell_printf("\r\n");
      }
    }
  }
  if (argc >= 2) {              // back to the frequencies of the sweep
#ifdef __BANDS__
    setting.multi_band = old_multi_band;
#endif
    sweep_points = old_points;
    update_frequencies();
  }
}

#ifdef TINYSA4
VNA_SHELL_FUNCTION(cmd_hop)
{
  if (argc < 1 || argc > 4) {
    usage_printf("hop {start(Hz)} {stop(Hz)} {step(Hz) | points} [outmask]\r\n");
    return;
  }
  freq_t start = my_atoui(argv[0]), stop = start, step = 1;
  // Output data after if set (faster data recive)
  uint16_t mask = 3;
  if (argc == 2)                // hop {frequency} {outmask}
    mask = my_atoui(argv[1]);
  if (argc >= 3) {
    stop = my_atoui(argv[1]);
    step = my_atoui(argv[2]);
  }
  if (argc == 4)
    mask = my_atoui(argv[3]);
  if (start > stop) {
      shell_printf("frequency range is invalid\r\n");
      return;
  }
  // point i of n is at start + mul * i / div
  freq_t mul = stop - start;
  uint32_t n = step, div = n > 1 ? n - 1 : 1;   // a number of points, the last one at stop
  if (step > POINTS_COUNT) {    // a step in Hz
    n = mul / step + 1;
    mul = step;
    div = 1;
  }
  int old_sweep = sweep_mode;
  if (old_sweep & SWEEP_ENABLE)
    pause_sweep();
  else
    dirty = true;
  freq_t old_frequency_step = setting.frequency_step;
  setting.frequency_step = setting.rbw_x10*100;
  if (mask) {
    int old_vbwSteps = vbwSteps;
//    vbwSteps = 1;
    for (uint32_t i = 0; i < n; i++) {
        freq_t f = start + mul * i / div;
        if (mask & 1) shell_printf("%U ", f);
        float v = PURE_TO_float(perform(false, 0, f, false));
        if (mask & 2) shell_printf("%f ", v);
        shell_printf("\r\n");
        if (operation_requested)
          break;
    }
    vbwSteps = old_vbwSteps;
  }
  setting.frequency_step = old_frequency_step;

  if (old_sweep & SWEEP_ENABLE)
    resume_sweep();
}
#endif

static void
update_markers_index(void)
{
  int m, idx;
  freq_t fstart = get_sweep_frequency(ST_START);
  freq_t fstop  = get_sweep_frequency(ST_STOP);
  for (m = 0; m < MARKERS_MAX; m++) {
    if (!markers[m].enabled)
      continue;
    if (markers[m].mtype & M_STORED)
      continue;
    freq_t f = markers[m].frequency;
    if (f == 0) idx = markers[m].index; // Not need update index in no freq
    else if (f < fstart) idx = 0;
    else if (f >= fstop) idx = sweep_points-1;
    else { // Search frequency index for marker frequency
#if 1
      for (idx = 1; idx < sweep_points; idx++) {
        if (getFrequency(idx) <= f) continue;
        if (f < (getFrequency(idx-1)/2 + getFrequency(idx)/2)) idx--; // Correct closest idx
        break;
      }
#else
      float r = ((float)(f - fstart))/(fstop - fstart);
      idx = r * (sweep_points-1);
#endif
    }
    set_marker_index(m, idx);
  }
}

void
set_marker_index(int m, int16_t idx)
{
  if ((uint32_t)m >= MARKERS_MAX || (uint16_t)idx >= sweep_points) return;
  markers[m].index = idx;
  markers[m].frequency = getFrequency(idx);
}

void set_marker_frequency(int m, freq_t f)
{
  if (m == MARKER_INVALID || !markers[m].enabled)
    return;
  int i = sweep_points - 1;
  markers[m].mtype &= ~M_TRACKING;
  freq_t s = (getFrequency(1) - getFrequency(0))/2;
  if (f >= getFrequency(i) + s)       // above the sweep, or zero span
    return;
  while (i >= 0 && f + s < getFrequency(i))
    i--;
  if (i < 0)                          // below the sweep
    return;
  markers[m].index = i;
  markers[m].frequency = f;
}

void set_marker_time(int m, float f)
{
  if (m == MARKER_INVALID || !markers[m].enabled)
    return;
  markers[m].mtype &= ~M_TRACKING;
  int i = f * (float)(sweep_points-1)* ONE_SECOND_TIME / setting.actual_sweep_time_us;
  if (i >= sweep_points)
    return;
  markers[m].index = i;
  markers[m].frequency = 0;
}

/*
 * Frequency list functions
 */
#ifdef __USE_FREQ_TABLE__
freq_t frequencies[POINTS_COUNT];
static void
set_frequencies(freq_t start, freq_t stop, uint16_t points)
{
  uint32_t i;
  freq_t step = (points - 1);
  freq_t span = stop - start;
  freq_t delta = span / step;
  freq_t error = span % step;
  freq_t f = start, df = step>>1;
  for (i = 0; i <= step; i++, f+=delta) {
    frequencies[i] = f;
    if ((df+=error) >= step) {f++; df-= step;}
  }
  // disable at out of sweep range
  for (; i < POINTS_COUNT; i++)
    frequencies[i] = 0;
  setting.frequency_step = delta;
  dirty = true;
}
#ifndef getFrequency
freq_t getFrequency(uint16_t idx) {return frequencies[idx];}
#endif
#else
#ifdef __BANDS__
static uint8_t  _f_band_index[POINTS_COUNT];
#endif
static freq_t   _f_start;
static freq_t   _f_delta;
static freq_t   _f_error;
static uint16_t _f_count;


#ifdef __BANDS__
int getBand(uint16_t idx) {
  if (setting.multi_band && !setting.multi_trace)
    return _f_band_index[idx];
  return 0;
}

void update_bands(void)
{
  if (!setting.multi_band)
    return;
  freq_t span = 0;
  for (int i=0; i<BANDS_MAX; i++) {
    if (setting.bands[i].enabled) {
      span += setting.bands[i].end - setting.bands[i].start;
    }
  }
  float _f_delta_float = span/(float)sweep_points;
  setting.frequency_step = (freq_t)_f_delta_float;
  int b=0;
  int idx = 0;
  do {
    if (!setting.bands[b].enabled) { b++; continue; }
    setting.bands[b].start_index = idx;
    while (idx < sweep_points) {
      freq_t f = (idx - setting.bands[b].start_index)* _f_delta_float + setting.bands[b].start;
      if (f < setting.bands[b].end) {
        _f_band_index[idx] = b;
        setting.bands[b].stop_index = idx;
        idx++;
        if (idx >= sweep_points) {
          b = BANDS_MAX;  // exit both loops
          break;
        }
      }
      else {
        b++;
        break;
      }
    }
  } while (b < BANDS_MAX);
  update_rbw();
  dirty = true;
}
#endif


static void
set_frequencies(freq_t start, freq_t stop, uint16_t points)
{
#ifdef __BANDS__
  if (setting.multi_band && !setting.multi_trace) {
    update_bands();
    return;
   }
#endif
  freq_t span = stop - start;
  _f_start = start;
  _f_count = (points - 1);
  _f_delta = span / _f_count;
  _f_error = span % _f_count;
  setting.frequency_step = _f_delta;
  dirty = true;
}
freq_t getFrequency(uint16_t idx) {
#ifdef __BANDS__
  if (setting.multi_band && !setting.multi_trace) {
    if (idx >= POINTS_COUNT)
      idx = POINTS_COUNT-1;
    int b = _f_band_index[idx];
    band_t *bp = &setting.bands[b];
    volatile freq_t f = bp->start + ((bp->end- bp->start) * (idx - bp->start_index)) / (bp->stop_index - bp->start_index) ;
    return f;
  } else
#endif
    return _f_start + _f_delta * idx + (_f_count / 2 + _f_error * idx) / _f_count;}
#endif

void
update_frequencies(void)
{
  freq_t start, stop;
  start = get_sweep_frequency(ST_START);
  stop  = get_sweep_frequency(ST_STOP);

  set_frequencies(start, stop, sweep_points);
  // operation_requested|= OP_FREQCHANGE;

  update_markers_index();

  // set grid layout
  update_grid();
}

void
set_sweep_frequency(int type, freq_t freq)
{
  // Check frequency for out of bounds (minimum SPAN can be any value)
  if (type != ST_SPAN && freq < START_MIN)
    freq = START_MIN;
  if (freq > STOP_MAX)
    freq = STOP_MAX;
  bool cw_mode = FREQ_IS_CW(); // remember old mode
  freq_t center, span=0;
  switch (type) {
    case ST_START:
      setting.freq_mode &= ~FREQ_MODE_CENTER_SPAN;
      setting.frequency0 = freq;
      // if start > stop then make start = stop
      if (setting.frequency1 < freq) setting.frequency1 = freq;
      span = (setting.frequency1 - setting.frequency0)/2;
      break;
    case ST_STOP:
      setting.freq_mode &= ~FREQ_MODE_CENTER_SPAN;
      setting.frequency1 = freq;
      // if start > stop then make start = stop
      if (setting.frequency0 > freq) setting.frequency0 = freq;
      span = (setting.frequency1 - setting.frequency0)/2;
      break;
    case ST_CENTER:
      setting.freq_mode |= FREQ_MODE_CENTER_SPAN;
      center = setting.frequency0/2 + setting.frequency1/2;
      span   = (setting.frequency1 - setting.frequency0)/2;
      if (freq < START_MIN + span)
        span = (freq - START_MIN);
      if (freq > STOP_MAX - span)
        span = (STOP_MAX - freq);
      setting.frequency0 = freq - span;
      setting.frequency1 = freq + span;
      break;
    case ST_SPAN:
      setting.freq_mode |= FREQ_MODE_CENTER_SPAN;
      center = setting.frequency0/2 + setting.frequency1/2;
      span = freq/2;
      if (center < START_MIN + span)
        center = START_MIN + span;
      if (center > STOP_MAX - span)
        center = STOP_MAX - span;
      setting.frequency0 = center - span;
      setting.frequency1 = center + span;
      break;
    case ST_CW:
    force_cw:
      setting.freq_mode |= FREQ_MODE_CENTER_SPAN;
      setting.frequency0 = freq;
      setting.frequency1 = freq;
      span = 0;
      break;
  }
  if (span !=0 && span < sweep_points/2) {
    freq = (setting.frequency1 + setting.frequency0)/2;
    if (freq & 0x0001)
      freq++;
    goto force_cw;
  }
  if (!cw_mode && FREQ_IS_CW()) // switch to CW mode
    setting.sweep_time_us = 0;  // use minimum as start
  update_frequencies();
}

freq_t
get_sweep_frequency(int type)
{
#ifdef __BANDS__
  if (setting.multi_band && !setting.multi_trace) {
    switch (type) {
      case ST_START:  return getFrequency(0);
      case ST_STOP:   return getFrequency(sweep_points);
      case ST_CENTER: return (getFrequency(sweep_points) + getFrequency(0))/2;
      case ST_SPAN:
        {
          freq_t span = 0;
          for (int i=0; i<BANDS_MAX; i++) {
            if (setting.bands[i].enabled) {
              span += setting.bands[i].end - setting.bands[i].start;
            }
          }
          return span;
        }
      case ST_CW:     return getFrequency(0);    // Should never happen
    }
  }
#endif
  // Obsolete, ensure correct start/stop, start always must be < stop
  if (setting.frequency0 > setting.frequency1) {
    freq_t t = setting.frequency0;
    setting.frequency0 = setting.frequency1;
    setting.frequency1 = t;
  }
  switch (type) {
    case ST_START:  return setting.frequency0;
    case ST_STOP:   return setting.frequency1;
    case ST_CENTER: return setting.frequency0/2 + setting.frequency1/2;
    case ST_SPAN:   return setting.frequency1 - setting.frequency0;
    case ST_CW:     return setting.frequency0;
  }
  return 0;
}

VNA_SHELL_FUNCTION(cmd_sweep)
{
  if (argc == 0) {
    shell_printf("%D %D %d\r\n", get_sweep_frequency(ST_START), get_sweep_frequency(ST_STOP), sweep_points);
    return;
  } else if (argc > 3) {
    goto usage;
  }
  if (argv[0][0] == '?')
    goto usage;
  freq_t value0 = 0;
  freq_t value1 = 0;
  freq_t value2 = 0;
  if (argc >= 1) value0 = my_atoui(argv[0]);
  if (argc >= 2) value1 = my_atoui(argv[1]);
  if (argc >= 3) value2 = my_atoui(argv[2]);
#if MAX_FREQ_TYPE != 5
#error "Sweep mode possibly changed, check cmd_sweep function"
#endif
  // Parse sweep {start|stop|center|span|cw} {freq(Hz)}
  // get enum ST_START, ST_STOP, ST_CENTER, ST_SPAN, ST_CW
  static const char sweep_cmd[] = "start|stop|center|span|cw";
  int type = get_str_index(argv[0], sweep_cmd);
  if (type >=0) {
    set_sweep_frequency(type, value1);
    dirty = true;
    return;
  }
  // Parse sweep {go|abort}
  static const char sweep_cmd2[] = "normal|precise|fast|noise|go|abort";
  int type2 = get_str_index(argv[0], sweep_cmd2);
  if (type2 >=0 && type2 <= 3) { set_step_delay(type2);return;}
  if (type2==4) { setting.sweep = true; return;}
  if (type2==5) { setting.sweep = false; return;}
  //  Parse sweep {start(Hz)} [stop(Hz)]
  set_sweep_frequency(ST_START, value0);
  if (value1)
    set_sweep_frequency(ST_STOP, value1);
  if (value2)
    set_sweep_points(value2);
  dirty = true;
  return;
usage:
  usage_printf("sweep {start(Hz)} [stop(Hz)] [points]\r\n"\
                    "\tsweep {%s}\r\n"\
                    "\tsweep {%s} {freq(Hz)}\r\n", sweep_cmd2, sweep_cmd);
}

VNA_SHELL_FUNCTION(cmd_save)
{
  if (argc != 1 || argv[0][0] == '?')
    goto usage;

  int id = my_atoi(argv[0]);
  if (id < 0 || id >= SAVEAREA_MAX)
    goto usage;
  caldata_save(id);
  redraw_request |= REDRAW_CAL_STATUS;
  return;

 usage:
  shell_printf("save {id}\r\n");
}

VNA_SHELL_FUNCTION(cmd_recall)
{
  if (argc != 1 || argv[0][0] == '?')
    goto usage;

  if (get_str_index(argv[0], "defaults") == 0) {
    reset_settings(M_LOW);      // as PRESET > LOAD DEFAULTS, but the startup preset stays
    set_refer_output(-1);
    menu_move_top();
    ui_mode_normal();
  } else {
    int id = my_atoi(argv[0]);
    if (id < 0 || id >= SAVEAREA_MAX)
      goto usage;
    // Check for success
    if (caldata_recall(id) == -1)
      shell_printf("Err, default load\r\n");
  }
  update_frequencies();
  redraw_request |= REDRAW_CAL_STATUS;
  return;
 usage:
  shell_printf("recall {id}|defaults\r\n");
}

VNA_SHELL_FUNCTION(cmd_channel)
{
  if (argc == 0) {
    for (int c=0;c<3;c++){
      shell_printf("channel[%d] : %4.1f\r\n", c+1, channel_power[c]);
    }
    return;
  }
  if (argc != 1)
    goto usage;
  if (argv[0][0] == '?')
    goto usage;
  int id = my_atoi(argv[0]);
  if (id < 1 || id > 3)
    goto usage;
  id -= 1;
  shell_printf("%4.1f\r\n",channel_power[id]);
  return;
 usage:
  shell_printf("channel [1-3]\r\n");
}

const char * const trc_channel_name[TRACES_MAX] = {
  [TRACE_ACTUAL] = "MEASURED",
  [TRACE_STORED] = "STORED",
  [TRACE_TEMP]   = "RAW",
};

void set_trace_scale(float scale)
{
  if (setting.trace_scale == scale) return;
  setting.trace_scale = scale;
  redraw_request |= REDRAW_AREA | REDRAW_CAL_STATUS;
}

void set_trace_refpos(float refpos)
{
  if (setting.trace_refpos == refpos) return;
  setting.trace_refpos = refpos;
  redraw_request |= REDRAW_AREA | REDRAW_CAL_STATUS;
}

VNA_SHELL_FUNCTION(cmd_trace)
{
  int t = 0;
  bool do_one = false;
  if (argc==1 && argv[0][0] == '?')
    goto usage;
  if (argc == 0) {
    for (t = 0; t < TRACES_MAX; t++) {
show_one:
      if (IS_TRACE_ENABLE(t)) {
        const char *type = unit_string[setting.unit]; // get_trace_typename(t);
//        const char *channel = trc_channel_name[t];
        float scale = get_trace_scale();
        float refpos = get_trace_refpos();
        shell_printf("%d: %s %f %f \r\n", t+1, type, refpos, scale, (setting.stored[t]?", frozen":""));
      }
      if (do_one) break;
    }
    return;
  }
  int next_arg = 0;
  if ('0' <= argv[0][0] && argv[0][0] <= '9') {
    t = my_atoi(argv[0]) - 1;
    next_arg++;
    argc--;
    if (t < 0 || t >= TRACES_MAX)
      goto usage;
    if (argc >= 1)
      goto process;
    do_one = true;
    goto show_one;
  }
#if MAX_UNIT_TYPE != 8
#error "Unit type enum possibly changed, check cmd_trace function"
#endif
  static const char cmd_type_list[] = "dBm|dBmV|dBuV|RAW|V|Vpp|W|dBV";
  if (argc == 1) {
    int type = get_str_index(argv[0], cmd_type_list);
    if (type >= 0) {
      set_unit(type);
      goto update;
    }
//    goto usage;
  }
  //                                            0      1
  static const char cmd_scale_ref_list[] = "scale|reflevel";
  if (argc == 2) {
    switch (get_str_index(argv[0], cmd_scale_ref_list)) {
    case 0:
      if (get_str_index(argv[1],"auto") == 0) {
        set_auto_reflevel(true);
      } else {
        user_set_scale(my_atof(argv[1]));
      }
      goto update;
    case 1:
      //trace[t].refpos = my_atof(argv[2]);
      if (get_str_index(argv[1],"auto") == 0) {
        set_auto_reflevel(true);
      } else {
        user_set_reflevel(my_atof(argv[1]));
      }
      goto update;
    }
  }

  static const char cmd_value_list[] = "value";
  process:
  if (argc == 1) {
    int type = get_str_index(argv[next_arg], cmd_value_list);
    if (type >= 0) {
      switch(type) {
      case 0:
        for (int i=0;i<sweep_points;i++) {
          shell_printf("trace %d value %d %.2f\r\n", t+1, i, measured[t][i]);
        }
      }
    }
//    goto usage;
  }
  static const char cmd_load_list[] = "copy|freeze|subtract|view|value";
  if (argc >= 2) {
    switch (get_str_index(argv[next_arg++], cmd_load_list)) {
    case 0: {
      int destination = my_atoi(argv[next_arg++])-1; // copy {trace}
      if ((uint32_t)destination >= TRACES_MAX)
        goto usage;
      store_trace(t, destination);
      goto update;
      }
    case 1:
      setting.stored[t]= (get_str_index(argv[next_arg++], "off|on") == 1); // freeze {off|on}
      goto update;
    case 2: {
      int source = my_atoi(argv[next_arg++])-1;
      if ((uint32_t)source >= TRACES_MAX)
        goto usage;
      subtract_trace(t, source);
      goto update;
      }
    case 3:
      if (get_str_index(argv[next_arg++], "off|on") == 1)
        { TRACE_ENABLE(1<<t); }
      else
        { TRACE_DISABLE(1<<t);}
      goto update;
    case 4:
      {
      if (argc != 3)
        goto usage;
      int i = my_atoi(argv[next_arg++]);
      if ((uint32_t)i >= sweep_points)
        goto usage;
      float v = my_atof(argv[next_arg]);
      measured[t][i] = v;
      return;
      }
    }
    goto usage;
  }
update:
redraw_request |= REDRAW_CAL_STATUS;
  return;
usage:
  shell_printf("trace {%s}\r\n"\
               "trace {%s} auto|{value}\r\n"\
               "trace [{trace#}] value\r\n"\
               "trace [{trace#}] {%s} {trace#}|off|on|[{index} {value}]\r\n"\
               , cmd_type_list,cmd_scale_ref_list, cmd_load_list);
}

VNA_SHELL_FUNCTION(cmd_marker)
{
  int t;
  if (argc == 0) {
    for (t = 0; t < MARKERS_MAX; t++) {
      if (markers[t].enabled) {
        shell_printf("%d %d %D %.2e\r\n", t+1, markers[t].index, markers[t].frequency, marker_to_value(t));
      }
    }
    return;
  }
  if (argv[0][0] == '?')
    goto usage;
  redraw_request |= REDRAW_MARKER;
  if (get_str_index(argv[0], "off") == 0) {
    active_marker = MARKER_INVALID;
    for (t = 0; t < MARKERS_MAX; t++)
      markers[t].enabled = FALSE;
    return;
  }
  t = my_atoi(argv[0])-1;
  if (t < 0 || t >= MARKERS_MAX)
    goto usage;
  if (argc == 1) {
  display_marker:
    shell_printf("%d %d %D %.2e\r\n", t+1, markers[t].index, markers[t].frequency, marker_to_value(t));
    active_marker = t;
    // select active marker
    markers[t].enabled = TRUE;
    return;
  }
  int tr;
  static const char cmd_marker_list[] = "on|off|peak|delta|noise|tracking|trace|trace_aver";
  static const char cmd_marker_on_off[] = "off|on";
  int marker_mask = 0;
  switch (get_str_index(argv[1], cmd_marker_list)) {
    case 0: markers[t].enabled = TRUE; active_marker = t; return;
    case 1: markers[t].enabled =FALSE; if (active_marker == t) active_marker = MARKER_INVALID; return;
    case 2: markers[t].enabled = TRUE; active_marker = t;
      int i = marker_search_max(active_marker);
      if (i == -1) i = 0;
      set_marker_index(active_marker, i);
      goto display_marker;
    default:
      // select active marker and move to index or frequency
      markers[t].enabled = TRUE;
      if (argv[1][0] < '0' || argv[1][0] > '9' )
        goto usage;
      freq_t value = my_atoui(argv[1]);
      markers[t].mtype &= ~M_TRACKING;
      active_marker = t;
      if (value > sweep_points)
        set_marker_frequency(active_marker, value);
      else
        set_marker_index(t, value);
      return;
      //      M_NORMAL=0,M_REFERENCE=1, M_DELTA=2, M_NOISE=4, M_STORED=8, M_AVER=16, M_TRACKING=32, M_DELETE=64  // Tracking must be last.
    case 3:
      tr=0;
      if (argc != 3)
        goto usage;
      if (argv[2][0] >= '1' && argv[2][0] <= '9') {
        tr = my_atoui(argv[2])-1;
        if ((uint32_t)tr >= MARKERS_MAX)
          goto usage;
        markers[t].mtype |= M_DELTA;
        markers[t].ref= tr;
      } else if (get_str_index(argv[2],cmd_marker_on_off) == 0) {
        markers[t].mtype &= ~M_DELTA;
      }
      return;
    case 4:
      marker_mask = M_NOISE;
      goto set_mask;
    case 5:
      marker_mask = M_TRACKING;
      goto set_mask;
    case 6:
      if (argc != 3 || argv[2][0] < '1' || argv[2][0] > '9')
        goto usage;
      tr = my_atoui(argv[2])-1;
      if ((uint32_t)tr >= TRACES_MAX)
        goto usage;
      markers[t].trace= tr;
      return;
    case 7:
      marker_mask = M_AVER;
    set_mask:
      if (argc == 3) {
        switch (get_str_index(argv[2],cmd_marker_on_off)) {
        default: goto usage;
        case 0: markers[t].mtype &= ~marker_mask; return;
        case 1: markers[t].mtype |= marker_mask; return;
        }
      }
      return;
  }
usage:
  shell_printf("marker [n] [%s|{freq}|{index}] [{n}|%s]\r\n", cmd_marker_list, cmd_marker_on_off);
}



VNA_SHELL_FUNCTION(cmd_touchcal)
{
  (void)argc;
  (void)argv;
  //extern int16_t touch_cal[4];
  int i;

  shell_printf("first touch upper left, then lower right...");
  touch_cal_exec();
  shell_printf("done\r\n");

  shell_printf("touch cal params: ");
  for (i = 0; i < 4; i++) {
    shell_printf("%d ", config.touch_cal[i]);
  }
  shell_printf("\r\n");
}

VNA_SHELL_FUNCTION(cmd_touchtest)
{
  (void)argc;
  (void)argv;
  do {
    touch_draw_test();
  } while (argc);
}

VNA_SHELL_FUNCTION(cmd_frequencies)
{
  int i;
  (void)argc;
  (void)argv;
  for (i = 0; i < sweep_points; i++)
    shell_printf("%U\r\n", getFrequency(i));
}

VNA_SHELL_FUNCTION(cmd_test)
{
  (void)argc;
  (void)argv;

#if 0
  int i;
  for (i = 0; i < 100; i++) {
    palClearPad(GPIOB, GPIOB_LED);
    set_frequency(10000000);
    palSetPad(GPIOB, GPIOB_LED);
    chThdSleepMilliseconds(50);

    palClearPad(GPIOB, GPIOB_LED);
    set_frequency(90000000);
    palSetPad(GPIOB, GPIOB_LED);
    chThdSleepMilliseconds(50);
  }
#endif

#if 0
  int i;
  int mode = 0;
  if (argc >= 1)
    mode = my_atoi(argv[0]);

  for (i = 0; i < 20; i++) {
    palClearPad(GPIOB, GPIOB_LED);
    ili9341_test(mode);
    palSetPad(GPIOB, GPIOB_LED);
    chThdSleepMilliseconds(50);
  }
#endif

#if 0
  //extern adcsample_t adc_samples[2];
  //shell_printf("adc: %d %d\r\n", adc_samples[0], adc_samples[1]);
  int i;
  int x, y;
  for (i = 0; i < 50; i++) {
    test_touch(&x, &y);
    shell_printf("adc: %d %d\r\n", x, y);
    chThdSleepMilliseconds(200);
  }
  //extern int touch_x, touch_y;
  //shell_printf("adc: %d %d\r\n", touch_x, touch_y);
#endif

  while (argc > 1) {
    int x, y;
    touch_position(&x, &y);
    shell_printf("touch: %d %d\r\n", x, y);
    chThdSleepMilliseconds(200);
  }
}

#ifndef VERSION
#define VERSION "unknown"
#endif

const char TINYSA_VERSION[] = VERSION;

#ifdef TINYSA4
typedef struct version_t {
  const uint16_t min_adc;
  const uint16_t max_adc;
  const char *text;
  const uint8_t hwid;
  const uint8_t hw_if;
  const char *hw_text;
} version_t;

const version_t hw_version_text[] =
{
 { 155, 179,    "V0.4.5.1",     1,      0, " ZS405"},   // a unit reads 165..166
 { 180, 195,    "V0.4.5.1.1",   2,      0, " ZS405"},
 { 250, 350,    "V0.4.6",       3,      1, "+ ZS406"},
 { 2051, 2199,  "V0.5.3",       103,    1, "+ ZS407"},   // a unit reads 2127
 { 2200, 2299,  "V0.5.4",       103,    1, "+ ZS407"},
};
#define MAX_VERSION_TEXT    (sizeof(hw_version_text) / sizeof(hw_version_text[0]))

uint16_t hwid = 0;
uint16_t hw_if = 0;
const char *hw_text = "";
const char *hw_version = "Unknown";
uint16_t hw_version_adc;

// Identify the board from its version voltage. Only once, at start-up: a wrong reading later on would change the
// hardware type of a running unit. Shortly after power on the voltage may still be settling, so it counts only when
// the averages over two successive blocks of 16 ms agree within one count and the table has it. An unknown board is
// given up after 1 s.
#define HW_ADC_SAMPLES  16
static void detect_hw_version(void)
{
  int last = 0;
  for (int t = 0; t < 1000 / HW_ADC_SAMPLES; t++) {
    int sum = 0;
    for (int i = 0; i < HW_ADC_SAMPLES; i++) {
      sum += adc1_single_read(0);
      chThdSleepMilliseconds(1);
    }
    int change = sum - last;
    last = sum;
    hw_version_adc = (sum + HW_ADC_SAMPLES / 2) / HW_ADC_SAMPLES;
    if (change < -HW_ADC_SAMPLES || change > HW_ADC_SAMPLES)
      continue;                                             // not stable yet
    for (size_t i = 0; i < MAX_VERSION_TEXT; i++) {
      const version_t *v = &hw_version_text[i];
      if (v->min_adc <= hw_version_adc && hw_version_adc <= v->max_adc) {
        hwid = v->hwid;
        hw_if = v->hw_if;
        hw_text = v->hw_text;
        hw_version = v->text;
        return;
      }
    }
  }
}
#else
const char *hw_text = "ZS304";
#endif

VNA_SHELL_FUNCTION(cmd_version)
{
  (void)argc;
  (void)argv;
#ifdef TINYSA4
  shell_printf("%s\r\nHW Version:%s %s\r\n", TINYSA_VERSION, hw_version, (max2871?"max2871":""));
#else
  shell_printf("%s\r\n", TINYSA_VERSION);
#endif
}

VNA_SHELL_FUNCTION(cmd_vbat)
{
  (void)argc;
  (void)argv;
  shell_printf("%d mV\r\n", adc_vbat_read());
}

#ifdef ENABLE_VBAT_OFFSET_COMMAND
VNA_SHELL_FUNCTION(cmd_vbat_offset)
{
  if (argc != 1 || argv[0][0] == '?') {
    shell_printf("%d\r\n", config.vbat_offset);
    return;
  }
  config.vbat_offset = (int16_t)my_atoi(argv[0]);
}
#endif

#ifdef ENABLE_INFO_COMMAND
VNA_SHELL_FUNCTION(cmd_info)
{
  (void)argc;
  (void)argv;
  int i = 0;
  while (info_about[i]) {
    shell_printf("%s%s\r\n", info_about[i], (i == 0 ? hw_text : ""));
    i++;
  }
#ifdef TINYSA3
  if (has_esd)
    shell_printf("ESD protected\r\n");
#endif
}
#endif

#ifdef ENABLE_COLOR_COMMAND
VNA_SHELL_FUNCTION(cmd_color)
{
  uint32_t color;
  int i;
  if (argc != 2) {
    usage_printf("color {id} {rgb24}\r\n");
    for (i=0; i < MAX_PALETTE; i++) {
      color = GET_PALTETTE_COLOR(i);
      color = HEXRGB(color);
      shell_printf(" %2d: 0x%06x\r\n", i, color);
    }
    return;
  }
  i = my_atoi(argv[0]);
  if (i < 0 || i >= MAX_PALETTE)
    return;
  color = RGBHEX(my_atoui(argv[1]));
  config.lcd_palette[i] = color;

  // Redraw all
  redraw_request|= REDRAW_AREA;
}
#endif

#ifdef ENABLE_THREADS_COMMAND
#if CH_CFG_USE_REGISTRY == FALSE
#error "Threads Requite enabled CH_CFG_USE_REGISTRY in chconf.h"
#endif
const char *const states[] = {CH_STATE_NAMES};
VNA_SHELL_FUNCTION(cmd_threads) 
{
  thread_t *tp;
  (void)argc;
  (void)argv;
  shell_printf("stklimit|        |stk free|    addr|refs|prio|    state|        name"VNA_SHELL_NEWLINE_STR);
  tp = chRegFirstThread();
  do {
    uint32_t max_stack_use = 0U;
#if (CH_DBG_ENABLE_STACK_CHECK == TRUE) || (CH_CFG_USE_DYNAMIC == TRUE)
    uint32_t stklimit = (uint32_t)tp->wabase;
#if CH_DBG_FILL_THREADS == TRUE
    uint8_t *p = (uint8_t *)tp->wabase; while(p[max_stack_use]==CH_DBG_STACK_FILL_VALUE) max_stack_use++;
#endif
#else
    uint32_t stklimit = 0U;
#endif
    shell_printf("%08x|%08x|%08x|%08x|%4u|%4u|%9s|%12s"VNA_SHELL_NEWLINE_STR,
             stklimit, (uint32_t)tp->ctx.sp, max_stack_use, (uint32_t)tp,
             (uint32_t)tp->refs - 1, (uint32_t)tp->prio, states[tp->state],
             tp->name == NULL ? "" : tp->name);
    tp = chRegNextThread(tp);
  } while (tp != NULL);
}
#endif

#ifdef ENABLE_USART_COMMAND
VNA_SHELL_FUNCTION(cmd_usart_cfg)
{
  if (argc != 1 || argv[0][0] == '?') goto result;
  uint32_t speed = my_atoui(argv[0]);
  if (speed < 300) speed = 300;
  config._serial_speed = speed;
  shell_update_speed();
result:
  shell_printf("Serial: %u baud\r\n", config._serial_speed);
}

VNA_SHELL_FUNCTION(cmd_usart)
{
  uint32_t time = 2000; // 200ms wait answer by default
  if (argc == 0 || argc > 2 || (config._mode & _MODE_SERIAL)) return;
  if (argc == 2) time = my_atoui(argv[1])*10;
  sdWriteTimeout(&SD1, (uint8_t *)argv[0], strlen(argv[0]), time);
  sdWriteTimeout(&SD1, (uint8_t *)VNA_SHELL_NEWLINE_STR, sizeof(VNA_SHELL_NEWLINE_STR)-1, time);
  uint32_t size;
  uint8_t buffer[64];
  while ((size = sdReadTimeout(&SD1, buffer, sizeof(buffer), time)))
    streamWrite(&SDU1, buffer, size);
}
#endif
#include "sa_cmd.c"
#ifdef __PULSE_CAL__
#include "pulse_cal.c"
#endif

//=============================================================================
VNA_SHELL_FUNCTION(cmd_help);

#pragma pack(push, 2)
typedef struct {
  const char           *sc_name;
  vna_shellcmd_t    sc_function;
  uint16_t flags;
} VNAShellCommand;
#pragma pack(pop)

static const VNAShellCommand commands[] =
{
    {"version"     , cmd_version     , CMD_DISK_OK},
    {"reset"       , cmd_reset       , CMD_DISK_OK},
    {"freq"        , cmd_freq        , CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD},
#ifdef __USE_RTC__
    {"time"        , cmd_time        , CMD_RUN_IN_LOAD},
#endif
    {"dac"         , cmd_dac         , CMD_RUN_IN_LOAD},
#ifdef __SWEEP_OUTPUT__
    {"sweep_voltage",cmd_sweep_voltage,CMD_RUN_IN_LOAD},
#endif
#ifdef __NOISE_FIGURE__
    {"nf",          cmd_nf,            CMD_RUN_IN_LOAD},
#endif
    {"saveconfig"  , cmd_saveconfig  , CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD},
    {"clearconfig" , cmd_clearconfig , CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD},
    {"data"        , cmd_data        , CMD_WAIT_MUTEX},
#ifdef ENABLED_DUMP
    {"dump"        , cmd_dump        , 0},
#endif
    {"frequencies" , cmd_frequencies , 0},
//  {"gamma"       , cmd_gamma       , 0},
    {"scan"        , cmd_scan        , CMD_WAIT_MUTEX},
#ifdef TINYSA4
    {"hop"         , cmd_hop         , CMD_WAIT_MUTEX},
#endif
    {"scanraw"     , cmd_scanraw     , CMD_WAIT_MUTEX | CMD_BINARY},
    {"abort"       , cmd_abort       , 0},
    {"zero"        , cmd_zero        , CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD},   // Will set the scanraw measured value offset (128 or 174)
    {"sweep"       , cmd_sweep       , CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD},
    {"test"        , cmd_test        , 0},
    {"touchcal"    , cmd_touchcal    , CMD_WAIT_MUTEX | CMD_UI_ON},
    {"touchtest"   , cmd_touchtest   , CMD_WAIT_MUTEX | CMD_UI_ON},
    {"pause"       , cmd_pause       , CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD},
#ifdef TINYSA4
    {"restart"     , cmd_restart     , CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD},
#endif
    {"resume"      , cmd_resume      , CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD},
    {"wait"        , cmd_wait        , CMD_RUN_IN_LOAD},                                 // This lets the sweep continue
    {"waitscan"    , cmd_waitscan    , CMD_RUN_IN_LOAD},                                 // This lets the sweep continue
    {"repeat"      , cmd_repeat      , CMD_RUN_IN_LOAD},
    {"status"      , cmd_status      , CMD_RUN_IN_LOAD},
    {"caloutput"   , cmd_caloutput   , CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD},
    {"save"        , cmd_save        , CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD},
    {"recall"      , cmd_recall      , CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD},
    {"trace"       , cmd_trace       , CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD},
    {"trigger"     , cmd_trigger     , CMD_RUN_IN_LOAD},
    {"marker"      , cmd_marker      , CMD_RUN_IN_LOAD},
    {"channel"     , cmd_channel     , CMD_WAIT_MUTEX },
    {"measure"     , cmd_measure     , CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD},
#ifdef __DRAW_LINE__
    {"line"        , cmd_line        , CMD_RUN_IN_LOAD},
#endif
#ifdef ENABLE_USART_COMMAND
    {"usart"       , cmd_usart       , CMD_WAIT_MUTEX},
    {"usart_cfg"   , cmd_usart_cfg   , CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD},
#endif
    {"capture"     , cmd_capture     , CMD_WAIT_MUTEX | CMD_RUN_IN_UI | CMD_BINARY},
#ifdef __REMOTE_DESKTOP__
    {"refresh"     , cmd_refresh     , CMD_DISK_OK},
    {"touch"       , cmd_touch       , CMD_DISK_OK},
    {"release"     , cmd_release     , CMD_DISK_OK},
#endif
#ifdef __UI_OFF__
    {"ui"          , cmd_ui          , CMD_WAIT_MUTEX},     // draws: runs in the sweep thread
#endif
    {"vbat"        , cmd_vbat        , CMD_WAIT_MUTEX},     // Uses same adc as touch!!!!!
#ifdef ENABLE_VBAT_OFFSET_COMMAND
    {"vbat_offset" , cmd_vbat_offset , CMD_RUN_IN_LOAD},
#endif
    {"help"        , cmd_help        , CMD_DISK_OK},
#ifdef ENABLE_INFO_COMMAND
    {"info"        , cmd_info        , CMD_DISK_OK},
#endif
#ifdef ENABLE_COLOR_COMMAND
    {"color"       , cmd_color       , CMD_RUN_IN_LOAD},
#endif
    { "if", cmd_if,    CMD_RUN_IN_LOAD },
#ifdef TINYSA4
    { "if1", cmd_if1,    CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD },
    { "ircal", cmd_ircal,    CMD_WAIT_MUTEX },
    { "lna2", cmd_lna2,    CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD },
    { "agc", cmd_agc,    CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD },
#endif
    { "actual_freq", cmd_actual_freq, CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD },
#ifdef TINYSA4
    { "freq_corr", cmd_freq_correction, CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD },
#endif
    { "attenuate", cmd_attenuate,    CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD },
    { "level", cmd_level,    CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD },
    { "sweeptime", cmd_sweeptime,    CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD },
    { "leveloffset", cmd_leveloffset,    CMD_RUN_IN_LOAD },
    { "levelchange", cmd_levelchange,    CMD_RUN_IN_LOAD },
    { "modulation", cmd_modulation,    CMD_RUN_IN_LOAD },
    { "rbw", cmd_rbw,    CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD },
    { "mode", cmd_mode,    CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD},
#ifdef __SPUR__
    { "spur", cmd_spur,    CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD },
#endif
#ifdef TINYSA4
    { "avoid", cmd_avoid,    CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD },
    { "lna", cmd_lna,    CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD },
    { "direct", cmd_direct, CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD },
#endif
#ifdef __ULTRA__
    { "ultra", cmd_ultra,    CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD },
//    { "ultra_start", cmd_ultra_start, CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD },
#endif
    { "load", cmd_load,   CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD },
    { "ext_gain", cmd_ext_gain, CMD_RUN_IN_LOAD},
    { "output", cmd_output,    CMD_RUN_IN_LOAD },
    { "deviceid", cmd_deviceid,    CMD_RUN_IN_LOAD },
#ifdef __UI_OFF__
    { "selftest", cmd_selftest,    CMD_WAIT_MUTEX | CMD_UI_ON },    // ui on: in the sweep thread
#else
    { "selftest", cmd_selftest,    0 },
#endif
    { "correction", cmd_correction,   CMD_RUN_IN_LOAD },
    { "calc", cmd_calc, CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD},
    { "menu", cmd_menu, CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD | CMD_UI_ON },
    { "text", cmd_text, CMD_WAIT_MUTEX | CMD_RUN_IN_LOAD | CMD_RUN_IN_UI},
    { "remark", cmd_remark, CMD_RUN_IN_LOAD },
#ifdef ENABLE_SD_CARD_CMD
    { "sd_list",   cmd_sd_list,   CMD_WAIT_MUTEX },
    { "sd_read",   cmd_sd_read,   CMD_WAIT_MUTEX | CMD_BINARY },
    { "sd_delete", cmd_sd_delete, CMD_WAIT_MUTEX },
#endif
#ifdef __USE_USB_MSC__
    { "usbdisk",   cmd_usbdisk,   CMD_DISK_OK },
#endif
#ifdef __APPS__
    { "decode",    cmd_decode,    CMD_WAIT_MUTEX | CMD_UI_ON },
#endif
#ifdef __SD_FIRMWARE_UPDATE__
    { "fwupdate",  cmd_fwupdate,  CMD_WAIT_MUTEX },
#endif
#ifdef ENABLE_THREADS_COMMAND
    {"threads"     , cmd_threads     , CMD_DISK_OK},
#endif
#ifdef __SINGLE_LETTER__
   { "y", cmd_y,    CMD_WAIT_MUTEX },
   { "i", cmd_i,	CMD_WAIT_MUTEX },
   { "v", cmd_v,	CMD_WAIT_MUTEX },
   { "a", cmd_a,	CMD_WAIT_MUTEX },
   { "b", cmd_b,	CMD_WAIT_MUTEX },
   { "t", cmd_t,    CMD_WAIT_MUTEX },
#ifdef TINYSA4
   { "k", cmd_k,    CMD_WAIT_MUTEX },
#endif
   { "e", cmd_e,	CMD_WAIT_MUTEX },
   { "s", cmd_s,	CMD_WAIT_MUTEX },
   { "m", cmd_m,	0 },
   { "p", cmd_p,    CMD_WAIT_MUTEX },
   { "w", cmd_w,	CMD_WAIT_MUTEX },
   { "o", cmd_o,    CMD_WAIT_MUTEX },
   { "d", cmd_d,    CMD_WAIT_MUTEX },
   { "f", cmd_f,    CMD_WAIT_MUTEX },
   { "u", cmd_u,    CMD_WAIT_MUTEX },
#endif
#ifdef TINYSA4
   { "q", cmd_q,    CMD_WAIT_MUTEX },
   { "g", cmd_g,    CMD_WAIT_MUTEX },
   { "n", cmd_n,    CMD_WAIT_MUTEX },
   { "z", cmd_z,    CMD_WAIT_MUTEX },
   { "r", cmd_r,    CMD_WAIT_MUTEX },
   { "c", cmd_c,    CMD_WAIT_MUTEX },
   { "h", cmd_h,    CMD_WAIT_MUTEX },
#endif
#ifdef __ADF4351__
    { "x", cmd_x,    CMD_WAIT_MUTEX },
#endif
    {NULL          , NULL            , 0}
};

VNA_SHELL_FUNCTION(cmd_help)
{
  (void)argc;
  (void)argv;
  const VNAShellCommand *scp = commands;
//#ifdef TINYSA4
  shell_printf("commands:");
//#endif
  while (scp->sc_name != NULL
#ifdef __SINGLE_LETTER__
      && scp->sc_function != cmd_y
#endif
      )   {
#ifdef TINYSA4
    if (scp->flags & CMD_RUN_IN_LOAD)
#endif
      shell_printf(" %s", scp->sc_name);
    scp++;
  }
#ifdef TINYSA4
  scp = commands;
  shell_printf("\r\nOther commands:");
  while (scp->sc_name != NULL
#ifdef __SINGLE_LETTER__
      && scp->sc_function != cmd_y
#endif
      )   {
    if (!(scp->flags & CMD_RUN_IN_LOAD))
    shell_printf(" %s", scp->sc_name);
    scp++;
  }
#endif
  shell_printf("\r\n");
  return;
}

/*
 * VNA shell functions
 */
// Check USB connection status
static bool usb_IsActive(void){
  return usbGetDriverStateI(&USBD1) == USB_ACTIVE;
}

// Check active connection for Shell
static bool shell_check_connect(void){
#ifdef __USE_SERIAL_CONSOLE__
  // Serial connection always active
  if (config._mode & _MODE_SERIAL)
    return true;
#endif
  // USB connection can be USB_SUSPENDED
  return usb_IsActive();
}

// Check Serial connection requirements
#ifdef __USE_SERIAL_CONSOLE__
#if HAL_USE_SERIAL == FALSE
#error "For serial console need HAL_USE_SERIAL as TRUE in halconf.h"
#endif

// Before start process command from shell, need select input stream
#define PREPARE_STREAM shell_stream = (config._mode&_MODE_SERIAL) ? (BaseSequentialStream *)&SD1 : (BaseSequentialStream *)&SDU1;

// Update Serial connection speed and settings
void shell_update_speed(void){
  // Update Serial speed settings
  SerialConfig s_config = {config._serial_speed, 0, USART_CR2_STOP1_BITS, 0 };
  sdStop(&SD1);
  sdStart(&SD1, &s_config);  // USART config
}

void shell_reset_console(void){
  osalSysLock();                           // I-class calls below, must run locked
  // Reset I/O queue over USB (for USB need also connect/disconnect)
  if (usb_IsActive()){
    if (config._mode & _MODE_SERIAL)
      sduDisconnectI(&SDU1);
    else
      sduConfigureHookI(&SDU1);
  }
  // Reset I/O queue over Serial
//  oqResetI(&SD1.oqueue);
//  iqResetI(&SD1.iqueue);
  qResetI(&SD1.oqueue);
  qResetI(&SD1.iqueue);
  osalOsRescheduleS();
  osalSysUnlock();
}


static void shell_init_connection(void) {
/*
 * Init shell thread object (need for switch threads)
 */
  osalThreadQueueObjectInit(&shell_thread);
/*
 * Initializes and start serial-over-USB CDC driver SDU1, connected to USBD1
 */
  sduObjectInit(&SDU1);
  sduStart(&SDU1, &serusbcfg);

/*
 * Set Serial speed settings for SD1
 */
  shell_update_speed();

#ifdef __USE_USB_MSC__
/*
 * Start the USB mass storage thread before the host can configure the device
 */
  msc_init();
#endif

/*
 * Activates the USB driver and then the USB bus pull-up on D+.
 * Note, a delay is inserted in order to not have to disconnect the cable
 * after a reset.
 */
  usbDisconnectBus(&USBD1);
  chThdSleepMilliseconds(100);
  usbStart(&USBD1, &usbcfg);
  usbConnectBus(&USBD1);

/*
 *  Set I/O stream (SDU1 or SD1) for shell
 */
  PREPARE_STREAM;
  shell_reset_console();
}

#else
// Only USB console, shell_stream always on USB
#define PREPARE_STREAM shell_stream = (BaseSequentialStream *)&SDU1;

#if 0           // Not used
// Check connection as Active, if no suspend input
static bool shell_check_connect(void){
  return SDU1.config->usbp->state == USB_ACTIVE;
}
#endif

// Init shell I/O connection over USB
static void shell_init_connection(void){
/*
 * Init shell thread object (need for switch threads)
 */
  osalThreadQueueObjectInit(&shell_thread);
/*
 * Initializes and start serial-over-USB CDC driver SDU1, connected to USBD1
 */
  sduObjectInit(&SDU1);
  sduStart(&SDU1, &serusbcfg);

#ifdef __USE_USB_MSC__
/*
 * Start the USB mass storage thread before the host can configure the device
 */
  msc_init();
#endif

/*
 * Activates the USB driver and then the USB bus pull-up on D+.
 * Note, a delay is inserted in order to not have to disconnect the cable
 * after a reset.
 */
  usbDisconnectBus(&USBD1);
  chThdSleepMilliseconds(100);
  usbStart(&USBD1, &usbcfg);
  usbConnectBus(&USBD1);

/*
 *  Set I/O stream SDU1 for shell
 */
  PREPARE_STREAM;
}
#endif

bool global_abort = false;

static inline char* vna_strpbrk(char *s1, const char *s2) {
  do {
    const char *s = s2;
    do {
      if (*s == *s1) return s1;
      s++;
    } while (*s);
    s1++;
  } while(*s1);
  return s1;
}

/*
 * Split line by arguments, return arguments count
 */
int parse_line(char *line, char* args[], int max_cnt) {
  char *lp = line, c;
  const char *brk;
  uint16_t nargs = 0;
  while ((c = *lp) != 0) {                   // While not end
    if (c != ' ' && c != '\t') {             // Skipping white space and tabs.
      if (c == '"') {lp++; brk = "\""; }     // string end is next quote or end
      else          {      brk = " \t";}     // string end is tab or space or end
      if (nargs < max_cnt) args[nargs] = lp; // Put pointer in args buffer (if possible)
      nargs++;                               // Substring count
      lp = vna_strpbrk(lp, brk);             // search end
      if (*lp == 0) break;                   // Stop, end of input string
      *lp = 0;                               // Set zero at the end of substring
    }
    lp++;
  }
  return nargs;
}

static const VNAShellCommand *VNAShell_find(const char *name)
{
  const VNAShellCommand *scp;
  for (scp = commands; scp->sc_name != NULL; scp++)
    if (get_str_index(scp->sc_name, name) == 0)
      return scp;
  return NULL;
}

const VNAShellCommand *VNAShell_parceLine(char *line){
  // Parse and execute line
  shell_nargs = parse_line(line, shell_args, ARRAY_COUNT(shell_args));
  if (shell_nargs > ARRAY_COUNT(shell_args)) {
    shell_printf("too many arguments, max " define_to_STR(VNA_SHELL_MAX_ARGUMENTS) "" VNA_SHELL_NEWLINE_STR);
    return NULL;
  }
  return shell_nargs > 0 ? VNAShell_find(shell_args[0]) : NULL;
}

//
// Read command line from shell_stream
//
static int VNAShell_readLine(char *line, int max_size)
{
  // send backspace, space for erase, backspace again
  char backspace[] = {0x08, 0x20, 0x08, 0x00};
  uint8_t c;
  // Prepare I/O for shell_stream
  PREPARE_STREAM;
  uint16_t j = 0;
  // Return 0 only if stream not active
  while (streamRead(shell_stream, &c, 1)) {
    // Backspace or Delete
    if (c == 0x08 || c == 0x7f) {
      if (j > 0) {shell_printf(backspace); j--;}
      continue;
    }
    // New line (Enter)
    if (c == '\r') {
      shell_printf(VNA_SHELL_NEWLINE_STR);
      line[j] = 0;
      return 1;
    }
    // Others (skip) or too long - skip
    if (c < ' ' || j >= max_size - 1) continue;
    if (shell_stream) streamPut(shell_stream, c); // Echo
    line[j++] = (char)c;
  }
  return 0;
}

//
// Parse and run command line
//
static void VNAShell_executeLine(char *line)
{
  // Execute line
  const VNAShellCommand *scp = VNAShell_parceLine(line);
#ifdef __UI_OFF__
  // The UI came back without "ui on" (touch, jog, a command that needs the user): tell the PC
  // here, in this thread before the reply, so it never splits other console output. Not in
  // front of binary data, that would shift it: then before the next text reply.
  if (ui_on_notice && !(scp && (scp->flags & CMD_BINARY))) {
    ui_on_notice = false;
    shell_printf("ui on" VNA_SHELL_NEWLINE_STR);
  }
#endif
  if (scp) {
    uint16_t cmd_flag = scp->flags;
#ifdef __USE_USB_MSC__
    // In USB DISK mode SPI1 and spi_buffer belong to the mass storage, only run commands that do not use them.
    // shell_direct_cmd tells usb_disk_mode() to wait for a command already running in this thread.
    chSysLock();
    bool refuse = msc_disk_mode && !(cmd_flag & CMD_DISK_OK);
#ifdef __SD_FIRMWARE_UPDATE__
    bool fw_update = fwu_active;        // firmware update owns SPI1 and the SD card, refuse all commands
    refuse |= fw_update;
#endif
    if (!refuse && !(cmd_flag & CMD_WAIT_MUTEX))
      shell_direct_cmd = true;
    chSysUnlock();
    if (refuse) {
#ifdef __SD_FIRMWARE_UPDATE__
      if (fw_update)
        shell_printf("firmware update active" VNA_SHELL_NEWLINE_STR VNA_SHELL_PROMPT_STR);
      else
#endif
      shell_printf("usb disk mode active" VNA_SHELL_NEWLINE_STR VNA_SHELL_PROMPT_STR);
      return;
    }
#endif
    // The sweep thread stays in an open keypad until it closes: answer at once instead of a 20 s timeout.
    // A CMD_RUN_IN_UI command (capture, text) runs there in shell_run_pending().
    if ((cmd_flag & (CMD_WAIT_MUTEX | CMD_RUN_IN_UI)) == CMD_WAIT_MUTEX && keypad_open) {
      shell_printf("keypad active" VNA_SHELL_NEWLINE_STR VNA_SHELL_PROMPT_STR);
      return;
    }
#ifdef __APPS__
    // A command ends a running decoder and waits until the settings are back. Not capture and text, nor the commands that
    // do not use the radio: touch and release, version
    for (int wait = 4000; app_running && !(cmd_flag & (CMD_RUN_IN_UI | CMD_DISK_OK)); wait--) {
      if (!wait) {                                        // 20 s, as below: it waits for the end of a touch
        shell_direct_cmd = false;
        shell_printf("Command timeout" VNA_SHELL_NEWLINE_STR VNA_SHELL_PROMPT_STR);
        return;
      }
      chSysLock();
      operation_requested |= OP_CONSOLE;
      chSysUnlock();
      chThdSleepMilliseconds(5);
    }
#endif
    if (cmd_flag & CMD_WAIT_MUTEX) {
      chSysLock();
      shell_function_flags = cmd_flag;
      shell_function = scp->sc_function;
      operation_requested|=OP_CONSOLE;      // this will abort current sweep to give priority to the new request
      chSysUnlock();
      // Wait execute command in sweep thread
      if (!abort_enabled && shell_function != 0){
        int timeout_count = 0;
        msg_t result;
        do {
          chSysLock();                          // S-class call, must run locked
          if (shell_function)
            result = osalThreadEnqueueTimeoutS(&shell_thread, MS2ST(5000));  // 5 second timeout
          else
            result = MSG_OK;
          chSysUnlock();
          if (result == MSG_TIMEOUT) {
            timeout_count++;
            if (timeout_count > 3) {
              chSysLock();
              bool stuck = shell_function != 0;   // 0: the sweep thread just took it and gives the prompt
              shell_function = 0;  // clear stuck command
              chSysUnlock();
              if (stuck)
                shell_printf("Command timeout" VNA_SHELL_NEWLINE_STR VNA_SHELL_PROMPT_STR);
              break;
            }
          }
        } while (shell_function);
      }
    } else {
      operation_requested = false; // otherwise commands  will be aborted
      scp->sc_function(shell_nargs - 1, &shell_args[1]);
      shell_printf(VNA_SHELL_PROMPT_STR);
      if (dirty)
        settings_changed = true;
#ifdef __APPS__
      if (settings_changed && !msc_disk_mode && !app_running) { // a decoder would end, it sets dirty itself
#elif defined(__USE_USB_MSC__)
      if (settings_changed && !msc_disk_mode) {
#else
      if (settings_changed) {
#endif
        chSysLock();
        operation_requested |= OP_CONSOLE;  // ensure output is updated: stop the sweep, not a lever event
        chSysUnlock();                      // shell_run_pending() draws: never in this thread
      }
#ifdef __USE_USB_MSC__
      shell_direct_cmd = false;
#endif
    }
    return;
  }
  shell_printf("%s?" VNA_SHELL_NEWLINE_STR, shell_args[0]);
  shell_printf(VNA_SHELL_PROMPT_STR);
}

#ifdef __SD_FILE_BROWSER__
void script_start(const char *name)
{
  plot_printf(script_file, sizeof script_file, "%s", name);
  script_pos = 0;
  break_execute = false;
}

// Run the command file up to a wait or its end. Called from the sweep loop, between two sweeps: so the tinySA sweeps
// and draws during a wait. The file is opened again for every line, the commands use the card and fs_file too.
static void script_run(void)
{
  static char line[128 + 1];
  const UINT max = sizeof line - 1;
  while (script_file[0]) {
    if (!break_execute &&                               // the jog button stops the file
        ((sweep_mode & SWEEP_ONCE) || chVTIsArmed(&script_timer) || (operation_requested & OP_CONSOLE)))
      return;                                           // wait, or a console command goes first
    UINT size = 0;
    if (!break_execute && f_mount(fs_volume, "", 1) == FR_OK && f_open(fs_file, script_file, FA_READ) == FR_OK) {
      uint32_t skip = script_pos;                       // the lines before: a file is small, f_lseek() is 0.6 kB of flash
      while (skip != 0 && f_read(fs_file, line, skip < max ? skip : max, &size) == FR_OK && size != 0)
        skip -= size;
      if (skip != 0 || f_read(fs_file, line, max, &size) != FR_OK)
        size = 0;
      f_close(fs_file);
    }
    if (size == 0) {                                    // the end
      chVTReset(&script_timer);
      script_file[0] = 0;
      return;
    }
    line[size] = 0;
    int i = 0;
    while (line[i] != 0 && line[i] != '\r' && line[i] != '\n')
      i++;
    line[i] = 0;
    script_pos += i + 1;
    char *args[VNA_SHELL_MAX_ARGUMENTS + 1];            // not shell_args: a PC can send a command at any moment
    int nargs = parse_line(line, args, ARRAY_COUNT(args));
    if (nargs == 0 || nargs > (int)ARRAY_COUNT(args))
      continue;
    const VNAShellCommand *scp = VNAShell_find(args[0]);
    if (scp && (scp->flags & CMD_RUN_IN_LOAD)) {
      script_thread = chThdGetSelfX();                  // no output to the console
      scp->sc_function(nargs - 1, &args[1]);
      script_thread = NULL;
    }
    else if (nargs == 2 && strcmp(args[0], "run") == 0)
      script_start(args[1]);                            // go on with another file
    if (dirty)
      settings_changed = true;
  }
}
#endif

#ifdef __SD_CARD_LOAD__
#ifndef __USE_SD_CARD__
#error "Need enable SD card support __USE_SD_CARD__ in nanovna.h, for use ENABLE_SD_CARD_CMD"
#endif
void sd_card_load_config(char *filename){
  // Mount card
  if (f_mount(fs_volume, "", 1) != FR_OK)
    return;

  if (f_open(fs_file, filename, FA_OPEN_EXISTING | FA_READ) != FR_OK)
    return;
  // Reset IO stream
  shell_stream = NULL;
  char *buf = (char *)spi_buffer;
  UINT size = 0;

  uint16_t j = 0, i;
  while (f_read(fs_file, buf, 512, &size) == FR_OK && size > 0){
    i = 0;
    while (i < size) {
      uint8_t c = buf[i++];
      // New line (Enter)
      if (c == '\r') {
//        shell_line[j  ] = '\r';
//        shell_line[j+1] = '\n';
//        shell_line[j+2] = 0;
//        shell_printf(shell_line);
        shell_line[j] = 0; j = 0;
        const VNAShellCommand *scp = VNAShell_parceLine(shell_line);
        if (scp && (scp->flags&CMD_RUN_IN_LOAD))
          scp->sc_function(shell_nargs - 1, &shell_args[1]);
        continue;
      }
      // Others (skip)
      if (c < 0x20) continue;
      // Store
      if (j < VNA_SHELL_MAX_LENGTH - 1)
        shell_line[j++] = (char)c;
    }
  }
  f_close(fs_file);
  // Prepare I/O for shell_stream
  PREPARE_STREAM;
  return;
}
#endif

#ifdef VNA_SHELL_THREAD
static THD_WORKING_AREA(waThread2, /* cmd_* max stack size + alpha */450);
THD_FUNCTION(myshellThread, p)
{
  (void)p;
  chRegSetThreadName("shell");
  shell_printf(VNA_SHELL_NEWLINE_STR"tinySA Shell"VNA_SHELL_NEWLINE_STR);
  shell_printf(VNA_SHELL_PROMPT_STR);
  while (true) {
    if (VNAShell_readLine(shell_line, VNA_SHELL_MAX_LENGTH))
      VNAShell_executeLine(shell_line);
    else // Putting a delay in order to avoid an endless loop trying to read an unavailable stream.
      osalThreadSleepMilliseconds(100);
  }
}
#endif

#pragma GCC pop_options

#ifdef __PWM__
static PWMConfig pwmcfg = {
  400000,                                    /* 400kHz PWM clock frequency.   */
  100,                                      /* Initial PWM frequency is 4kHz  */
  NULL,
  {
   {PWM_OUTPUT_DISABLED, NULL},
   {PWM_OUTPUT_ACTIVE_HIGH, NULL},
   {PWM_OUTPUT_DISABLED, NULL},
   {PWM_OUTPUT_DISABLED, NULL}
  },
  0,
  0
};

#define PWM_TIMER   PWMD3
#define PWM_CHANNEL 1           // Channel 2
void pwm_init(void) {
  palSetPadMode(GPIOA, 4, PAL_MODE_ALTERNATE(2)); // PA4 Time 3 channel 2
//  pwmStart(&PWM_TIMER, &pwmcfg);
//  pwmEnableChannel(&PWM_TIMER, PWM_CHANNEL, PWM_PERCENTAGE_TO_WIDTH(&PWM_TIMER, 5000));
//  pwmEnableChannelNotification(&PWM_TIMER, PWM_CHANNEL);
}

void pwm_start(int f)
{
  pwmcfg.frequency = f*100;
  pwmStart(&PWM_TIMER, &pwmcfg);
//  pwmChangePeriod(&PWM_TIMER, f);
  pwmEnableChannel(&PWM_TIMER, PWM_CHANNEL, PWM_PERCENTAGE_TO_WIDTH(&PWM_TIMER, 5000));
}

void pwm_stop(void)
{
  pwmDisableChannel(&PWM_TIMER, PWM_CHANNEL);
}


static uint16_t audio_mode = A_DAC;

void set_audio_mode(uint16_t new_mode)
{
  if (new_mode == audio_mode)
    return;
#ifdef __EXT_TRIGGER__
  if (audio_mode == A_INPUT)
    extChannelDisable(&EXTD1, 4);                     // no trigger interrupts from the audio signal
#endif
  if (new_mode != A_DAC) {
    DAC->CR&= ~DAC_CR_EN1; // Disable DAC CH1
#ifdef __EXT_TRIGGER__
    if (new_mode == A_INPUT) {                        // trigger input, low when nothing is connected
      palSetPadMode(GPIOA, 4, PAL_MODE_INPUT_PULLDOWN);
      extChannelEnable(&EXTD1, 4);                    // a rising edge sets ext_trigger_seen
    } else
#endif
    pwm_init();
  } else {
    palSetPadMode(GPIOA, 4, PAL_MODE_INPUT);        // Back to DAC mode
    DAC->CR|= DAC_CR_EN1 | DAC_CR_EN2; // Use DAC: CH1 and CH2
  }
  audio_mode = new_mode;
}
#endif

static const GPTConfig gpt4cfg = {
  8000000, // 8 MHz timer clock.
  NULL, // No callback
  0, 0
};

#ifdef TINYSA4
#define DELAY_TIMER GPTD4
#else
#define DELAY_TIMER GPTD14
#endif

void my_microsecond_delay(int t)
{
  while (t >= 0x1000) { // 16 bit timer
    gptPolledDelay(&DELAY_TIMER, 0x1000<<3); // t us delay
    t -= 0x1000;
  }
  if (t>1) gptPolledDelay(&DELAY_TIMER, t<<3); // t us delay
}

void my_veryfast_delay(int t) // In 8MHz ticks
{
  while (t >= 0x1000) { // 16 bit timer
    gptPolledDelay(&DELAY_TIMER, 0x1000); // t us delay
    t -= 0x1000;
  }
  if (t>1) gptPolledDelay(&DELAY_TIMER, t); // t us delay
}

/* Main thread stack size defined in makefile USE_PROCESS_STACKSIZE = 0x200
 * Profile stack usage (enable threads command by def ENABLE_THREADS_COMMAND) show:
 *Stack maximum usage = 472 bytes (need test more and run all commands), free stack = 40 bytes
 */
static void dac_init(void){
  rccEnableDAC1(false); // Enable DAC1
}

#ifdef TINYSA4__
#undef PULSE
#define PULSE {   palClearPad(GPIOB, 14); my_microsecond_delay(2); palSetPad(GPIOB, 14); }
#else
#undef PULSE
#define PULSE
#endif

#ifdef TINYSA4
void set_freq_boundaries(void) {
  // Input: the spur removal flips the LO side between MIN_BELOW_IF_FREQ and MAX_ABOVE_IF_FREQ (a mirror then moves by
  // 4 IF), elsewhere it shifts the IF. Below 1830 MHz the LO below (< 760 MHz) loses mixer gain (ZS407 -5.5 dB at
  // 1500 MHz); an ADF4351 flips worse than the shift below 2430 MHz (ZS405: -32 dBc left at 2045 and 2300 MHz). The
  // LO above loses 1.4 dB from 5.6 GHz and more above 5.9 GHz (MAX2871: 3 dB at 6.0 GHz), or 2 dB above 4.2 GHz
  // (ADF4351). Bench 2026-12-18.
  // The level structure keeps the earlier boundaries (_CAL): the level jumps there (shift3, shift4) hold for all higher
  // frequencies, LEVEL CAL measures them with the earlier split (odd harmonics of 30 MHz of the CAL output), and the
  // generator uses them. The flip ranges added since read within 0.8 dB of the earlier split.
  MIN_BELOW_IF_FREQ_CAL = 2430000000ULL + config.overclock;
  if (max2871) {
    MAX_LO_FREQ         = 6300000000ULL + config.overclock;
    MAX_ABOVE_IF_FREQ   = 4770000000ULL + config.overclock;
    MAX_ABOVE_IF_FREQ_CAL = 4470000000ULL + config.overclock;
    MIN_BELOW_IF_FREQ   = 1830000000ULL + config.overclock;
  } else {
    MAX_LO_FREQ         = 4350000000ULL + config.overclock;
    MAX_ABOVE_IF_FREQ   = (hw_if ? 3150000000ULL : 3210000000ULL) + config.overclock;  // LO above <= ~4.2 GHz: 1070 / 978 MHz IF
    MAX_ABOVE_IF_FREQ_CAL = 3030000000ULL + config.overclock;
    MIN_BELOW_IF_FREQ   = 2430000000ULL + config.overclock;
  }
  set_jump_freq( MAX_ABOVE_IF_FREQ_CAL, MIN_BELOW_IF_FREQ_CAL, (config.harmonic_start?config.harmonic_start:ULTRA_MAX_FREQ)); // Harmonic must be last
}
#endif

int main(void)
{
  halInit();
  /*
   *  Initiate 1/8 micro second timer
   */
  gptStart(&DELAY_TIMER, &gpt4cfg);
  gptPolledDelay(&DELAY_TIMER, 80); // 10 us delay

  PULSE
  chSysInit();
  PULSE
 /*
  * Initialize RTC library (not used ChibiOS RTC module)
  */
  #ifdef __USE_RTC__
    rtc_init();
  #endif
  PULSE

  //palSetPadMode(GPIOB, 8, PAL_MODE_ALTERNATE(1) | PAL_STM32_OTYPE_OPENDRAIN);
  //palSetPadMode(GPIOB, 9, PAL_MODE_ALTERNATE(1) | PAL_STM32_OTYPE_OPENDRAIN);
#ifdef __VNA__
  i2cStart(&I2CD1, &i2ccfg);
  si5351_init();
#endif

#ifdef TINYSA3
  has_esd = ((palReadPort(GPIOB) & (1<<12)) ? false : true );
  bool has_new_switch = ((palReadPort(GPIOA) & (1<<5)) ? false : true ) || ((palReadPort(GPIOB) & (1<<12)) ? false : true );
#endif


#ifdef __SI4432__
 /*
  * Powercycle the RF part to reset SI4432
  */

#if 0
  palClearPad(GPIOB, GPIOA_RF_PWR);
  chThdSleepMilliseconds(200);
#endif
  palSetPad(GPIOB, GPIO_RF_PWR);
  chThdSleepMilliseconds(500);
#endif

#if 0
  palSetPadMode(GPIOA, 9, PAL_MODE_INPUT_ANALOG);
  palSetPadMode(GPIOA, 10, PAL_MODE_OUTPUT_PUSHPULL);
  int s;

  adc_stop();

  // drive high to low on Y line (coordinates from left to right)
  palSetPad(GPIOB, GPIOB_YN);
  palClearPad(GPIOA, GPIOA_YP);
  // Set Y line as output
  palSetPadMode(GPIOB, GPIOB_YN, PAL_MODE_OUTPUT_PUSHPULL);
  palSetPadMode(GPIOA, GPIOA_YP, PAL_MODE_OUTPUT_PUSHPULL);
  // Set X line as input
  palSetPadMode(GPIOB, GPIOB_XN, PAL_MODE_INPUT);        // Hi-z mode
  palSetPadMode(GPIOA, GPIOA_XP, PAL_MODE_INPUT_ANALOG); // <- ADC_TOUCH_X channel


  while (1) {
//      palSetPad(GPIOA, 10);
//      shell_printf("%d\n\r", adc_single_read(ADC_CHSELR_CHSEL9));
//      palClearPad(GPIOA, 10);
      shell_printf("%d\n\r", adc_single_read(ADC_TOUCH_X));
  }
#endif

  spi_init();
  PULSE

//#ifdef __PWM__
//  pwm_init();
//  pwm_start(2000);
//  pwm_stop();
//#endif
  /*
   * Set LCD display brightness (use DAC2 for control)
   * Starting DAC1 driver, setting up the output pin as analog as suggested by the Reference Manual.
   */
  dac_init();
  adc_init();
#ifdef __EXT_TRIGGER__
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;   // CPU cycle counter: trigger pulse times, time per sweep point
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif
  PULSE
  DAC->CR|= DAC_CR_EN1 | DAC_CR_EN2; // Use DAC: CH1 and CH2
  DAC->DHR12R1 = 0;                  // Setup DAC: CH1 value

  /*
 * SPI LCD Initialize
 */
#ifdef TINYSA4
  detect_hw_version();              // This sets the hwid, must be before ili9341_init;
#endif
  ili9341_init();
  PULSE
  #ifdef  __LCD_BRIGHTNESS__
    // Backlight on only now the screen is cleared: a panel in reset or before its init
    // shows white (the ZS405 panel, ZS406/ZS407 stay black)
    lcd_setBrightness(DEFAULT_BRIGHTNESS);
  #endif

#ifdef TINYSA4
  ili9341_set_foreground(LCD_FG_COLOR);
  PULSE
  ili9341_drawstring_7x13("Starting...", 0, 0);
  PULSE
#ifdef __DISABLE_HOT_INSERT__
  sd_card_inserted_at_boot = SD_Inserted();
#endif
  disk_initialize(0);
  SI4463_init_rx();             // Needed bacause calldata recall may change SI4463 parameters
  PULSE
//  SD_PowerOn();
#endif


/*
 *  Initiate 1 micro second timer
 */
 gptStart(&DELAY_TIMER, &gpt4cfg);
 gptPolledDelay(&DELAY_TIMER, 80); // 10 us delay

/* restore config */
#ifdef TINYSA3
  if (has_new_switch)
    config.switch_offset = -5.0;
#endif
  int reset_state = btn_side();
#ifdef TINYSA4
  if (hw_if) {
    ULTRA_THRESHOLD = 800000000ULL;
    NORMAL_MAX_FREQ = 900000000ULL;
    config.frequency_IF1 = DEFAULT_IF_PLUS;
  } else {
    ULTRA_THRESHOLD = 700000000ULL;
    NORMAL_MAX_FREQ = 800000000ULL;
    config.frequency_IF1 = DEFAULT_IF;
  }
  if (hwid >= 100) {
    max2871 = true;
    memcpy(config.correction_frequency, v5_2_correction_frequency, sizeof(config.correction_frequency));
    memcpy(config.correction_value, v5_2_correction_value, sizeof(config.correction_value));
    config.harmonic_level_offset = v5_2_harmonic_level_offset;
    config.harmonic_lna_level_offset = v5_2_harmonic_lna_level_offset;
    ULTRA_MAX_FREQ      = 6300000000 + config.frequency_IF1;
  } else {
    if (hw_if) {
      memcpy(config.correction_frequency, v4_6_correction_frequency, sizeof(config.correction_frequency));
      memcpy(config.correction_value, v4_6_correction_value, sizeof(config.correction_value));
      config.harmonic_level_offset = v4_6_harmonic_level_offset;
      config.harmonic_lna_level_offset = v4_6_harmonic_lna_level_offset;
      config.low_level_output_offset = 1;

//      ULTRA_MAX_FREQ      = 5450000000ULL;
    }
//    else
//      ULTRA_MAX_FREQ      = 5340000000ULL;
    ULTRA_MAX_FREQ = 4350000000 + config.frequency_IF1;
    config.direct_start =  config.frequency_IF1 - 10000000;
    config.direct_stop =  config.frequency_IF1 + 10000000;
  }
  set_freq_boundaries();
#endif
  if (!reset_state) {
    if(config_recall()) {
      clear_backup();
    }
  }
#ifdef TINYSA4
  set_freq_boundaries();        // In case harmonic_start was set
  SI4463_apply_ircal();         // the Si4468 was set up before the config was read
#endif
  ili9341_flip(config.flip);

  if (reset_state || caldata_recall(0) == -1) {
    load_LCD_properties();
  }
#ifdef __ULTRA__
  else
    ultra_start = (config.ultra_start == ULTRA_AUTO ? ULTRA_THRESHOLD : config.ultra_start);
#endif


/*
 * Init Shell console connection data (after load config for settings)
 */

  shell_init_connection();

  set_sweep_points(POINTS_COUNT);

  #ifdef __AUDIO__
/*
 * I2S Initialize
 */
  tlv320aic3204_init();
  i2sInit();
  i2sObjectInit(&I2SD2);
  i2sStart(&I2SD2, &i2sconfig);
  i2sStartExchange(&I2SD2);
#endif

  setup_sa();
//  if (setting.mode != -1) {
//    menu_mode_cb(setting.mode,0);
//  }
  redraw_frame();
#ifdef TINYSA3
  set_mode(M_HIGH);
  set_sweep_frequency(ST_STOP, (freq_t) 30000000);
  sweep(false);
  osalThreadSleepMilliseconds(100);

  set_mode(M_LOW);
  set_sweep_frequency(ST_STOP, (freq_t) 4000000);
  sweep(false);
#endif
#ifdef __WATCHDOG__
  static const WDGConfig scan_wdgcfg = {
    STM32_IWDG_PR_256,
    STM32_IWDG_RL(1 * (40000 / 256)), /* 1 second */
    STM32_IWDG_WIN_DISABLED
  };
  wdgInit();
  wdgStart(&WDGD1, &scan_wdgcfg);
#endif
  if (reset_state|| (caldata_recall(0) == -1)) {
    load_LCD_properties();
  }
  ui_mode_normal();
  if ((!reset_state) && !(config._mode & _MODE_DONT_SAVE_STATE) ) {
    backup_t b;
    uint32_t *f = &backup;
    uint32_t *t = (uint32_t *)&b;
    int i = USED_BACKUP_SIZE;
    while (i--)
      *t++ = *f++;
    uint8_t *c = (uint8_t *)&b;
    int ci = sizeof(backup_t)-1;
    uint8_t checksum = 0x55;
    while (ci--) {
      checksum ^= *c++;
    }
    if (b.data.checksum == checksum) {
#ifdef TINYSA4       // Set mode not working reliably
      set_mode(b.data.mode);
      switch (b.data.mode) {
      case M_LOW:
      case M_HIGH:
        break;
      case M_GENLOW:
        menu_push_submenu(menu_mode);
        menu_push_submenu(menu_lowoutputmode);
        break;
      case M_GENHIGH:
        menu_push_submenu(menu_mode);
        menu_push_submenu(menu_highoutputmode);
        break;
      }
      set_harmonic(b.data.harmonic);
#endif
      set_external_gain(b.data.external_gain/2);
      if (b.data.frequency0 != 0 || b.data.frequency1 != 0) {
        if (b.data.mode <= M_HIGH){
          set_sweep_frequency(ST_START, b.data.frequency0);
          set_sweep_frequency(ST_STOP, b.data.frequency1);
        } else {
          set_sweep_frequency(ST_CW, (b.data.frequency0 + b.data.frequency1)/2);
          set_sweep_frequency(ST_SPAN, (b.data.frequency1 - b.data.frequency0));
          ui_mode_menu();
        }
        if (b.data.attenuation == 0) {
          set_auto_attenuation();
        } else {
          set_attenuation((b.data.attenuation - 1)/2.0);
        }
        if (b.data.reflevel == 0) {
          set_auto_reflevel(true);
        } else {
          set_auto_reflevel(false);
          user_set_reflevel((float)(b.data.reflevel-140));
        }
        if (b.data.RBW == 0) {
          setting.rbw_x10 = 0;
        } else {
          set_RBW(force_rbw(b.data.RBW-1));
        }
      }
    }
  }
  set_refer_output(-1);
  //  ui_mode_menu();       // Show menu when autostarting mode

  /*
   * Set LCD display brightness (use DAC2 for control)
   * Starting DAC1 driver, setting up the output pin as analog as suggested by the Reference Manual.
   */
#ifdef  __LCD_BRIGHTNESS__
    lcd_setBrightness(config._brightness);
  #else
    DAC->DHR12R2 = config.dac_value; // Setup DAC: CH2 value
  #endif

  chThdCreateStatic(waThread1, sizeof(waThread1), NORMALPRIO-1, Thread1, NULL);


 // toggle_debug_avoid();

  while (1) {
//    if (SDU1.config->usbp->state == USB_ACTIVE) {
    if (shell_check_connect()) {
#ifdef VNA_SHELL_THREAD
#if CH_CFG_USE_WAITEXIT == FALSE
#error "VNA_SHELL_THREAD use chThdWait, need enable CH_CFG_USE_WAITEXIT in chconf.h"
#endif
      thread_t *shelltp = chThdCreateStatic(waThread2, sizeof(waThread2),
                                            NORMALPRIO + 1,
                                            myshellThread, NULL);
      chThdWait(shelltp);
#else
      shell_printf(VNA_SHELL_NEWLINE_STR"tinySA Shell"VNA_SHELL_NEWLINE_STR);
      shell_printf(VNA_SHELL_PROMPT_STR);
      do {
        if (VNAShell_readLine(shell_line, VNA_SHELL_MAX_LENGTH))
          VNAShell_executeLine(shell_line);
        else
          chThdSleepMilliseconds(200);
//      } while (SDU1.config->usbp->state == USB_ACTIVE);
      } while (shell_check_connect());
#endif
    }
    chThdSleepMilliseconds(1000);
  }
}

/* The prototype shows it is a naked function - in effect this is just an
assembly function. */
void HardFault_Handler(void);

void hard_fault_handler_c(uint32_t *sp) __attribute__((naked));


void HardFault_Handler(void)
{
  uint32_t *sp;
  //__asm volatile ("mrs %0, msp \n\t": "=r" (sp) );
  __asm volatile("mrs %0, psp \n\t" : "=r"(sp));
  hard_fault_handler_c(sp);
}

void hard_fault_handler_c(uint32_t *sp)
{
#ifdef TINYSA4
  uint32_t r0  = sp[0];
  uint32_t r1  = sp[1];
  uint32_t r2  = sp[2];
  uint32_t r3  = sp[3];
  register uint32_t  r4 __asm("r4");
  register uint32_t  r5 __asm("r5");
  register uint32_t  r6 __asm("r6");
  register uint32_t  r7 __asm("r7");
  register uint32_t  r8 __asm("r8");
  register uint32_t  r9 __asm("r9");
  register uint32_t r10 __asm("r10");
  register uint32_t r11 __asm("r11");
  uint32_t r12 = sp[4];
  uint32_t lr  = sp[5];
  uint32_t pc  = sp[6];
  uint32_t psr = sp[7];
  int y = 0;
  int x = OFFSETX + 1;
  ili9341_set_background(LCD_BG_COLOR);
  ili9341_set_foreground(LCD_FG_COLOR);
  lcd_printf(x, y+=FONT_STR_HEIGHT, "SP  0x%08x",  (uint32_t)sp);
  lcd_printf(x, y+=FONT_STR_HEIGHT, "R0  0x%08x",  r0);
  lcd_printf(x, y+=FONT_STR_HEIGHT, "R1  0x%08x",  r1);
  lcd_printf(x, y+=FONT_STR_HEIGHT, "R2  0x%08x",  r2);
  lcd_printf(x, y+=FONT_STR_HEIGHT, "R3  0x%08x",  r3);
  lcd_printf(x, y+=FONT_STR_HEIGHT, "R4  0x%08x",  r4);
  lcd_printf(x, y+=FONT_STR_HEIGHT, "R5  0x%08x",  r5);
  lcd_printf(x, y+=FONT_STR_HEIGHT, "R6  0x%08x",  r6);
  lcd_printf(x, y+=FONT_STR_HEIGHT, "R7  0x%08x",  r7);
  lcd_printf(x, y+=FONT_STR_HEIGHT, "R8  0x%08x",  r8);
  lcd_printf(x, y+=FONT_STR_HEIGHT, "R9  0x%08x",  r9);
  lcd_printf(x, y+=FONT_STR_HEIGHT, "R10 0x%08x", r10);
  lcd_printf(x, y+=FONT_STR_HEIGHT, "R11 0x%08x", r11);
  lcd_printf(x, y+=FONT_STR_HEIGHT, "R12 0x%08x", r12);
  lcd_printf(x, y+=FONT_STR_HEIGHT, "LR  0x%08x",  lr);
  lcd_printf(x, y+=FONT_STR_HEIGHT, "PC  0x%08x",  pc);
  lcd_printf(x, y+=FONT_STR_HEIGHT, "PSR 0x%08x", psr);
#ifdef ENABLE_THREADS_COMMAND
  thread_t *tp;
  tp = chRegFirstThread();
  do {
    uint32_t max_stack_use = 0U;
#if (CH_DBG_ENABLE_STACK_CHECK == TRUE) || (CH_CFG_USE_DYNAMIC == TRUE)
    uint32_t stklimit = (uint32_t)tp->wabase;
#if CH_DBG_FILL_THREADS == TRUE
    uint8_t *p = (uint8_t *)tp->wabase; while(p[max_stack_use]==CH_DBG_STACK_FILL_VALUE) max_stack_use++;
#endif
#else
    uint32_t stklimit = 0U;
#endif
    lcd_printf(x, y+=FONT_STR_HEIGHT, "%08x|%08x|%08x|%08x|%4u|%4u|%9s|%12s",
             stklimit, (uint32_t)tp->ctx.sp, max_stack_use, (uint32_t)tp,
             (uint32_t)tp->refs - 1, (uint32_t)tp->prio, states[tp->state],
             tp->name == NULL ? "" : tp->name);
    tp = chRegNextThread(tp);
  } while (tp != NULL);
#endif
  shell_printf("===================================\r\n");
#else
  ili9341_set_background(LCD_BG_COLOR);
  ili9341_set_foreground(LCD_FG_COLOR);
  ili9341_drawstring("FATAL ERROR", OFFSETX, 120);
   (void)sp;
#endif
  while (true) {
  }
}



