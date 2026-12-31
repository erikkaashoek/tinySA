/*
 * Loadable decoders and emulators ("apps") for the tinySA Ultra: the interface between the firmware (app.c) and an app.
 *
 * An app is a file in the folder APPS of the SD card. One at a time is loaded at the start of the CCM RAM and runs there.
 * The table app_host_t is the only thing it knows of the firmware. The sources of the apps are in the tinySA-apps
 * repository, which has a copy of this file: new functions are added only at the end of the table, with a new APP_ABI.
 */
#include <stdint.h>
#include <stdbool.h>

#define APP_MAGIC   0x31415354      // "TSA1"
#define APP_ABI     2               // an app needs a firmware with at least its APP_ABI
#define APP_TX      1               // flags: an emulator, it transmits
#define APP_CALLS   2               // it runs other apps with call(), and has the memory keep and the keys (APP_ABI 2)
#define APP_BANDS   3

// For call(): the app returns from run(), the other one runs in its place, then it starts again. It finds its data in keep
#define APP_LEVEL   32              // bytes of a recording for one level
typedef struct {
  char     file[48];                // "APPS/folder/name.app". Empty: only another frequency
  uint32_t freq;                    // Hz. 0: no tuning
  uint32_t ms;                      // how long it gets the radio. 0 and no recording: it takes over, for good
  const uint8_t *rec;               // or a recording in the place of the radio: 8 samples in a byte
  const int8_t  *level;             // and its levels in dBm. The first one is the noise
  uint16_t size;                    // of the recording, bytes
  uint16_t rate, app_rate;          // samples in 10 ms: of the recording, and as the other app wants them
  uint16_t text_size;
  char     *text;                   // gets the lines of the other app, a 0 behind each, and an empty one at the end
} app_call_t;

typedef struct {                    // the services of the firmware
  // radio
  int  (*api)(void *cmd, uint8_t len, void *reply, uint8_t reply_len);  // one Si4468 command
  void (*config)(const uint8_t *table);         // commands for the 868 MHz band: length, bytes, ... 0. Adapted to the band
  void (*rx)(uint16_t len);                     // start receiving packets of len bytes (0: endless)
  int  (*fifo_rx)(void);                        // bytes waiting in the RX FIFO
  void (*fifo_read)(void *buf, uint8_t len);
  void (*tx)(uint16_t len, uint8_t repeat);     // send len bytes, first fill the FIFO
  int  (*fifo_tx)(void);                        // free space in the TX FIFO
  void (*fifo_write)(const void *buf, uint8_t len);
  int  (*rssi)(void);                           // dBm, at the sync word or now, as the app configured it
  // system
  uint32_t (*ms)(void);
  bool (*stop)(void);                           // return from run() when true. Every loop must call it: it handles the
                                                // buttons, the touch screen and the console
  void (*sleep)(uint32_t ms);
  // text
  void (*print)(const char *text);              // a line in the list, at most 79 characters. A space first: no time before it
  int  (*format)(char *buf, int size, const char *fmt, ...);    // lower case letters only: %D, %X mean a 64 bit value
  void *work, *work_end;                        // RAM for larger buffers, the CCM RAM can not be used for DMA
  // APP_ABI 2, for APP_CALLS
  void *keep, *keep_end;                        // RAM that stays when another app runs. 0 at the start
  void (*call)(app_call_t *call);               // in keep. For after run()
  void (*show)(int row, int x, const char *text, int fg, int bg);       // a row of the screen from x on, colors of the palette.
                                                // Row -1: to the console
  int  (*key)(void);                            // touched since the last time: a button 1 to 3, or 4 + the row. 0: nothing
  int  (*card)(const char *file, void *buf, int size, int write);       // a file of the SD card: 0 reads, 1 writes, 2 adds to it. The bytes.
                                                // buf in keep or work
  uint32_t (*clock)(void);                      // date and time as in a FAT file system
  uint32_t (*freq)(void);                       // where the radio is tuned, Hz
} app_host_t;

typedef struct {
  uint32_t magic;
  uint16_t abi, flags;
  uint32_t size, end;                           // bytes to load, end address including the zeroed variables. More bytes in
                                                // the file (APP_ABI 2) are data, for the start of work
  uint32_t crc;                                 // CRC32 of the file with this field 0
  void (*run)(const app_host_t *h);
  struct {
    uint32_t freq, min, max;                    // Hz: its frequency, and where it starts at the marker frequency instead
  } band[APP_BANDS];                            // unused: 0
  char name[24];
} app_header_t;
