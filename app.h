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
#define APP_ABI     1               // an app needs a firmware with at least its APP_ABI
#define APP_TX      1               // flags: an emulator, it transmits
#define APP_BANDS   3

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
  void (*print)(const char *text);              // a line in the list, at most 67 characters
  int  (*format)(char *buf, int size, const char *fmt, ...);    // lower case letters only: %D, %X mean a 64 bit value
  void *work, *work_end;                        // RAM for larger buffers, the CCM RAM can not be used for DMA
} app_host_t;

typedef struct {
  uint32_t magic;
  uint16_t abi, flags;
  uint32_t size, end;                           // bytes in the file, end address including the zeroed variables
  uint32_t crc;                                 // CRC32 of the file with this field 0
  void (*run)(const app_host_t *h);
  struct {
    uint32_t freq, min, max;                    // Hz: its frequency, and where it starts at the marker frequency instead
  } band[APP_BANDS];                            // unused: 0
  char name[24];
} app_header_t;
