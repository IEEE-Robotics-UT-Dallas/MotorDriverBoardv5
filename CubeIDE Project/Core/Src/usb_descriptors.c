/*
 * usb_descriptors.c
 *
 * USB descriptors for a single CDC-ACM interface (virtual COM port).
 * Based on the TinyUSB cdc_msc example (MIT license).
 */

#include <string.h>

#include "stm32h5xx.h"
#include "tusb.h"

// 0xCafe is TinyUSB's shared test VID. Fine for development; get a real
// VID/PID (e.g. from pid.codes) before shipping hardware to anyone else.
#define USB_VID   0xCafe
#define USB_PID   0x4001
#define USB_BCD   0x0200

//--------------------------------------------------------------------+
// Device descriptor
//--------------------------------------------------------------------+
static tusb_desc_device_t const desc_device = {
    .bLength            = sizeof(tusb_desc_device_t),
    .bDescriptorType    = TUSB_DESC_DEVICE,
    .bcdUSB             = USB_BCD,

    // IAD is required for CDC (class must be Misc / Common / IAD)
    .bDeviceClass       = TUSB_CLASS_MISC,
    .bDeviceSubClass    = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol    = MISC_PROTOCOL_IAD,

    .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,

    .idVendor           = USB_VID,
    .idProduct          = USB_PID,
    .bcdDevice          = 0x0100,

    .iManufacturer      = 0x01,
    .iProduct           = 0x02,
    .iSerialNumber      = 0x03,

    .bNumConfigurations = 0x01
};

uint8_t const *tud_descriptor_device_cb(void) {
  return (uint8_t const *) &desc_device;
}

//--------------------------------------------------------------------+
// Configuration descriptor
//--------------------------------------------------------------------+
enum {
  ITF_NUM_CDC = 0,
  ITF_NUM_CDC_DATA,
  ITF_NUM_TOTAL
};

#define EPNUM_CDC_NOTIF   0x81
#define EPNUM_CDC_OUT     0x02
#define EPNUM_CDC_IN      0x82

#define CONFIG_TOTAL_LEN  (TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN)

static uint8_t const desc_fs_configuration[] = {
    // Config number, interface count, string index, total length, attribute, power in mA
    TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, CONFIG_TOTAL_LEN, 0x00, 100),

    // Interface number, string index, EP notification address and size, EP data address (out, in) and size.
    TUD_CDC_DESCRIPTOR(ITF_NUM_CDC, 4, EPNUM_CDC_NOTIF, 8, EPNUM_CDC_OUT, EPNUM_CDC_IN, CFG_TUD_CDC_EP_BUFSIZE),
};

uint8_t const *tud_descriptor_configuration_cb(uint8_t index) {
  (void) index;
  return desc_fs_configuration;
}

//--------------------------------------------------------------------+
// String descriptors
//--------------------------------------------------------------------+
enum {
  STRID_LANGID = 0,
  STRID_MANUFACTURER,
  STRID_PRODUCT,
  STRID_SERIAL,
  STRID_CDC,
};

static char const *string_desc_arr[] = {
    (const char[]) { 0x09, 0x04 }, // 0: English (0x0409)
    "MotorDriverBoard",            // 1: Manufacturer
    "MotorDriverBoard v5",         // 2: Product
    NULL,                          // 3: Serial (from chip unique ID)
    "micro-ROS CDC",               // 4: CDC interface
};

static uint16_t _desc_str[32 + 1];

// 96-bit unique device ID -> 24 hex characters.
// The UID lives in the flash read-only area, which on the H5 bus-faults on
// byte accesses - it must be read as 32-bit words.
static size_t usb_get_serial(uint16_t *desc, size_t max_chars) {
  static const char hex[] = "0123456789ABCDEF";
  const volatile uint32_t *uid = (const volatile uint32_t *) UID_BASE;
  size_t n = 0;
  for (size_t w = 0; w < 3; w++) {
    uint32_t v = uid[w];
    for (int shift = 28; shift >= 0 && n < max_chars; shift -= 4) {
      desc[n++] = hex[(v >> shift) & 0x0F];
    }
  }
  return n;
}

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
  (void) langid;
  size_t chr_count;
  size_t const max_count = sizeof(_desc_str) / sizeof(_desc_str[0]) - 1;

  switch (index) {
    case STRID_LANGID:
      memcpy(&_desc_str[1], string_desc_arr[0], 2);
      chr_count = 1;
      break;

    case STRID_SERIAL:
      chr_count = usb_get_serial(_desc_str + 1, max_count);
      break;

    default:
      if (index >= sizeof(string_desc_arr) / sizeof(string_desc_arr[0])) return NULL;
      {
        const char *str = string_desc_arr[index];
        chr_count = strlen(str);
        if (chr_count > max_count) chr_count = max_count;
        for (size_t i = 0; i < chr_count; i++) {
          _desc_str[1 + i] = (uint16_t) str[i];
        }
      }
      break;
  }

  _desc_str[0] = (uint16_t) ((TUSB_DESC_STRING << 8) | (2 * chr_count + 2));
  return _desc_str;
}
