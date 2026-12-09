#ifndef IAQ_MANAGER_H
#define IAQ_MANAGER_H
#include <stdint.h>
#include <stdbool.h>
#include <esp_zigbee_type.h>
#include <zcl/esp_zigbee_zcl_command.h>

typedef struct {
  uint16_t short_addr;
  esp_zb_ieee_addr_t ieee_addr;
  int64_t last_heard;   // milliseconds since boot (esp_timer)
  bool active;
  bool has_data;        // false until the first sensor report arrives

  float temperature;    // °C
  float humidity;       // %  
  float pm25;           // μg/m³
  float pressure;       // hPa
  float co2;            // ppm
  float altitude;       // meters
} device_info_t;

typedef struct {
  float temperature;    // °C
  float humidity;       // %  
  float pm25;           // μg/m³
  float pressure;       // hPa
  float co2;            // ppm
  float altitude;       // meters
  int num_devices_included;
} IAQ_Collected_Data;

// Permanent spoke ID sent to the Boron: the last two bytes of the spoke's hardware (IEEE) address.
// Unlike the short address, it never changes when the network is rebuilt. Zigbee stores the
// address least significant byte first, so ieee_addr[1]:ieee_addr[0] is the end of the MAC.
static inline uint16_t iaq_device_id(const device_info_t *d) {
  return (uint16_t)(((uint16_t)d->ieee_addr[1] << 8) | d->ieee_addr[0]);
}

#define MAX_DEVICES 10
#define TAG "IAQ_MANAGER"
// Spokes report every 300 s. These must stay well above that.
#define DEVICE_TIMEOUT_MS (12 * 60 * 1000)  // silent this long: marked inactive
#define DEVICE_REMOVE_MS  (30 * 60 * 1000)  // silent this long: dropped from the registry

// Call once before any task that touches the registry is started.
void iaq_manager_init(void);

// Adds a spoke, or refreshes it if its IEEE or short address is already known.
bool iaq_manager_add_device(uint16_t short_addr, const uint8_t *ieee_addr);

bool iaq_manager_remove_device(uint16_t short_addr);

bool iaq_manager_check_all_endpoint_status();

int iaq_manager_get_number_of_devices();

IAQ_Collected_Data iaq_manager_get_avg_data();

// Copies every spoke that has sent data into out, sorted by IEEE address.
int iaq_manager_snapshot(device_info_t *out, int max_out);

void iaq_manager_handle_incoming_report(esp_zb_zcl_report_attr_message_t *report);

void iaq_manager_send_keepalives(void);

bool iaq_manager_check_device_timeouts();

void iaq_mgr_print_data_snapshot();

#endif
