#include "iaq_manager.h"
#include "esp_zigbee_core.h"
#include "esp_zigbee_cluster.h"
#include "esp_zigbee_endpoint.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <string.h>

// The registry is shared by the Zigbee, monitoring, keepalive and data bridge
// tasks, so every access goes through registry_lock.
static device_info_t devices[MAX_DEVICES];
static int numDevices = 0;
static SemaphoreHandle_t registry_lock;

#define LOCK()   xSemaphoreTake(registry_lock, portMAX_DELAY)
#define UNLOCK() xSemaphoreGive(registry_lock)

static int64_t now_ms(void){
    return esp_timer_get_time() / 1000;
}

static bool ieee_is_known(const uint8_t *ieee_addr){
    static const esp_zb_ieee_addr_t none = {0};
    return ieee_addr != NULL && memcmp(ieee_addr, none, sizeof(esp_zb_ieee_addr_t)) != 0;
}

static int find_by_short(uint16_t short_addr){
    for(int i = 0; i < numDevices; i++){
        if(devices[i].short_addr == short_addr) return i;
    }
    return -1;
}

static int find_by_ieee(const uint8_t *ieee_addr){
    if(!ieee_is_known(ieee_addr)) return -1;
    for(int i = 0; i < numDevices; i++){
        if(memcmp(devices[i].ieee_addr, ieee_addr, sizeof(esp_zb_ieee_addr_t)) == 0) return i;
    }
    return -1;
}

static void remove_at(int index){
    memmove(&devices[index], &devices[index + 1], (numDevices - index - 1) * sizeof(device_info_t));
    numDevices--;
    memset(&devices[numDevices], 0, sizeof(device_info_t));
}

// Caller holds the lock. Returns NULL only when the registry is full.
static device_info_t *upsert(uint16_t short_addr, const uint8_t *ieee_addr){
    // The IEEE address is the physical identity; the short address can change.
    int i = find_by_ieee(ieee_addr);

    if(i < 0){
        i = find_by_short(short_addr);
        // Same short address but a different physical board: forget the old one.
        if(i >= 0 && ieee_is_known(ieee_addr) && ieee_is_known(devices[i].ieee_addr)){
            remove_at(i);
            i = -1;
        }
    } else if(devices[i].short_addr != short_addr){
        ESP_LOGW(TAG, "Spoke changed address 0x%04x -> 0x%04x", devices[i].short_addr, short_addr);
        int stale = find_by_short(short_addr);
        if(stale >= 0){
            remove_at(stale);
            i = find_by_ieee(ieee_addr);
        }
    }

    if(i < 0){
        if(numDevices >= MAX_DEVICES){
            ESP_LOGW(TAG, "Device list is full. Cannot add 0x%04x", short_addr);
            return NULL;
        }
        i = numDevices++;
        memset(&devices[i], 0, sizeof(device_info_t));
        ESP_LOGI(TAG, "Device 0x%04x added to list", short_addr);
    } else {
        ESP_LOGI(TAG, "Device 0x%04x refreshed", short_addr);
    }

    devices[i].short_addr = short_addr;
    if(ieee_is_known(ieee_addr)){
        memcpy(devices[i].ieee_addr, ieee_addr, sizeof(esp_zb_ieee_addr_t));
    }
    devices[i].active = true;
    devices[i].last_heard = now_ms();
    return &devices[i];
}

void iaq_manager_init(void){
    registry_lock = xSemaphoreCreateMutex();
    configASSERT(registry_lock);
}

bool iaq_manager_add_device(uint16_t short_addr, const uint8_t *ieee_addr){
    LOCK();
    bool added = upsert(short_addr, ieee_addr) != NULL;
    UNLOCK();
    return added;
}

bool iaq_manager_remove_device(uint16_t short_addr){
    LOCK();
    int i = find_by_short(short_addr);
    if(i >= 0) remove_at(i);
    UNLOCK();
    return i >= 0;
}

int iaq_manager_get_number_of_devices(){
    return numDevices;
}

bool iaq_manager_check_all_endpoint_status(){
    bool all_active = true;
    LOCK();
    for (int i = 0; i < numDevices; i++) {
        if(!devices[i].active) all_active = false;
    }
    UNLOCK();
    return all_active;
}

IAQ_Collected_Data iaq_manager_get_avg_data(){
    IAQ_Collected_Data avg_data = {0};
    int accounted_devices = 0;

    LOCK();
    for(int i = 0; i < numDevices; i++){
        device_info_t dev = devices[i];
        if(dev.active){
            avg_data.altitude += dev.altitude;
            avg_data.co2 += dev.co2;
            avg_data.humidity += dev.humidity;
            avg_data.pm25 += dev.pm25;
            avg_data.pressure += dev.pressure;
            avg_data.temperature += dev.temperature;
            accounted_devices++;
        }
    }
    UNLOCK();

    if(accounted_devices > 0){
        avg_data.altitude /= accounted_devices;
        avg_data.co2 /= accounted_devices;
        avg_data.humidity /= accounted_devices;
        avg_data.pm25 /= accounted_devices; 
        avg_data.pressure /= accounted_devices;
        avg_data.temperature /= accounted_devices;
    }

    avg_data.num_devices_included = accounted_devices;
    return avg_data;
}

int iaq_manager_snapshot(device_info_t *out, int max_out){
    int count = 0;

    LOCK();
    for(int i = 0; i < numDevices && count < max_out; i++){
        if(!devices[i].has_data) continue;  // never ship all-zero placeholders

        // Insertion sort by IEEE address so the row order does not depend on join order
        int j = count;
        while(j > 0 && memcmp(out[j - 1].ieee_addr, devices[i].ieee_addr, sizeof(esp_zb_ieee_addr_t)) > 0){
            out[j] = out[j - 1];
            j--;
        }
        out[j] = devices[i];
        count++;
    }
    UNLOCK();
    return count;
}

void iaq_manager_handle_incoming_report(esp_zb_zcl_report_attr_message_t *report){
    uint8_t endpoint = report->src_endpoint;
    uint16_t short_addr = report->src_address.u.short_addr;

    ESP_LOGI(TAG, "Report from 0x%04x, endpoint %d, attr 0x%04x",
                short_addr, endpoint, report->attribute.id);

    esp_zb_ieee_addr_t ieee_addr = {0};
    if(esp_zb_ieee_address_by_short(short_addr, ieee_addr) != ESP_OK){
        memset(ieee_addr, 0, sizeof(ieee_addr));
    }

    LOCK();
    // Hearing a report is proof of life: this adds or reactivates the sender.
    device_info_t *sender = upsert(short_addr, ieee_addr);
    if(sender == NULL || report->attribute.data.value == NULL){
        UNLOCK();
        return;
    }
    sender->has_data = true;

    if (report->cluster == ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT) {
        int16_t temp_raw = *(int16_t*)report->attribute.data.value;
        sender->temperature = temp_raw / 100.0f;
    }
    else if (report->cluster == ESP_ZB_ZCL_CLUSTER_ID_PRESSURE_MEASUREMENT) {
        int16_t pressure_raw = *(int16_t*)report->attribute.data.value;
        sender->pressure = pressure_raw;
    }
    else if (report->cluster == ESP_ZB_ZCL_CLUSTER_ID_PM2_5_MEASUREMENT) {
        int16_t pm25_raw = *(int16_t*)report->attribute.data.value;
        sender->pm25 = pm25_raw / 10.0f;
    }
    else if (report->cluster == ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT) {
        float value = *(float*)report->attribute.data.value;
        if (endpoint == 11) {
            sender->humidity = value;
        } else if (endpoint == 14) {
            sender->co2 = value;
        } else if (endpoint == 15) {
            sender->altitude = value;
        }
    }
    UNLOCK();
}

void iaq_manager_send_keepalives(void) {
    // Copy the addresses so the lock is not held while sending
    uint16_t targets[MAX_DEVICES];
    int count;

    LOCK();
    count = numDevices;
    for(int i = 0; i < count; i++) targets[i] = devices[i].short_addr;
    UNLOCK();

    // Ping every registered spoke, active or not, so a quiet one can recover
    for(int i = 0; i < count; i++) {
        esp_zb_zcl_write_attr_cmd_t write_req = {0};

        write_req.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
        write_req.zcl_basic_cmd.dst_addr_u.addr_short = targets[i];
        write_req.zcl_basic_cmd.dst_endpoint = 16;
        write_req.zcl_basic_cmd.src_endpoint = 16;

        esp_zb_zcl_attribute_t attr;
        attr.id = ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_PRESENT_VALUE_ID;
        float keepalive_value = 1.0f;
        attr.data.type = ESP_ZB_ZCL_ATTR_TYPE_SINGLE;
        attr.data.value = &keepalive_value;
        attr.data.size = sizeof(keepalive_value);

        write_req.clusterID = ESP_ZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT;
        write_req.attr_number = 1;
        write_req.attr_field = &attr;

        ESP_LOGI(TAG, "Keepalive -> 0x%04x", targets[i]);
        esp_zb_zcl_write_attr_cmd_req(&write_req);

        vTaskDelay(pdMS_TO_TICKS(500));  // Small delay between devices
    }
}

bool iaq_manager_check_device_timeouts(){
    bool status = true;

    LOCK();
    int64_t now = now_ms();

    // Walk backwards so removing an entry does not skip the next one
    for (int i = numDevices - 1; i >= 0; i--) {
        int64_t silent = now - devices[i].last_heard;
        if (silent <= DEVICE_TIMEOUT_MS) continue;

        status = false;
        if (silent > DEVICE_REMOVE_MS) {
            ESP_LOGW(TAG, "Device 0x%04x silent for %.1f minutes. Removing from registry",
                devices[i].short_addr, silent / 60000.0f);
            remove_at(i);
        } else {
            ESP_LOGW(TAG, "Device 0x%04x timed out: no data for %.1f minutes",
                devices[i].short_addr, silent / 60000.0f);
            devices[i].active = false;
        }
    }
    UNLOCK();

    ESP_LOGI(TAG, "IAQ Network Status: %s", status ? "Good" : "Bad");
    return status;
}

void iaq_mgr_print_data_snapshot(){
    IAQ_Collected_Data snapshot = iaq_manager_get_avg_data();

    ESP_LOGI(TAG, "========= START OF SNAPSHOT =========");
    ESP_LOGI(TAG, "Temp: %.2f°C", snapshot.temperature);
    ESP_LOGI(TAG, "Humidity: %.2f%%", snapshot.humidity);
    ESP_LOGI(TAG, "PM25: %.2f μg/m³", snapshot.pm25);
    ESP_LOGI(TAG, "Pressure: %.2f hPa", snapshot.pressure);
    ESP_LOGI(TAG, "CO2: %.2f ppm", snapshot.co2);
    ESP_LOGI(TAG, "Altitude: %.2f meters", snapshot.altitude);
    ESP_LOGI(TAG, "# of Included Devices: %d", snapshot.num_devices_included);
    ESP_LOGI(TAG, "========== END OF SNAPSHOT ==========");
}
