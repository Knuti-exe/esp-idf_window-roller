#include "ble_listening.h"

QueueHandle_t ble_data_queue = NULL;
QueueHandle_t weather_data_queue = NULL;
static bool ble_running = false;
// static const uint8_t plants_mac[6] = {0xac, 0xa7, 0x04, 0xb9, 0x1e, 0xc6};
static const uint8_t plants_mac_reverse[6] = {0xc6, 0x1e, 0xb9, 0x04, 0xa7, 0xac};
// static const uint8_t weather_mac[6] = {0xEC, 0xE2, 0x92, 0x1B, 0xEB, 0x91};
static const uint8_t weather_mac_reverse[6] = {0x91, 0xeb, 0x1b, 0x92, 0xe2, 0xec};

static int ble_gap_event_handler(struct ble_gap_event *event, void *arg) 
{    
    if (event->type == BLE_GAP_EVENT_DISC) 
    {
        struct ble_gap_disc_desc *disc = &event->disc;
        
        if (memcmp(disc->addr.val, plants_mac_reverse, 6) == 0)  // PLANTS
        {
            struct ble_hs_adv_fields fields;
            uint8_t temp_last_msg_id = 0;
            
            int rc = ble_hs_adv_parse_fields(&fields, disc->data, disc->length_data);
            
            ble_payload_t payload = {
                .bat = 0x0000,
                .hum1 = 0xff,
                .hum2 = 0xff,
                .brownout = false
            };

            if (rc == 0 && fields.mfg_data != NULL && fields.mfg_data_len > 6)
            {
                int len = fields.mfg_data_len;

                temp_last_msg_id = fields.mfg_data[len - 1];
                
                payload.brownout = fields.mfg_data[len - 2] == 0x01 ? true : false;
                payload.bat = (fields.mfg_data[len - 4] << 8) | fields.mfg_data[len - 3];
                payload.hum2 = fields.mfg_data[len - 5];
                payload.hum1 = fields.mfg_data[len - 6];
            }

            if (temp_last_msg_id != soil_last_msg_id) xQueueSend(ble_data_queue, &payload, 0);

            soil_last_msg_id = temp_last_msg_id;
        }
        else if (memcmp(disc->addr.val, weather_mac_reverse, 6) == 0)  // WEATHER STATION
        {
            struct ble_hs_adv_fields fields;
            uint8_t temp_last_msg_id = 1;
            
            int rc = ble_hs_adv_parse_fields(&fields, disc->data, disc->length_data);
            
            weather_payload_t payload = {
                .temperature = 0,
                .pressure = 0,
                .bat_volt = 0,
                .brownout = false,
            };

            if (rc == 0 && fields.mfg_data != NULL && fields.mfg_data_len > 6)
            {
                int len = fields.mfg_data_len;

                if (fields.mfg_data && fields.mfg_data_len >= 12) 
                {
                    const weather_payload_t *incoming = (const weather_payload_t *)fields.mfg_data;
                
                    payload.brownout = (incoming->brownout == 0x01);
                    payload.counter = incoming->counter;
                    payload.bat_volt = incoming->bat_volt;
                    payload.pressure = incoming->pressure;
                    payload.temperature = (int16_t)incoming->temperature;
    
                    temp_last_msg_id = payload.counter;
                    
                } else {
                   ESP_LOGW("ble", "Could not read data -> too short payload");
                }
            }

            if (temp_last_msg_id != weather_last_msg_id) xQueueSend(weather_data_queue, &payload, 0);

            weather_last_msg_id = temp_last_msg_id;
        }

    }
    
    return 0;
}

static void start_ble_scan(void) 
{
    ble_addr_t wl_addr[2];
    wl_addr[0].type = BLE_ADDR_PUBLIC;
    memcpy(wl_addr[0].val, plants_mac_reverse, 6);
    wl_addr[1].type = BLE_ADDR_PUBLIC;
    memcpy(wl_addr[1].val, weather_mac_reverse, 6);

    int rc = ble_gap_wl_set(wl_addr, 2);  // set MAC whitelist

    struct ble_gap_disc_params scan_params;    
    memset(&scan_params, 0, sizeof(scan_params));
    
    scan_params.itvl = 80;   // Interval (50ms / 0.625ms)
    scan_params.window = 48; // Window (30ms / 0.625ms)
    
    scan_params.passive = 1; 
    scan_params.limited = 0;
    scan_params.filter_policy = BLE_HCI_SCAN_FILT_USE_WL;
    
    rc = ble_gap_disc(BLE_OWN_ADDR_PUBLIC, BLE_HS_FOREVER, 
                          &scan_params, ble_gap_event_handler, NULL);
                          
    if (rc != 0) 
    {
        ESP_LOGE("BLE", "BLE scanner did not start!");
    }
}

static void ble_on_sync(void) 
{
    start_ble_scan(); 
}

void ble_host_task(void *param) 
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void init_ble_scanner(QueueHandle_t _ble_queue, QueueHandle_t _weather_ble_queue)
{
    ble_running = true;

    ble_data_queue = _ble_queue;
    weather_data_queue = _weather_ble_queue;

    nimble_port_init();

    ble_hs_cfg.sync_cb = ble_on_sync;

    nimble_port_freertos_init(ble_host_task);
}

void suspend_ble() 
{
    if (ble_running) 
    {
        ble_gap_disc_cancel(); 
        nimble_port_stop();
        nimble_port_deinit();
        ble_running = false;
    }
}

void resume_ble() 
{
    if (!ble_running) 
    {
        init_ble_scanner(ble_data_queue, weather_data_queue);
        ble_running = true;
    }
}