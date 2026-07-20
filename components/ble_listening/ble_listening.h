#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"

typedef struct {
    uint16_t bat;
    uint8_t hum1;
    uint8_t hum2;
    bool brownout;
} ble_payload_t;

typedef struct {
	uint16_t company_code;
	int16_t temperature; 
	uint32_t pressure;
	uint16_t bat_volt;
    uint8_t counter; 
    bool brownout;
} weather_payload_t;

static uint8_t soil_last_msg_id;
static uint8_t weather_last_msg_id;

/**
 * @brief Initializes NimBLE stack
 * @param ble_queue BLE Queue, where received data will be inserted
 */
void init_ble_scanner(QueueHandle_t _ble_queue, QueueHandle_t _weather_ble_queue);

/**
 * @brief Stops BLE listening
 */
void suspend_ble();

/**
 * @brief Resumes BLE listening
 */
void resume_ble();
