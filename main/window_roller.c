#include "window_roller.h"

void app_main(void)
{
    //                              WiFi configuration
    /************************************************************************ */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    set_hostname("ESP32C3-WindowRoller");
    
    wifi_init_sta();

    //                              MQTT configuration
    /************************************************************************ */
    extern const uint8_t ca_crt_start[] asm("_binary_ca_cert_pem_start");   // same certificate for MQTTS and HTTPS

    esp_mqtt_topic_t topics[6];

    topics[0].filter = strdup(topic_motor_sub);
    topics[0].qos = 1;
    topics[1].filter = strdup(topic_force_ota_sub);
    topics[1].qos = 1;
    topics[2].filter = strdup(topic_set_motor_sub);
    topics[2].qos = 1;
    topics[3].filter = strdup(topic_ram_log_sub);
    topics[3].qos = 1;
    topics[4].filter = strdup(topic_soil_reset_id_sub);
    topics[4].qos = 1;
    topics[5].filter = strdup(topic_weather_reset_id_sub);
    topics[5].qos = 1;
    
    ret = mqtt_start(topics, 4, (char *)&ca_crt_start);

    if (ret != ESP_OK) ESP_LOGE(tag, "mqtt_start() ERROR: %s", esp_err_to_name(ret));
    else ESP_LOGI(tag, "mqtt started successfuly!");
    
    for (int i=0; i<4; i++)
    {
        free((void *)topics[i].filter);
        topics[i].filter = NULL;
    }
    motorQueue = xQueueCreate(10, sizeof(int));

    xTaskCreate(process_input, "Listen & process data", 4096, (void *)motorQueue, 3, NULL);

    logs_queue = xQueueCreateStatic(20, sizeof(LogsMsg_t), (uint8_t *)xPayloadStorage, &static_logs_queue);
    xTaskCreate(send_logs, "Sends loggs", 4096, (void *)logs_queue, 5, NULL);
    

    //                              HTTPS OTA configuration
    /************************************************************************ */
    blockUpdate = xSemaphoreCreateMutex();
    xSemaphoreGive(blockUpdate);
    
    input_ota_conf_t config = {
        .URL = strdup("https://192.168.0.100/window_roller/latest.bin"),
        .cert = (char *)ca_crt_start,
        .update_interval_h = atoi(OTA_UPDATES_INTERVAL),
        ._blockUpdate = blockUpdate,
        .logs_queue = logs_queue
    };

    
    ret = https_ota_init(&config);
    if (ret == ESP_FAIL) queue_log("OTA init: Cert or URL is empty!", 3);
    else queue_log("OTA init: ok", 1);


    //                              Motor driver configuration
    /************************************************************************ */
    gpio_config_t gpio_conf = {
        .pin_bit_mask = GPIO_OUTPUT_PIN_SEL,
        .mode = GPIO_MODE_OUTPUT,
        .intr_type = GPIO_INTR_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
    };

    gpio_config(&gpio_conf);

    ret = load_config();
    if (ret != ESP_OK)
    {
        ESP_LOGE(tag, "Could not read config!");
    }

    xTaskCreate(runMotor, "Motor driver", 4096, (void *)motorQueue, 2, NULL);

    motor_sem = xSemaphoreCreateBinary();
    esp_timer_create(&timer_args, &motor_timer);
    esp_timer_create(&log_timer_args, &logs_timer);

    
    //                              BLE scanner configuration
    /************************************************************************ */
    plants_ble_queue = xQueueCreate(5, sizeof(ble_payload_t));
    weather_ble_queue = xQueueCreate(5, sizeof(weather_payload_t));

    init_ble_scanner(plants_ble_queue, weather_ble_queue);

    xTaskCreate(send_ble_data, "BLE receiver", 4096, (void *)plants_ble_queue, 2, NULL);


    xTaskCreate(send_weather_ble_data, "BLE receiver", 4096, (void *)weather_ble_queue, 2, NULL);

    //                              Version publish
    /************************************************************************ */
    payload_t data = {0};

    char *ver_topic = "smart_home/window_roller/version";

    data.topic = strdup(ver_topic);
    data.retain = 1;
    
    char *ver_msg = getRunningVer();
    data.msg_len = strlen(ver_msg);
    data.msg = ver_msg;

    ret = mqtt_pub(&data);
    ESP_LOGI(tag, "Version publicated: %s", esp_err_to_name(ret));

    free(data.topic);
    free(ver_msg);
    data.msg = NULL;

    //                              Logs and other stuff
    /************************************************************************ */

    xTaskCreate(heap_stats, "Heap stats publishing", 4096, NULL, 2, &ram_task_handle);

    if (!logging_ram) vTaskSuspend(ram_task_handle);

    log_reset_reason();

    xTaskCreate(blink, "Blinks every 10 sec", 4096, NULL, 24, NULL);

    soil_last_msg_id = 0xab;
    weather_last_msg_id = 0xab;
}


void runMotor(void *pvParameters)
{
    QueueHandle_t queue = (QueueHandle_t) pvParameters;
    int goal;
    
    for (;;)
    {
        if (xQueueReceive(queue, &goal, portMAX_DELAY) != pdTRUE) continue;
        
        ESP_LOGI(tag, "Running motor... (steps: %ld; goal: %d)", motor.steps, goal);

        target_step = goal;

        if (xSemaphoreTake(blockUpdate, portMAX_DELAY) == pdPASS)
        {
            xQueueReset(motor_sem);  // same as => xSemaphoreTake(motor_sem, 0);

            esp_timer_start_periodic(motor_timer, 2000);
            esp_timer_start_periodic(logs_timer, 2000000);  // 20 sec

            if (xSemaphoreTake(motor_sem, portMAX_DELAY) == pdPASS)
            {
                queue_log("Motor state: in desired position", 1);

                ESP_LOGI(tag, "Motor state: in desired position");

                esp_timer_stop(logs_timer);

                save_config();

                if (!cancel_rollback)
                {
                    cancel_rollback = true;
                    ota_cancel_rollback();
                }

                for (int i=0; i<8; i++) 
                {
                    gpio_set_level(sequence[i][0], 0);
                    if (sequence[i][1] != -1) gpio_set_level(sequence[i][1], 0);
                }
                if (xSemaphoreGive(blockUpdate) == pdFAIL) ESP_LOGE(tag, "Could not relase blockUpdate semaphore");
            }
        }
    }
}

void motor_timer_callback(void* arg) 
{
    if (target_step == motor.steps)
    {
        esp_timer_stop((esp_timer_handle_t)arg);
        xSemaphoreGive(motor_sem);
        return;
    }
    gpio_set_level(sequence[seq_index][0], 0);
    if (sequence[seq_index][1] != -1) gpio_set_level(sequence[seq_index][1], 0);

    if (motor.steps < target_step) 
    {
        seq_index = (seq_index + 1) % 8;
        motor.steps++;
    }
    else if (motor.steps > target_step) 
    {
        seq_index = (seq_index - 1 + 8) % 8;
        motor.steps--;
    }

    gpio_set_level(sequence[seq_index][0], 1);
    if (sequence[seq_index][1] != -1) gpio_set_level(sequence[seq_index][1], 1);
}

void log_timer_callback(void* arg)
{   
    LogsMsg_t payload = {0};
    
    snprintf(payload.msg, 64, "Motor steps: %ld", motor.steps);    
    payload.msg_len = strlen(payload.msg);

    mqtt_log(&payload, topic_steps_pub);
    
    ESP_LOGI(tag, "Motor steps: %ld", motor.steps);
}

void process_input(void *pvParameters)
{
    QueueHandle_t queue = (QueueHandle_t) pvParameters;
    payload_t *data = malloc(sizeof(payload_t));
    data->msg = NULL;
    data->topic = NULL;
    for (;;)
    {
        if (data->msg) free(data->msg);
        if (data->topic) free(data->topic);

        data = mqtt_get(); // blocks code

        ESP_LOGI(tag, "Got topic:msg - %.*s:%.*s", data->topic_len, data->topic, data->msg_len, data->msg);
        
        if (strcmp(data->topic, topic_motor_sub) == 0)
        {
            if (strcmp(data->msg, "up") == 0) 
            {
                ESP_LOGI(tag, "Going up");

                if (xQueueSend(queue, &ROLLER_UP, 100) != pdPASS)
                {
                    ESP_LOGW(tag, "Queue full - waiting for pending operations...");
                }
            }
            else if (strcmp(data->msg, "half") == 0)
            {
                ESP_LOGI(tag, "Going half-way");

                if (xQueueSend(queue, &ROLLER_HALF, 100) != pdPASS)
                {
                    ESP_LOGW(tag, "Queue full - waiting for pending operations...");
                }
                
            }
            else if (strcmp(data->msg, "down") == 0)
            {
                ESP_LOGI(tag, "Going down");

                if (xQueueSend(queue, &ROLLER_DOWN, 100) != pdPASS)
                {
                    ESP_LOGW(tag, "Queue full - waiting for pending operations...");
                }
            }
            else continue;
        }
        else if (strcmp(data->topic, topic_force_ota_sub) == 0)
        {
            if (strcmp(data->msg, "true") == 0 && xSemaphoreTake(blockUpdate, 0) == pdPASS)
            {
                xSemaphoreGive(blockUpdate);
                ESP_LOGW(tag, "Trying to update software manually...");
                
                queue_log("OTA: Sent signal to manual update.");
                force_ota_update();
            }
        }
        else if (strcmp(data->topic, topic_set_motor_sub) == 0)
        {
            if (strcmp(data->msg, "up") == 0) motor.steps = ROLLER_UP;
            else if (strcmp(data->msg, "half") == 0) motor.steps = ROLLER_HALF;
            else if (strcmp(data->msg, "down") == 0) motor.steps = ROLLER_DOWN;
            else continue;
            target_step = motor.steps;
            save_config();
        }
        else if (strcmp(data->topic, topic_ram_log_sub) == 0)
        {
            if (strcmp(data->msg, "true") == 0)
            {
                queue_log("FREE RAM: Logging turned ON");

                vTaskResume(ram_task_handle);
            } 
            else if (strcmp(data->msg, "false") == 0) 
            {
                queue_log("FREE RAM: Logging turned OFF");

                vTaskSuspend(ram_task_handle);
            }
            else continue;
            
            save_config();
        }
        else if (strcmp(data->topic, topic_soil_reset_id_sub) == 0)
        {
            soil_last_msg_id = (esp_random() % 255);
        }
        else if (strcmp(data->topic, topic_weather_reset_id_sub) == 0)
        {
            weather_last_msg_id = (esp_random() % 255);
        }
        free(data);
    }    
}

void save_config() 
{
    nvs_handle_t handle;
    esp_err_t err;

    eTaskState state = eTaskGetState(ram_task_handle);
    int8_t running = state == eSuspended ? 0 : 1;

    ESP_LOGI(tag, "Saving log_state: %d", running);

    err = nvs_open("motor_data", NVS_READWRITE, &handle);
    if (err != ESP_OK)
    {
        ESP_LOGW(tag, "Error while opening NVS namespace: %s\n", esp_err_to_name(err));
        return;
    }
    err = nvs_set_u32(handle, "steps", motor.steps);
    if (err != ESP_OK) printf("Error while saving!\n");

    err = nvs_open("ram_logging", NVS_READWRITE, &handle);
    if (err != ESP_OK)
    {
        ESP_LOGW(tag, "Error while opening NVS namespace: %s\n", esp_err_to_name(err));
        return;
    }
    err = nvs_set_i8(handle, "state", running);
    if (err != ESP_OK) printf("Error while saving!\n");
    
    err = nvs_commit(handle);
    if (err != ESP_OK) ESP_LOGE(tag, "Could not commit save to NVS!\n");

    nvs_close(handle);
}

esp_err_t load_config() {
    nvs_handle_t handle_motor, handle_ram;
    uint32_t steps = 0; 
    esp_err_t ret;
    int8_t state = 0;

    if (nvs_open("motor_data", NVS_READONLY, &handle_motor) == ESP_OK)
    {
        ret = nvs_get_u32(handle_motor, "steps", &steps);
        nvs_close(handle_motor);
    }
    else 
    {
        ESP_LOGE(tag, "NVS: ERROR - problem with opening \"motor_data\" namespace");
        return ESP_FAIL;
    }
    
    if (ret != ESP_OK)
    {
        ESP_LOGE(tag, "NVS: ERROR - problem with reading \"motor_data/steps\" attr");
        return ret;
    } 

    motor.steps = steps;

    if (nvs_open("ram_logging", NVS_READONLY, &handle_ram) == ESP_OK)
    {
        ret = nvs_get_i8(handle_ram, "state", &state);
        nvs_close(handle_ram);
    }
    else 
    {
        ESP_LOGE(tag, "NVS: ERROR - problem with opening \"ram_logging\" namespace");
        return ESP_FAIL;
    }

    if (ret != ESP_OK)
    {
        ESP_LOGE(tag, "NVS: ERROR - problem with reading \"ram_logging/state\" attr");
        return ret;
    } 

    ESP_LOGI(tag, "Reading log_state: %d", state);

    logging_ram = state == 0 ? false : true;

    return ESP_OK;
}

void send_logs(void *pvParameters)
{
    QueueHandle_t queue = (QueueHandle_t) pvParameters;
    LogsMsg_t data;
    payload_t payload;
    esp_err_t ret;

    payload.topic = strdup(topic_logs_pub);

    for (;;)
    {
        if (xQueueReceive(queue, &data, portMAX_DELAY) == pdPASS)
        {
            payload.msg = data.msg;
            payload.msg_len = data.msg_len;

            ret = mqtt_pub(&payload);

            if (ret != ESP_OK)
            {
                ESP_LOGE(tag, "Error while publicating logs!");
            }

            payload.msg = NULL;
        }
    }
}

void send_ble_data(void *pvParameters)
{
    QueueHandle_t queue = (QueueHandle_t) pvParameters;
    ble_payload_t data;
    payload_t mqtt_data[3];
    esp_err_t ret;

    for (int i=0; i<3; i++)
    {
        mqtt_data[i].retain = 1;
        mqtt_data[i].qos = 0;
        mqtt_data[i].msg = malloc(5);
        memset(mqtt_data[i].msg, 0, 5);
    }
    mqtt_data[0].topic = strdup(topic_plant1_pub);
    mqtt_data[1].topic = strdup(topic_plant2_pub);
    mqtt_data[2].topic = strdup(topic_battery_pub);

    for (;;)
    {
        if (xQueueReceive(queue, &data, portMAX_DELAY) == pdPASS)
        {
            snprintf(mqtt_data[0].msg, 5, "%u%%", data.hum1);  // "XXX%" => 4 chars + '\0'
            mqtt_data[0].msg_len = 5;

            snprintf(mqtt_data[1].msg, 5, "%u%%", data.hum2);  // "XXX%" => 4 chars + '\0'
            mqtt_data[1].msg_len = 5;
            
            snprintf(mqtt_data[2].msg, 9, "%u mV", (unsigned int)data.bat);  // "XXXXX mV" => max 8 chars + '\0'
            mqtt_data[2].msg_len = 8;  // we dont want last char, which will be random trash

            ret = mqtt_pub(&mqtt_data[2]);
            memset(mqtt_data[2].msg, 0, 5);

            if (data.brownout == false)
            {
                for (int i=0; i<2; i++)
                {
                    ret = mqtt_pub(&mqtt_data[i]);
                    memset(mqtt_data[i].msg, 0, 5);
                }
            }
        }
    }
}

void heap_stats(void *pvParameters)
{
    uint32_t free_ram, min_free_ram;
    size_t largest_block;

    char log_msg[50];
    LogsMsg_t payload;

    for (;;)
    {
        if (xSemaphoreTake(blockUpdate, 0) == pdPASS)
        {
            memset(log_msg, 0, 50);

            free_ram = esp_get_free_heap_size();
            min_free_ram = esp_get_minimum_free_heap_size();
            largest_block = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);

            snprintf(payload.msg, 50, "Free RAM: %lub; %zub; %lub", free_ram, largest_block, min_free_ram);
            payload.msg_len = strlen(payload.msg);

            esp_err_t ret = mqtt_log(&payload, topic_ram_log_pub);

            if (ret != ESP_OK) queue_log("Free RAM: Error while sending RAM stats.");

            xSemaphoreGive(blockUpdate);
        }  
        vTaskDelay(pdMS_TO_TICKS(1000 * 60)); // once every 1min
    }
}

void queue_log_fun(fun_args args)
{
    if (strlen(args.msg) == 0) return;
    int _lvl = args.lvl < 4 ? args.lvl : 0;

    LogsMsg_t payload = {0};

    if (_lvl == 2) snprintf(payload.msg, 64, "%s\t%.*s",log_lvl[_lvl], strlen(args.msg), args.msg);
    else snprintf(payload.msg, 64, "%s\t\t%.*s",log_lvl[_lvl], strlen(args.msg), args.msg);

    payload.msg_len = strlen(payload.msg);

    xQueueSend(logs_queue, &payload, 0);
}

void log_reset_reason()
{
    char msg[32] = {0};
    char *code = NULL;
    
    switch (esp_reset_reason()) 
    {
        case ESP_RST_UNKNOWN:
            code = strdup("ESP_RST_UNKNOWN");
            break;
        case ESP_RST_POWERON:
            code = strdup("ESP_RST_POWERON");
            break;
        case ESP_RST_EXT:
            code = strdup("ESP_RST_EXT");
            break;
        case ESP_RST_SW:
            code = strdup("ESP_RST_SW");
            break;
        case ESP_RST_PANIC:
            code = strdup("ESP_RST_PANIC");
            break;
        case ESP_RST_INT_WDT:
            code = strdup("ESP_RST_INT_WDT");
            break;
        case ESP_RST_TASK_WDT:
            code = strdup("ESP_RST_TASK_WDT");
            break;
        case ESP_RST_WDT:
            code = strdup("ESP_RST_WDT");
            break;
        case ESP_RST_DEEPSLEEP:
            code = strdup("ESP_RST_DEEPSLEEP");
            break;
        case ESP_RST_BROWNOUT:
            code = strdup("ESP_RST_BROWNOUT");
            break;
        case ESP_RST_SDIO:
            code = strdup("ESP_RST_SDIO");
            break;
        case ESP_RST_USB:
            code = strdup("ESP_RST_USB");
            break;
        case ESP_RST_JTAG:
            code = strdup("ESP_RST_JTAG");
            break;
        case ESP_RST_EFUSE:
            code = strdup("ESP_RST_EFUSE");
            break;
        case ESP_RST_PWR_GLITCH:
            code = strdup("ESP_RST_PWR_GLITCH");
            break;
        case ESP_RST_CPU_LOCKUP:
            code = strdup("ESP_RST_CPU_LOCKUP");
            break;
        default:
            code = strdup("ESP_RST_UNKNOWN_VAL");
            break;
    }

    snprintf(msg, 32, "Last reset: %s", code);
    queue_log(msg, 2);

    free(code);
}

void blink(void *pvParameters)
{
    for (;;)
    {
        gpio_set_level(GPIO_8, 0);

        vTaskDelay(pdMS_TO_TICKS(300));

        gpio_set_level(GPIO_8, 1);

        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}

void send_weather_ble_data(void *pvParameters)
{
    QueueHandle_t queue = (QueueHandle_t) pvParameters;
    weather_payload_t data;
    payload_t mqtt_data[3];
    esp_err_t ret;

    for (int i=0; i<3; i++)
    {
        mqtt_data[i].retain = 1;
        mqtt_data[i].qos = 0;
        mqtt_data[i].msg = malloc(16);
        memset(mqtt_data[i].msg, 0, 16);
    }
    mqtt_data[0].topic = strdup(topic_weather_temp_pub);
    mqtt_data[1].topic = strdup(topic_weather_press_pub);
    mqtt_data[2].topic = strdup(topic_weather_bat_pub);

    for (;;)
    {
        if (xQueueReceive(queue, &data, portMAX_DELAY) == pdPASS)
        {
            snprintf(mqtt_data[0].msg, 16, "%.1f C", (float)data.temperature / 100.0f);
            mqtt_data[0].msg_len = 16;

            snprintf(mqtt_data[1].msg, 16, "%.1f hPa", ((float)data.pressure / 100.0f) + 23.5f);    // sea-level relative pressure
            mqtt_data[1].msg_len = 16;
            
            snprintf(mqtt_data[2].msg, 16, "%u mV", (unsigned int)data.bat_volt);
            mqtt_data[2].msg_len = 16;  // we dont want last char, which will be random trash

            ret = mqtt_pub(&mqtt_data[2]);
            memset(mqtt_data[2].msg, 0, 16);

            if (data.brownout == false)
            {
                for (int i=0; i<2; i++)
                {
                    ret = mqtt_pub(&mqtt_data[i]);
                    memset(mqtt_data[i].msg, 0, 16);
                }
            }
        }
    }
}