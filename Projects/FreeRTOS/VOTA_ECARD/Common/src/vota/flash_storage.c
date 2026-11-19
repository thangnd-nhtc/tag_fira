#include "flash_storage.h"
#include "FreeRTOS.h"
#include "task.h"

/*
======================================================

=================== DATA INTEGRITY ===================

======================================================
*/

/** OK
 * @brief Calculates a 16-bit CRC checksum using the CRC-16-IBM (Modbus) polynomial.
 * @param[in] data    Pointer to the data buffer.
 * @param[in] length  Length of the data buffer in bytes.
 * @return 16-bit CRC checksum result.
 */
static uint16_t calculate_crc16(const uint8_t *data, uint16_t length) 
{
    if (data == NULL || length == 0) { return 0; }

    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < length; i++) {
        crc ^= (uint16_t)data[i];
        for (uint16_t j = 0; j < 8; j++) {
            if (crc & 0x0001) {
                crc = (crc >> 1) ^ 0xA001; 
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

/** OK
 * @brief Validates the integrity of data stored in Flash memory.
 * @param[in] data Pointer to the flash structure to be validated.
 * @return true if both Magic Number and CRC16 match, false otherwise.
 */
static bool flash_check_valid(flash_t *data)
{
    // Basic validation: Safety check
    if (data == NULL) 
    {
        printf_TRILE(">>> [FLASH_CHECK]: FLASH_NULL_DATA! <<<\n");
        return false;
    }

    // Magic Number check: Detect uninitialized or wiped flash memory
    if (data->CFG_MAGIC != FLASH_DEFAULT.CFG_MAGIC) 
    {
      printf_TRILE(">>> [FLASH_CHECK]: MAGIC_NUMBER_MISMATCH! <<<\n");
      printf_TRILE(">>> EXPECTED: 0x%08X, RECEIVED: 0x%08X\n", 
              (unsigned int)FLASH_DEFAULT.CFG_MAGIC, 
              (unsigned int)data->CFG_MAGIC);
      return false;
    }

    // Integrity check: Recalculate CRC for the entire struct 
    // (excluding the last 2 bytes which store the CRC itself)
    uint16_t calculated_crc = calculate_crc16((uint8_t*)data, offsetof(flash_t, CRC)); 

    // Comparison: Verify if calculated CRC matches the stored CRC
    if (calculated_crc != data->CRC) 
    {
      printf_TRILE(">>> [FLASH_CHECK]: CRC_CHECK_FAILED! <<<\n");
      printf_TRILE(">>> CALCULATED: 0x%04X, STORED: 0x%04X\n", 
              calculated_crc, 
              data->CRC);
      return false;
    }

    printf_TRILE(">>> [FLASH_CHECK]: FLASH_VALIDATION_PASSED (MAGIC & CRC OK) <<<\n");
    printf_TRILE(">>> CFG_MAGIC: 0x%04X, CRC: 0x%04X <<<\n", 
          data->CFG_MAGIC, 
          data->CRC);

    return true;
}

/*
======================================================

=============== SYSTEM SYNCHRONIZATION ===============

======================================================
*/

/** OK
 * @brief Resets the configuration buffer to factory default values.
 * @details Populates the FLASH_DEFAULT structure and synchronizes it 
 * with the runtime global configuration buffer (FLASH_T).
 */
static void flash_default_update(void)
{
    dwt_map_config(&UWB_CONFIG_DEFAULT, &UWB_CONFIG_HEX_T, CONFIG_TO_HEX);
    FLASH_DEFAULT.UWB_CONFIG_HEX = UWB_CONFIG_HEX_T; 

    FLASH_T = FLASH_DEFAULT;
}

/** OK
 * @brief  Updates the Flash staging buffer with current system runtime values.
 * @details This function captures active system states (Timers, Battery, ID, and UWB) 
 * and synchronizes them into the FLASH_T structure, preparing it for a permanent 
 * write operation to physical Flash memory.
 */
static void flash_new_update_from_system(void)
{
    FLASH_T.BATT           = tx_tag.Data.TAG.Battery;
    FLASH_T.TIMER          = TIMER_T;
    FLASH_T.ID_TAG         = tx_tag.Src;
    FLASH_T.UWB_CONFIG_HEX = UWB_CONFIG_HEX_T;

    convert_uint32_to_hex_array(FLASH_T.ID_TAG, ID_TAG_FRAME); 
}

/** OK
 * @brief Synchronizes system runtime variables with the data loaded from Flash.
 * @details This function maps the configuration stored in FLASH_T to the active 
 * global variables used by the Timer, UWB, and Data Frame modules.
 */
static void flash_new_update_from_flash(void)
{
    TIMER_T                 = FLASH_T.TIMER;
    TIMER_INT.DEFAULT       = TIMER_T.SEND_TAG.MOTION;

    tx_tag.Src              = FLASH_T.ID_TAG;

    #if (DEVICE == ONTRAK_SIGNAL_RX)

      //HELLO

    #elif (DEVICE == VOTA_ECARD)

        m_batt.percent_ref      = FLASH_T.BATT;
        tx_tag.Data.TAG.Battery = m_batt.percent_ref;

    #endif

    UWB_CONFIG_HEX_T        = FLASH_T.UWB_CONFIG_HEX;

    convert_uint32_to_hex_array(FLASH_T.ID_TAG, ID_TAG_FRAME);  
} 

/*
======================================================

=============== FLASH HARDWARE CONTROL ===============

======================================================
*/

/** OK
 * @brief Blocks execution until all pending Flash operations are complete.
 * @return true once the Flash peripheral is no longer busy.
 */
static bool wait_ready_flash(nrf_fstorage_t const * p_fs)
{
    // Poll the fstorage busy status until the queue is empty
    while (nrf_fstorage_is_busy(p_fs)) 
    { 
        if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
        {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        else
        {
            sd_app_evt_wait();
        }
    }
    return true;
}

/** OK
 * @brief Flash storage event handler.
 * @details This callback is triggered by the SoftDevice/fstorage framework 
 */
void fstorage_evt_handler(nrf_fstorage_evt_t * p_evt)
{
    if (p_evt->result != NRF_SUCCESS) {
        printf_TRILE("\n>>> [FLASH_EVT]  : ERROR at addr=0x%08x rc=0x%08x", p_evt->addr, p_evt->result);
        return;
    }

    switch (p_evt->id) {
    case NRF_FSTORAGE_EVT_WRITE_RESULT:
        printf_TRILE("\n>>> [FLASH_EVT]  : WRITE DONE 0x%08x len=%u", p_evt->addr, p_evt->len);
        break;
    case NRF_FSTORAGE_EVT_ERASE_RESULT:
        printf_TRILE("\n>>> [FLASH_EVT]  : ERASE DONE 0x%08x pages=%u", p_evt->addr, p_evt->len);
        break;
    default:
        break;
    }
}

NRF_FSTORAGE_DEF(nrf_fstorage_t g_fstorage_cfg) =
{
    .evt_handler = fstorage_evt_handler,
    .start_addr  = 0,
    .end_addr    = 0,
};

/** OK
 * @brief Reads and validates configuration record from Flash memory.
 * @param[out] data Pointer to the RAM buffer where validated data will be copied.
 * @return true if valid data was found and copied; false otherwise.
 */
static bool flash_read_data(flash_t *data)
{
    // Safety check for NULL pointer
    if (data == NULL)  { return false; }

    /* Map pointer to the physical Flash address.
       On nRF52, Flash is memory-mapped, allowing direct pointer access. */
    flash_t *r = (flash_t *)g_fstorage_cfg.start_addr;

    // Validate data integrity (Magic Number & CRC) directly in Flash
    // Note: ensure check_valid_flash accepts (const flash_t *)
    if (!flash_check_valid(r)) 
    {
        return false; 
    }

    // Copy the validated record from Flash to the provided RAM buffer
    memcpy(data, r, sizeof(flash_t));

    return true; 
}

/** OK
 * @brief Erases the designated configuration pages in Flash memory.
 * @return true if the erase operation was successful.
 */
static bool flash_clear_data(void)
{
    // Calculate the number of pages to erase based on the configured address range.
    uint32_t pages = (g_fstorage_cfg.end_addr - g_fstorage_cfg.start_addr) / NRF_FICR->CODEPAGESIZE;
    
    // Initiate an asynchronous erase operation via the SoftDevice backend.
    // In Flash memory, bits can only be changed from 1 to 0; 
    // an erase is required to reset all bits to 1 (0xFF) before writing.
    ret_code_t rc = nrf_fstorage_erase(&g_fstorage_cfg, g_fstorage_cfg.start_addr, pages, NULL);
    if (rc != NRF_SUCCESS) 
    {
        printf_TRILE("\n>>> [FLASH_ERASE]: REQUEST FAIL: 0x%08x", rc);
        return false;
    }
    
    // Block execution until the operation is reported complete
    return wait_ready_flash(&g_fstorage_cfg);
}

/** OK
 * @brief Commits configuration data to Flash with integrity verification.
 * @param[in] p_config Pointer to the source configuration in RAM.
 * @return true if erase, write, and verification were successful.
 */
static bool flash_save_data(flash_t *data)
{
    if (data == NULL)  { return false; }

    // Initialize temporary structure and clear memory to 0x00
    // This ensures hidden padding bytes are zeroed, keeping CRC consistent
    flash_t tmp;
    memset(&tmp, 0, sizeof(flash_t)); 

    // Copy source data into the temporary structure
    memcpy(&tmp, data, sizeof(flash_t));

    // Set the Magic Number to verify initialization status
    tmp.CFG_MAGIC = FLASH_DEFAULT.CFG_MAGIC;

    // Calculate CRC16 based on the offset of the CRC field
    // offsetof(flash_t, CRC) provides the exact length of data before the CRC field
    tmp.CRC = calculate_crc16((uint8_t*)&tmp, offsetof(flash_t, CRC));
    
    // 5. Erase existing data on Flash before writing new values
    if (!flash_clear_data()) { return false; }

    // Initiate asynchronous write operation to Flash
    // sizeof(tmp) is guaranteed to be a multiple of 4 due to __attribute__((aligned(4)))
    ret_code_t err_code = nrf_fstorage_write(&g_fstorage_cfg,
                                             g_fstorage_cfg.start_addr,
                                             &tmp,
                                             sizeof(tmp),
                                             NULL);

    // Block execution until the Flash operation is reported complete
    if (err_code != NRF_SUCCESS) 
    {
        printf_TRILE("\n>>> [FLASH_WRITE]: REQUEST FAIL: 0x%08x", err_code);
        return false;
    }
  
    if (wait_ready_flash(&g_fstorage_cfg)) 
    {
        printf_TRILE("\n>>> [FLASH_WRITE]: REQUEST SUCCESSFUL\n\n");
    }

    // Final Verification (Read back and check CRC)
    flash_t verify_data;
    if (flash_read_data(&verify_data)) 
    {
        if (verify_data.CRC == tmp.CRC) {
            printf_TRILE(">>> [FLASH_WRITE]: DATA VERIFIED SUCCESSFUL\n");
            printf_TRILE(">>> [FLASH_WRITE]: SAVE DATA SUCCESSFUL\n\n");
            return true;
        }
    }

    printf_TRILE(">>> [FLASH_WRITE]: VERIFICATION FAILED!\n\n");
    return false;
}

/*
======================================================

============= INITIALIZATION & TASK LOOP =============

======================================================
*/

/**
 * @brief Initializes Flash storage and loads system configuration.
 * @return true if initialization was successful.
 */
bool flash_init(void)
{
    // Calculate Flash boundaries (Last pages of the code area)
    uint32_t page_sz = NRF_FICR -> CODEPAGESIZE;
    uint32_t code_sz = NRF_FICR -> CODESIZE;

    //g_fstorage_cfg.start_addr = page_sz * (code_sz - FLASH_CFG_PAGES);
    //g_fstorage_cfg.end_addr   = page_sz * (code_sz);

    g_fstorage_cfg.start_addr = 0x76000;
    g_fstorage_cfg.end_addr   = 0x78000;

    printf_TRILE("\n>>> [FLASH_INIT]: PAGE_SIZE = %lu - CODE_SIZE = %lu - FLASH_CFG_PAGES = %lu\n",
           page_sz, code_sz, (unsigned long)FLASH_CFG_PAGES);
    printf_TRILE(">>> [FLASH_INIT]: START_ADDR = 0x%08lX - END_ADDR = 0x%08lX\n",
           (unsigned long)g_fstorage_cfg.start_addr,
           (unsigned long)g_fstorage_cfg.end_addr);

    // --- IMPORTANT: Use nrf_fstorage_sd backend ---
    // NOTE: ble_stack_init() MUST be called BEFORE this function.
    TRILE_CHECK_ERROR(nrf_fstorage_init(&g_fstorage_cfg, &nrf_fstorage_sd, NULL), "FLASH STORAGE INIT", 1, 1);

    /**
     * Try to load configuration from Flash with a retry mechanism.
     * If all attempts fail, revert to factory default settings.
    **/
    uint8_t retry = 3;

    while (retry > 0) {
        if (flash_read_data(&FLASH_T)) 
        {
            break; // Exit loop immediately on success
        }
    
        retry--;
        printf_TRILE("\n>>> [FLASH_INIT]: READ FAILED, RETRYING... (%d ATTEMPTS LEFT) <<<\n", retry);
        nrf_delay_ms(1000); // Short delay to allow voltage/hardware to stabilize
    }

    if(retry == 0)
    {
        // All retries failed - data is likely corrupted or not initialized
        printf_TRILE(">>> [FLASH_INIT]: STORAGE READ ERROR: DATA CORRUPTED OR UNINITIALIZED <<<\n");
        printf_TRILE(">>> [FLASH_INIT]: FALLING BACK TO DEFAULT CONFIGURATION <<<\n");

        // Load factory defaults into the runtime buffer
        flash_default_update();
        flash_save_data(&FLASH_T);
    }
    else 
    {
        printf_TRILE(">>> [FLASH_INIT]: STORAGE CONFIG LOADED SUCCESSFULLY <<<\n");
    }

    printf_TRILE("\n>>> [FLASH_INIT]: SIZE OF FLASH_T = %u bytes <<<\n", sizeof(flash_t));
    while (sizeof(flash_t) % 4 != 0) 
    {
        printf_TRILE(">>> [FLASH_INIT]: WARNING: SIZE OF FLASH_T IS NOT ALIGNED TO 4 BYTES! <<<\n");
        printf_TRILE(">>> [FLASH_INIT]: SIZE OF FLASH_T = %u bytes <<<\n\n", sizeof(flash_t));
        nrf_delay_ms(1000);
    }

    // Apply loaded configuration to runtime variables
    flash_new_update_from_flash();
   
    return true;
}

void flash_loop_task(void)
{
    if(flag.flash.update)
    { 
        if(flag.ble.sys_config_default)
        {
            flash_default_update();
            FLASH_T.ID_TAG = tx_tag.Src;
            flash_new_update_from_flash();
        }
        else
        {
            flash_new_update_from_system();
        }

        if(flash_save_data(&FLASH_T)) 
        {
            flag.flash.update           = false;
            flag.ble.sys_config_default = false;
        }
    }
}