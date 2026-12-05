// src/af_store.cpp  
// ============================================================================  
// af_store.cpp — банки настроек во flash (Core 0)  
//  
// Хранилище — последний сектор flash (4 КБ), тот же, что использует
// EEPROM-эмуляция ядра Philhower. Чтение — напрямую из XIP в s_sector_img,
// запись — напрямую flash_range_erase/flash_range_program из RAM-функции
// do_flash_write. Схема окна (баг 4, все условия обязательны):
//   af_store_core1_park → af_usb_set_muted(true)  
//   → af_set_clk_nominal (125 МГц) → af_capture_pause → af_pwm off    
//   → IRQ-off → do_flash_write → flash_flush_cache → IRQ-on    
//   → af_capture_resume → af_usb_set_muted(false)    
//   → af_set_clk (320 МГц) → af_pwm restore → af_store_core1_unpark  
// af_pwm off — глушение выхода: без него на границах окна слышен щелчок.      
// USB-мьют: poll пишет нули (fade-out/in в af_usb). Промывка poll'ами      
// убрана — tight-loop с блокирующим usb_out.write() вешал ftest,      
// когда хост приостанавливал чтение UAC-стрима. В окно уходит      
// хвост живого звука из буфера AudioTools (~46 мс) — принято.       
//  
// Раскладка сектора:  
//   [0..1]   magic 'A','F'    
//   [2]      версия формата    
//   [3]      last-bank: номер последнего 'save N' (1..7), 0xFF = нет.  
//            При boot af_store_init применяет его через af_store_load.  
//   [4..]    7 записей по sizeof(af_bank_rec_t)      
//   [0x800]  CW.TXT: 'C','W',ver,crc + 4 строки по 256 Б + 4 Б мод      
//            (сообщения магнитофона/маяка, ver 2)      
//  
// Запись — по 'save x' / 'banks clr' и один раз при старте, если сектор    
// пустой/чужой: af_store_init заполняет образ дефолтами и ставит флаг,    
// af_store_poll пишет их во flash из loop() (в boot-пути запись висла).    
// Чтение — по 'load x', при смене кода на GP2..GP4 и при старте    
// (af_gpio_ctl_init -> apply_bank -> af_store_load).    
// Дефолты — единая таблица af_store_fill_defaults (все поля af_bank_t).    
// ============================================================================  
#include <Arduino.h>  
#include "af_store.h"  
#include "af_config.h"  
#include "af_dsp.h"  
#include "af_tx.h"  
#include "af_voice.h"
#include "af_led.h"
#include "af_capture.h"               // af_capture_pause/resume — DMA-окно
#include "af_pwm.h"                   // af_pwm_set_enabled — глушение выхода на окно
#include "af_usb.h"                   // af_usb_set_muted/poll — тишина в USB на окно
#include "af_gpio_ctl.h"              // af_gpio_set_bank_code — stats 'bank=' при автозагрузке
#include "af_fm.h"                    // af_fm_request_sync — перерендер SET.TXT   
#include "modes/cw_rx.h"              // cwdec_wpm/sql/set_wpm/set_sql — банк декодера
#include "modes/rtty_rx.h"            // rttydec_set_*/rttydec_*_en — поля rtty_* банка
  
#include "pico/stdlib.h"
#include "hardware/flash.h"  
#include "pico/flash.h"  
#include "pico/multicore.h"

#define AF_STORE_MAGIC0   'A'    
#define AF_STORE_MAGIC1   'F'    

// Смещение сектора банков от начала flash — последний сектор чипа.  
// Активный вариант: от PICO_FLASH_SIZE_BYTES (совпадает с сектором  
// EEPROM-эмуляции ядра Philhower). ВНИМАНИЕ: при сборке под 4 МБ  
// адрес уедет на 0x3FF000 — на 2-МБ плате это за пределами чипа.  
// Альтернатива — фиксированный 0x1FF000 (закомментирован).  
// #define AF_FLASH_OFF      0x1FF000u    
#define AF_FLASH_OFF  (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)   

// Кооперативная парковка Core 1: idleOtherCore не работает, т.к. loop1  
// не возвращается в Arduino-обёртку и не обрабатывает FIFO-handshake.  
static volatile bool g_park_req = false;  
static volatile bool g_parked   = false;  
  
// Вызывается с Core 1 из core1_main (перед af_dsp_poll). Вся функция в RAM — во время    
// erase/program flash недоступен, spin-цикл обязан быть не во flash.  
void __not_in_flash_func(af_store_core1_park_poll)(void) {    
    if (!g_park_req) return;    
    uint32_t irq = save_and_disable_interrupts();  // IRQ Core 1 off —    
                                                   // ISR лежит во flash    
    g_parked = true;    
    __dmb();    
    while (g_park_req) { /* spin в RAM, без IRQ */ }    
    g_parked = false;    
    restore_interrupts(irq);    
}
  
// Экспорт для af_rec: припарковать Core 1 перед flash-операцией.    
// Возвращает false по таймауту — Core 1 продолжает работать.    
bool af_store_core1_park(uint32_t timeout_ms) {    
    g_park_req = true;    
    __dmb();    
    uint32_t t0 = millis();    
    while (!g_parked) {    
        if (millis() - t0 > timeout_ms) { g_park_req = false; return false; }    
    }    
    return true;    
}    
  
// Отпустить Core 1 — spin в af_store_core1_park_poll завершится,    
// Core 1 вернётся в af_dsp_poll.    
void af_store_core1_unpark(void) {    
    g_park_req = false;    
    __dmb();    
}    
  
#pragma pack(push, 1)  
struct af_bank_rec_t {  
    af_bank_t d;  
    uint8_t   crc;        // XOR всех байт d; пустая ячейка = вся запись 0xFF  
};  
#pragma pack(pop)  
  
// Образ всего сектора — читаем, патчим, пишем целиком.    
static uint8_t s_sector_img[FLASH_SECTOR_SIZE];    
  
// Флаг отложенной записи дефолтов через af_store_poll (не в init:      
// там запись висла). Ставится, когда сектор пустой/чужой.      
static bool s_need_defaults = false;          
  
// Флаг отложенной записи дефолтных CW-вызовов — ставится, когда      
// CW-блок в секторе пустой/битый (чистая плата, стёртый сектор).      
static bool s_need_cw_save = false;           
  
static uint8_t crc8(const void* p, size_t n) {  
    const uint8_t* b = (const uint8_t*)p;  
    uint8_t c = 0;  
    for (size_t i = 0; i < n; i++) c ^= b[i];  
    return c;  
}  
  
static int rec_addr(uint8_t idx) {           // idx = 1..7  
    return 4 + (idx - 1) * (int)sizeof(af_bank_rec_t);  
}  

#define AF_CW_OFF   0x800u          // область CW.TXT в секторе банков      
#define AF_CW_VER   2               // ver 2: + af_cw_mode[4] после текстов      
    
char    af_cw_msgs[AF_CW_MSGS][AF_CW_MSG_LEN];      
uint8_t af_cw_mode[AF_CW_MSGS];     // AF_CW_MODE_* — мода каждого слота      

// Forward: RAM-функция записи сектора, определена ниже.  
static void __not_in_flash_func(do_flash_write)(void* param);  

void af_store_cw_init(void) {        
    const uint8_t* m = &s_sector_img[AF_CW_OFF];        
    // Блок ver 2: 'C','W',ver,crc + msgs[4][256] + mode[4].        
    // crc считается по данным (msgs + mode), заголовок не входит.        
    if (m[0] == 'C' && m[1] == 'W' && m[2] == AF_CW_VER &&        
        m[3] == crc8(m + 4, AF_CW_MSGS * AF_CW_MSG_LEN + AF_CW_MSGS)) {        
        memcpy(af_cw_msgs, m + 4, AF_CW_MSGS * AF_CW_MSG_LEN);        
        memcpy(af_cw_mode, m + 4 + AF_CW_MSGS * AF_CW_MSG_LEN, AF_CW_MSGS);        
    } else {          
        // Чистая плата / битый блок / старый ver: демонстрационные слоты          
        // из AF_CW_DEFAULTS (CW + RTTY + JTTY + NULL).          
        // af_store_poll зафиксирует их во flash (запись из init висла).          
        memset(af_cw_msgs, 0, sizeof(af_cw_msgs));          
        memset(af_cw_mode, 0, sizeof(af_cw_mode));          
        for (uint8_t i = 0; i < AF_CW_MSGS; i++) {          
            af_cw_mode[i] = AF_CW_DEFAULTS[i].mode;          
            if (AF_CW_DEFAULTS[i].text[0])          
                strncpy(af_cw_msgs[i], AF_CW_DEFAULTS[i].text, AF_CW_MSG_LEN - 1);          
        }          
        s_need_cw_save = true;          
    }          
    for (uint8_t i = 0; i < AF_CW_MSGS; i++) {        
        af_cw_msgs[i][AF_CW_MSG_LEN - 1] = '\0';     // страховка от мусора        
        if (af_cw_mode[i] > AF_CW_MODE_JTTY)         // страховка от мусора в моде        
            af_cw_mode[i] = AF_CW_MODE_NULL;        
    }        
}        

bool af_store_cw_save(void) {    
    memcpy(s_sector_img, (const void*)(XIP_BASE + AF_FLASH_OFF), sizeof(s_sector_img));    
    uint8_t* m = &s_sector_img[AF_CW_OFF];      
    m[0] = 'C'; m[1] = 'W'; m[2] = AF_CW_VER;      
    memcpy(m + 4, af_cw_msgs, AF_CW_MSGS * AF_CW_MSG_LEN);      
    memcpy(m + 4 + AF_CW_MSGS * AF_CW_MSG_LEN, af_cw_mode, AF_CW_MSGS);      
    m[3] = crc8(m + 4, AF_CW_MSGS * AF_CW_MSG_LEN + AF_CW_MSGS);      
  
    if (!af_store_core1_park(5000)) {    
        Serial.println("# cw msg: park TIMEOUT — abort");    
        return false;    
    }    
    af_usb_set_muted(true);    
    af_set_clk_nominal();    
    af_capture_pause();    
    const bool pwm_was = af_pwm_is_enabled();    
    if (pwm_was) af_pwm_set_enabled(false);    
    uint32_t ints = save_and_disable_interrupts();    
    do_flash_write(NULL);    
    flash_flush_cache();    
    restore_interrupts(ints);    
    af_capture_resume();    
    af_dsp_reset_state();    
    af_usb_set_muted(false);    
    af_set_clk();    
    if (pwm_was) af_pwm_set_enabled(true);    
    af_store_core1_unpark();    
    af_fm_request_sync();    
    return true;    
}    

// ---------------------------------------------------------------------------    
// Запись сектора во flash. Вызывается напрямую под IRQ-off из    
// af_store_save/af_store_write_all (flash_safe_execute не используется —    
// rc=-4 при припаркованной Core 1, см. BUGS.MD баг 1).    
// ---------------------------------------------------------------------------    
// Вся функция в RAM: во время erase/program XIP недоступен,    
// вызов из flash-кода = зависание Core 0.    
static void __not_in_flash_func(do_flash_write)(void* param) {    
    (void)param;    
    flash_range_erase(AF_FLASH_OFF, FLASH_SECTOR_SIZE);    
    flash_range_program(AF_FLASH_OFF, s_sector_img, FLASH_SECTOR_SIZE);    
}    
  
// ---------------------------------------------------------------------------  
// API  
// ---------------------------------------------------------------------------  
void af_store_init(void) {      
    // Читаем НАШ сектор напрямую из XIP — не через EEPROM.    
    memcpy(s_sector_img, (const void*)(XIP_BASE + AF_FLASH_OFF), FLASH_SECTOR_SIZE);    
    
    // Диагностика: что лежит в секторе и куда смотрим.    
    Serial.printf("# store: off=0x%x img=%02x %02x %02x %02x | rec[1]=%02x %02x\n",    
        (unsigned)AF_FLASH_OFF,    
        s_sector_img[0], s_sector_img[1], s_sector_img[2], s_sector_img[3],    
        s_sector_img[rec_addr(1)], s_sector_img[rec_addr(1) + 1]);    
    Serial.printf("# store: PICO_FLASH_SIZE_BYTES=0x%x\n",    
        (unsigned)PICO_FLASH_SIZE_BYTES);    
    
    if (s_sector_img[0] != AF_STORE_MAGIC0 ||          
        s_sector_img[1] != AF_STORE_MAGIC1 ||          
        s_sector_img[2] != AF_STORE_VER) {          
        // Сектор пустой/чужой: заполняем образ дефолтами и ставим        
        // флаг — af_store_poll запишет их во flash из loop()        
        // (в boot-пути запись висла, см. BUGS.MD).        
        af_bank_t def[AF_STORE_BANKS];        
        af_store_fill_defaults(def);        
        s_sector_img[0] = AF_STORE_MAGIC0;        
        s_sector_img[1] = AF_STORE_MAGIC1;        
        s_sector_img[2] = AF_STORE_VER;        
        s_sector_img[3] = 0xFF;        
        for (uint8_t i = 1; i <= AF_STORE_BANKS; i++) {          
            af_bank_rec_t r;          
            r.d = def[i - 1];          
            r.crc = crc8(&r.d, sizeof(r.d));          
            memcpy(&s_sector_img[rec_addr(i)], &r, sizeof(r));          
        }          
        s_need_defaults = true;              
        // Применить дефолтный банк 1 к тракту сразу — иначе до первого    
        // load/пинов DSP работает на статических инициализаторах    
        // (gain x1, rxeq/rxshelf on), а не на дефолтах таблицы.    
        // af_store_load читает из s_sector_img — он уже заполнен.    
        if (af_store_load(1)) {    
            af_gpio_set_bank_code(1);   // stats 'bank=' = дефолтный банк    
            Serial.println("[STORE] sector blank/foreign — defaults applied (bank 1)");    
        } else {    
            Serial.println("[STORE] sector blank/foreign — defaults pending");    
        }             
    } else {      
        s_need_defaults = false;      
        // Автозагрузка последнего сохранённого банка (байт [3]).    
        // Пины GP2..GP4 применят свой банк позже в af_gpio_ctl_init —    
        // приоритет у пинов.    
        const uint8_t last = s_sector_img[3];      
        if (last >= 1 && last <= AF_STORE_BANKS) {      
            if (af_store_load(last)) {      
                af_gpio_set_bank_code(last);   // stats 'bank=' = автозагруженный    
                Serial.printf("[STORE] autoload bank %u\n", (unsigned)last);      
            } else {      
                Serial.printf("[STORE] autoload bank %u: bad crc — skipped\n",      
                              (unsigned)last);      
            }      
        }  
    }  
    af_store_cw_init();   // всегда: при пустом/чужом секторе CW-область    
                          // тоже надо прочитать (или обнулить по crc)    
}      
  
bool af_store_read(uint8_t idx, af_bank_t* out) {    
    if (idx < 1 || idx > AF_STORE_BANKS) return false;    
    // Читаем из s_sector_img — образ сектора AF_FLASH_OFF, заполнен      
    // af_store_init напрямую из XIP (EEPROM.get не используем —      
    // читаем свой сектор явно, без зависимости от эмуляции).      
    af_bank_rec_t r;      
    memcpy(&r, &s_sector_img[rec_addr(idx)], sizeof(r));      
    // Пустая ячейка = ВСЯ запись 0xFF (стёртый flash). Проверять только      
    // crc == 0xFF нельзя: валидная запись может иметь crc = 0xFF      
    // (XOR данных), и тогда она ошибочно читалась как пустая — банк 5.      
    bool all_ff = true;      
    for (size_t i = 0; i < sizeof(r); i++) {      
        if (((const uint8_t*)&r)[i] != 0xFF) { all_ff = false; break; }      
    }      
    if (all_ff) return false;                              // пустая      
    if (r.crc != crc8(&r.d, sizeof(r.d))) return false;    // битая      
    *out = r.d;      
    return true;      
}  
  
// Снимок текущих настроек DSP в af_bank_t (полный снимок RX+TX).    
// Используется af_store_save и таблицей banks (столбец "cur").    
void af_store_snapshot(af_bank_t* out) {    
    // RX      
    out->lo_hz    = (uint16_t)af_dsp_band_lo_hz();      
    out->hi_hz    = (uint16_t)af_dsp_band_hi_hz();      
    out->cw_on    = af_dsp_cw_on() ? 1 : 0;      
    out->cw_f0    = (uint16_t)af_dsp_cw_freq();      
    out->cw_bw    = (uint16_t)af_dsp_cw_bw();      
    out->cw_noise = (uint16_t)af_dsp_cw_noise();      
    out->cwdec_on    = af_dsp_cwdec_on() ? 1 : 0;        
    out->cw_wpm      = cwdec_wpm();        
    out->cw_sql_x100 = (uint32_t)(cwdec_sql() * 100.0f + 0.5f);          
    out->rtty_on       = af_dsp_rtty_on() ? 1 : 0;  
    out->rtty_scan     = rttydec_scan_en() ? 1 : 0;  
    out->rtty_rsid     = rttydec_rsid_en() ? 1 : 0;  
    out->rtty_rev      = rttydec_rev() ? 1 : 0;    
    out->rtty_dbg      = rttydec_dbg_en() ? 1 : 0;    
    out->rtty_ctr      = 0;   // центр не персистентен — при load всегда авто-захват    
    out->rtty_sql_x100 = (uint32_t)(rttydec_sql() * 100.0f + 0.5f);    
    out->agc_on   = af_dsp_agc_on() ? 1 : 0;        
    out->gain_pct = (uint32_t)(af_dsp_gain() * 256.0f + 0.5f);
    out->voice_vol = af_voice_volume();    
    out->agc_ref      = (uint16_t)af_dsp_agcref();      
    out->agc_max_x100 = (uint32_t)(af_dsp_agcmax() * 100.0f + 0.5f);          
    out->agc_min_x100 = (uint32_t)(af_dsp_agcmin() * 100.0f + 0.5f);  
    out->cw_agc_max_x100 = (uint32_t)(af_dsp_cw_agcmax() * 100.0f + 0.5f);  
    out->lim_ceil     = (uint16_t)af_dsp_limceil();      
    out->nr_depth     = (uint16_t)af_dsp_nrdepth();      
    out->nr_makeup    = (uint32_t)af_dsp_nrmakeup();      
    out->nt_mu        = (uint16_t)af_dsp_ntmu();  
    out->nr_mu        = (uint16_t)af_dsp_nrmu();  
    out->rx_pres_on   = af_dsp_rxpres_on() ? 1 : 0;    
    out->rx_presmax   = (uint16_t)af_dsp_rxpresmax();    
    out->rx_pres_freq = (uint16_t)af_dsp_rxpresf();    
    out->rx_pres_q    = (uint16_t)af_dsp_rxpresq();    
    out->nb_on        = af_dsp_nb_on() ? 1 : 0;      
    out->nb_thr_x10   = (uint16_t)af_dsp_nbthr();      
    out->rx_shelf_db   = (uint16_t)af_dsp_rxshelf();      
    out->rx_shelf_freq = (uint16_t)af_dsp_rxshelff();      
    out->rx_shelf_q    = (uint16_t)af_dsp_rxshelfq();      
    out->rx_exc_on     = af_dsp_rxexc_on() ? 1 : 0;          
    out->rx_exc_mix    = (uint16_t)af_dsp_rxexcmix();          
    out->rxband_on     = af_dsp_rxband_on() ? 1 : 0;    
    // Пост-фильтр на выходе — свои границы band2, независимые от band.  
    out->lo2_hz        = (uint16_t)af_dsp_band2_lo_hz();  
    out->hi2_hz        = (uint16_t)af_dsp_band2_hi_hz();  
    out->band2_on      = af_dsp_rxband2_on() ? 1 : 0;  
    out->rxeq_on       = af_dsp_rxeq_on() ? 1 : 0;    
    out->rxshelf_on    = af_dsp_rxshelf_on() ? 1 : 0;  
    // RX EQ (3-полосный, дБx10 + Гц)      
    out->rxeq_lo_db  = (int16_t)af_dsp_rxeq(0);    
    out->rxeq_mid_db = (int16_t)af_dsp_rxeq(1);    
    out->rxeq_hi_db  = (int16_t)af_dsp_rxeq(2);    
    out->rxeq_lo_f   = (uint16_t)af_dsp_rxeqf(0);    
    out->rxeq_mid_f  = (uint16_t)af_dsp_rxeqf(1);    
    out->rxeq_hi_f   = (uint16_t)af_dsp_rxeqf(2);    
    // TX        
    out->tx_lo_hz      = (uint16_t)af_tx_lo_hz();        
    out->tx_hi_hz      = (uint16_t)af_tx_hi_hz();        
    out->tx_ratio_x10  = (uint16_t)af_tx_ratio();      
    out->tx_clip       = (uint16_t)af_tx_clip();      
    out->tx_agc_target = (uint16_t)af_tx_agc();      
    out->tx_agc_max_x10= (uint16_t)af_tx_agcmax();      
    out->tx_gate_thr   = (uint16_t)af_tx_gate();      
    out->tx_gate_hold_ms  = (uint16_t)af_tx_gatehold();      
    out->tx_gate_hyst_x10 = (uint8_t)af_tx_gatehyst();      
    out->tx_gfloor     = (uint16_t)af_tx_gfloor();      
    out->tx_ap_on      = af_tx_ap() ? 1 : 0;      
    out->tx_softclip   = af_tx_softclip() ? 1 : 0;      
    out->tx_2band_on   = af_tx_2band() ? 1 : 0;      
    out->tx_split_hz   = (uint16_t)af_tx_split();      
    out->tx_lr2_on     = af_tx_lr2() ? 1 : 0;      
    out->tx_comp_thr    = (uint16_t)af_tx_compthr();      
    out->tx_comp_thr_lo = (uint16_t)af_tx_compthrlo();      
    out->tx_comp_thr_hi = (uint16_t)af_tx_compthrhi();      
    out->tx_duck_on    = af_tx_duck() ? 1 : 0;      
    out->tx_duckmax    = (uint16_t)af_tx_duckmax();      
    out->tx_intel_on   = af_tx_intel() ? 1 : 0;      
    out->tx_intel_tgt   = (uint16_t)af_tx_inteltgt();      
    out->tx_intel_cut   = (uint16_t)af_tx_intelcut();      
    out->tx_intel_boost = (uint16_t)af_tx_intelboost();      
    out->tx_pres_on    = af_tx_pres() ? 1 : 0;      
    out->tx_presmax    = (uint16_t)af_tx_presmax();      
    out->tx_pres_freq  = (uint16_t)af_tx_presfreq();      
    out->tx_pres_q     = (uint16_t)af_tx_presq();      
    out->tx_shelf_db   = (uint16_t)af_tx_shelf();      
    out->tx_shelf_freq = (uint16_t)af_tx_shelffreq();      
    out->tx_shelf_q    = (uint16_t)af_tx_shelfq();      
    out->tx_exc_on     = af_tx_exc() ? 1 : 0;      
    out->tx_excmix     = (uint16_t)af_tx_excmix();      
    out->tx_notch_on   = af_tx_notch() ? 1 : 0;        
    out->tx_notch1_hz  = (uint16_t)af_tx_notch1();          
    out->tx_notch2_hz  = (uint16_t)af_tx_notch2();          
    out->txband_on     = af_tx_band_on() ? 1 : 0;  
    out->txeq_on       = af_tx_txeq_on() ? 1 : 0;  
    out->txagc_on      = af_tx_agc_on() ? 1 : 0;  
    out->txgate_on     = af_tx_gate_on() ? 1 : 0;  
    out->txcomp_on     = af_tx_comp_on() ? 1 : 0;  
    out->txclip_on     = af_tx_clip_on() ? 1 : 0;  
    out->txshelf_on    = af_tx_shelf_on() ? 1 : 0;  
    // TX EQ (3-полосный, дБx10 + Гц)      
    out->txeq_lo_db  = (int16_t)af_tx_txeq(0);    
    out->txeq_mid_db = (int16_t)af_tx_txeq(1);    
    out->txeq_hi_db  = (int16_t)af_tx_txeq(2);    
    out->txeq_lo_f   = (uint16_t)af_tx_txeqf(0);      
    out->txeq_mid_f  = (uint16_t)af_tx_txeqf(1);      
    out->txeq_hi_f   = (uint16_t)af_tx_txeqf(2);      
    // Ключ: режим педали (0=off 1=iambicA 2=iambicB 3=straight)    
    out->key_mode    = af_gpio_key_mode();    
}        
    
bool af_store_save(uint8_t idx) {    
    if (idx < 1 || idx > AF_STORE_BANKS) return false;    
    
    af_bank_rec_t r;      
    af_store_snapshot(&r.d);          // текущие настройки -> запись    
    r.crc = crc8(&r.d, sizeof(r.d));      
  
    // Читаем текущий сектор из flash напрямую (XIP), патчим запись.    
    memcpy(s_sector_img, (const void*)(XIP_BASE + AF_FLASH_OFF), sizeof(s_sector_img));    
    // Гарантируем заголовок: если сектор был пустой/чужой, без magic    
    // af_store_init при следующем boot сотрёт образ — банк потеряется.    
    s_sector_img[0] = AF_STORE_MAGIC0;      
    s_sector_img[1] = AF_STORE_MAGIC1;      
    s_sector_img[2] = AF_STORE_VER;      
    s_sector_img[3] = idx;              // last-bank: автозагрузка при boot  
    memcpy(s_sector_img + rec_addr(idx), &r, sizeof(r));         

    if (!af_store_core1_park(5000)) {    
        Serial.println("# save: park TIMEOUT — abort");    
        return false;    
    }    
    
    af_usb_set_muted(true);             // USB -> тишина (fade-out в poll)
    af_set_clk_nominal();               // 125 МГц на окно — обязательно,
                                        // на 250 МГц erase/program виснет
    af_capture_pause();                 // DMA-окно: ADC+DMA стоп до XIP-off
    const bool pwm_was = af_pwm_is_enabled();   // запомнить состояние выхода
    if (pwm_was) af_pwm_set_enabled(false);     // глушим — иначе щелчок на окне
    uint32_t ints = save_and_disable_interrupts();
    do_flash_write(NULL);               // RAM: erase+program, XIP off
    flash_flush_cache();                // ДО restore_interrupts: иначе pending
                                        // DMA IRQ прыгнет в ISR на протухшем
                                        // XIP-кэше -> вис
    restore_interrupts(ints);
    af_capture_resume();                // рестарт цепочки A->B->A  
    af_dsp_reset_state();               // сброс dc_est/FIR/NT/NR/АРУ на Core 1 —    
                                        // иначе протухшие буферы дают гребёнку    
    af_usb_reset_state();               // Фарроу/bq_af/primed — иначе стык через    
                                        // 45-мс разрыв и раскачка rs_step    
    af_usb_set_muted(false);            // USB -> звук (fade-in, если предусмотрен)    
    af_set_clk();                       // возврат на 320 МГц — обязательно,    
                                        // иначе следующий save входит в окно
                                        // на 125 МГц в нештатном состоянии
    if (pwm_was) af_pwm_set_enabled(true);      // вернуть выход (мягкий рестарт  
                                              // через duty_ready в af_pwm_poll)  
    af_store_core1_unpark();  
    af_fm_request_sync();               // банк изменился — SET.TXT перерендерить  
    return true;  
}  
  
bool af_store_load(uint8_t idx) {  
    af_bank_t b;  
    if (!af_store_read(idx, &b)) return false;  
  
    // Порядок важен: сначала CW-параметры и флаг (при cw on полоса    
    // подтянется к f0±250), затем полоса — при cw off она встанет как    
    // сохранённая, при cw on set_band отклонится и сработает follow.    
    af_dsp_set_cw_freq(b.cw_f0);      
    af_dsp_set_cw_bw(b.cw_bw);      
    af_dsp_set_cw_noise(b.cw_noise);    
    // CW-декодер: wpm/sql до set_cw — при cw on идёт cwdec_init(cw_f0),    
    // который читает cw_wpm для стартового dot_samples.    
    cwdec_set_wpm(b.cw_wpm);      
    cwdec_set_sql((float)b.cw_sql_x100 / 100.0f);      
    af_dsp_set_cwdec(b.cwdec_on != 0);      
    // RTTY-декодер: параметры до флага on — декодер стартует с уже  
    // загруженными scan/rsid/rev/sql, а не со старыми.  
    rttydec_set_scan(b.rtty_scan != 0);  
    rttydec_set_rsid(b.rtty_rsid != 0);  
    rttydec_set_rev(b.rtty_rev != 0);    
    rttydec_set_dbg(b.rtty_dbg != 0);    
    rttydec_set_sql((float)b.rtty_sql_x100 / 100.0f);    
    if (b.rtty_ctr) rttydec_set_center((float)b.rtty_ctr);  
    af_dsp_set_rtty(b.rtty_on != 0);  
    af_dsp_set_agc(b.agc_on != 0);        
    af_dsp_set_gain((float)b.gain_pct / 256.0f);  
    af_voice_set_volume(b.voice_vol);  
    af_dsp_set_cw(b.cw_on != 0);    
    if (!b.cw_on) af_dsp_set_band(b.lo_hz, b.hi_hz);    
    // RX: АРУ/лимитер/NR-параметры (on/off NT/NR/rxnotch не трогаем —    
    // они включаются по обстановке с GP5/GP6 и консоли).    
    af_dsp_set_agcref((int32_t)b.agc_ref);    
    af_dsp_set_agcmax((float)b.agc_max_x100 / 100.0f);      
    af_dsp_set_agcmin((float)b.agc_min_x100 / 100.0f);      
    af_dsp_set_cw_agcmax((float)b.cw_agc_max_x100 / 100.0f);   // потолок АРУ ТЛГ  
    af_dsp_set_limceil((int32_t)b.lim_ceil);    
    af_dsp_set_nrdepth((int32_t)b.nr_depth);    
    af_dsp_set_nrmakeup((int32_t)b.nr_makeup);    
    af_dsp_set_ntmu((int32_t)b.nt_mu);  
    af_dsp_set_nrmu((int32_t)b.nr_mu);  
    // RX presence: параметры до флага on — при включении блок  
    // стартует с уже загруженными f/q/max, а не со старыми.  
    af_dsp_set_rxpresmax((int32_t)b.rx_presmax);    
    af_dsp_set_rxpresf((uint32_t)b.rx_pres_freq);    
    af_dsp_set_rxpresq((uint32_t)b.rx_pres_q);    
    af_dsp_set_rxpres(b.rx_pres_on != 0);    
    // Noise blanker: порог до флага on — блок стартует с загруженным thr.      
    af_dsp_set_nbthr((int32_t)b.nb_thr_x10);      
    af_dsp_set_nb(b.nb_on != 0);      
    // RX shelf/exciter: параметры до флага on — пересчёт биквадов    
    // идёт в сеттерах freq/q/db, блок стартует с загруженными.    
    af_dsp_set_rxshelff((uint32_t)b.rx_shelf_freq);      
    af_dsp_set_rxshelfq((uint32_t)b.rx_shelf_q);      
    af_dsp_set_rxshelf((int32_t)b.rx_shelf_db);       // после freq/q — пересчёт    
    af_dsp_set_rxexcmix((int32_t)b.rx_exc_mix);          
    af_dsp_set_rxexc(b.rx_exc_on != 0);          
    af_dsp_set_rxband(b.rxband_on != 0);    
    // Пост-фильтр: границы до флага on — тапы пересчитаются в set_band2,  
    // фильтр стартует с загруженной полосой, а не со старой.  
    af_dsp_set_band2(b.lo2_hz, b.hi2_hz);  
    af_dsp_set_rxband2(b.band2_on != 0);  
    af_dsp_set_rxeq_on(b.rxeq_on != 0);    
    af_dsp_set_rxshelf_on(b.rxshelf_on != 0);  
    // RX EQ: частоты до gain — пересчёт биквадов идёт в сеттерах,      
    // блок стартует с загруженными f/db.    
    af_dsp_set_rxeqf(0, b.rxeq_lo_f);    
    af_dsp_set_rxeqf(1, b.rxeq_mid_f);    
    af_dsp_set_rxeqf(2, b.rxeq_hi_f);    
    af_dsp_set_rxeq(0, b.rxeq_lo_db);    
    af_dsp_set_rxeq(1, b.rxeq_mid_db);    
    af_dsp_set_rxeq(2, b.rxeq_hi_db);    
    // TX: весь тракт. Порядок — как в tx_apply_profile: сначала         
    // параметры, от которых зависят пересчёты (split, presfreq/q,    
    // shelffreq/q, notchf), затем on/off и уровни.    
    af_tx_set_band(b.tx_lo_hz, b.tx_hi_hz);    
    af_tx_set_ratio(b.tx_ratio_x10);    
    af_tx_set_clip(b.tx_clip);    
    af_tx_set_agc(b.tx_agc_target);    
    af_tx_set_agcmax(b.tx_agc_max_x10);    
    af_tx_set_gate(b.tx_gate_thr);    
    af_tx_set_gatehold(b.tx_gate_hold_ms);    
    af_tx_set_gatehyst(b.tx_gate_hyst_x10);    
    af_tx_set_gfloor(b.tx_gfloor);    
    af_tx_set_ap(b.tx_ap_on != 0);    
    af_tx_set_softclip(b.tx_softclip != 0);    
    af_tx_set_2band(b.tx_2band_on != 0);    
    af_tx_set_split(b.tx_split_hz);    
    af_tx_set_lr2(b.tx_lr2_on != 0);    
    af_tx_set_compthr((int32_t)b.tx_comp_thr);    
    af_tx_set_compthrlo((int32_t)b.tx_comp_thr_lo);    
    af_tx_set_compthrhi((int32_t)b.tx_comp_thr_hi);    
    af_tx_set_duck(b.tx_duck_on != 0);    
    af_tx_set_duckmax(b.tx_duckmax);    
    af_tx_set_intel(b.tx_intel_on != 0);    
    af_tx_set_inteltgt((int32_t)b.tx_intel_tgt);    
    af_tx_set_intelcut((int32_t)b.tx_intel_cut);    
    af_tx_set_intelboost((int32_t)b.tx_intel_boost);    
    af_tx_set_pres(b.tx_pres_on != 0);    
    af_tx_set_presmax(b.tx_presmax);    
    af_tx_set_presfreq(b.tx_pres_freq);    
    af_tx_set_presq(b.tx_pres_q);    
    af_tx_set_shelffreq(b.tx_shelf_freq);    
    af_tx_set_shelfq(b.tx_shelf_q);    
    af_tx_set_shelf(b.tx_shelf_db);       // после freq/q — пересчёт биквада    
    af_tx_set_exc(b.tx_exc_on != 0);    
    af_tx_set_excmix(b.tx_excmix);    
    af_tx_set_notch(b.tx_notch_on != 0);        
    af_tx_set_notchf(b.tx_notch1_hz, b.tx_notch2_hz);        
    // Bypass-флаги блоков — после параметров, чтобы блок стартовал  
    // с уже загруженными настройками.  
    af_tx_set_band_on(b.txband_on != 0);  
    af_tx_set_txeq_on(b.txeq_on != 0);  
    af_tx_set_agc_on(b.txagc_on != 0);  
    af_tx_set_gate_on(b.txgate_on != 0);  
    af_tx_set_comp_on(b.txcomp_on != 0);  
    af_tx_set_clip_on(b.txclip_on != 0);  
    af_tx_set_shelf_on(b.txshelf_on != 0);  
    // TX EQ: частоты до gain — как в RX.      
    af_tx_set_txeqf(0, b.txeq_lo_f);    
    af_tx_set_txeqf(1, b.txeq_mid_f);    
    af_tx_set_txeqf(2, b.txeq_hi_f);    
    af_tx_set_txeq(0, b.txeq_lo_db);      
    af_tx_set_txeq(1, b.txeq_mid_db);      
    af_tx_set_txeq(2, b.txeq_hi_db);      
    // Ключ: режим педали — последним, чтобы не зависеть от порядка TX-блоков    
    af_gpio_key_mode(b.key_mode);    
    return true;        
}    

void af_store_write_all(const af_bank_t banks[AF_STORE_BANKS]) {  
    // Читаем текущий сектор, патчим все записи, пишем целиком.  
    memcpy(s_sector_img, (const void*)(XIP_BASE + AF_FLASH_OFF), FLASH_SECTOR_SIZE);  
  
    s_sector_img[0] = 'A';  
    s_sector_img[1] = 'F';  
    s_sector_img[2] = AF_STORE_VER;  
    s_sector_img[3] = 0xFF;  
  
    for (uint8_t i = 1; i <= AF_STORE_BANKS; i++) {  
        af_bank_rec_t r;  
        r.d = banks[i - 1];  
        r.crc = crc8((const uint8_t*)&r.d, sizeof(r.d));  
        memcpy(&s_sector_img[rec_addr(i)], &r, sizeof(r));  
    }  

    if (!af_store_core1_park(5000)) {    
        Serial.println("# banks: park TIMEOUT — abort");    
        return;    
    }    

    af_usb_set_muted(true);             // USB -> тишина (fade-out в poll)  
    af_set_clk_nominal();            
    af_capture_pause();                 // DMA-окно: ADC+DMA стоп до XIP-off      
    const bool pwm_was = af_pwm_is_enabled();      
    if (pwm_was) af_pwm_set_enabled(false);     // глушим выход на окно      
    uint32_t ints = save_and_disable_interrupts();          
    do_flash_write(NULL);               // RAM: erase+program, XIP off          
    flash_flush_cache();                // ДО restore_interrupts — см. save      
    restore_interrupts(ints);          
    af_capture_resume();                // рестарт цепочки A->B->A  
    af_dsp_reset_state();               // сброс состояния тракта — как в save  
    af_usb_set_muted(false);            // USB -> звук      
    af_set_clk();          
    if (pwm_was) af_pwm_set_enabled(true);      
    af_store_core1_unpark();        
  
    Serial.println("# OK banks written");        
    af_fm_request_sync();               // банки изменились — SET.TXT перерендерить  
}  

// ---------------------------------------------------------------------------    
// Дефолтные банки - banks clr ссылается сюда
// ---------------------------------------------------------------------------    
// Единая таблица дефолтов — источник истины для всех банков.      
// Используется af_store_init (пустой/чужой сектор) и 'banks clr' в af_cli.cpp.      
// Все поля af_bank_t заполняются явно.      
void af_store_fill_defaults(af_bank_t b[AF_STORE_BANKS]) {        
    memset(b, 0, sizeof(af_bank_t) * AF_STORE_BANKS);        
    for (int i = 0; i < AF_STORE_BANKS; i++) {        
        // RX — из af_config.h      
        b[i].lo_hz = 300;  b[i].hi_hz = 3000;      
        b[i].cw_on = 0;  b[i].cw_f0 = 700;  b[i].cw_bw = 150;  b[i].cw_noise = 0;          
        b[i].cwdec_on = 0;  b[i].cw_wpm = 20;  b[i].cw_sql_x100 = 25;      
        b[i].key_mode = 1;   // ямбик A по умолчанию во всех банках    
        b[i].rtty_on = 0;  b[i].rtty_scan = 1;  b[i].rtty_rsid = 1;  
        b[i].rtty_rev = 0; b[i].rtty_ctr = 0;   b[i].rtty_sql_x100 = 15;    
        b[i].rtty_dbg = 0;   // диагностика выключена по умолчанию    
        b[i].agc_on = 1;  b[i].gain_pct = 25600;  b[i].voice_vol = 300;    // gain x100  
        b[i].agc_ref = AGC_REF;      
        b[i].agc_max_x100 = (uint32_t)(AGC_MAX_GAIN * 100.0f + 0.5f);          
        b[i].agc_min_x100 = (uint32_t)(AGC_MIN_GAIN * 100.0f + 0.5f);          
        b[i].cw_agc_max_x100 = (uint32_t)(CW_AGC_MAX_GAIN * 100.0f + 0.5f);  
        b[i].lim_ceil = LIMIT_CEIL;      
        b[i].nr_depth = NR_DEPTH_Q15;  b[i].nr_makeup = NR_MAKEUP_Q15;      
        b[i].nt_mu = NOTCH_MU_Q;  b[i].nr_mu = NR_MU_Q;  
        b[i].rx_pres_on   = AF_RX_PRES_ON_DEFAULT;    
        b[i].rx_presmax   = 60;                    // +6.0 дБ      
        b[i].rx_pres_freq = AF_RX_PRES_FREQ_HZ;    // 2300    
        b[i].rx_pres_q    = AF_RX_PRES_Q_X100;     // 100    
        b[i].nb_on        = AF_NB_ON_DEFAULT;      // 0 — выключен      
        b[i].nb_thr_x10   = AF_NB_THR_X10;         // 30 = x3.0      
        b[i].rx_shelf_db   = AF_RX_SHELF_DB_X10_DEFAULT;  // 30 = +3 дБ    
        b[i].rx_shelf_freq = AF_RX_SHELF_FREQ_HZ;         // 450    
        b[i].rx_shelf_q    = AF_RX_SHELF_Q_X100;          // 70    
        b[i].rx_exc_on     = AF_RX_EXC_ON_DEFAULT;        // 0 — выключен        
        b[i].rx_exc_mix    = AF_RX_EXC_MIX_PCT_DEFAULT;   // 10 = 10%  
        // Bypass-флаги блоков: по умолчанию всё в тракте (поведение как раньше)  
        b[i].rxband_on = 1;  b[i].rxeq_on = 0;  b[i].rxshelf_on = 0;
        // Пост-фильтр на выходе: по умолчанию выключен, полоса = широкая.  
        b[i].lo2_hz = 100;  b[i].hi2_hz = 3100;  b[i].band2_on = 0;  
        b[i].txband_on = 1;  b[i].txeq_on = 1;  b[i].txagc_on = 1;  
        b[i].txgate_on = 1;  b[i].txcomp_on = 1; b[i].txclip_on = 1;  
        b[i].txshelf_on = 1;  
        // EQ: плоский по умолчанию (0 дБ), частоты стандартные      
        b[i].rxeq_lo_db = 0;  b[i].rxeq_mid_db = 0;  b[i].rxeq_hi_db = 0;    
        b[i].rxeq_lo_f = 300; b[i].rxeq_mid_f = 1000; b[i].rxeq_hi_f = 2500;    
        b[i].txeq_lo_db = 0;  b[i].txeq_mid_db = 0;  b[i].txeq_hi_db = 0;    
        b[i].txeq_lo_f = 300; b[i].txeq_mid_f = 1000; b[i].txeq_hi_f = 2500;    
        // TX — рабочая точка (как базис tx_apply_profile)          
        b[i].tx_lo_hz = 300;  b[i].tx_hi_hz = 2700;      
        b[i].tx_ratio_x10 = 40;  b[i].tx_clip = 26000;      
        b[i].tx_agc_target = 18000;  b[i].tx_agc_max_x10 = AF_TX_AGC_MAX_X10;      
        b[i].tx_gate_thr = AF_TX_GATE_THR;      
        b[i].tx_gate_hold_ms = AF_TX_GATE_HOLD_MS;      
        b[i].tx_gate_hyst_x10 = AF_TX_GATE_HYST_X10;      
        b[i].tx_gfloor = AF_TX_GATE_FLOOR_Q16;      
        b[i].tx_ap_on = 1;  b[i].tx_softclip = 1;  b[i].tx_2band_on = 1;      
        b[i].tx_split_hz = AF_TX_SPLIT_HZ;  b[i].tx_lr2_on = 1;      
        b[i].tx_comp_thr = 8192;      
        b[i].tx_comp_thr_lo = AF_TX_COMP_THR_LO;      
        b[i].tx_comp_thr_hi = AF_TX_COMP_THR_HI;      
        b[i].tx_duck_on = 1;  b[i].tx_duckmax = 30;      
        b[i].tx_intel_on = 1;      
        b[i].tx_intel_tgt = AF_TX_INTEL_TGT_Q15;      
        b[i].tx_intel_cut = AF_TX_INTEL_CUT_Q15;      
        b[i].tx_intel_boost = AF_TX_INTEL_BOOST_Q15;      
        b[i].tx_pres_on = 1;  b[i].tx_presmax = 15;      
        b[i].tx_pres_freq = AF_TX_PRES_FREQ_HZ;  b[i].tx_pres_q = AF_TX_PRES_Q_X100;      
        b[i].tx_shelf_db = 0;      
        b[i].tx_shelf_freq = AF_TX_SHELF_FREQ_HZ;  b[i].tx_shelf_q = AF_TX_SHELF_Q_X100;      
        b[i].tx_exc_on = 1;  b[i].tx_excmix = 3277;      
        b[i].tx_notch_on = 1;      
        b[i].tx_notch1_hz = AF_TX_NOTCH1_HZ;  b[i].tx_notch2_hz = AF_TX_NOTCH2_HZ;
                // TX — профиль i+1 (1 flat .. 7 max), как tx_apply_profile в af_cli.cpp.  
        // Общее для всех профилей:  
        b[i].tx_softclip = 1;  
        b[i].tx_split_hz = 900;  
        b[i].tx_comp_thr = 8192;  
        b[i].tx_gate_hyst_x10 = 7;  
        b[i].tx_pres_freq = 1900;  b[i].tx_pres_q = 90;  
        b[i].tx_shelf_freq = 1800; b[i].tx_shelf_q = 70;  
        b[i].tx_notch1_hz = 1000;  b[i].tx_notch2_hz = 2000;  
        b[i].tx_intel_tgt = 15400; b[i].tx_intel_cut = 16384; b[i].tx_intel_boost = 32768;  
  
        // Per-профиль отличия — таблица по индексу банка:  
        //   {lo,hi, ratio,clip, agc,agcmax, gate,hold,gfloor, ap,2band,lr2,  
        //    cthr_lo,cthr_hi, pres,pmax, exc,emix, duck,dmax, intel, shelf, notch}  
        static const struct {  
            uint16_t lo, hi, ratio, clip, agc, agcmax, gate, hold, gfloor;  
            uint8_t  ap, b2, lr2;  
            uint16_t cthr_lo, cthr_hi;  
            uint8_t  pres;  uint16_t pmax;  
            uint8_t  exc;   uint16_t emix;  
            uint8_t  duck;  uint16_t dmax;  
            uint8_t  intel; uint16_t shelf; uint8_t notch;  
        } TXP[AF_STORE_BANKS] = {  
            // 1 FLAT — линейный тракт  
            { 300,2700, 10,32767, 18000,200,   0,  0, 65535, 0,0,0, 8192,6144, 0, 0, 0,3277, 0,30, 0,  0, 0 },  
            // 2 NATURAL — мягкий повседневный  
            { 300,2700, 30,20000, 16000,200, 250,180, 4120, 1,1,1, 8192,6144, 1,15, 0,3277, 0,30, 1,  0, 1 },  
            // 3 DX — пробив на слабом сигнале  
            { 300,2700, 60,12000, 18000,200, 250,200, 4120, 1,1,1, 8192,6144, 1,30, 1,3277, 1,30, 1, 20, 1 },  
            // 4 BASS — низкий голос  
            { 350,2700, 40,26000, 16000,200, 250,180, 4120, 1,1,1, 8192,6144, 1,20, 0,3277, 1,40, 1, 10, 1 },  
            // 5 WHISPER — тихая речь  
            { 300,2700, 50,16000, 20000,200, 150,250, 4120, 1,1,1, 8192,6144, 1,30, 1,1638, 0,30, 1,  0, 1 },  
            // 6 LOUD — громкий голос  
            { 300,2700, 40,24000, 14000,200, 350,150, 4120, 1,1,1, 8192,6144, 1,15, 0,3277, 1,30, 1,  0, 1 },  
            // 7 MAX — максимум плотности  
            { 300,2400, 80, 6144, 18000,300, 250,180, 4120, 1,1,1, 6144,6144, 1,30, 1,3277, 1,30, 1, 40, 1 },  
        };  
        b[i].tx_lo_hz = TXP[i].lo;        b[i].tx_hi_hz = TXP[i].hi;  
        b[i].tx_ratio_x10 = TXP[i].ratio; b[i].tx_clip = TXP[i].clip;  
        b[i].tx_agc_target = TXP[i].agc;  b[i].tx_agc_max_x10 = TXP[i].agcmax;  
        b[i].tx_gate_thr = TXP[i].gate;   b[i].tx_gate_hold_ms = TXP[i].hold;  
        b[i].tx_gfloor = TXP[i].gfloor;  
        b[i].tx_ap_on = TXP[i].ap;        b[i].tx_2band_on = TXP[i].b2;  
        b[i].tx_lr2_on = TXP[i].lr2;  
        b[i].tx_comp_thr_lo = TXP[i].cthr_lo;  b[i].tx_comp_thr_hi = TXP[i].cthr_hi;  
        b[i].tx_pres_on = TXP[i].pres;    b[i].tx_presmax = TXP[i].pmax;  
        b[i].tx_exc_on = TXP[i].exc;      b[i].tx_excmix = TXP[i].emix;  
        b[i].tx_duck_on = TXP[i].duck;    b[i].tx_duckmax = TXP[i].dmax;  
        b[i].tx_intel_on = TXP[i].intel;  
        b[i].tx_shelf_db = TXP[i].shelf;  
        b[i].tx_notch_on = TXP[i].notch;  
    }        
    // Пресеты полос RX — как в 'banks clr':          
    b[0].lo_hz = 100;  b[0].hi_hz = 3100;   // 1: SSB широкая          
    b[1].lo_hz = 300;  b[1].hi_hz = 2200;   // 2: SSB узкая          
    b[2].lo_hz = 100;  b[2].hi_hz = 4000;   // 3: широкая          
    b[3].lo_hz = 450;  b[3].hi_hz = 950;          
    b[3].cw_on = 1;                         // 4: CW 700 Гц          
    b[4].lo_hz = 300;  b[4].hi_hz = 900;    // 5: резерв узкая          
    b[5].lo_hz = 300;  b[5].hi_hz = 3000;   // 6: AM, АРУ off          
    b[5].agc_on = 0;   b[5].gain_pct = 384;          
    b[6].lo_hz = 0;    b[6].hi_hz = 7532;   // 7: резерв          
  
    // Варианты RX-эмфазиса (dynamic presence EQ) — для прослушивания речи.  
    // Поля: rx_pres_on, rx_presmax (дБx10, кламп 0..60),  
    //       rx_pres_freq (Гц, кламп 1000..4000), rx_pres_q (x100, кламп 30..300).  
    // 1: presence выключен — рабочий банк под текущую панель.    
    b[0].rx_pres_on   = 0;    
    b[0].rx_presmax   = 60;
    b[0].rx_pres_freq = 2300;    
    b[0].rx_pres_q    = 100;    
    // 2: тёплый низ — широкий мягкий пик +3 дБ на 1.2 кГц, Q=0.6.  
    //    Меньше шипения, «бархатный» звук на узкой полосе 300..2200.  
    b[1].rx_pres_on   = 1;  
    b[1].rx_presmax   = 30;  
    b[1].rx_pres_freq = 1200;  
    b[1].rx_pres_q    = 60;
    // RX EQ: +24 дБ НЧ-полка — B-петля АРУ (boost_est) сама дожимает gain,  
    // насыщения rx_soft_clip в установившемся режиме нет.  
    b[1].rxeq_on    = 0;  
    b[1].rxeq_lo_db = 0;
    b[1].rxeq_mid_db = 0;
    b[1].rxeq_hi_db = 200; 
    // Пост-фильтр на выходе: финальная полоса 100..3100 под динамик.  
    b[1].band2_on = 1;  
    b[1].lo2_hz   = 300;
    b[1].hi2_hz   = 2200;
    // 3: плоский тракт — эмфазис выключен (эталон «как есть»,  
    //    широкая полоса 100..4000). Поля остаются дефолтными.  
    b[2].rx_pres_on   = 0;  
    // 7: узкий резкий пик +6 дБ на 3 кГц, Q=3.0 — тест разборчивости,    
    //    подчёркивает «с»/«ш», может звучать резко.    
    b[6].rx_pres_on   = 0;    
    b[6].rx_presmax   = 60;    
    b[6].rx_pres_freq = 3000;    
    b[6].rx_pres_q    = 300;         
  
    // Банк 1 — рабочая точка под текущую панель (пико-чувствительная АРУ):  
    // горячий ref + высокий потолок — реальный gain держит пиковый кламп  
    // lim_ceil/(pk·B), клипов нет. gain=5 — ручной на случай agc off.  
    b[0].agc_ref         = 28000;  
    b[0].agc_max_x100    = 30000;    // x300 — потолок держит пиковый кламп  
    b[0].cw_agc_max_x100 = 20000;    // x200  
    b[0].agc_min_x100    = 25;       // x0.25  
    b[0].lim_ceil        = 30000;  
    b[0].gain_pct        = 25600;    // gain = 100.00
    // RX EQ: +24 дБ НЧ-полка — B-петля АРУ (boost_est) сама дожимает gain,  
    // насыщения rx_soft_clip в установившемся режиме нет.  
    b[0].rxeq_on    = 0;  
    b[0].rxeq_lo_db = 0;
    b[0].rxeq_mid_db = 0;
    b[0].rxeq_hi_db = 200; 

    // RX shelf/exciter — выключены (дефолт rx_shelf_db=30 заменяем на 0).  
    b[0].rx_shelf_db = 30;  
    b[0].rx_exc_on   = 0;  
    b[0].rx_exc_mix  = 50;           // 50% (новая семантика — проценты)
}            
  
// Записать дефолтные банки — вызывается из af_store_poll при пустом секторе.    
static void af_store_write_defaults(void) {    
    af_bank_t preset[AF_STORE_BANKS];    
    af_store_fill_defaults(preset);      
    Serial.println("# store: no banks — writing defaults");    
    Serial.flush();    
    af_store_write_all(preset);   // park + nominal + DMA-окно + erase/program    
}    
  
// Core 0, из loop(): отложенная запись дефолтных банков при пустом секторе      
// и дефолтных CW-вызовов при пустом/битом CW-блоке.      
void af_store_poll(void) {          
    if (s_need_defaults) {          
        s_need_defaults = false;          
        af_store_write_defaults();          
    }          
    if (s_need_cw_save) {      
        s_need_cw_save = false;      
        af_store_cw_save();    // то же окно записи, что и 'cw msg'      
    }      
}    

// ============================================================================  
// FLASH-TEST: отработка механизма записи в изоляции.  
// Тестовый сектор 0x100000 — свободная зона по fmap (0x0ef000..0x13ffff).  
// Не пересекается ни с прошивкой, ни с банками (0x1ff000), ни с rec-слотом.  
// Четыре варианта окна — чтобы найти, какой фактор вносит зависание:  
//   mode 0: чистое окно (IRQ-off -> erase -> program -> IRQ-on)  
//   mode 1: + парковка Core 1 (af_store_core1_park/unpark)  
//   mode 2: + даунклок (af_set_clk_nominal -> окно -> af_set_clk)  
//   mode 3: парковка + даунклок + DMA-окно (полная схема, как af_store_save)    
// ============================================================================  
  
// AF_TEST_FLASH_OFF — в af_config.h (0x100000, свободная зона    
// между прошивкой и rec-slot). 
#define AF_TEST_MAGIC0      'T'  
#define AF_TEST_MAGIC1      'E'  
  
static uint8_t s_test_img[FLASH_SECTOR_SIZE];  
  
// Окно записи тестового сектора — вся в RAM, как do_flash_write.  
static void __not_in_flash_func(do_test_write)(void* param) {  
    (void)param;  
    flash_range_erase(AF_TEST_FLASH_OFF, FLASH_SECTOR_SIZE);  
    flash_range_program(AF_TEST_FLASH_OFF, s_test_img, FLASH_SECTOR_SIZE);  
}  
  
// Одна итерация: заполнить образ паттерном, записать, верифицировать.  
// Возвращает true при совпадении readback.  
static bool af_store_test_iter(uint8_t mode, uint32_t iter) {    
    // Сторож: тестовый сектор не должен пересекаться ни с банками,    
    // ни с rec-slot. При переносе AF_TEST_FLASH_OFF ближе к ним    
    // тест откажется работать, а не сотрёт таблицу настроек/записи.    
    const uint32_t t0 = AF_TEST_FLASH_OFF;    
    const uint32_t t1 = t0 + FLASH_SECTOR_SIZE;    
    if ((t0 < AF_FLASH_OFF + FLASH_SECTOR_SIZE && t1 > AF_FLASH_OFF) ||    
        (t0 < AF_REC_FLASH_OFF + AF_REC_FLASH_LEN && t1 > AF_REC_FLASH_OFF)) {    
        Serial.println("# ftest: ABORT — test area overlaps banks/rec-slot");    
        return false;    
    }    
    // Паттерн: сигнатура + номер итерации + пилообразные данные.    
    s_test_img[0] = AF_TEST_MAGIC0;    
    s_test_img[1] = AF_TEST_MAGIC1;  
    s_test_img[2] = (uint8_t)(iter & 0xFF);  
    s_test_img[3] = (uint8_t)(iter >> 8);  
    for (uint32_t i = 4; i < FLASH_SECTOR_SIZE; i++) {  
        s_test_img[i] = (uint8_t)(i + iter);   // детерминированный паттерн  
    }  
  
    bool parked = false;  
    if (mode == 1 || mode == 3) {  
        if (!af_store_core1_park(5000)) {  
            Serial.println("# ftest: park TIMEOUT");  
            return false;  
        }  
        parked = true;  
    }  
    if (mode == 2 || mode == 3) {  
        af_set_clk_nominal();  
    }  
  
    af_usb_set_muted(true);           // USB -> тишина (fade-out в poll)  
    af_capture_pause();               // DMA-окно: ADC+DMA стоп до XIP-off        
    const bool pwm_was = af_pwm_is_enabled();      
    if (pwm_was) af_pwm_set_enabled(false);   // глушим выход — как в save      
    uint32_t ints = save_and_disable_interrupts();        
    do_test_write(NULL);        
    flash_flush_cache();              // ДО restore_interrupts: иначе pending        
                                      // DMA IRQ прыгнет в ISR на протухшем        
                                      // XIP-кэше -> вис        
    restore_interrupts(ints);        
    af_capture_resume();              // рестарт цепочки A->B->A  
    af_dsp_reset_state();             // сброс состояния тракта — как в save  
    af_usb_set_muted(false);          // USB -> звук (fade-in в poll)    
    if (pwm_was) af_pwm_set_enabled(true);      
  
    if (mode == 2 || mode == 3) {  
        af_set_clk();  
    }  
    if (parked) {  
        af_store_core1_unpark();  
    }  
  
    // Верификация: readback через XIP, сравнение с образом.  
    const uint8_t* rb = (const uint8_t*)(XIP_BASE + AF_TEST_FLASH_OFF);  
    if (rb[0] != AF_TEST_MAGIC0 || rb[1] != AF_TEST_MAGIC1) return false;  
    for (uint32_t i = 4; i < FLASH_SECTOR_SIZE; i++) {  
        if (rb[i] != (uint8_t)(i + iter)) return false;  
    }  
    return true;  
}  
  
// Публичный вход из CLI: af_store_test(mode, iters).  
// mode 0..3 (см. выше), iters — число циклов erase/program/verify.  
void af_store_test(uint8_t mode, uint32_t iters) {  
    Serial.printf("# ftest: mode=%u iters=%lu off=0x%x\n",  
                  (unsigned)mode, (unsigned long)iters, (unsigned)AF_TEST_FLASH_OFF);  
    Serial.flush();  
    uint32_t fails = 0;  
    for (uint32_t i = 0; i < iters; i++) {  
        if (!af_store_test_iter(mode, i)) {  
            fails++;  
            Serial.printf("# ftest: iter %lu FAIL\n", (unsigned long)i);  
            Serial.flush();  
        } else if ((i % 10) == 0 || i == iters - 1) {  
            Serial.printf("# ftest: iter %lu ok\n", (unsigned long)i);  
            Serial.flush();  
        }  
    }  
    Serial.printf("# ftest: done, %lu/%lu ok\n",  
                  (unsigned long)(iters - fails), (unsigned long)iters);  
    Serial.flush();  
}
// =======================   КОНЕЦ БЛОКА ТЕСТОВ   =============================
