/*これで確定!!
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
/* Get recv router csi

   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"

#include "driver/uart.h"

#include "nvs_flash.h"

#include "esp_mac.h"
#include "rom/ets_sys.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_event.h"
#include "esp_err.h"

#include "lwip/inet.h"
#include "lwip/netdb.h"
#include "lwip/sockets.h"
#include "esp_timer.h"
#include "lwip/def.h"
#include <errno.h>

#include "protocol_examples_common.h"
#include "esp_csi_gain_ctrl.h"

#define CONFIG_SEND_FREQUENCY 500 // target ICMP Echo Requests per second

// ========================================
// Device configuration
// ========================================

#define DEVICE_NAME "D"

// 1 = 5 GHz
// 0 = 2.4 GHz
#define DEVICE_BAND_5G 0

// 1 = Ping sender
// 0 = Passive receiver
#define ENABLE_PING_SENDER 0

// Not used for filtering in this broadcast test (boot log only).
#define CAPTURE_OWN_MAC 0

// This is a temporary TEXT-ONLY diagnostic build for physical A.
// Do not use Python CSI recorder while this is enabled.
#define CSI_DIAG_MODE 0
// 2 = RAW/Queue/TX checks WITH normal AA56 UART streaming, one report after 20 seconds

#if CONFIG_IDF_TARGET_ESP32C5 || CONFIG_IDF_TARGET_ESP32C61
#define CSI_FORCE_LLTF 0
#endif
#define CONFIG_FORCE_GAIN 0

#if CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32C3 || CONFIG_IDF_TARGET_ESP32C5 || CONFIG_IDF_TARGET_ESP32C6 || CONFIG_IDF_TARGET_ESP32C61
#define CONFIG_GAIN_CONTROL 0
#endif

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
#define ESP_IF_WIFI_STA ESP_MAC_WIFI_STA
#endif

static const char *TAG = "csi_recv_router";

// CSI取得対象の宛先MACアドレス
static uint8_t target_dmac[6];

/*キューに入れる箱の形*/
#define CSI_MAX_LEN 512
#define CSI_QUEUE_SIZE 64
#define CSI_PHY_HEADER_SIZE 49  // AA58: AA57 header + dmac[6] + addr1[6]

typedef struct
{
    int seq; // 受信機内部のCSI取得番号

    uint16_t seq_ctrl; // Wi-Fi Sequence Control
    uint8_t retry;     // 再送フラグ
    uint8_t qos_tid;   // QoS TID（非QoSは255）

    int len;
    int8_t rssi;
    uint32_t timestamp;

    uint8_t channel;
    uint8_t rx_format;
    uint8_t secondary_channel;

    bool first_word_invalid;
    uint8_t estimate_valid;
    uint8_t rx_state;
    uint8_t rxend_state;
    uint8_t rate;
    uint16_t sig_len;
    uint32_t he_siga1;
    uint16_t he_siga2;
    uint16_t estimate_len;
    uint16_t frame_control;
    uint8_t dmac[6];       // CSI callback destination
    uint8_t addr1[6];      // 802.11 header Address 1 (RA/DA for FromDS)

    int8_t data[CSI_MAX_LEN];

} csi_queue_item_t;

#define WIFI_MAXIMUM_RETRY 3

#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT BIT1

static EventGroupHandle_t s_wifi_event_group = NULL;
static int s_retry_num = 0;

// 後始末中に再接続しないためのフラグ
static bool s_wifi_shutting_down = false;

static QueueHandle_t csi_queue = NULL;

static uint32_t ping_reply_count = 0;
static uint32_t ping_timeout_count = 0;
static uint32_t csi_received_count = 0;
static uint32_t csi_processed_count = 0;
static uint32_t csi_dropped_count = 0;

// Diagnostic counters (updated only in CSI callback / queue consumer).
static volatile uint32_t diag_cb_frames = 0;
static volatile uint32_t diag_raw_changed = 0;
// CSI validity counters: official ESP32-C5 rx_ctrl fields.
static volatile uint32_t diag_estimate_valid = 0;
static volatile uint32_t diag_estimate_invalid = 0;
static volatile uint32_t diag_valid_changed = 0;
static volatile uint32_t diag_invalid_changed = 0;
static volatile uint32_t diag_rx_state_error = 0;
static volatile uint32_t diag_rxend_state_error = 0;
static volatile uint32_t diag_first_word_invalid = 0;
static volatile uint32_t diag_queue_frames = 0;
static volatile uint32_t diag_queue_changed = 0;
static volatile uint32_t diag_tx_changed = 0;
static volatile uint32_t diag_tx_copy_mismatch = 0;
static volatile uint32_t diag_copy_mismatch = 0;
static volatile uint32_t diag_timestamp_changed = 0;
static volatile int diag_rssi_min = 127;
static volatile int diag_rssi_max = -128;

/* QueueにCSIが来るまで待って、来たら item に取り出す*/
static void csi_process_task(void *arg)
{
    csi_queue_item_t item;

    uint8_t frame[CSI_PHY_HEADER_SIZE + CSI_MAX_LEN];

    frame[0] = 0xAA;
    frame[1] = 0x58; // Address metadata; use AA58 reader only.

    while (1)
    {
        if (xQueueReceive(
                csi_queue,
                &item,
                portMAX_DELAY) == pdTRUE)
        {
#if CSI_DIAG_MODE == 1
            // This path does not write any CSI binary to UART.
            static int8_t prev_queue[CSI_MAX_LEN];
            static int prev_queue_len = -1;
            if (prev_queue_len >= 0 &&
                (prev_queue_len != item.len ||
                 memcmp(prev_queue, item.data, item.len) != 0)) {
                diag_queue_changed++;
            }
            memcpy(prev_queue, item.data, item.len);
            prev_queue_len = item.len;
            diag_queue_frames++;
#else
#if CSI_DIAG_MODE == 2
            // Capture the Queue contents in the NORMAL UART streaming path.
            static int8_t prev_queue[CSI_MAX_LEN];
            static int prev_queue_len = -1;
            if (prev_queue_len >= 0 &&
                (prev_queue_len != item.len ||
                 memcmp(prev_queue, item.data, item.len) != 0)) {
                diag_queue_changed++;
            }
            memcpy(prev_queue, item.data, item.len);
            prev_queue_len = item.len;
            diag_queue_frames++;
#endif
            const uint32_t ts = item.timestamp;
            const uint16_t seq_ctrl = item.seq_ctrl;
            const uint16_t len = (uint16_t)item.len;

            // Timestamp
            frame[2] = (uint8_t)ts;
            frame[3] = (uint8_t)(ts >> 8);
            frame[4] = (uint8_t)(ts >> 16);
            frame[5] = (uint8_t)(ts >> 24);

            // Sequence Control
            frame[6] = (uint8_t)seq_ctrl;
            frame[7] = (uint8_t)(seq_ctrl >> 8);

            // Retry Flag
            frame[8] = item.retry;

            // QoS TID
            frame[9] = item.qos_tid;

            // CSI Length
            frame[10] = (uint8_t)len;
            frame[11] = (uint8_t)(len >> 8);

            // Extended per-frame metadata, explicitly little-endian.
            const uint32_t local_seq = (uint32_t)item.seq;
            frame[12] = (uint8_t)local_seq;
            frame[13] = (uint8_t)(local_seq >> 8);
            frame[14] = (uint8_t)(local_seq >> 16);
            frame[15] = (uint8_t)(local_seq >> 24);
            frame[16] = (uint8_t)item.rssi;
            frame[17] = item.rx_format;
            frame[18] = item.channel;
            frame[19] = item.secondary_channel;
            frame[20] = item.estimate_valid;
            frame[21] = item.first_word_invalid ? 1 : 0;
            frame[22] = item.rx_state;
            frame[23] = item.rxend_state;
            frame[24] = item.rate;
            frame[25] = (uint8_t)item.sig_len;
            frame[26] = (uint8_t)(item.sig_len >> 8);
            frame[27] = (uint8_t)item.he_siga1;
            frame[28] = (uint8_t)(item.he_siga1 >> 8);
            frame[29] = (uint8_t)(item.he_siga1 >> 16);
            frame[30] = (uint8_t)(item.he_siga1 >> 24);
            frame[31] = (uint8_t)item.he_siga2;
            frame[32] = (uint8_t)(item.he_siga2 >> 8);
            frame[33] = (uint8_t)item.estimate_len;
            frame[34] = (uint8_t)(item.estimate_len >> 8);
            frame[35] = (uint8_t)item.frame_control;
            frame[36] = (uint8_t)(item.frame_control >> 8);

            memcpy(frame + 37, item.dmac, 6);
            memcpy(frame + 43, item.addr1, 6);

            // CSI data follows extended header.
            memcpy(frame + CSI_PHY_HEADER_SIZE, item.data, len);

#if CSI_DIAG_MODE == 2
            // Check bytes immediately BEFORE uart_write_bytes().
            static uint8_t prev_tx[CSI_MAX_LEN];
            static int prev_tx_len = -1;
            if (prev_tx_len >= 0 &&
                (prev_tx_len != len ||
                 memcmp(prev_tx, frame + CSI_PHY_HEADER_SIZE, len) != 0)) {
                diag_tx_changed++;
            }
            if (memcmp(frame + CSI_PHY_HEADER_SIZE, item.data, len) != 0) {
                diag_tx_copy_mismatch++;
            }
            memcpy(prev_tx, frame + CSI_PHY_HEADER_SIZE, len);
            prev_tx_len = len;
#endif
            const int written = uart_write_bytes(
                UART_NUM_0,
                frame,
                CSI_PHY_HEADER_SIZE + len);

            if (written == (int)(CSI_PHY_HEADER_SIZE + len))
            {
                csi_processed_count++;
            }
#endif  // CSI_DIAG_MODE
        }
    }
}

/*
 * 60秒後にCSIの受信・処理・ドロップ数を表示するTask
 */
static void csi_stats_task(void *arg)
{
    // One report, after 20 seconds, then stop this reporting task.
    vTaskDelay(pdMS_TO_TICKS(20000));
#if CSI_DIAG_MODE == 2
    // No further CSI bytes after this point; let queued UART data drain.
    ESP_ERROR_CHECK(esp_wifi_set_csi(false));
    vTaskDelay(pdMS_TO_TICKS(1000));
    ESP_ERROR_CHECK(uart_wait_tx_done(UART_NUM_0, pdMS_TO_TICKS(2000)));
#endif
    ESP_LOGI(TAG, "========== CSI DEBUG 20 SEC ==========");
    ESP_LOGI(TAG, "Callback CSI frames : %lu", (unsigned long)diag_cb_frames);
    ESP_LOGI(TAG, "RAW changed vs prev : %lu", (unsigned long)diag_raw_changed);
    ESP_LOGI(TAG, "CSI estimate valid    : %lu", (unsigned long)diag_estimate_valid);
    ESP_LOGI(TAG, "CSI estimate invalid  : %lu", (unsigned long)diag_estimate_invalid);
    ESP_LOGI(TAG, "RAW changes (valid)   : %lu", (unsigned long)diag_valid_changed);
    ESP_LOGI(TAG, "RAW changes (invalid) : %lu", (unsigned long)diag_invalid_changed);
    ESP_LOGI(TAG, "RX state != 0         : %lu", (unsigned long)diag_rx_state_error);
    ESP_LOGI(TAG, "RX end state != 0     : %lu", (unsigned long)diag_rxend_state_error);
    ESP_LOGI(TAG, "First word invalid    : %lu", (unsigned long)diag_first_word_invalid);
    ESP_LOGI(TAG, "Queue CSI frames    : %lu", (unsigned long)diag_queue_frames);
    ESP_LOGI(TAG, "Queue changed       : %lu", (unsigned long)diag_queue_changed);
    ESP_LOGI(TAG, "TX changed          : %lu", (unsigned long)diag_tx_changed);
    ESP_LOGI(TAG, "TX/COPY mismatches  : %lu", (unsigned long)diag_tx_copy_mismatch);
    ESP_LOGI(TAG, "UART frames written : %lu", (unsigned long)csi_processed_count);
    ESP_LOGI(TAG, "RAW/COPY mismatches : %lu", (unsigned long)diag_copy_mismatch);
    ESP_LOGI(TAG, "Timestamp changed   : %lu", (unsigned long)diag_timestamp_changed);
    ESP_LOGI(TAG, "RSSI min..max       : %d .. %d", (int)diag_rssi_min, (int)diag_rssi_max);
    ESP_LOGI(TAG, "Queue dropped       : %lu", (unsigned long)csi_dropped_count);
    ESP_LOGI(TAG, "======================================");
    vTaskDelete(NULL);
}

static void wifi_csi_rx_cb(void *ctx, wifi_csi_info_t *info)
{
    // ① CSIデータの有効性確認
    if (!info || !info->buf || !ctx)
    {
        return;
    }

    // ② 送信元MACアドレスの確認
    // APから送信されたフレームのみ取得
    if (memcmp(info->mac, ctx, 6) != 0)
    {
        return;
    }

    // Only group broadcast frames; inspect the actual 802.11 Address 1 below.
    // Do not filter on target_dmac.

    const wifi_pkt_rx_ctrl_t *rx_ctrl = &info->rx_ctrl;

    // ④ CSIデータ長の確認
    if (info->len == 0 || info->len > CSI_MAX_LEN)
    {
        csi_dropped_count++;
        return;
    }

    // ⑤ Wi-Fiヘッダーの確認
    if (!info->hdr || rx_ctrl->sig_len < 24)
    {
        return;
    }

    const uint8_t *hdr = info->hdr;

    // Frame Controlの取得
    uint16_t fc =
        (uint16_t)hdr[0] |
        ((uint16_t)hdr[1] << 8);

    // データフレーム以外は除外
    if ((fc & 0x000C) != 0x0008)
    {
        return;
    }

    // APからSTAへのフレームに限定
    if ((fc & 0x0300) != 0x0200)
    {
        return;
    }

    // FromDS frames: Address 1 is the receiver/destination.
    // Require a physical broadcast frame, not an AP-converted unicast.
    static const uint8_t broadcast_mac[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
    if (memcmp(hdr + 4, broadcast_mac, 6) != 0)
    {
        return;
    }

    // ⑥ Queueに格納する構造体の作成
    static int s_count = 0;

    csi_queue_item_t item = {0};

    // ⑦ Wi-Fiフレーム識別情報の取得

    // Sequence Control
    item.seq_ctrl =
        (uint16_t)hdr[22] |
        ((uint16_t)hdr[23] << 8);

    // Retry Flag
    item.retry = (fc & 0x0800) ? 1 : 0;

    // QoS TID
    item.qos_tid = 255;

    if (fc & 0x0080)
    {
        if (rx_ctrl->sig_len < 26)
        {
            return;
        }

        item.qos_tid = hdr[24] & 0x0F;
    }

    // ⑧ CSIの基本情報をコピー
    item.seq = s_count++;
    item.len = info->len;
    item.rssi = rx_ctrl->rssi;
    item.timestamp = rx_ctrl->timestamp;
    item.channel = rx_ctrl->channel;
    item.rx_format = rx_ctrl->cur_bb_format;
    item.secondary_channel = rx_ctrl->second;
    item.first_word_invalid = info->first_word_invalid;
    item.estimate_valid = rx_ctrl->rx_channel_estimate_info_vld != 0;
    item.rx_state = rx_ctrl->rx_state;
    item.rxend_state = rx_ctrl->rxend_state;
    item.rate = rx_ctrl->rate;
    item.sig_len = rx_ctrl->sig_len;
    item.he_siga1 = rx_ctrl->he_siga1;
    item.he_siga2 = rx_ctrl->he_siga2;
    item.estimate_len = rx_ctrl->rx_channel_estimate_len;
    item.frame_control = fc;
    memcpy(item.dmac, info->dmac, 6);
    memcpy(item.addr1, hdr + 4, 6);

    // ⑨ CSIの生データをコピー
    memcpy(item.data, info->buf, item.len);

#if CSI_DIAG_MODE
    // Count HW validity *after the existing MAC / 802.11 filters*.
    const bool estimate_valid = (rx_ctrl->rx_channel_estimate_info_vld != 0);
    if (estimate_valid) diag_estimate_valid++;
    else diag_estimate_invalid++;
    if (rx_ctrl->rx_state != 0) diag_rx_state_error++;
    if (rx_ctrl->rxend_state != 0) diag_rxend_state_error++;
    if (info->first_word_invalid) diag_first_word_invalid++;

    // Compare fresh info->buf BEFORE the callback returns.
    static int8_t prev_raw[CSI_MAX_LEN];
    static int prev_raw_len = -1;
    static uint32_t prev_timestamp = 0;
    if (prev_raw_len >= 0 &&
        (prev_raw_len != item.len ||
         memcmp(prev_raw, info->buf, item.len) != 0)) {
        diag_raw_changed++;
        if (estimate_valid) diag_valid_changed++;
        else diag_invalid_changed++;
    }
    if (prev_raw_len >= 0 && prev_timestamp != item.timestamp) {
        diag_timestamp_changed++;
    }
    if (memcmp(item.data, info->buf, item.len) != 0) {
        diag_copy_mismatch++;
    }
    memcpy(prev_raw, info->buf, item.len);
    prev_raw_len = item.len;
    prev_timestamp = item.timestamp;
    if ((int)item.rssi < diag_rssi_min) diag_rssi_min = (int)item.rssi;
    if ((int)item.rssi > diag_rssi_max) diag_rssi_max = (int)item.rssi;
    diag_cb_frames++;
#endif

    csi_received_count++;

    // ⑩ Queueに格納
    if (xQueueSend(csi_queue, &item, 0) != pdTRUE)
    {
        csi_dropped_count++;
    }
}

static void wifi_csi_init()
{
    // Normal STA reception, no promiscuous capture.
    ESP_ERROR_CHECK(
        esp_wifi_set_promiscuous(false));

    /**
     * @brief In order to ensure the compatibility of routers, only LLTF sub-carriers are selected.
     */
#if CONFIG_IDF_TARGET_ESP32C5 || CONFIG_IDF_TARGET_ESP32C61
    wifi_csi_config_t csi_config = {
        .enable = true,
        .acquire_csi_legacy = true,
        .acquire_csi_force_lltf = CSI_FORCE_LLTF,
        .acquire_csi_ht20 = true,
        .acquire_csi_ht40 = false,
        .acquire_csi_vht = false,
        .acquire_csi_su = false,
        .acquire_csi_mu = false,
        .acquire_csi_dcm = false,
        .acquire_csi_beamformed = false,
        .acquire_csi_he_stbc_mode = 2,
        .val_scale_cfg = 0,
        .dump_ack_en = false,
        .lltf_bit_mode = 1,
        .reserved = false};
#elif CONFIG_IDF_TARGET_ESP32C6
    wifi_csi_config_t csi_config = {
        .enable = true,
        .acquire_csi_legacy = true,
        .acquire_csi_ht20 = true,
        .acquire_csi_ht40 = true,
        .acquire_csi_su = false,
        .acquire_csi_mu = false,
        .acquire_csi_dcm = false,
        .acquire_csi_beamformed = false,
        .acquire_csi_he_stbc = 2,
        .val_scale_cfg = false,
        .dump_ack_en = false,
        .reserved = false};
#else
    wifi_csi_config_t csi_config = {
        .lltf_en = true,
        .htltf_en = false,
        .stbc_htltf2_en = false,
        .ltf_merge_en = true,
        .channel_filter_en = true,
        .manu_scale = true,
        .shift = true,
    };
#endif
    static wifi_ap_record_t s_ap_info = {0};

    ESP_ERROR_CHECK(
        esp_wifi_sta_get_ap_info(&s_ap_info));

        ESP_LOGI(
            TAG,
            "AP BSSID: " MACSTR,
            MAC2STR(s_ap_info.bssid)
        );

        ESP_LOGI(
            TAG,
            "CHANNEL : %u",
            (unsigned int)s_ap_info.primary
        );

    // ========================================
    // ① CSI取得対象の宛先MACアドレスを設定
    // ========================================

#if CAPTURE_OWN_MAC

    // Ping送信機：自分自身のMACアドレス
    ESP_ERROR_CHECK(
        esp_wifi_get_mac(WIFI_IF_STA, target_dmac));
    ESP_LOGI(
        TAG,
        "Target MAC: %02X:%02X:%02X:%02X:%02X:%02X",
        target_dmac[0],
        target_dmac[1],
        target_dmac[2],
        target_dmac[3],
        target_dmac[4],
        target_dmac[5]);


#else

    // Pingを送信しない受信機：
    // Ping送信機のMACアドレスを指定
    const uint8_t sender_mac[6] = {
        0xD0, 0xCF, 0x13,
        0xFF, 0x31, 0x10};

    memcpy(target_dmac, sender_mac, 6);
    ESP_LOGI(
        TAG,
        "Target MAC: %02X:%02X:%02X:%02X:%02X:%02X",
        target_dmac[0],
        target_dmac[1],
        target_dmac[2],
        target_dmac[3],
        target_dmac[4],
        target_dmac[5]
    );

#endif

    // ========================================
    // ② CSIの取得設定
    // ========================================

    ESP_ERROR_CHECK(
        esp_wifi_set_csi_config(&csi_config));

    // ========================================
    // ③ CSIコールバックの登録
    // ========================================

    ESP_ERROR_CHECK(
        esp_wifi_set_csi_rx_cb(
            wifi_csi_rx_cb,
            s_ap_info.bssid));

    // ========================================
    // ④ CSI取得開始
    // ========================================

    ESP_ERROR_CHECK(
        esp_wifi_set_csi(true));
}

// ICMP Echo Request (IPv4), wire format. Separate send/receive tasks.
// CSI binary framing: AA56 + metadata + CSI
#define ICMP_ECHO_REQUEST 8
#define ICMP_ECHO_REPLY 0
#define ICMP_IDENTIFIER 0xC512
#define ICMP_PACKET_LEN 16

static int icmp_sock = -1;
static struct sockaddr_in icmp_target;
static TaskHandle_t icmp_sender_handle = NULL;
static esp_timer_handle_t icmp_timer = NULL;
static volatile uint32_t icmp_send_ok_count = 0;
static volatile uint32_t icmp_send_error_count = 0;
static volatile uint32_t icmp_timer_missed_count = 0;

static uint16_t icmp_checksum(const uint8_t *data, size_t len)
{
    uint32_t sum = 0;
    while (len >= 2)
    {
        sum += ((uint16_t)data[0] << 8) | data[1];
        data += 2;
        len -= 2;
    }
    if (len)
        sum += ((uint16_t)data[0] << 8);
    while (sum >> 16)
        sum = (sum & 0xffff) + (sum >> 16);
    return (uint16_t)~sum;
}

static void icmp_tick_callback(void *arg)
{
    if (icmp_sender_handle != NULL)
    {
        xTaskNotifyGive(icmp_sender_handle);
    }
}

static void icmp_sender_task(void *arg)
{
    uint16_t sequence = 0;
    uint8_t packet[ICMP_PACKET_LEN] = {0};
    packet[0] = ICMP_ECHO_REQUEST;
    packet[4] = (uint8_t)(ICMP_IDENTIFIER >> 8);
    packet[5] = (uint8_t)ICMP_IDENTIFIER;
    // Small fixed payload; the CSI is taken from the AP's Echo Reply.
    for (int i = 8; i < ICMP_PACKET_LEN; ++i)
        packet[i] = (uint8_t)i;

    for (;;)
    {
        // Discard backlog instead of generating an artificial burst after stalls.
        uint32_t ticks = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (ticks > 1)
            icmp_timer_missed_count += ticks - 1;
        packet[6] = (uint8_t)(sequence >> 8);
        packet[7] = (uint8_t)sequence;
        sequence++;
        packet[2] = 0;
        packet[3] = 0;
        uint16_t checksum = icmp_checksum(packet, sizeof(packet));
        packet[2] = (uint8_t)(checksum >> 8);
        packet[3] = (uint8_t)checksum;

        int n = sendto(icmp_sock, packet, sizeof(packet), 0,
                       (struct sockaddr *)&icmp_target, sizeof(icmp_target));
        if (n == (int)sizeof(packet))
            icmp_send_ok_count++;
        else
            icmp_send_error_count++;
    }
}

static void icmp_receiver_task(void *arg)
{
    uint8_t packet[160];
    for (;;)
    {
        struct sockaddr_in from;
        socklen_t fromlen = sizeof(from);
        int n = recvfrom(icmp_sock, packet, sizeof(packet), 0,
                         (struct sockaddr *)&from, &fromlen);
        if (n <= 0)
            continue;
        if (from.sin_addr.s_addr != icmp_target.sin_addr.s_addr)
            continue;

        // lwIP raw IPv4 sockets generally return an IP header before ICMP.
        // Accept both representations defensively.
        int offset = 0;
        if ((packet[0] >> 4) == 4)
        {
            offset = (packet[0] & 0x0f) * 4;
            if (offset < 20 || offset > n)
                continue;
        }
        if (n - offset < 8)
            continue;
        const uint8_t *icmp = packet + offset;
        if (icmp[0] != ICMP_ECHO_REPLY || icmp[1] != 0)
            continue;
        uint16_t id = ((uint16_t)icmp[4] << 8) | icmp[5];
        if (id == ICMP_IDENTIFIER)
            ping_reply_count++;
    }
}

static esp_err_t wifi_ping_router_start(void)
{
    esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    esp_netif_ip_info_t local_ip;
    if (!netif || esp_netif_get_ip_info(netif, &local_ip) != ESP_OK)
    {
        return ESP_FAIL;
    }

    icmp_target.sin_family = AF_INET;
    icmp_target.sin_port = 0;
    icmp_target.sin_addr.s_addr = ip4_addr_get_u32(&local_ip.gw);
    icmp_sock = socket(AF_INET, SOCK_RAW, IPPROTO_ICMP);
    if (icmp_sock < 0)
    {
        ESP_LOGE(TAG, "ICMP raw socket failed: errno=%d", errno);
        return ESP_FAIL;
    }

    // The timer callback only notifies; network I/O runs in a normal task.
    if (xTaskCreate(icmp_receiver_task, "icmp_receiver", 3072, NULL, 6, NULL) != pdPASS ||
        xTaskCreate(icmp_sender_task, "icmp_sender", 3072, NULL, 6,
                    &icmp_sender_handle) != pdPASS)
    {
        close(icmp_sock);
        icmp_sock = -1;
        return ESP_ERR_NO_MEM;
    }
    const esp_timer_create_args_t timer_args = {
        .callback = &icmp_tick_callback,
        .arg = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "icmp_tick",
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &icmp_timer));
    // 1000 Hz -> 1000 us; independent of Echo Reply arrival.
    ESP_ERROR_CHECK(esp_timer_start_periodic(icmp_timer,
                                             1000000ULL / CONFIG_SEND_FREQUENCY));
    return ESP_OK;
}

static void my_wifi_got_ip_handler(
    void *arg,
    esp_event_base_t event_base,
    int32_t event_id,
    void *event_data)
{
    ESP_LOGI(TAG, "IP address acquired");

    s_retry_num = 0;

    xEventGroupClearBits(
        s_wifi_event_group,
        WIFI_FAIL_BIT);

    xEventGroupSetBits(
        s_wifi_event_group,
        WIFI_CONNECTED_BIT);
}

static void my_wifi_disconnected_handler(
    void *arg,
    esp_event_base_t event_base,
    int32_t event_id,
    void *event_data)
{
    ESP_LOGW(TAG, "Wi-Fi disconnected");

    // 接続済みの状態を解除
    xEventGroupClearBits(
        s_wifi_event_group,
        WIFI_CONNECTED_BIT);

    // 後始末中なら再接続しない
    if (s_wifi_shutting_down)
    {
        return;
    }

    // 最大3回まで再接続
    if (s_retry_num < WIFI_MAXIMUM_RETRY)
    {

        s_retry_num++;

        ESP_LOGW(TAG,
                 "Retry Wi-Fi connection: %d/%d",
                 s_retry_num,
                 WIFI_MAXIMUM_RETRY);

        esp_err_t err = esp_wifi_connect();

        if (err == ESP_OK)
        {
            return;
        }

        ESP_LOGE(TAG,
                 "Reconnect request failed: %s",
                 esp_err_to_name(err));
    }

    // 再接続できない場合は失敗を通知
    xEventGroupSetBits(
        s_wifi_event_group,
        WIFI_FAIL_BIT);
}

static esp_err_t my_wifi_connect(void)
{
    esp_err_t err = ESP_OK;
    bool wifi_initialized = false;
    bool wifi_started = false;

    esp_event_handler_instance_t got_ip_instance = NULL;
    esp_event_handler_instance_t disconnected_instance = NULL;

    s_retry_num = 0;
    s_wifi_shutting_down = false;

    // ① STA用ネットワークインターフェース作成
    esp_netif_t *sta_netif =
        esp_netif_create_default_wifi_sta();

    if (sta_netif == NULL)
    {
        return ESP_ERR_NO_MEM;
    }

    // ② Event Group作成
    s_wifi_event_group = xEventGroupCreate();

    if (s_wifi_event_group == NULL)
    {
        err = ESP_ERR_NO_MEM;
        goto cleanup;
    }

    // ③ Wi-Fiドライバ初期化
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();

    err = esp_wifi_init(&cfg);
    if (err != ESP_OK)
    {
        goto cleanup;
    }
    wifi_initialized = true;

    // ④ STAモード設定
    err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err != ESP_OK)
    {
        goto cleanup;
    }

    // ⑤ イベントハンドラ登録
    err = esp_event_handler_instance_register(
        IP_EVENT,
        IP_EVENT_STA_GOT_IP,
        &my_wifi_got_ip_handler,
        NULL,
        &got_ip_instance);
    if (err != ESP_OK)
    {
        goto cleanup;
    }

    err = esp_event_handler_instance_register(
        WIFI_EVENT,
        WIFI_EVENT_STA_DISCONNECTED,
        &my_wifi_disconnected_handler,
        NULL,
        &disconnected_instance);
    if (err != ESP_OK)
    {
        goto cleanup;
    }

    // ⑥ Wi-Fiドライバ起動
    err = esp_wifi_start();
    if (err != ESP_OK)
    {
        goto cleanup;
    }
    wifi_started = true;

    // ========================================
    // 使用する周波数帯を固定
    // ========================================

    #if DEVICE_BAND_5G

        err = esp_wifi_set_band_mode(
            WIFI_BAND_MODE_5G_ONLY
        );

    #else

        err = esp_wifi_set_band_mode(
            WIFI_BAND_MODE_2G_ONLY
        );

    #endif

    if (err != ESP_OK)
    {
        ESP_LOGE(
            TAG,
            "Failed to set Wi-Fi band: %s",
            esp_err_to_name(err)
        );

        goto cleanup;
    }

    // ⑦ 使用するWi-Fi規格を設定
    wifi_protocols_t protocols = {
        .ghz_2g = WIFI_PROTOCOL_11B |
                  WIFI_PROTOCOL_11G |
                  WIFI_PROTOCOL_11N,

        .ghz_5g = WIFI_PROTOCOL_11A |
                  WIFI_PROTOCOL_11N};

    err = esp_wifi_set_protocols(WIFI_IF_STA, &protocols);
    if (err != ESP_OK)
    {
        goto cleanup;
    }

    ESP_ERROR_CHECK(
    esp_wifi_set_bandwidth(
        WIFI_IF_STA,
        WIFI_BW_HT20));

    // ⑧ SSID・パスワード設定
    wifi_config_t wifi_config = {
        .sta = {
            .ssid = CONFIG_EXAMPLE_WIFI_SSID,
            .password = CONFIG_EXAMPLE_WIFI_PASSWORD,
        },
    };

    err = esp_wifi_set_config(WIFI_IF_STA, &wifi_config);
    if (err != ESP_OK)
    {
        goto cleanup;
    }

    // ⑨ APへの接続開始
    err = esp_wifi_connect();
    if (err != ESP_OK)
    {
        goto cleanup;
    }

    // ⑩ 接続成功・失敗の通知を待つ
    EventBits_t bits = xEventGroupWaitBits(
        s_wifi_event_group,
        WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
        pdFALSE,
        pdFALSE,
        pdMS_TO_TICKS(10000));

    if (bits & WIFI_FAIL_BIT)
    {
        ESP_LOGE(TAG, "Wi-Fi connection failed");
        err = ESP_FAIL;
        goto cleanup;
    }

    if (!(bits & WIFI_CONNECTED_BIT))
    {
        ESP_LOGE(TAG, "Wi-Fi connection timeout");
        err = ESP_ERR_TIMEOUT;
        goto cleanup;
    }

    ESP_LOGI(TAG, "Wi-Fi connected and IP acquired");

    // 成功時はイベント登録とEvent Groupを残す
    return ESP_OK;

cleanup:
    ESP_LOGE(TAG,
             "Wi-Fi setup failed: %s",
             esp_err_to_name(err));

    // 後始末中の再接続を禁止
    s_wifi_shutting_down = true;

    // Wi-Fiを停止
    if (wifi_started)
    {
        esp_wifi_stop();
    }

    // イベントハンドラ登録を解除
    if (disconnected_instance != NULL)
    {
        esp_event_handler_instance_unregister(
            WIFI_EVENT,
            WIFI_EVENT_STA_DISCONNECTED,
            disconnected_instance);
    }

    if (got_ip_instance != NULL)
    {
        esp_event_handler_instance_unregister(
            IP_EVENT,
            IP_EVENT_STA_GOT_IP,
            got_ip_instance);
    }

    // Wi-Fiドライバの後始末
    if (wifi_initialized)
    {
        esp_wifi_deinit();
    }

    // Event Group削除
    if (s_wifi_event_group != NULL)
    {
        vEventGroupDelete(s_wifi_event_group);
        s_wifi_event_group = NULL;
    }

    // ネットワークインターフェース削除
    esp_netif_destroy_default_wifi(sta_netif);

    return err;
}

void app_main()
{
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    // UART0ドライバが未インストールの場合だけ初期化
    if (!uart_is_driver_installed(UART_NUM_0))
    {
        uart_config_t uart_config = {
            .baud_rate = 2000000,
            .data_bits = UART_DATA_8_BITS,
            .parity = UART_PARITY_DISABLE,
            .stop_bits = UART_STOP_BITS_1,
            .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
            .source_clk = UART_SCLK_DEFAULT,
        };

        ESP_ERROR_CHECK(uart_param_config(UART_NUM_0, &uart_config));

        ESP_ERROR_CHECK(uart_driver_install(
            UART_NUM_0,
            4096,
            4096,
            0,
            NULL,
            0));
    }
    // Apply baud rate even when UART0 was already installed by the console.
    ESP_ERROR_CHECK(uart_set_baudrate(UART_NUM_0, 2000000));

    /**
     * @brief This helper function configures Wi-Fi, as selected in menuconfig.
     *        Read "Establishing Wi-Fi Connection" section in esp-idf/examples/protocols/README.md
     *        for more information about this function.
     */
    ESP_ERROR_CHECK(my_wifi_connect());

    uint8_t sta_mac[6];

    ESP_ERROR_CHECK(
        esp_wifi_get_mac(
            WIFI_IF_STA,
            sta_mac
        )
    );


    // ========================================
    // Device information
    // ========================================

    ESP_LOGI(
        TAG,
        "===== DEVICE CONFIG ====="
    );

    ESP_LOGI(
        TAG,
        "DEVICE : %s",
        DEVICE_NAME
    );

    #if DEVICE_BAND_5G

    ESP_LOGI(
        TAG,
        "BAND   : 5 GHz"
    );

    #else

    ESP_LOGI(
        TAG,
        "BAND   : 2.4 GHz"
    );

    #endif


    #if ENABLE_PING_SENDER
    
    ESP_LOGI(
        TAG,
        "ROLE   : PING_SENDER"
    );

    #else

    ESP_LOGI(
        TAG,
        "ROLE   : PASSIVE_RECEIVER"
    );

    #endif


    ESP_LOGI(
        TAG,
        "STA MAC: %02X:%02X:%02X:%02X:%02X:%02X",
        sta_mac[0],
        sta_mac[1],
        sta_mac[2],
        sta_mac[3],
        sta_mac[4],
        sta_mac[5]
    );

    ESP_LOGI(
        TAG,
        "========================="
    );

    // Wi-Fiの省電力制御を無効化
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    /*
     * CSIデータを一時的に入れるQueueを作成
     */
    csi_queue = xQueueCreate(
        CSI_QUEUE_SIZE,
        sizeof(csi_queue_item_t));

    if (csi_queue == NULL)
    {
        ESP_LOGE(TAG, "Failed to create CSI queue");
        return;
    }

    /*
     * QueueからCSIを取り出すTaskを作成
     */
    BaseType_t task_result = xTaskCreate(
        csi_process_task,   // 実行する関数
        "csi_process_task", // Task名
        4096,               // Stackサイズ
        NULL,               // 引数
        5,                  // Priority
        NULL                // Task handle
    );

    if (task_result != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create CSI task");
        return;
    }

    // In diagnostic mode no binary is written, so a one-shot log is safe.
    wifi_csi_init();
#if CSI_DIAG_MODE
    BaseType_t debug_task_result = xTaskCreate(
        csi_stats_task, "csi_stats", 3072, NULL, 4, NULL);
    if (debug_task_result != pdPASS) {
        ESP_LOGE(TAG, "Failed to create CSI diagnostic task");
        return;
    }
#endif
#if ENABLE_PING_SENDER
    ESP_ERROR_CHECK(wifi_ping_router_start());
#endif
}