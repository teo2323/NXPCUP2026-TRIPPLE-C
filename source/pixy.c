#include "pixy.h"
#include "peripherals.h"
#include "fsl_lpi2c_edma.h"
#include "fsl_common.h"
#include <stdbool.h>
#include <string.h>

extern volatile uint32_t g_systick_ms;

#define PIXY_I2C_TIMEOUT_MS 50U

static volatile bool     transferDone;
static volatile status_t s_transferStatus;

static void pixy_edma_cb(LPI2C_Type *base,
                         lpi2c_master_edma_handle_t *handle,
                         status_t status,
                         void *userData)
{
    (void)base; (void)handle; (void)userData;
    s_transferStatus = status;
    transferDone     = true;
}

void pixy_init(pixy_t *cam,
               LPI2C_Type *inst,
               uint8_t addr,
               edma_handle_t *rxHandle,
               edma_handle_t *txHandle)
{
    cam->instance = inst;
    cam->address  = addr;
    memset(&cam->diag, 0, sizeof(cam->diag));
    LPI2C_MasterCreateEDMAHandle(
        cam->instance,
        &cam->edmaHandle,
        rxHandle,
        txHandle,
        pixy_edma_cb,
        NULL);
}

static status_t pixy_wait_transfer(pixy_t *cam)
{
    uint32_t start_ms = g_systick_ms;
    while (!transferDone)
    {
        if ((g_systick_ms - start_ms) >= PIXY_I2C_TIMEOUT_MS)
        {
            LPI2C_MasterTransferAbortEDMA(cam->instance, &cam->edmaHandle);
            transferDone = true;
            return kStatus_Timeout;
        }
    }
    return s_transferStatus;
}

static status_t pixy_send(pixy_t *cam, const uint8_t *cmd, size_t len)
{
    transferDone     = false;
    s_transferStatus = kStatus_Success;
    lpi2c_master_transfer_t xfer = {
        .slaveAddress   = cam->address,
        .direction      = kLPI2C_Write,
        .subaddressSize = 0,
        .data           = (uint8_t *)cmd,
        .dataSize       = len,
        .flags          = kLPI2C_TransferDefaultFlag,
    };
    status_t s = LPI2C_MasterTransferEDMA(cam->instance, &cam->edmaHandle, &xfer);
    if (s != kStatus_Success) return s;
    return pixy_wait_transfer(cam);
}

static status_t pixy_recv(pixy_t *cam, uint8_t *buf, size_t len)
{
    transferDone     = false;
    s_transferStatus = kStatus_Success;
    lpi2c_master_transfer_t xfer = {
        .slaveAddress   = cam->address,
        .direction      = kLPI2C_Read,
        .subaddressSize = 0,
        .data           = buf,
        .dataSize       = len,
        .flags          = kLPI2C_TransferDefaultFlag,
    };
    status_t s = LPI2C_MasterTransferEDMA(cam->instance, &cam->edmaHandle, &xfer);
    if (s != kStatus_Success) return s;
    return pixy_wait_transfer(cam);
}

status_t pixy_set_led(pixy_t *cam, uint8_t r, uint8_t g, uint8_t b)
{
    uint8_t cmd[7] = {0xAE, 0xC1, 20, 3, r, g, b};
    status_t s = pixy_send(cam, cmd, sizeof(cmd));
    if (s != kStatus_Success) return s;
    SDK_DelayAtLeastUs(250U, SystemCoreClock);
    uint8_t resp[10] = {0};
    s = pixy_recv(cam, resp, sizeof(resp));
    if (s != kStatus_Success) return s;
    /* Only report success if Pixy really answered with a valid response header */
    if (resp[0] != 0xAF || resp[1] != 0xC1) return kStatus_Fail;
    return kStatus_Success;
}

status_t pixy_get_vectors(pixy_t *cam,
                          uint16_t *vectors,
                          size_t max_vectors,
                          size_t *num_vectors)
{
    if (cam == NULL || vectors == NULL || num_vectors == NULL) {
        return kStatus_InvalidArgument;
    }
    *num_vectors = 0;

    /* Passive diagnostics: record what this poll looked like (never alters the result) */
    pixy_frame_diag_t *fd = &cam->diag.frame;
    fd->i2c_status  = kStatus_Success;
    fd->sync_ok     = false;
    fd->packet_type = 0;
    fd->payload_len = 0;
    fd->checksum_ok = false;
    cam->diag.total_polls++;

    uint8_t cmd[6] = {0xAE, 0xC1, 48, 2, 1, 1};
    status_t s = pixy_send(cam, cmd, sizeof(cmd));
    if (s != kStatus_Success) { fd->i2c_status = s; return s; }

    /* Turnaround delay: give Pixy2 processor time to prepare the response */
    SDK_DelayAtLeastUs(250U, SystemCoreClock);

    uint8_t buf[100] = {0};
    s = pixy_recv(cam, buf, sizeof(buf));
    if (s != kStatus_Success) { fd->i2c_status = s; return s; }

    /* Validate Pixy2 response packet header: sync word 0xc1af (0xaf, 0xc1) */
    if (buf[0] != 0xAF || buf[1] != 0xC1) {
        return kStatus_Fail;
    }

    /* ---- diagnostics only: header type, length, checksum, payload copy ---- */
    fd->sync_ok     = true;
    fd->packet_type = buf[2];
    fd->payload_len = buf[3];
    if (buf[3] <= PIXY_DIAG_MAX_PAYLOAD) {
        uint16_t sum = 0;
        for (uint8_t i = 0; i < buf[3]; i++) {
            sum = (uint16_t)(sum + buf[6 + i]);
        }
        fd->checksum_ok = (sum == (uint16_t)(buf[4] | ((uint16_t)buf[5] << 8)));
        memcpy(fd->payload, &buf[6], buf[3]);
    }
    /* ---------------------------------------------------------------------- */

    /* Packet length includes 6 bytes of header (sync[2], type[1], len[1], checksum[2]) + payload */
    uint16_t packetLen = (uint16_t)buf[3] + 6U;
    if (packetLen > sizeof(buf)) {
        packetLen = sizeof(buf);
    }

    size_t   count = 0;
    uint16_t idx   = 6;

    while ((idx + 2U) <= packetLen && count < max_vectors) {
        uint8_t featType = buf[idx];
        uint8_t featLen  = buf[idx + 1];
        if (featLen == 0 || (idx + 2U + featLen) > packetLen) {
            break;
        }

        /* Feature type 1: Line tracking vectors */
        if (featType == 1U) {
            uint8_t *data = &buf[idx + 2];
            uint8_t  nvec = featLen / 6U;

            for (uint8_t i = 0; i < nvec && count < max_vectors; i++) {
                size_t off = i * 6U;
                vectors[4 * count + 0] = data[off + 0];
                vectors[4 * count + 1] = data[off + 1];
                vectors[4 * count + 2] = data[off + 2];
                vectors[4 * count + 3] = data[off + 3];
                count++;
            }
        }
        idx += 2U + featLen;
    }

    *num_vectors = count;
    return kStatus_Success;
}

/* ========================================================================= */
/* Camera-freeze diagnostics + Pixy LED visual confirmation                  */
/* ========================================================================= */

status_t pixy_init_led_with_selftest(pixy_t *cam, uint32_t timeout_ms)
{
    uint32_t start = g_systick_ms;
    status_t s;

    /* Pixy2 needs ~0.5-1.5 s to boot; keep trying until it ACKs the LED command */
    while ((s = pixy_set_led(cam, 255, 0, 0)) != kStatus_Success) {
        if ((g_systick_ms - start) >= timeout_ms) {
            return s;
        }
        SDK_DelayAtLeastUs(50000U, SystemCoreClock);
    }
    SDK_DelayAtLeastUs(250000U, SystemCoreClock);
    (void)pixy_set_led(cam, 0, 0, 255);
    SDK_DelayAtLeastUs(250000U, SystemCoreClock);
    return pixy_set_led(cam, 0, 255, 0);   /* Healthy = solid green */
}

void pixy_diag_reset(pixy_t *cam, uint32_t now_ms)
{
    pixy_diag_t *d = &cam->diag;
    d->latched_fault       = PIXY_FAULT_NONE;
    d->led_sync_pending    = false;
    d->last_led_try_ms     = now_ms;
    d->consecutive_errors  = 0;
    d->last_feature_pkt_ms = now_ms;
    d->have_prev           = false;
    d->prev_len            = 0;
    d->identical_start_ms  = now_ms;
    d->total_polls         = 0;
    d->i2c_errors          = 0;
    d->busy_packets        = 0;
    d->checksum_errors     = 0;
    d->max_identical_ms    = 0;
}

static void pixy_fault_color(pixy_fault_t f, uint8_t *r, uint8_t *g, uint8_t *b)
{
    switch (f) {
        case PIXY_FAULT_I2C_ERROR:    *r = 255; *g = 0;   *b = 0;   break; /* red */
        case PIXY_FAULT_CHECKSUM:     *r = 255; *g = 255; *b = 255; break; /* white */
        case PIXY_FAULT_VISION_STALL: *r = 255; *g = 0;   *b = 255; break; /* magenta */
        case PIXY_FAULT_FROZEN_FRAME: *r = 0;   *g = 0;   *b = 255; break; /* blue */
        default:                      *r = 0;   *g = 255; *b = 0;   break; /* green */
    }
}

static void pixy_latch(pixy_diag_t *d, pixy_fault_t f)
{
    d->latched_fault    = f;
    d->led_sync_pending = true;
    d->last_led_try_ms  = 0U;  /* force immediate first attempt */
}

void pixy_diag_update(pixy_t *cam, uint32_t now_ms, bool monitoring_active,
                      bool in_turn, size_t num_vectors)
{
    pixy_diag_t *d  = &cam->diag;
    pixy_frame_diag_t *f = &d->frame;

    if (!monitoring_active) {
        /* Parked / stopped: keep timers fresh so no fault can fire on start-up */
        d->consecutive_errors  = 0;
        d->last_feature_pkt_ms = now_ms;
        d->identical_start_ms  = now_ms;
        d->have_prev           = false;
    }
    else if (d->latched_fault == PIXY_FAULT_NONE) {
        if (f->i2c_status != kStatus_Success || !f->sync_ok) {
            /* Priority 1: I2C / sync failure */
            d->i2c_errors++;
            d->have_prev = false;
            d->consecutive_errors++;
            if (f->i2c_status == kStatus_Timeout ||
                d->consecutive_errors >= PIXY_DIAG_I2C_ERR_LIMIT) {
                pixy_latch(d, PIXY_FAULT_I2C_ERROR);
            }
        }
        else {
            d->consecutive_errors = 0;

            if (f->packet_type == 0x31U) {
                if (!f->checksum_ok) {
                    /* Priority 2: corrupted payload */
                    d->checksum_errors++;
                    pixy_latch(d, PIXY_FAULT_CHECKSUM);
                }
                else {
                    d->last_feature_pkt_ms = now_ms;

                    /* Priority 4: identical non-empty payload while turning */
                    if (in_turn && num_vectors > 0U && f->payload_len > 0U &&
                        f->payload_len <= PIXY_DIAG_MAX_PAYLOAD) {
                        if (d->have_prev && d->prev_len == f->payload_len &&
                            memcmp(d->prev_payload, f->payload, f->payload_len) == 0) {
                            uint32_t same_ms = now_ms - d->identical_start_ms;
                            if (same_ms > d->max_identical_ms) d->max_identical_ms = same_ms;
                            if (same_ms >= PIXY_DIAG_FROZEN_MS) {
                                pixy_latch(d, PIXY_FAULT_FROZEN_FRAME);
                            }
                        } else {
                            memcpy(d->prev_payload, f->payload, f->payload_len);
                            d->prev_len           = f->payload_len;
                            d->have_prev          = true;
                            d->identical_start_ms = now_ms;
                        }
                    } else {
                        d->have_prev          = false;
                        d->identical_start_ms = now_ms;
                    }
                }
            }
            else {
                /* Priority 3: Pixy answers but produces no line-feature frame */
                d->busy_packets++;
                d->have_prev = false;
                if ((now_ms - d->last_feature_pkt_ms) >= PIXY_DIAG_STALL_MS) {
                    pixy_latch(d, PIXY_FAULT_VISION_STALL);
                }
            }
        }
    }

    /* Apply (or retry applying) the latched fault color on the Pixy LED */
    if (d->led_sync_pending &&
        (d->last_led_try_ms == 0U || (now_ms - d->last_led_try_ms) >= PIXY_DIAG_LED_RETRY_MS)) {
        uint8_t r, g, b;
        pixy_fault_color(d->latched_fault, &r, &g, &b);
        d->last_led_try_ms = (now_ms == 0U) ? 1U : now_ms;
        if (pixy_set_led(cam, r, g, b) == kStatus_Success) {
            d->led_sync_pending = false;
        }
    }
}
