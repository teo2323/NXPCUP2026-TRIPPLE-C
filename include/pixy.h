#ifndef PIXY_H_
#define PIXY_H_

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "fsl_common.h"
#include "fsl_lpi2c_edma.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Camera-freeze diagnostics (non-intrusive, see pixy_diag_update) ---- */

#define PIXY_DIAG_MAX_PAYLOAD        94U    /* 100-byte read buffer - 6-byte header */
#define PIXY_DIAG_STALL_MS           150U   /* No 0x31 frame while I2C still answers */
#define PIXY_DIAG_FROZEN_MS          250U   /* Identical non-empty payload while turning */
#define PIXY_DIAG_I2C_ERR_LIMIT      2U     /* Consecutive I2C/sync errors (timeout = immediate) */
#define PIXY_DIAG_LED_RETRY_MS       100U   /* Retry period for applying a latched fault LED */

typedef enum {
    PIXY_FAULT_NONE = 0,
    PIXY_FAULT_I2C_ERROR,      /* LED RED     */
    PIXY_FAULT_CHECKSUM,       /* LED WHITE   */
    PIXY_FAULT_VISION_STALL,   /* LED MAGENTA */
    PIXY_FAULT_FROZEN_FRAME    /* LED BLUE    */
} pixy_fault_t;

/* Filled passively by every pixy_get_vectors() call. */
typedef struct {
    status_t i2c_status;
    bool     sync_ok;                              /* header == 0xAF 0xC1 */
    uint8_t  packet_type;                          /* 0x31 = line features, 0x03 = busy/error */
    uint8_t  payload_len;                          /* header length byte */
    bool     checksum_ok;                          /* 16-bit payload sum matches header */
    uint8_t  payload[PIXY_DIAG_MAX_PAYLOAD];       /* copy of payload (for freeze detection) */
} pixy_frame_diag_t;

typedef struct {
    pixy_frame_diag_t frame;                       /* Last polled frame */

    pixy_fault_t latched_fault;
    bool         led_sync_pending;
    uint32_t     last_led_try_ms;

    uint8_t      consecutive_errors;
    uint32_t     last_feature_pkt_ms;

    bool         have_prev;
    uint8_t      prev_payload[PIXY_DIAG_MAX_PAYLOAD];
    uint8_t      prev_len;
    uint32_t     identical_start_ms;

    /* Counters (inspect in debugger) */
    uint32_t     total_polls;
    uint32_t     i2c_errors;
    uint32_t     busy_packets;
    uint32_t     checksum_errors;
    uint32_t     max_identical_ms;
} pixy_diag_t;

typedef struct {
    LPI2C_Type                   *instance;
    uint8_t                       address;
    lpi2c_master_edma_handle_t    edmaHandle;
    pixy_diag_t                   diag;
} pixy_t;


void pixy_init(pixy_t *cam,
               LPI2C_Type *inst,
               uint8_t addr,
               edma_handle_t *rxHandle,
               edma_handle_t *txHandle);


status_t pixy_set_led(pixy_t *cam, uint8_t r, uint8_t g, uint8_t b);


status_t pixy_get_vectors(pixy_t *cam,
                          uint16_t *vectors,
                          size_t max_vectors,
                          size_t *num_vectors);

/** Wait (up to timeout_ms) for Pixy to boot, then flash Red->Blue->Green. Leaves LED solid green. */
status_t pixy_init_led_with_selftest(pixy_t *cam, uint32_t timeout_ms);

/** Clear diagnostic state and any latched fault (does NOT touch the LED). */
void pixy_diag_reset(pixy_t *cam, uint32_t now_ms);

/**
 * Evaluate the last pixy_get_vectors() result; latch a fault and show it on the Pixy LED.
 * Call once per control-loop iteration, AFTER steering/motors were updated.
 * @param monitoring_active true only while the robot is actually driving
 * @param in_turn           true while in a curve / steering is significantly deflected
 * @param num_vectors       vector count returned by the last pixy_get_vectors()
 */
void pixy_diag_update(pixy_t *cam, uint32_t now_ms, bool monitoring_active,
                      bool in_turn, size_t num_vectors);

#ifdef __cplusplus
}
#endif

#endif
