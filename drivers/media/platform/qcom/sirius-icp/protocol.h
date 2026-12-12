/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef SIRIUS_ICP_PROTOCOL_H
#define SIRIUS_ICP_PROTOCOL_H
#ifdef __KERNEL__
#include <linux/elf.h>
#include <linux/errno.h>
#include <linux/mutex.h>
#include <linux/string.h>
#include <linux/dma-mapping.h>
#else
#include <elf.h>
#include <stdbool.h>
#include <stdint.h>
#include <errno.h>
#include <string.h>
#include <stdatomic.h>
#define __iomem
#define __packed __attribute__((__packed__))
typedef uint32_t u32;
typedef uint64_t u64;
typedef uint8_t u8;
struct mutex { int unused; };
#define dma_wmb() atomic_thread_fence(memory_order_release)
#define dma_rmb() atomic_thread_fence(memory_order_acquire)
#define dma_mb() atomic_thread_fence(memory_order_seq_cst)
#define READ_ONCE(x) __atomic_load_n(&(x), __ATOMIC_RELAXED)
#define WRITE_ONCE(x, v) __atomic_store_n(&(x), (v), __ATOMIC_RELAXED)
#define static_assert _Static_assert
#endif
#include "hfi/hfi_reg.h"
#include "hfi/hfi_sys_defs.h"
#include "hfi/hfi_session_defs.h"

/* The geometry follows msm_cam_smmu_icp in sdm670-camera.dtsi. */
#define FW_LEN          0x00500000U
#define SHARED_BASE     0x07400000U
#define SHARED_LEN      0x09600000U
#define HEAP_BASE       0x10a00000U
#define HEAP_LEN        0x00100000U
#define TRACE_BASE      0x10b00000U
#define IO_BASE         0x10c00000U
#define IO_LEN          0xcf300000U
#define QTABLE_IOVA     SHARED_BASE
#define CMD_IOVA        (SHARED_BASE + 0x200000)
#define MSG_IOVA        (SHARED_BASE + 0x400000)
#define DEBUG_IOVA      (SHARED_BASE + 0x600000)
#define SFR_IOVA        (SHARED_BASE + 0x800000)
#define WORDS           (ICP_CMD_Q_SIZE_IN_BYTES / 4)
#define MAX_REPLY_WORDS ICP_HFI_MAX_PKT_SIZE_MSGQ_IN_WORDS

int icp_load_elf(void *buf, size_t cap, const void *data, size_t len);
void icp_queues_init(struct hfi_qtbl *t);
int icp_push(struct hfi_q_hdr *q, u32 *ring, const u32 *pkt, size_t bytes);
int icp_pop(struct hfi_q_hdr *q, const u32 *ring, u32 *out, size_t max_bytes);
#endif
