// SPDX-License-Identifier: GPL-2.0-only
/* Port of the SDM670 A5 loader and HFI rings. Based on Qualcomm's
 * cam_icp/icp_hw/a5_hw/a5_core.c and cam_icp/hfi.c.
 * Copyright (c) 2017-2019, The Linux Foundation. All rights reserved.
 */
#include "protocol.h"

static_assert(sizeof(struct hfi_qtbl_hdr) == 24, "ICP table header");
static_assert(sizeof(struct hfi_q_hdr) == 956, "ICP queue header");
static_assert(sizeof(struct hfi_qtbl) == 3848, "ICP table");
static_assert(sizeof(struct hfi_cmd_create_handle) == 28, "packed HFI ABI");
static_assert(sizeof(struct hfi_cmd_ipebps_async) == 40, "packed HFI ABI");

int icp_load_elf(void *buf, size_t cap, const void *data, size_t len)
{
	Elf32_Ehdr eh;
	Elf32_Phdr seg[16];
	bool entry = false;
	int i, j;

	if (len < sizeof(eh) || cap != FW_LEN)
		return -EINVAL;
	memcpy(&eh, data, sizeof(eh));
	if (memcmp(eh.e_ident, ELFMAG, SELFMAG) ||
	    eh.e_ident[EI_CLASS] != ELFCLASS32 || eh.e_ident[EI_DATA] != ELFDATA2LSB ||
	    eh.e_machine != EM_ARM || eh.e_type != ET_EXEC || eh.e_entry ||
	    eh.e_phentsize != sizeof(*seg) || !eh.e_phnum || eh.e_phnum > 16 ||
	    eh.e_phoff > len || eh.e_phnum > (len - eh.e_phoff) / sizeof(*seg))
		return -ENOEXEC;

	memcpy(seg, (const u8 *)data + eh.e_phoff, eh.e_phnum * sizeof(*seg));
	for (i = 0; i < eh.e_phnum; ++i) {
		Elf32_Phdr *p = &seg[i];

		if (p->p_type != PT_LOAD || !p->p_flags)
			continue;
		if (p->p_filesz > p->p_memsz || p->p_vaddr >= cap ||
		    p->p_memsz > cap - p->p_vaddr || p->p_offset > len ||
		    p->p_filesz > len - p->p_offset)
			return -EFBIG;
		for (j = 0; j < i; j++) {
			Elf32_Phdr *prev = &seg[j];

			if (prev->p_type == PT_LOAD && prev->p_flags &&
			    prev->p_vaddr < p->p_vaddr + p->p_memsz &&
			    p->p_vaddr < prev->p_vaddr + prev->p_memsz)
				return -ENOEXEC;
		}
		if (!p->p_vaddr && p->p_filesz && (p->p_flags & PF_X))
			entry = true;
	}
	if (!entry)
		return -ENOEXEC;
	memset(buf, 0, cap);
	for (i = 0; i < eh.e_phnum; ++i) {
		Elf32_Phdr *p = &seg[i];

		if (p->p_type == PT_LOAD && p->p_flags && p->p_filesz)
			memcpy((u8 *)buf + p->p_vaddr, (const u8 *)data + p->p_offset,
			       p->p_filesz);
	}
	return 0;
}

void icp_queues_init(struct hfi_qtbl *t)
{
	static const u32 iova[] = { CMD_IOVA, MSG_IOVA, DEBUG_IOVA };
	static const u32 size[] = { ICP_CMD_Q_SIZE_IN_BYTES, ICP_MSG_Q_SIZE_IN_BYTES,
				    ICP_DBG_Q_SIZE_IN_BYTES };
	struct hfi_qtbl_hdr *hdr = &t->q_tbl_hdr;
	int i;

	memset(t, 0, sizeof(*t));
	hdr->qtbl_version = ~0U;
	hdr->qtbl_size = sizeof(*t);
	hdr->qtbl_qhdr0_offset = sizeof(*hdr);
	hdr->qtbl_qhdr_size = sizeof(struct hfi_q_hdr);
	hdr->qtbl_num_q = ICP_HFI_NUMBER_OF_QS;
	hdr->qtbl_num_active_q = ICP_HFI_NUMBER_OF_ACTIVE_QS;

	for (i = 0; i < ICP_HFI_NUMBER_OF_QS; ++i) {
		struct hfi_q_hdr *q = &t->q_hdr[i];

		q->qhdr_status = QHDR_ACTIVE;
		q->qhdr_type = i;
		q->qhdr_start_addr = iova[i];
		q->qhdr_q_size = size[i] / 4;
		q->qhdr_rx_wm = SET;
		q->qhdr_tx_wm = i == Q_DBG ? SET_WM : SET;
		q->qhdr_rx_req = i == Q_DBG ? RESET : SET;
	}
	dma_wmb();
}

/* Indices are in words, packet lengths in bytes. Leave a guard word. */
int icp_push(struct hfi_q_hdr *q, u32 *ring, const u32 *pkt, size_t bytes)
{
	u32 r = READ_ONCE(q->qhdr_read_idx), w = READ_ONCE(q->qhdr_write_idx);
	u32 n, i;

	if (r >= WORDS || w >= WORDS || q->qhdr_q_size != WORDS)
		return -EPROTO;
	if (bytes < 8 || bytes >= WORDS * 4 || bytes % 4 || pkt[0] != bytes)
		return -EINVAL;
	n = bytes / 4;
	if (n > (r + WORDS - w - 1) % WORDS)
		return -ENOSPC;
	dma_mb();
	for (i = 0; i < n; i++)
		ring[(w + i) % WORDS] = pkt[i];
	dma_wmb();
	WRITE_ONCE(q->qhdr_write_idx, (w + n) % WORDS);
	return 0;
}

int icp_pop(struct hfi_q_hdr *q, const u32 *ring, u32 *out, size_t max_bytes)
{
	u32 r = READ_ONCE(q->qhdr_read_idx), w = READ_ONCE(q->qhdr_write_idx);
	u32 len, i;

	if (r >= WORDS || w >= WORDS || q->qhdr_q_size != WORDS)
		return -EPROTO;
	if (r == w)
		return -EAGAIN;
	dma_rmb();
	len = READ_ONCE(ring[r]);
	if (len < 8 || len % 4 || len > max_bytes ||
	    len / 4 > (w + WORDS - r) % WORDS)
		return -EPROTO;
	out[0] = len;
	for (i = 1; i < len / 4; i++)
		out[i] = READ_ONCE(ring[(r + i) % WORDS]);
	dma_mb();
	WRITE_ONCE(q->qhdr_read_idx, (r + len / 4) % WORDS);
	return len;
}
