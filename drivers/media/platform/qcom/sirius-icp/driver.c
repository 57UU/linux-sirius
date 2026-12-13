// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sirius SDM670/710 camera image co-processor.
 * Derived from the downstream Qualcomm cam_icp and cam_smmu drivers.
 * Copyright (c) 2017-2019, The Linux Foundation. All rights reserved.
 *
 * Offline RAW10 to P010. CAMSS owns the sensor and IFE. Only the ICP
 * stream IDs are attached to this device.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/interconnect.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/vmalloc.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/miscdevice.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>
#include "dmabuf.h"

enum { FW, QTABLE, CMD, MSG, DEBUG_Q, SFR, HEAP, TRACE, CONFIG_BUF, CDM, RAW, PROCESSED, NBUF };
struct layout {
	u32 addr;
	u32 size;
};

static const struct layout regions[NBUF] = {
	[FW]      = { 0, FW_LEN },
	[QTABLE]  = { QTABLE_IOVA, SZ_1M },
	[CMD]     = { CMD_IOVA, SZ_1M },
	[MSG]     = { MSG_IOVA, SZ_1M },
	[DEBUG_Q] = { DEBUG_IOVA, SZ_1M },
	[SFR]     = { SFR_IOVA, SZ_8K },
	[HEAP]    = { HEAP_BASE, HEAP_LEN },
	[CONFIG_BUF] = { CONFIG_IOVA, SZ_1M },
	[CDM] = { CDM_BASE, SZ_1M },
	[RAW] = { RAW_BASE, SZ_1M },
	[PROCESSED] = { P010_BASE, SZ_1M },
	/* Private trace sink for the QDSS window. */
	[TRACE]   = { TRACE_BASE, SZ_1M },
};

struct icp_buffer {
	void *cpu;
	dma_addr_t dma;
	size_t mapped, size;
};

struct batch {
	struct bps_format fmt;
	u8 *in, *out;
	struct bps_imports *imports;
	const int *ccm;
	struct file *stream;
	u32 count;
};

static const struct {
	const char *id;
	unsigned long rate;
} rates[] = {
	{ "fast-ahb", 200000000 }, { "cpas-ahb", 80000000 },
	{ "icp", 400000000 }, { "bps", 404000000 },
	{ "ipe0", 404000000 }, { "ipe1", 404000000 },
};

struct icp {
	struct device *dev;
	struct platform_device *pool;
	struct iommu_domain *domain;
	struct icp_buffer buf[NBUF];
	struct dev_pm_domain_list *pds;
	struct clk_bulk_data *clks;
	int nclk, irq;
	struct icc_bulk_data paths[3];
	struct clk *sources[ARRAY_SIZE(rates)];
	unsigned long saved[ARRAY_SIZE(rates)];
	int domains_on, clocks_on;
	struct mutex lock;
	void __iomem *base, *cpas;
	u32 caps;
	struct completion done;
	u32 irq_status;
	u32 hw, ver, init_response, last_msg, cmd_read, msg_write;
	u32 reply[MAX_REPLY_WORDS];
	unsigned int irqs, pings, opened, closed, configured;
	bool config, bps;
	struct batch *batch;
	struct miscdevice misc;
	/* A single opt-in session, owned by an open file description. No
	 * userspace pointers or stack-backed batch data survive the ioctl. */
	struct file *owner;
	struct bps_imports pinned;
	struct bps_format format;
	u32 handle, cdm;
	unsigned long expires;
	struct delayed_work idle;
	u64 frame_us;
	u32 dma_frames;
	u32 frames;
	const char *phase;
	int result;
};

/* ICP's private SMMUv2 context is quiescent here. Clear all PTEs,
 * then invalidate that context once before returning ANY page. This
 * avoids a register access per 4 KiB leaf on the Snapdragon SMMU.
 */
static void unmap_all(struct icp *s, struct bps_imports *images, u32 frames)
{
	struct iommu_domain *domain = s->domain;
	struct iommu_iotlb_gather gather;
	bool grouped = !domain->is_iommupt && domain->ops->flush_iotlb_all;
	u32 count = images ? 2 * frames : 0;
	bool dirty = false;

	iommu_iotlb_gather_init(&gather);
	gather.queued = grouped;
	for (u32 i = 0; i < NBUF + count; ++i) {
		unsigned long iova;
		size_t size, done;

		if (i < NBUF) {
			iova = regions[i].addr;
			size = s->buf[i].mapped;
		} else {
			struct bps_import *image = &images->plane[i - NBUF];

			iova = image->iova;
			size = image->mapped;
		}
		if (!size)
			continue;
		if (grouped)
			done = iommu_unmap_fast(domain, iova, size, &gather);
		else
			done = iommu_unmap(domain, iova, size);
		if (done != size)
			dev_err(s->dev, "incomplete unmap %zu/%zu\n", done, size);
		dirty = true;
	}
	if (grouped && dirty)
		iommu_flush_iotlb_all(domain);
}

static void release_mem(struct icp *s)
{
	int i;

	for (i = NBUF - 1; i >= 0; i--) {
		struct icp_buffer *b = &s->buf[i];

		if (b->cpu)
			dma_free_wc(&s->pool->dev, b->size, b->cpu, b->dma);
		memset(b, 0, sizeof(*b));
	}
}

static int alloc_region(struct icp *s, unsigned int i)
{
	struct device *alloc = &s->pool->dev;
	struct icp_buffer *b = &s->buf[i];
	const struct layout *l = &regions[i];
	struct sg_table pages;
	int ret, flags = IOMMU_READ | IOMMU_WRITE;
	ssize_t len;

	b->size = l->size;
	if (s->bps && i == RAW)
		b->size = PAGE_ALIGN(s->batch->fmt.raw_bytes);
	if (s->bps && i == PROCESSED)
		b->size = PAGE_ALIGN(s->batch->fmt.p010_bytes) + PAGE_SIZE;
	b->cpu = dma_alloc_wc(alloc, b->size, &b->dma, GFP_KERNEL);
	if (!b->cpu)
		return -ENOMEM;
	memset(b->cpu, 0, b->size);
	ret = dma_get_sgtable_attrs(alloc, &pages, b->cpu, b->dma, b->size,
				    DMA_ATTR_WRITE_COMBINE);
	if (ret)
		return ret;
	if (i == FW)
		flags |= IOMMU_PRIV;
	else
		flags |= IOMMU_NOEXEC;

	len = iommu_map_sgtable(s->domain, l->addr, &pages, flags);
	sg_free_table(&pages);
	if (len < 0)
		return len;
	b->mapped = len;
	return len == b->size ? 0 : -EIO;
}

static int prepare_mem(struct icp *s)
{
	const struct firmware *fw;
	const char *name;
	int ret, i;

	s->phase = "firmware";
	ret = device_property_read_string(s->dev, "firmware-name", &name);
	if (ret)
		return ret;
	ret = request_firmware_direct(&fw, name, s->dev);
	if (ret)
		return dev_err_probe(s->dev, ret, "cannot load %s\n", name);
	if (!fw->size || fw->size > SZ_8M) {
		ret = -EFBIG;
		goto out;
	}
	s->phase = "map";
	for (i = 0; i < NBUF; i++) {
		if (s->batch->imports && (i == RAW || i == PROCESSED))
			continue;
		ret = alloc_region(s, i);
		if (ret) {
			dev_err(s->dev, "IOVA region %d failed: %d\n", i, ret);
			goto out;
		}
	}
	s->phase = "elf";
	ret = icp_load_elf(s->buf[FW].cpu, FW_LEN, fw->data, fw->size);
	if (ret)
		goto out;
	icp_queues_init(s->buf[QTABLE].cpu);
	((struct sfr_buf *)s->buf[SFR].cpu)->size = ICP_MSG_SFR_SIZE_IN_BYTES;
	dma_wmb();
out:
	release_firmware(fw);
	return ret;
}

static void power_down(struct icp *s)
{
	int i;

	if (s->clocks_on)
		clk_bulk_disable_unprepare(s->clocks_on, s->clks);
	s->clocks_on = 0;
	for (i = ARRAY_SIZE(rates) - 1; i >= 0; --i) {
		if (s->saved[i] && s->saved[i] != rates[i].rate)
			clk_set_rate(s->sources[i], s->saved[i]);
		s->saved[i] = 0;
	}
	while (s->domains_on > 0)
		pm_runtime_put_sync(s->pds->pd_devs[--s->domains_on]);
	icc_bulk_disable(ARRAY_SIZE(s->paths), s->paths);
}

static int power_up(struct icp *s)
{
	int i, ret;

	s->phase = "bandwidth";
	ret = icc_bulk_enable(ARRAY_SIZE(s->paths), s->paths);
	if (ret)
		return ret;
	ret = icc_bulk_set_bw(ARRAY_SIZE(s->paths), s->paths);
	if (ret)
		goto fail;
	/* TITAN_TOP and the bus clocks must be on before reading CPAS_TOP.
	 * The common downstream DT includes IPE1 even on single-IPE silicon.
	 */
	for (i = 0; i < s->pds->num_pds; ++i) {
		int j, first = i ? i + 2 : 0, last = i + 3;
		int n = i ? 4 : 7;

		if (i == 3 && !(s->caps & BIT(13)))
			break;
		s->phase = "domains";
		ret = pm_runtime_resume_and_get(s->pds->pd_devs[i]);
		if (ret < 0)
			goto fail;
		s->domains_on++;
		s->phase = "rates";
		for (j = first; j < last; ++j) {
			s->saved[j] = clk_get_rate(s->sources[j]);
			ret = clk_set_rate(s->sources[j], rates[j].rate);
			if (ret)
				goto fail;
		}
		s->phase = "clocks";
		ret = clk_bulk_prepare_enable(n, s->clks + s->clocks_on);
		if (ret)
			goto fail;
		s->clocks_on += n;
		if (!i) {
			s->phase = "capabilities";
			s->caps = readl(s->cpas + 8);
			dev_info(s->dev, "Titan %#x CPAS %#x caps %#x\n",
				 readl(s->cpas), readl(s->cpas + 4), s->caps);
			if (s->caps == U32_MAX || !(s->caps & BIT(12)) ||
			    !(s->caps & BIT(10))) {
				ret = -ENODEV;
				goto fail;
			}
		}
	}
	s->phase = "version";
	s->hw = readl(s->base + HFI_REG_A5_HW_VERSION);
	if (!s->hw || s->hw == U32_MAX) {
		ret = -ENODEV;
		goto fail;
	}
	return 0;
fail:
	power_down(s);
	return ret;
}

static irqreturn_t icp_irq(int irq, void *data)
{
	struct icp *s = data;
	u32 val = readl(s->base + HFI_REG_A5_CSR_A2HOSTINTSTATUS);

	if (!val)
		return IRQ_NONE;
	writel(val, s->base + HFI_REG_A5_CSR_A2HOSTINTCLR);
	s->irq_status |= val;
	s->irqs++;
	complete(&s->done);
	return IRQ_HANDLED;
}

static int command(struct icp *s, const u32 *cmd, size_t size,
		   u32 wanted, unsigned int min_len)
{
	struct hfi_qtbl *tbl = s->buf[QTABLE].cpu;
	unsigned long deadline = jiffies + msecs_to_jiffies(1500);
	int ret;

	reinit_completion(&s->done);
	ret = icp_push(&tbl->q_hdr[Q_CMD], s->buf[CMD].cpu, cmd, size);
	if (ret)
		return ret;
	if (!wanted)
		return 0;
	writel(INTR_ENABLE, s->base + HFI_REG_A5_CSR_HOST2ICPINT);
	do {
		if (READ_ONCE(s->irq_status) & (INTR_ENABLE_WD0 | INTR_ENABLE_WD1))
			return -EIO;
		ret = icp_pop(&tbl->q_hdr[Q_MSG], s->buf[MSG].cpu, s->reply, sizeof(s->reply));
		if (ret == -EAGAIN) {
			wait_for_completion_timeout(&s->done, msecs_to_jiffies(10));
			continue;
		}
		if (ret < 0)
			return ret;
		s->last_msg = s->reply[1];
		if (s->last_msg == HFI_MSG_EVENT_NOTIFY)
			return -EREMOTEIO;
		if (s->last_msg == wanted)
			return ret >= min_len ? 0 : -EPROTO;
		if (s->last_msg != HFI_MSG_SYS_IDLE && s->last_msg != HFI_MSG_SYS_DEBUG)
			return -EPROTO;
	} while (time_before(jiffies, deadline));
	return -ETIMEDOUT;
}

static void fw_errors(struct icp *s)
{
	struct hfi_qtbl *t = s->buf[QTABLE].cpu;
	struct hfi_q_hdr *q = &t->q_hdr[Q_DBG];
	u32 *ring = s->buf[DEBUG_Q].cpu;
	u32 r = 0, w = READ_ONCE(q->qhdr_write_idx);
	struct sfr_buf *sfr = s->buf[SFR].cpu;
	u32 j, lines = 0;

	dma_rmb();
	dev_info(s->dev, "event: %08x %08x %08x %08x %08x %08x %08x, sfr %.160s dbg %u\n",
		 s->reply[0], s->reply[1], s->reply[2], s->reply[3], s->reply[4],
		 s->reply[5], s->reply[6], sfr->msg, w);
	if (w > ICP_DBG_Q_SIZE_IN_BYTES / 4)
		return;
	while (w - r >= 6 && lines < 8) {
		u32 n = READ_ONCE(ring[r]);
		char text[171];

		if (n < 24 || n % 4 || n / 4 > w - r)
			break;
		if (ring[r + 2] & 0x18) {
			for (j = 0; j < min(170U, n - 24); j++) {
				char c = ((char *)&ring[r + 6])[j];

				text[j] = c >= ' ' && c <= '~' ? c : ' ';
			}
			text[j] = 0;
			dev_info(s->dev, "A5: %s\n", text);
			lines++;
		}
		r += n / 4;
	}
}

static int process_bps(struct icp *s, u32 handle, u32 cdm, u32 seq, u32 slot)
{
	u32 cmd[] = { 40, HFI_CMD_IPEBPS_ASYNC_COMMAND_INDIRECT,
		HFI_IPEBPS_CMD_OPCODE_BPS_FRAME_PROCESS, 1, 0, seq, 0, 1,
		handle, CONFIG_IOVA + FRAME_OFF };
	struct batch *b = s->batch;
	const struct bps_format *fmt = &b->fmt;
	u8 *out = s->buf[PROCESSED].cpu;
	u8 *in = s->buf[RAW].cpu;
	u8 *result;
	ktime_t start;
	int ret;

	s->phase = "bps-frame";
	/* Require the tested CONFIG_IO budget before submitting stripes. */
	if (cdm > regions[CDM].size || cdm < fmt->mode->cdm_bytes)
		return -EPROTO;
	bps_setup(s->buf[CONFIG_BUF].cpu, cdm, seq, fmt, slot, b->ccm);
	if (!b->imports) {
		if (b->in)
			memcpy(in, b->in + (seq - 1) * fmt->raw_bytes, fmt->raw_bytes);
		else
			raw_pattern(in, fmt, seq == 2);
		memset(out, 0xa5, s->buf[PROCESSED].size);
	}
	dma_wmb();
	start = ktime_get();
	ret = command(s, cmd, sizeof(cmd), HFI_MSG_IPEBPS_ASYNC_COMMAND_INDIRECT_ACK, 56);
	s->frame_us += ktime_us_delta(ktime_get(), start);
	if (ret)
		return ret;
	if (s->reply[2] != cmd[2] || s->reply[3] != cmd[3] ||
	    s->reply[5] != seq || s->reply[7] || s->reply[8])
		return -EREMOTEIO;
	dma_rmb();
	if (b->imports) {
		s->dma_frames++;
		s->frames++;
		return 0;
	}
	/* Synthetic frames are checked immediately and share one output. */
	result = b->out + (b->in ? seq - 1 : 0) * fmt->p010_bytes;
	if (memchr_inv(out + fmt->p010_bytes, 0xa5, PAGE_SIZE))
		return -EOVERFLOW;
	memcpy(result, out, fmt->p010_bytes);
	if (!b->in) {
		s->phase = "check-pattern";
		ret = check_pattern((uint16_t *)result, fmt, seq == 2);
		if (ret)
			return ret;
	}
	s->frames++;
	return 0;
}

static int configure(struct icp *s, u32 type, u32 handle)
{
	bool bps = type == HFI_IPEBPS_HANDLE_TYPE_BPS;
	u32 cmd[] = { 40, HFI_CMD_IPEBPS_ASYNC_COMMAND_INDIRECT,
		bps ? HFI_IPEBPS_CMD_OPCODE_BPS_CONFIG_IO : HFI_IPEBPS_CMD_OPCODE_IPE_CONFIG_IO,
		type, 0, 0, 0, 1, handle, CONFIG_IOVA };
	int ret;

	s->phase = "config";
	setup_config(s->buf[CONFIG_BUF].cpu, type, &s->batch->fmt);
	dma_wmb();
	ret = command(s, cmd, sizeof(cmd), HFI_MSG_IPEBPS_ASYNC_COMMAND_INDIRECT_ACK,
		      bps ? 48 : 56);
	if (ret)
		return ret;
	dev_info(s->dev, "CONFIG_IO type=%u len=%u err=%u rc=%u scratch=%u cdm=%u\n",
		 type, s->reply[0], s->reply[7], s->reply[8], bps ? 0 : s->reply[9],
		 bps ? s->reply[9] : s->reply[10]);
	if (s->reply[2] != cmd[2] || s->reply[3] != type ||
	    s->reply[7] || s->reply[8])
		return -EREMOTEIO;
	s->configured++;
	if (bps && s->bps) {
		u32 cdm = s->reply[9];

		s->cdm = cdm;
		for (u32 seq = 1; seq <= s->batch->count; ++seq) {
			ret = process_bps(s, handle, cdm, seq, s->batch->imports ? seq - 1 : 0);
			if (ret)
				return ret;
		}
	}
	return 0;
}

static int destroy_session(struct icp *s, u32 type, u32 handle)
{
	u32 destroy[] = { 44, HFI_CMD_IPEBPS_ASYNC_COMMAND_DIRECT,
		type == HFI_IPEBPS_HANDLE_TYPE_BPS ? HFI_IPEBPS_CMD_OPCODE_BPS_DESTROY :
			HFI_IPEBPS_CMD_OPCODE_IPE_DESTROY, type, 0, 0, 0, 1, handle, 0, 0 };
	int ret;

	s->phase = "destroy";
	ret = command(s, destroy, sizeof(destroy), HFI_MSG_IPEBPS_ASYNC_COMMAND_DIRECT_ACK, 32);
	if (ret)
		return ret;
	if (s->reply[2] != destroy[2] || s->reply[3] != type || s->reply[7])
		return -EREMOTEIO;
	s->closed++;
	return 0;
}

static int check_session(struct icp *s, u32 type)
{
	u32 create[] = { 28, HFI_CMD_IPEBPS_CREATE_HANDLE, type, type, 0, 0, 0 };
	int ret;

	s->phase = "create";
	ret = command(s, create, sizeof(create), HFI_MSG_IPEBPS_CREATE_HANDLE_ACK, 32);
	if (ret)
		return ret;
	if (s->reply[2] || s->reply[4] != type || s->reply[5])
		return -EREMOTEIO;
	s->opened++;
	s->handle = s->reply[3];
	if (s->config) {
		ret = configure(s, type, s->handle);
		if (ret)
			return ret;
	}
	if (s->batch->stream)
		return 0;
	return destroy_session(s, type, s->handle);
}

static int transact(struct icp *s, bool sessions)
{
	void __iomem *base = s->base;
	u32 debug[] = { 24, HFI_CMD_SYS_SET_PROPERTY, 1, HFI_PROP_SYS_DEBUG_CFG,
			0x1f, HFI_DEBUG_MODE_QUEUE };
	u32 init[] = { 8, HFI_CMD_SYS_INIT };
	u32 ping[] = { 16, HFI_CMD_SYS_PING, 0x71517151, 0x42184218 };
	u32 ubwc[] = { 24, HFI_CMD_SYS_SET_PROPERTY, 1, HFI_PROP_SYS_UBWC_CFG, 0x73, 0x1cf };
	int ret, i;

	s->phase = "boot";
	writel(ICP_FLAG_CSR_A5_EN, base + HFI_REG_A5_CSR_A5_CONTROL);
	writel(0x10, base + HFI_REG_A5_CSR_NSEC_RESET);
	writel(ICP_FLAG_A5_CTRL_EN, base + HFI_REG_A5_CSR_A5_CONTROL);
	writel(QTABLE_IOVA, base + HFI_REG_QTBL_PTR);
	writel(SFR_IOVA, base + HFI_REG_SFR_PTR);
	writel(SHARED_BASE, base + HFI_REG_SHARED_MEM_PTR);
	writel(SHARED_LEN, base + HFI_REG_SHARED_MEM_SIZE);
	writel(HEAP_BASE, base + HFI_REG_UNCACHED_HEAP_PTR);
	writel(HEAP_LEN, base + HFI_REG_UNCACHED_HEAP_SIZE);
	writel(TRACE_BASE, base + HFI_REG_QDSS_IOVA);
	writel(SZ_1M, base + HFI_REG_QDSS_IOVA_SIZE);
	writel(IO_BASE, base + HFI_REG_IO_REGION_IOVA);
	writel(IO_LEN, base + HFI_REG_IO_REGION_SIZE);
	writel(ICP_INIT_REQUEST_SET, base + HFI_REG_HOST_ICP_INIT_REQUEST);
	ret = readl_poll_timeout(base + HFI_REG_ICP_HOST_INIT_RESPONSE,
				 s->init_response, s->init_response != 0, 100, 1000000);
	s->ver = readl(base + HFI_REG_FW_VERSION);
	if (ret)
		return ret;
	if (s->init_response != ICP_INIT_RESP_SUCCESS)
		return -EREMOTEIO;

	s->phase = "sys-init";
	writel(INTR_ENABLE | INTR_ENABLE_WD0 | INTR_ENABLE_WD1,
	       base + HFI_REG_A5_CSR_A2HOSTINTEN);
	ret = command(s, init, sizeof(init), HFI_MSG_SYS_INIT_DONE, 16);
	if (ret || s->reply[2])
		return ret ?: -EREMOTEIO;

	if (s->bps) {
		ret = command(s, debug, sizeof(debug), 0, 0);
		if (ret)
			return ret;
	}
	s->phase = "ubwc";
	ret = command(s, ubwc, sizeof(ubwc), 0, 0);
	if (ret)
		return ret;
	s->phase = "ping";
	for (i = 0; i < 3; ++i) {
		ping[2]++;
		ret = command(s, ping, sizeof(ping), HFI_MSG_SYS_PING_ACK, 16);
		if (ret || s->reply[2] != ping[2] || s->reply[3] != ping[3])
			return ret ?: -EPROTO;
		s->pings++;
	}
	if (sessions) {
		if (s->config && s->ver != 0x01000100)
			return -EPROTONOSUPPORT;
		if (s->batch->imports || s->batch->in || s->batch->fmt.width > 640)
			return check_session(s, HFI_IPEBPS_HANDLE_TYPE_BPS);
		for (i = HFI_IPEBPS_HANDLE_TYPE_BPS; i <= HFI_IPEBPS_HANDLE_TYPE_IPE_NON_RT; ++i) {
			ret = check_session(s, i);
			if (ret)
				return ret;
		}
	}
	return 0;
}

static void stop_cpu(struct icp *s)
{
	struct hfi_qtbl *t = s->buf[QTABLE].cpu;
	void __iomem *base = s->base;
	u32 val;

	readl_poll_timeout(base + HFI_REG_A5_CSR_A5_STATUS, val,
			   val & ICP_CSR_A5_STATUS_WFI, 200, 50000);
	writel(0, base + HFI_REG_A5_CSR_A2HOSTINTEN);
	disable_irq(s->irq);
	val = readl(base + HFI_REG_A5_CSR_A5_CONTROL);
	val &= ~(ICP_FLAG_CSR_A5_EN | ICP_FLAG_CSR_WAKE_UP_EN);
	writel(val, base + HFI_REG_A5_CSR_A5_CONTROL);
	val = readl(base + HFI_REG_A5_CSR_NSEC_RESET);
	writel(val, base + HFI_REG_A5_CSR_NSEC_RESET);
	writel(0, base + HFI_REG_HOST_ICP_INIT_REQUEST);
	readl(base + HFI_REG_A5_CSR_A5_CONTROL);
	s->cmd_read = READ_ONCE(t->q_hdr[Q_CMD].qhdr_read_idx);
	s->msg_write = READ_ONCE(t->q_hdr[Q_MSG].qhdr_write_idx);
}

/* All session transitions are serialized with normal jobs and removal. */
static void end_stream(struct icp *s, int error)
{
	lockdep_assert_held(&s->lock);
	if (!s->owner)
		return;

	cancel_delayed_work(&s->idle);
	if (!error)
		error = destroy_session(s, HFI_IPEBPS_HANDLE_TYPE_BPS, s->handle);
	stop_cpu(s);
	if (error)
		fw_errors(s);
	power_down(s);
	unmap_all(s, &s->pinned, 1);
	release_mem(s);
	bps_import_detach(&s->pinned);
	bps_import_put(&s->pinned);
	memset(&s->pinned, 0, sizeof(s->pinned));
	s->owner = NULL;
	s->result = error;
	s->phase = error ? "stream-error" : "complete";
}

static void stream_idle(struct work_struct *work)
{
	struct icp *s = container_of(to_delayed_work(work), struct icp, idle);

	mutex_lock(&s->lock);
	/* A previously queued timeout may have raced a new frame. */
	if (s->owner && time_after_eq(jiffies, s->expires))
		end_stream(s, 0);
	mutex_unlock(&s->lock);
}

static void arm_idle(struct icp *s)
{
	unsigned long delay = msecs_to_jiffies(1500);

	s->expires = jiffies + delay;
	mod_delayed_work(system_wq, &s->idle, delay);
	s->phase = "stream";
	s->result = 0;
}

static int next_frame(struct icp *s, struct batch *batch)
{
	int ret;

	if (s->owner != batch->stream)
		return -EBUSY;
	if (batch->fmt.mode != s->format.mode ||
	    batch->fmt.raw_stride != s->format.raw_stride ||
	    batch->imports->plane[0].buf != s->pinned.plane[0].buf ||
	    batch->imports->plane[1].buf != s->pinned.plane[1].buf)
		return -EINVAL;

	/* The same input/output buffers are pinned. Every submission still
	 * checks the descriptors, fences and CCM. Only the cookie advances.
	 */
	s->batch = batch;
	ret = process_bps(s, s->handle, s->cdm, s->frames + 1, 0);
	s->batch = NULL;
	if (ret)
		end_stream(s, ret);
	else
		arm_idle(s);
	return ret;
}

static ssize_t report_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct icp *s = dev_get_drvdata(dev);
	int n;

	mutex_lock(&s->lock);
	n = sysfs_emit(buf, "phase=%s result=%d caps=%#x hw=%#x fw=%#x init=%#x irq=%#x irqs=%u msg=%#x cmd_r=%u msg_w=%u pings=%u opened=%u closed=%u config=%u frames=%u frame_us=%llu dma_frames=%u stream=%u\n",
		       s->phase, s->result, s->caps, s->hw, s->ver, s->init_response,
		       READ_ONCE(s->irq_status), READ_ONCE(s->irqs), s->last_msg, s->cmd_read,
		       s->msg_write, s->pings, s->opened, s->closed, s->configured, s->frames,
		       s->frame_us, s->dma_frames, !!s->owner);
	mutex_unlock(&s->lock);
	return n;
}
static DEVICE_ATTR_RO(report);

static int run_icp(struct device *dev, const char *buf, struct batch *batch)
{
	struct icp *s = dev_get_drvdata(dev);
	bool memory = sysfs_streq(buf, "memory");
	bool power = sysfs_streq(buf, "power");
	bool bps = batch->count != 0;
	bool config = sysfs_streq(buf, "config") || bps;
	bool sessions = sysfs_streq(buf, "sessions") || config;
	ktime_t begin, mapped, prepared, processed, down, freed, end;
	int ret;

	if (!memory && !power && !sessions && !sysfs_streq(buf, "ping"))
		return -EINVAL;
	/* Entry points check access. Only a validated single colour frame
	 * may be submitted by an ordinary camera client.
	 */
	if (!(batch->imports && batch->ccm && batch->count == 1) &&
	    !capable(CAP_SYS_ADMIN))
		return -EPERM;
	if (!mutex_trylock(&s->lock))
		return -EBUSY;

	if (s->owner) {
		ret = next_frame(s, batch);
		mutex_unlock(&s->lock);
		return ret;
	}
	begin = ktime_get();
	s->bps = bps;
	s->batch = batch;
	s->frame_us = 0;
	s->dma_frames = 0;
	s->frames = 0;
	s->configured = 0;
	s->caps = 0;
	memset(s->reply, 0, sizeof(s->reply));
	s->config = config;
	s->hw = s->ver = s->init_response = s->irq_status = s->last_msg = 0;
	s->pings = s->irqs = s->opened = s->closed = s->cmd_read = s->msg_write = 0;
	if (batch->imports) {
		s->phase = "dma-buf";
		ret = bps_import_map(batch->imports, &s->pool->dev, s->domain);
		if (ret)
			goto release;
	}
	mapped = ktime_get();
	ret = prepare_mem(s);
	prepared = ktime_get();
	if (ret || memory)
		goto release;
	ret = power_up(s);
	if (ret)
		goto release;
	if (!power) {
		enable_irq(s->irq);
		ret = transact(s, sessions);
		if (!ret && batch->stream) {
			/* Move the mapped attachments and their references out of
			 * this ioctl. Its bps_import_put() now has nothing to drop.
			 */
			s->pinned = *batch->imports;
			memset(batch->imports, 0, sizeof(*batch->imports));
			s->format = batch->fmt;
			s->owner = batch->stream;
			s->batch = NULL;
			arm_idle(s);
			mutex_unlock(&s->lock);
			return 0;
		}
		processed = ktime_get();
		stop_cpu(s);
		if (ret)
			fw_errors(s);
	}
	power_down(s);
	down = ktime_get();
release:
	unmap_all(s, batch->imports, batch->count);
	release_mem(s);
	freed = ktime_get();
	if (batch->imports)
		bps_import_detach(batch->imports);
	if (!ret && bps && !memory && !power) {
		end = ktime_get();
		dev_info(dev, "timings_us import=%lld prepare=%lld power_and_hfi=%lld frames=%llu stop=%lld release=%lld detach=%lld\n",
			 ktime_us_delta(mapped, begin), ktime_us_delta(prepared, mapped),
			 ktime_us_delta(processed, prepared), s->frame_us,
			 ktime_us_delta(down, processed), ktime_us_delta(freed, down),
			 ktime_us_delta(end, freed));
	}
	if (!ret)
		s->phase = "complete";
	s->result = ret;
	dev_info(dev, "stage %s: rc %d hw %#x fw %#x init %u irq %#x msg %#x pings %u handles %u/%u\n",
		 s->phase, ret, s->hw, s->ver, s->init_response, s->irq_status,
		 s->last_msg, s->pings, s->opened, s->closed);
	s->batch = NULL;
	mutex_unlock(&s->lock);
	return ret;
}

static ssize_t run_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct batch batch = {0};
	const struct bps_mode *mode = &bps_modes[0];
	int ret;

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	for (unsigned int i = 0; i < ARRAY_SIZE(bps_modes); ++i) {
		if (sysfs_streq(buf, bps_modes[i].test)) {
			mode = &bps_modes[i];
			batch.count = 2; /* gray ramp and colour bars */
			break;
		}
	}
	ret = select_format(&batch.fmt, mode->width, mode->height, 1);
	if (ret)
		return ret;
	if (batch.count) {
		batch.out = vmalloc(batch.fmt.p010_bytes);
		if (!batch.out)
			return -ENOMEM;
	}
	ret = run_icp(dev, buf, &batch);
	vfree(batch.out);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(run);

static int bps_open(struct inode *inode, struct file *file)
{
	struct miscdevice *m = file->private_data;

	file->private_data = get_device(m->parent);
	return nonseekable_open(inode, file);
}

static struct platform_driver icp_driver;

static int bps_release(struct inode *inode, struct file *file)
{
	struct device *dev = file->private_data;
	struct icp *s;

	device_lock(dev);
	s = dev_get_drvdata(dev);
	if (dev->driver == &icp_driver.driver && s) {
		mutex_lock(&s->lock);
		if (s->owner == file)
			end_stream(s, 0);
		mutex_unlock(&s->lock);
	}
	device_unlock(dev);
	put_device(dev);
	return 0;
}

static int submit_batch(struct device *dev, struct batch *batch)
{
	int ret;

	if (!device_trylock(dev))
		return -EBUSY;
	if (dev->driver != &icp_driver.driver || !dev_get_drvdata(dev))
		ret = -ENODEV;
	else
		ret = run_icp(dev, "frame", batch);
	device_unlock(dev);
	return ret;
}

static int submit_dmabuf(struct device *dev, void __user *arg, bool color, struct file *stream)
{
	struct sirius_bps_color params;
	const struct sirius_bps_dmabuf *req = &params.buffers;
	struct bps_imports imports = {};
	struct batch batch = { .imports = &imports, .stream = stream };
	int ret;

	if (copy_from_user(&params, arg, color ? sizeof(params) : sizeof(*req)))
		return -EFAULT;
	if (stream && (req->count != 1 || req->width == 640))
		return -EINVAL;
	if (color) {
		if ((req->count != 1 || req->width == 640) && !capable(CAP_SYS_ADMIN))
			return -EPERM;
		if (!valid_ccm(params.rgb_q10))
			return -EINVAL;
		batch.ccm = params.rgb_q10;
	}
	ret = select_dma_format(&batch.fmt, req->width, req->height, req->count, req->raw_stride);
	if (ret)
		return ret;
	batch.count = req->count;
	ret = bps_import_get(&imports, req, &batch.fmt);
	if (!ret && stream && strcmp(imports.plane[0].buf->exp_name, "system"))
		ret = -EOPNOTSUPP;
	if (!ret)
		ret = submit_batch(dev, &batch);
	bps_import_put(&imports);
	return ret;
}

static long bps_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct device *dev = file->private_data;
	struct sirius_bps_batch req;
	struct batch batch = {0};
	size_t bytes;
	int ret;

	if (cmd == SIRIUS_BPS_COLOR || cmd == SIRIUS_BPS_STREAM_COLOR) {
		if (!(file->f_mode & FMODE_WRITE))
			return -EACCES;
		return submit_dmabuf(dev, (void __user *)arg, true,
				     cmd == SIRIUS_BPS_STREAM_COLOR ? file : NULL);
	}
	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	if (cmd == SIRIUS_BPS_DMABUF)
		return submit_dmabuf(dev, (void __user *)arg, false, NULL);
	if (cmd != SIRIUS_BPS_PROCESS)
		return -ENOTTY;
	if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
		return -EFAULT;
	if (req.reserved || select_format(&batch.fmt, req.width, req.height, req.count))
		return -EINVAL;
	batch.count = req.count;
	bytes = req.count * batch.fmt.p010_bytes;
	if (!req.p010 || !access_ok(u64_to_user_ptr(req.p010), bytes))
		return -EFAULT;

	/* No user address is referenced with clocks running, nor is any
	 * user page mapped directly to the coprocessor.
	 */
	batch.in = vmemdup_user(u64_to_user_ptr(req.raw), req.count * batch.fmt.raw_bytes);
	if (IS_ERR(batch.in))
		return PTR_ERR(batch.in);
	batch.out = vmalloc(bytes);
	if (!batch.out) {
		ret = -ENOMEM;
		goto done;
	}
	ret = submit_batch(dev, &batch);
	if (!ret && copy_to_user(u64_to_user_ptr(req.p010), batch.out, bytes))
		ret = -EFAULT;
done:
	vfree(batch.out);
	kvfree(batch.in);
	return ret;
}

static const struct file_operations bps_ops = {
	.owner = THIS_MODULE,
	.open = bps_open,
	.release = bps_release,
	.unlocked_ioctl = bps_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = compat_ptr_ioctl,
#endif
};

static void remove_bps(void *arg)
{
	misc_deregister(arg);
}


static struct attribute *icp_attrs[] = {
	&dev_attr_report.attr, &dev_attr_run.attr, NULL
};
ATTRIBUTE_GROUPS(icp);

static void teardown_dma(void *arg)
{
	struct icp *s = arg;

	iommu_detach_device(s->domain, s->dev);
	iommu_domain_free(s->domain);
	iommu_device_release_dma_owner(s->dev);
	platform_device_unregister(s->pool);
}

static int require_private_group(struct device *member, void *owner)
{
	return member == owner ? 0 : -EBUSY;
}

static int setup_dma(struct icp *s)
{
	/* Separate allocator, as in the downstream icp_fw device. No fixed
	 * mappings are installed into a DMA-API managed domain.
	 */
	struct platform_device_info info = {
		.name = "sirius-icp-mem",
		.id = PLATFORM_DEVID_NONE,
		.dma_mask = DMA_BIT_MASK(32),
	};
	struct iommu_group *group;
	int ret;

	group = iommu_group_get(s->dev);
	if (!group)
		return -ENODEV;
	ret = iommu_group_for_each_dev(group, s->dev, require_private_group);
	iommu_group_put(group);
	if (ret)
		return ret;

	s->pool = platform_device_register_full(&info);
	if (IS_ERR(s->pool))
		return PTR_ERR(s->pool);
	/* Imported pages may live above 4 GiB. Streaming DMA maps use
	 * full addresses while the original coherent pool stays 32-bit.
	 */
	ret = dma_set_mask(&s->pool->dev, DMA_BIT_MASK(64));
	if (ret)
		goto pool;
	ret = iommu_device_claim_dma_owner(s->dev, s);
	if (ret)
		goto pool;
	s->domain = iommu_paging_domain_alloc(s->dev);
	if (IS_ERR(s->domain)) {
		ret = PTR_ERR(s->domain);
		goto release;
	}
	ret = iommu_attach_device(s->domain, s->dev);
	if (ret)
		goto domain;
	return devm_add_action_or_reset(s->dev, teardown_dma, s);
domain:
	iommu_domain_free(s->domain);
release:
	iommu_device_release_dma_owner(s->dev);
pool:
	platform_device_unregister(s->pool);
	return ret;
}

static int icp_probe(struct platform_device *pdev)
{
	static const char * const pds[] = {"top", "bps", "ipe0", "ipe1"};
	const struct dev_pm_domain_attach_data data = {
		.pd_names = pds,
		.num_pd_names = ARRAY_SIZE(pds),
		.pd_flags = PD_FLAG_NO_DEV_LINK | PD_FLAG_DETACH_POWER_OFF,
	};
	struct device *dev = &pdev->dev;
	struct icp *s;
	int ret, i;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	s->dev = dev;
	s->phase = "idle";
	mutex_init(&s->lock);
	INIT_DELAYED_WORK(&s->idle, stream_idle);
	init_completion(&s->done);
	platform_set_drvdata(pdev, s);
	s->base = devm_platform_ioremap_resource_byname(pdev, "sierra");
	if (IS_ERR(s->base))
		return PTR_ERR(s->base);
	s->cpas = devm_platform_ioremap_resource_byname(pdev, "cpas");
	if (IS_ERR(s->cpas))
		return PTR_ERR(s->cpas);
	s->irq = platform_get_irq(pdev, 0);
	if (s->irq < 0)
		return s->irq;
	ret = devm_request_irq(dev, s->irq, icp_irq, IRQF_NO_AUTOEN, "sirius-icp", s);
	if (ret)
		return dev_err_probe(dev, ret, "IRQ\n");
	ret = devm_pm_domain_attach_list(dev, &data, &s->pds);
	if (ret != ARRAY_SIZE(pds))
		return dev_err_probe(dev, ret < 0 ? ret : -ENODEV, "power domains\n");
	s->nclk = devm_clk_bulk_get_all(dev, &s->clks);
	if (s->nclk != 19)
		return dev_err_probe(dev, s->nclk < 0 ? s->nclk : -EINVAL, "clocks\n");
	for (i = 0; i < ARRAY_SIZE(rates); i++) {
		int j;

		for (j = 0; j < s->nclk; j++) {
			if (!strcmp(rates[i].id, s->clks[j].id)) {
				s->sources[i] = s->clks[j].clk;
				break;
			}
		}
		if (!s->sources[i])
			return -EINVAL;
	}
	s->paths[0] = (struct icc_bulk_data){ .name = "ahb", .peak_bw = 150000 };
	s->paths[1] = (struct icc_bulk_data){ .name = "sf", .peak_bw = 1000000, .avg_bw = 40000 };
	s->paths[2] = (struct icc_bulk_data){ .name = "uncomp", .peak_bw = 3000000 };
	ret = devm_of_icc_bulk_get(dev, ARRAY_SIZE(s->paths), s->paths);
	if (ret)
		return dev_err_probe(dev, ret, "interconnect\n");
	for (i = 0; i < ARRAY_SIZE(s->paths); i++)
		if (!s->paths[i].path)
			return -ENODEV;
	ret = setup_dma(s);
	if (ret)
		return dev_err_probe(dev, ret, "private domain\n");
	s->misc = (struct miscdevice) {
		.minor = MISC_DYNAMIC_MINOR, .name = "sirius-bps",
		.parent = dev, .mode = 0600, .fops = &bps_ops,
	};
	ret = misc_register(&s->misc);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, remove_bps, &s->misc);
	if (ret)
		return ret;
	dev_info(dev, "ready: dedicated SMMU, four power domains, 19 clocks\n");
	return 0;
}

static int icp_suspend(struct device *dev)
{
	struct icp *s = dev_get_drvdata(dev);

	mutex_lock(&s->lock);
	end_stream(s, 0);
	mutex_unlock(&s->lock);
	return 0;
}

static void icp_stop(struct platform_device *pdev)
{
	struct icp *s = platform_get_drvdata(pdev);

	icp_suspend(&pdev->dev);
	cancel_delayed_work_sync(&s->idle);
}

static DEFINE_SIMPLE_DEV_PM_OPS(icp_pm, icp_suspend, NULL);

static const struct of_device_id icp_match[] = {
	{ .compatible = "qcom,sdm670-sirius-icp" },
	{}
};
MODULE_DEVICE_TABLE(of, icp_match);
static struct platform_driver icp_driver = {
	.driver = {
		.name = "sirius-icp",
		.of_match_table = icp_match,
		.dev_groups = icp_groups,
		.pm = pm_sleep_ptr(&icp_pm),
	},
	.driver_managed_dma = true,
	.probe = icp_probe,
	.remove = icp_stop,
	.shutdown = icp_stop,
};
module_platform_driver(icp_driver);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Sirius Titan 170 ICP and offline BPS");
MODULE_FIRMWARE("qcom/sdm710/sirius/CAMERA_ICP.elf");
