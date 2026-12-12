// SPDX-License-Identifier: GPL-2.0-only
/* DMA-BUF import for the private Sirius ICP SMMU domain. */
#include <linux/dma-resv.h>
#include <linux/fs.h>
#include <linux/module.h>
#include "dmabuf.h"

MODULE_IMPORT_NS("DMA_BUF");

static_assert(SIRIUS_BPS_MAX_FDS * SLOT_SPAN <= IO_LEN);

void bps_import_put(struct bps_imports *set)
{
	for (int i = ARRAY_SIZE(set->plane) - 1; i >= 0; --i)
		if (set->plane[i].buf)
			dma_buf_put(set->plane[i].buf);
}

/* Take references before waiting, with no hardware or driver locks held.
 * Synchronous ownership transfer: DQBUF -> ioctl -> consumer or QBUF.
 * The ioctl completion is the release point. No asynchronous work remains.
 */
int bps_import_get(struct bps_imports *set, const struct sirius_bps_dmabuf *req,
		   const struct bps_format *fmt)
{
	if (!req->count || req->count > SIRIUS_BPS_MAX_FDS)
		return -EINVAL;
	for (u32 i = 0; i < 2 * req->count; ++i) {
		struct bps_import *p = &set->plane[i];
		bool output = i & 1;
		u32 slot = i / 2;
		int fd = output ? req->p010_fd[slot] : req->raw_fd[slot];
		size_t bytes = output ? fmt->p010_bytes : fmt->raw_bytes;
		struct dma_buf *buf = dma_buf_get(fd);
		long wait;

		if (IS_ERR(buf))
			return PTR_ERR(buf);
		p->buf = buf;
		for (u32 j = 0; j < i; ++j)
			if (buf == set->plane[j].buf)
				return -EINVAL;
		if (!(buf->file->f_mode & (output ? FMODE_WRITE : FMODE_READ)))
			return -EACCES;
		/* Only the two tested regular RAM exporters are supported.
		 * Never accept a peer device's bus addresses as memory.
		 */
		if (!buf->exp_name || (strcmp(buf->exp_name, "system") &&
		    (output || strcmp(buf->exp_name, "videobuf2_dma_sg"))))
			return -EOPNOTSUPP;
		if (buf->size != PAGE_ALIGN(bytes))
			return -EMSGSIZE;
		p->dir = output ? DMA_FROM_DEVICE : DMA_TO_DEVICE;
		p->iova = (output ? P010_BASE : RAW_BASE) + slot * SLOT_SPAN;
		wait = dma_resv_wait_timeout(buf->resv, dma_resv_usage_rw(output),
					     true, msecs_to_jiffies(1000));
		if (wait <= 0)
			return wait < 0 ? wait : -ETIMEDOUT;
	}
	return 0;
}

void bps_import_detach(struct bps_imports *set)
{
	for (int i = ARRAY_SIZE(set->plane) - 1; i >= 0; --i) {
		struct bps_import *p = &set->plane[i];

		if (p->sgt)
			dma_buf_unmap_attachment_unlocked(p->attachment, p->sgt, p->dir);
		if (p->attachment)
			dma_buf_detach(p->buf, p->attachment);
	}
}

static int map_one(struct bps_import *p, struct device *pool, struct iommu_domain *domain)
{
	struct dma_buf_attachment *a;
	struct sg_table *sgt;
	struct scatterlist *sg;
	size_t total = 0;
	ssize_t len;
	u32 i;
	int perm = p->dir == DMA_TO_DEVICE ? IOMMU_READ : IOMMU_WRITE;

	a = dma_buf_attach(p->buf, pool);
	if (IS_ERR(a))
		return PTR_ERR(a);
	p->attachment = a;
	sgt = dma_buf_map_attachment_unlocked(a, p->dir);
	if (IS_ERR(sgt))
		return PTR_ERR(sgt);
	p->sgt = sgt;

	/* The pool device provides direct DMA cache maintenance. Reject
	 * bounce buffers and translated addresses. ICP uses its own IOVAs.
	 */
	if (sgt->nents != sgt->orig_nents)
		return -EOPNOTSUPP;
	for_each_sgtable_sg(sgt, sg, i) {
		if (!sg_page(sg) || sg->offset || !sg->length ||
		    !PAGE_ALIGNED(sg->length) || sg_dma_is_swiotlb(sg) ||
		    sg_dma_is_bus_address(sg) || sg_dma_address(sg) != sg_phys(sg) ||
		    sg_dma_len(sg) != sg->length)
			return -EOPNOTSUPP;
		if (sg->length > p->buf->size - total)
			return -EMSGSIZE;
		total += sg->length;
	}
	if (total != p->buf->size)
		return -EMSGSIZE;
	len = iommu_map_sgtable(domain, p->iova, sgt, perm | IOMMU_NOEXEC);
	if (len < 0)
		return len;
	p->mapped = len;
	return len == total ? 0 : -EIO;
}

int bps_import_map(struct bps_imports *set, struct device *pool, struct iommu_domain *domain)
{
	for (u32 i = 0; i < ARRAY_SIZE(set->plane) && set->plane[i].buf; ++i) {
		int ret = map_one(&set->plane[i], pool, domain);

		if (ret)
			return ret;
	}
	return 0;
}
