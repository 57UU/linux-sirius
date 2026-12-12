/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef SIRIUS_DMABUF_H
#define SIRIUS_DMABUF_H

#include <linux/dma-buf.h>
#include <linux/iommu.h>
#include <linux/sirius_bps.h>
#include "frame.h"

struct bps_import {
	struct dma_buf *buf;
	struct dma_buf_attachment *attachment;
	struct sg_table *sgt;
	enum dma_data_direction dir;
	u32 iova;
	size_t mapped;
};

struct bps_imports {
	struct bps_import plane[2 * SIRIUS_BPS_MAX_FDS];
};

int bps_import_get(struct bps_imports *set, const struct sirius_bps_dmabuf *req,
		   const struct bps_format *fmt);
void bps_import_put(struct bps_imports *set);
int bps_import_map(struct bps_imports *set, struct device *pool, struct iommu_domain *domain);
void bps_import_detach(struct bps_imports *set);
#endif
