// SPDX-License-Identifier: GPL-2.0-only
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#include "../frame.h"
#include <linux/sirius_bps.h>

static_assert(SIRIUS_BPS_COLOR == 0x40545303, "colour ioctl number");
static_assert(sizeof(struct sirius_bps_dmabuf) == 48, "DMA-BUF UAPI");
static_assert(SIRIUS_BPS_DMABUF == 0x40305302, "fd ioctl number");
static_assert(sizeof(struct sirius_bps_batch) == 32, "batch UAPI");
static_assert(SIRIUS_BPS_PROCESS == 0x40205301, "Python ioctl number");

/* Header and three toy segments, no executable vendor code. */
static u8 *fixture(size_t *size)
{
	*size = 0x400;
	u8 *file = calloc(1, *size);
	assert(file);
	Elf32_Ehdr *eh = (void *)file;
	eh->e_ident[EI_CLASS] = ELFCLASS32;
	eh->e_ident[EI_DATA] = ELFDATA2LSB;
	memcpy(eh->e_ident, ELFMAG, SELFMAG);
	eh->e_machine = EM_ARM;
	eh->e_type = ET_EXEC;
	eh->e_phoff = sizeof(*eh);
	eh->e_phentsize = sizeof(Elf32_Phdr);
	eh->e_phnum = 3;
	Elf32_Phdr *ph = (void *)(file + eh->e_phoff);
	for (int i = 0; i < 3; ++i) {
		ph[i].p_type = PT_LOAD;
		ph[i].p_vaddr = 0x1000 * i;
		ph[i].p_offset = 0x100 * (i + 1);
		ph[i].p_filesz = i == 1 ? 0 : 64;
		ph[i].p_memsz = 0x1000;
		ph[i].p_flags = PF_R | (i == 0 ? PF_X : PF_W);
		memset(file + ph[i].p_offset, i + 1, 64);
	}
	return file;
}

static void geometry(u32 w, u32 h, u32 n, u32 stripes, u32 cdm)
{
	struct bps_format fmt;
	assert(select_format(&fmt, w, h, n + 1) == -EINVAL);
	assert(select_format(&fmt, w, h, 0) == -EINVAL);
	assert(select_format(&fmt, w, h - 1, 1) == -EINVAL);
	assert(!select_format(&fmt, w, h, n));
	assert(fmt.mode->cdm_bytes == cdm && stripes <= MAX_STRIPES);
	assert(fmt.raw_stride % 64 == 0 && fmt.raw_stride >= w * 5 / 4);
	assert(fmt.raw_bytes < P010_BASE - RAW_BASE);
	assert(fmt.p010_bytes == w*h*3 && fmt.y_bytes == w*h*2);
	u8 *raw = calloc(fmt.raw_bytes, 1), *config = calloc(65536, 1);
	assert(raw && config);
	setup_config(config, HFI_IPEBPS_HANDLE_TYPE_BPS, &fmt);
	struct sdm_bps_config *cfg = (void *)config;
	assert(cfg->image[BPS_INPUT_IMAGE].plane[0].buf_stride == fmt.raw_stride);
	assert(cfg->image[BPS_OUTPUT_IMAGE_FULL].plane[1].buf_height == h / 2);
	bps_setup(config, cdm, 42, &fmt, 0, NULL);
	struct bps_frame *f = (void *)(config + FRAME_OFF);
	struct bps_stripes *str = (void *)(config + STRIPE_OFF);
	struct bps_pass *p = &str->pass[0];
	struct bps_program *prog = (void *)(config + PROGRAM_OFF);
	assert(f->data.cdm_buffer_size == cdm && f->data.request_id == 42);
	assert(f->data.buffers[BPS_OUTPUT_IMAGE_FULL].buf_ptr[1] == P010_BASE + w*h*2);
	assert((u8 *)p + p->stripes_offset == (u8 *)str->stripe);
	assert(str->used == stripes && p->num_stripes == stripes);
	assert(prog->base == CONFIG_IOVA + REG_OFF && prog->count == 1);
	assert((prog->length_flags >> 12) + 1 == 80);
	u32 pos = 0;
	for (u32 i = 0; i < stripes; ++i) {
		struct bps_stripe *s = &str->stripe[i];
		struct span in = s->pixels[0], out = s->pixels[2];
		assert(in.first % 64 == 0 && in.last < w);
		assert(in.last - in.first + 1 <= 480);
		assert(out.first == pos && out.last >= pos);
		assert(out.first == in.first + s->mod.crop[0].first);
		assert(out.last == in.first + s->mod.crop[0].last);
		assert(!i || out.first >= in.first + 8);
		assert(i + 1 == stripes || out.last + 8 <= in.last);
		assert(s->mod.mnds[2].output * 2 == out.last - out.first + 1);
		pos = out.last + 1;
	}
	assert(pos == w);
	raw_pattern(raw, &fmt, false);
	assert(raw[0] == 16 && raw[80] == 40);
	raw_pattern(raw, &fmt, true);
	if (w == 2592 || w == 5184) {
		assert(cfg->image[BPS_INPUT_IMAGE].info.bayer_order == FIRST_PIXEL_GR);
		assert(raw[0] == 16 && raw[1] == 16 && raw[fmt.raw_stride] == 208);
	} else {
		assert(cfg->image[BPS_INPUT_IMAGE].info.bayer_order == FIRST_PIXEL_B);
		assert(raw[0] == 208 && raw[1] == 16 && raw[fmt.raw_stride] == 16);
	}
	setup_config(config, HFI_IPEBPS_HANDLE_TYPE_IPE_RT, &fmt);
	struct sdm_ipe_config *ipe = (void *)config;
	assert(ipe->image[IPE_OUTPUT_IMAGE_DISPLAY].plane[0].buf_stride == w);
	u32 stride = (w * 5 / 4 + 15) & ~15U;
	assert(select_dma_format(&fmt, w, h, 1, 0) < 0);
	assert(select_dma_format(&fmt, w, h, 1, stride - 1) < 0);
	assert(select_dma_format(&fmt, w, h, 1, ~0U) < 0);
	assert(!select_dma_format(&fmt, w, h, 1, stride));
	assert(fmt.raw_bytes == h * stride);
	for (u32 i = 0; i < SIRIUS_BPS_MAX_FDS; ++i) {
		bps_setup(config, cdm, i + 1, &fmt, i, NULL);
		u32 raw_addr = RAW_BASE + i * SLOT_SPAN;
		u32 p010_addr = P010_BASE + i * SLOT_SPAN;
		assert(f->data.buffers[BPS_INPUT_IMAGE].buf_ptr[0] == raw_addr);
		assert(f->data.buffers[BPS_OUTPUT_IMAGE_FULL].buf_ptr[0] == p010_addr);
		assert(f->data.buffers[BPS_OUTPUT_IMAGE_FULL].buf_ptr[1] == p010_addr + w*h*2);
		assert(raw_addr + fmt.raw_bytes < p010_addr);
		assert(p010_addr + fmt.p010_bytes < raw_addr + SLOT_SPAN);
	}
	free(config);
	free(raw);
	printf("Geometry %ux%u, %u stripes: passed\n", w, h, stripes);
}

static void color_matrix(void)
{
	u8 *buf = calloc(65536, 1);
	u32 *reg;
	int swap_rb[9] = { 0, 0, 1024, 0, 1024, 0, 1024, 0, 0 };

	assert(buf && valid_ccm(swap_rb));
	reg = (void *)(buf + REG_OFF);
	program_color(buf, swap_rb);
	assert(reg[8] == (601 | (306 << 16)) && reg[9] == 117);
	assert(reg[12] == ((-339 & 8191U) | ((-173 & 8191U) << 16)));
	assert(reg[13] == 512);
	program_color(buf, NULL);
	assert(reg[8] == (601 | (117 << 16)) && reg[9] == 306);
	swap_rb[0] = 17;
	assert(!valid_ccm(swap_rb));
	swap_rb[0] = 3073;
	swap_rb[1] = -3073;
	assert(!valid_ccm(swap_rb));
	free(buf);
}

int main(int argc, char **argv)
{
	struct hfi_qtbl t;
	struct hfi_q_hdr *q = &t.q_hdr[Q_CMD];
	u32 words[WORDS] = {0}, pkt[32] = {0}, out[32];
	size_t size;
	u8 *file, *img = malloc(FW_LEN);
	assert(img && (argc == 1 || argc == 2));
	color_matrix();
	geometry(640, 480, 8, 2, 17216);
	geometry(2016, 1512, 4, 6, 41216);
	geometry(4032, 3024, 1, 12, 77216);
	geometry(2592, 1944, 1, 8, 53216);
	geometry(2592, 1940, 1, 8, 53216);
	geometry(5184, 3880, 1, 15, 95200);
	if (argc == 2) {
		FILE *f = fopen(argv[1], "rb");
		assert(f);
		assert(!fseek(f, 0, SEEK_END));
		size = ftell(f);
		assert(size <= 8 * 1024 * 1024);
		rewind(f);
		file = malloc(size);
		assert(file && fread(file, 1, size, f) == size);
		fclose(f);
	} else {
		file = fixture(&size);
	}
	memset(img, 0x77, FW_LEN);
	assert(!icp_load_elf(img, FW_LEN, file, size));
	Elf32_Ehdr *eh = (void *)file;
	Elf32_Phdr *ph = (void *)(file + eh->e_phoff);
	assert(eh->e_phnum == 3 && eh->e_phoff % 4 == 0);
	for (int i = 0; i < eh->e_phnum; i++) {
		assert(ph[i].p_type == PT_LOAD && ph[i].p_flags);
		assert(!memcmp(img + ph[i].p_vaddr, file + ph[i].p_offset, ph[i].p_filesz));
		for (u32 j = ph[i].p_filesz; j < ph[i].p_memsz; j++)
			assert(!img[ph[i].p_vaddr+j]);
	}
	printf("Loaded %d ARM ELF segments, including %#x bytes of heap\n",eh->e_phnum,ph[1].p_memsz);
	assert(icp_load_elf(img, FW_LEN, file, 15) < 0);
	assert(icp_load_elf(img, FW_LEN, file, ph[2].p_offset + 1) < 0);
	ph[1].p_vaddr = 1;
	assert(icp_load_elf(img, FW_LEN, file, size) == -ENOEXEC);
	ph[1].p_vaddr = 0xfffff000;
	assert(icp_load_elf(img, FW_LEN, file, size) == -EFBIG);
	eh->e_phoff = ~0U;
	assert(icp_load_elf(img, FW_LEN, file, size) < 0);
	free(img);
	free(file);
	icp_queues_init(&t);
	assert(t.q_tbl_hdr.qtbl_num_active_q == 3);
	assert(t.q_hdr[3].qhdr_status == 0);
	assert(t.q_hdr[Q_DBG].qhdr_q_size == 25600);
	assert(t.q_hdr[Q_DBG].qhdr_tx_wm == 1024);
	assert(q->qhdr_start_addr == CMD_IOVA && t.q_hdr[Q_MSG].qhdr_start_addr == MSG_IOVA);
	assert((char *)&q->qhdr_read_idx - (char *)q == 828);
	assert((char *)&q->qhdr_write_idx - (char *)q == 892);
	for (u32 i = 0; i < WORDS; ++i) {
		q->qhdr_read_idx = q->qhdr_write_idx = i;
		for (u32 n = 2; n <= 32; n++) {
			pkt[0] = n * 4;
			pkt[1] = HFI_CMD_SYS_PING;
			for (u32 j = 2; j < n; ++j)
				pkt[j] = i + j;
			assert(!icp_push(q, words, pkt, pkt[0]));
			assert(icp_pop(q, words, out, sizeof(out)) == (int)pkt[0]);
			assert(!memcmp(pkt,out,pkt[0]));
			assert(icp_pop(q, words, out, sizeof(out)) == -EAGAIN);
		}
	}
	q->qhdr_read_idx = 0;
	q->qhdr_write_idx = WORDS - 1;
	assert(icp_push(q, words, pkt, pkt[0]) == -ENOSPC);
	q->qhdr_write_idx = 2;
	for (u32 len = 0; len < 2048; ++len) {
		if (len == 8) continue;
		words[0] = len;
		assert(icp_pop(q,words,out,sizeof(out)) == -EPROTO);
		assert(q->qhdr_read_idx == 0);
	}
	q->qhdr_write_idx = WORDS;
	assert(icp_pop(q,words,out,sizeof(out)) == -EPROTO);
	puts("Passed 31744 packet round trips, full/empty, malformed reply and bad ELF tests");
}
