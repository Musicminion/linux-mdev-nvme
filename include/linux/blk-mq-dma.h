/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef BLK_MQ_DMA_H
#define BLK_MQ_DMA_H

#include <linux/blk-mq.h>
#include <linux/pci-p2pdma.h>

struct blk_map_iter {
	struct bvec_iter		iter;
	struct bio			*bio;
	struct bio_vec			*bvecs;
	bool				is_integrity;
};

struct blk_dma_iter {
	/* Output address range for this iteration */
	dma_addr_t			addr;
	u32				len;
	struct pci_p2pdma_map_state	p2pdma;

	/* Status code. Only valid when blk_rq_dma_map_iter_* returned false */
	blk_status_t			status;

	/* Internal to blk_rq_dma_map_iter_* */
	struct blk_map_iter		iter;
};

bool blk_rq_dma_map_iter_start(struct request *req, struct device *dma_dev,
		struct dma_iova_state *state, struct blk_dma_iter *iter);

/*
 * DMA pre-mapping: pages mapped for DMA once, for the device of a block
 * device, by a submitter that does I/O to them over and over; its bios
 * tagged with bio_set_premap() are mapped page by page from there, and
 * not unmapped after the I/O: for the data of a request that
 * blk_rq_premapped() says is pre-mapped, the driver has nothing to unmap
 * (no blk_rq_dma_unmap()), like for P2P bus addresses.  The submitter
 * keeps the pages in the mapping while it has I/O in flight to them.
 */
struct blk_dma_premap;
#ifdef CONFIG_BLK_DMA_PREMAP
struct blk_dma_premap *blk_dma_premap_alloc(struct block_device *bdev);
void blk_dma_premap_free(struct blk_dma_premap *pm);
int blk_dma_premap_add(struct blk_dma_premap *pm, struct page **pages,
		unsigned int nr);
void blk_dma_premap_remove(struct blk_dma_premap *pm, struct page **pages,
		unsigned int nr);
bool blk_dma_premap_lookup(struct blk_dma_premap *pm, phys_addr_t paddr,
		dma_addr_t *dma);
bool bio_set_premap(struct bio *bio, struct blk_dma_premap *pm);

static inline bool blk_rq_premapped(struct request *req)
{
	return req->bio && req->bio->bi_premap;
}
#else
static inline bool blk_rq_premapped(struct request *req)
{
	return false;
}
#endif
bool blk_rq_dma_map_iter_next(struct request *req, struct device *dma_dev,
		struct blk_dma_iter *iter);

/**
 * blk_rq_dma_map_coalesce - were all segments coalesced?
 * @state: DMA state to check
 *
 * Returns true if blk_rq_dma_map_iter_start coalesced all segments into a
 * single DMA range.
 */
static inline bool blk_rq_dma_map_coalesce(struct dma_iova_state *state)
{
	return dma_use_iova(state);
}

/**
 * blk_rq_dma_unmap - try to DMA unmap a request
 * @req:	request to unmap
 * @dma_dev:	device to unmap from
 * @state:	DMA IOVA state
 * @mapped_len: number of bytes to unmap
 * @map:	peer-to-peer mapping type
 *
 * Returns %false if the callers need to manually unmap every DMA segment
 * mapped using @iter or %true if no work is left to be done.
 */
static inline bool blk_rq_dma_unmap(struct request *req, struct device *dma_dev,
		struct dma_iova_state *state, size_t mapped_len,
		enum pci_p2pdma_map_type map)
{
	if (map == PCI_P2PDMA_MAP_BUS_ADDR)
		return true;

	if (dma_use_iova(state)) {
		unsigned int attrs = 0;

		if (map == PCI_P2PDMA_MAP_THRU_HOST_BRIDGE)
			attrs |= DMA_ATTR_MMIO;

		dma_iova_destroy(dma_dev, state, mapped_len, rq_dma_dir(req),
				 attrs);
		return true;
	}

	return !dma_need_unmap(dma_dev);
}
#endif /* BLK_MQ_DMA_H */
