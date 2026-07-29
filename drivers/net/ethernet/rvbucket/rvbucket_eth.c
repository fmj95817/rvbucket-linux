// SPDX-License-Identifier: GPL-2.0
/* RVBucket descriptor DMA Ethernet controller. */

#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <net/page_pool/helpers.h>
#include <asm/csr.h>
#include "soc/rvbucket/regs/eth.h"

#define RVB_ETH_DESC_CTRL_IRQ		BIT(31)
#define RVB_ETH_DESC_STATUS_LEN		GENMASK(15, 0)
#define RVB_ETH_DESC_STATUS_DONE	BIT(16)
#define RVB_ETH_DESC_STATUS_ERROR	BIT(17)
#define RVB_ETH_DESC_STATUS_TCP_CHKSUM_CHECKED	BIT(21)
#define RVB_ETH_DESC_STATUS_TCP_CHKSUM_BAD	BIT(22)

#define RVB_ETH_IRQ_NAPI_MASK		(RVB_ETH_IRQ_STATUS_REG_TX_MASK | \
					 RVB_ETH_IRQ_STATUS_REG_RX_MASK | \
					 RVB_ETH_IRQ_STATUS_REG_RX_DROP_MASK | \
					 RVB_ETH_IRQ_STATUS_REG_ERROR_MASK)

#define RVB_ETH_RING_SIZE		64
#define RVB_ETH_DESC_STRIDE		64
#define RVB_ETH_MAX_FRAME		1536
#define RVB_ETH_RX_BUF_SIZE		2048
#define RVB_ETH_RX_HEADROOM		NET_SKB_PAD

struct rvb_eth_desc {
	u32 addr;
	u32 ctrl;
	u32 status;
	u32 user;
	u32 reserved[12];
};

static_assert(sizeof(struct rvb_eth_desc) == RVB_ETH_DESC_STRIDE);

struct rvb_eth_profile_stat {
	u64 cycles;
	u32 count;
	u32 max_cycles;
};

struct rvb_eth_profile {
	struct rvb_eth_profile_stat irq;
	struct rvb_eth_profile_stat napi_poll;
	struct rvb_eth_profile_stat tx_clean;
	struct rvb_eth_profile_stat tx_consume;
	struct rvb_eth_profile_stat rx_poll;
	struct rvb_eth_profile_stat rx_desc;
	struct rvb_eth_profile_stat rx_page_alloc;
	struct rvb_eth_profile_stat rx_skb_prepare;
	struct rvb_eth_profile_stat rx_stack;
	struct rvb_eth_profile_stat rx_refill;
	struct rvb_eth_profile_stat rx_tail;
	struct rvb_eth_profile_stat napi_complete;
	struct rvb_eth_profile_stat tx_xmit;
};

struct rvb_eth {
	struct net_device *ndev;
	struct device *dev;
	void __iomem *base;
	int irq;
	struct napi_struct napi;
	spinlock_t tx_lock;

	struct rvb_eth_desc *tx_desc;
	dma_addr_t tx_desc_dma;
	bool tx_desc_mapped;
	u8 *tx_buffer[RVB_ETH_RING_SIZE];
	dma_addr_t tx_buffer_dma[RVB_ETH_RING_SIZE];
	bool tx_buffer_mapped[RVB_ETH_RING_SIZE];
	struct sk_buff *tx_skb[RVB_ETH_RING_SIZE];
	u32 tx_cons;
	u32 tx_prod;

	struct rvb_eth_desc *rx_desc;
	dma_addr_t rx_desc_dma;
	bool rx_desc_mapped;
	struct page_pool *rx_page_pool;
	struct page *rx_page[RVB_ETH_RING_SIZE];
	u32 rx_cons;
	u32 rx_tail;

	struct rvb_eth_profile profile;
};

static __always_inline u32 rvb_eth_profile_start(void)
{
	return csr_read(CSR_CYCLE);
}

static __always_inline void
rvb_eth_profile_end(struct rvb_eth_profile_stat *stat, u32 start)
{
	u32 cycles = csr_read(CSR_CYCLE) - start;

	stat->cycles += cycles;
	stat->count++;
	if (cycles > stat->max_cycles)
		stat->max_cycles = cycles;
}

static ssize_t rvb_eth_profile_emit(char *buf, ssize_t offset,
				    const char *name,
				    const struct rvb_eth_profile_stat *stat)
{
	return sysfs_emit_at(buf, offset, "%-16s %llu %u %llu %u\n",
			     name, stat->cycles, stat->count,
			     stat->count ? div_u64(stat->cycles,
						   stat->count) : 0,
			     stat->max_cycles);
}

static ssize_t hotpath_profile_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct net_device *ndev = dev_get_drvdata(dev);
	struct rvb_eth *priv = netdev_priv(ndev);
	ssize_t len = 0;

	len += sysfs_emit_at(buf, len,
			     "section          cycles count avg max\n");
	len += rvb_eth_profile_emit(buf, len, "irq", &priv->profile.irq);
	len += rvb_eth_profile_emit(buf, len, "napi_poll",
				    &priv->profile.napi_poll);
	len += rvb_eth_profile_emit(buf, len, "tx_clean",
				    &priv->profile.tx_clean);
	len += rvb_eth_profile_emit(buf, len, "tx_consume",
				    &priv->profile.tx_consume);
	len += rvb_eth_profile_emit(buf, len, "rx_poll",
				    &priv->profile.rx_poll);
	len += rvb_eth_profile_emit(buf, len, "rx_desc",
				    &priv->profile.rx_desc);
	len += rvb_eth_profile_emit(buf, len, "rx_page_alloc",
				    &priv->profile.rx_page_alloc);
	len += rvb_eth_profile_emit(buf, len, "rx_skb_prepare",
				    &priv->profile.rx_skb_prepare);
	len += rvb_eth_profile_emit(buf, len, "rx_stack",
				    &priv->profile.rx_stack);
	len += rvb_eth_profile_emit(buf, len, "rx_refill",
				    &priv->profile.rx_refill);
	len += rvb_eth_profile_emit(buf, len, "rx_tail",
				    &priv->profile.rx_tail);
	len += rvb_eth_profile_emit(buf, len, "napi_complete",
				    &priv->profile.napi_complete);
	len += rvb_eth_profile_emit(buf, len, "tx_xmit",
				    &priv->profile.tx_xmit);
	return len;
}

static ssize_t hotpath_profile_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct net_device *ndev = dev_get_drvdata(dev);
	struct rvb_eth *priv = netdev_priv(ndev);

	if (!sysfs_streq(buf, "reset"))
		return -EINVAL;
	memset(&priv->profile, 0, sizeof(priv->profile));
	return count;
}

static DEVICE_ATTR_RW(hotpath_profile);

static void rvb_eth_set_hw_mac(struct rvb_eth *priv)
{
	const u8 *mac = priv->ndev->dev_addr;
	u32 lo = mac[0] | (mac[1] << 8) | (mac[2] << 16) | (mac[3] << 24);
	u32 hi = mac[4] | (mac[5] << 8);

	writel(lo, priv->base + RVB_ETH_MAC_LO_REG_OFFSET);
	writel(hi, priv->base + RVB_ETH_MAC_HI_REG_OFFSET);
}

static void rvb_eth_update_link(struct rvb_eth *priv)
{
	if (readl(priv->base + RVB_ETH_STATUS_REG_OFFSET) & RVB_ETH_STATUS_REG_LINK_UP_MASK)
		netif_carrier_on(priv->ndev);
	else
		netif_carrier_off(priv->ndev);
}

static void rvb_eth_enable_irqs(struct rvb_eth *priv)
{
	writel(RVB_ETH_IRQ_ENABLE_REG_MASK,
	       priv->base + RVB_ETH_IRQ_ENABLE_REG_OFFSET);
}

static void rvb_eth_disable_irqs(struct rvb_eth *priv)
{
	writel(0, priv->base + RVB_ETH_IRQ_ENABLE_REG_OFFSET);
}

static struct sk_buff *rvb_eth_tx_clean(struct rvb_eth *priv)
{
	struct net_device *ndev = priv->ndev;
	struct sk_buff *completed = NULL;
	u32 head = readl(priv->base + RVB_ETH_TX_HEAD_REG_OFFSET);

	dma_rmb();
	while (priv->tx_cons != head) {
		u32 slot = priv->tx_cons & (RVB_ETH_RING_SIZE - 1);
		struct sk_buff *skb = priv->tx_skb[slot];
		u32 status;

		if (!skb)
			break;
		dma_sync_single_range_for_cpu(priv->dev, priv->tx_desc_dma,
				slot * sizeof(*priv->tx_desc),
				sizeof(*priv->tx_desc), DMA_BIDIRECTIONAL);
		dma_rmb();
		status = READ_ONCE(priv->tx_desc[slot].status);
		dma_sync_single_for_cpu(priv->dev, priv->tx_buffer_dma[slot],
					RVB_ETH_MAX_FRAME, DMA_TO_DEVICE);
		if (status & RVB_ETH_DESC_STATUS_ERROR)
			ndev->stats.tx_errors++;
		else {
			ndev->stats.tx_packets++;
			ndev->stats.tx_bytes += skb->len;
		}
		priv->tx_skb[slot] = NULL;
		skb->next = completed;
		completed = skb;
		priv->tx_cons++;
	}
	if (netif_queue_stopped(ndev) &&
	    priv->tx_prod - priv->tx_cons < RVB_ETH_RING_SIZE)
		netif_wake_queue(ndev);
	return completed;
}

static void rvb_eth_consume_tx(struct sk_buff *skb, int budget)
{
	while (skb) {
		struct sk_buff *next = skb->next;

		skb->next = NULL;
		napi_consume_skb(skb, budget);
		skb = next;
	}
}

static void rvb_eth_refill_rx(struct rvb_eth *priv, u32 slot)
{
	dma_addr_t dma = page_pool_get_dma_addr(priv->rx_page[slot]) +
		RVB_ETH_RX_HEADROOM;

	WRITE_ONCE(priv->rx_desc[slot].addr, lower_32_bits(dma));
	WRITE_ONCE(priv->rx_desc[slot].ctrl,
		   RVB_ETH_MAX_FRAME | RVB_ETH_DESC_CTRL_IRQ);
	WRITE_ONCE(priv->rx_desc[slot].status, 0);
	WRITE_ONCE(priv->rx_desc[slot].user, 0);
	dma_sync_single_range_for_device(priv->dev, priv->rx_desc_dma,
			slot * sizeof(*priv->rx_desc),
			sizeof(*priv->rx_desc), DMA_BIDIRECTIONAL);
}

static struct page *rvb_eth_alloc_rx_page(struct rvb_eth *priv, gfp_t gfp)
{
	struct page *page;
	dma_addr_t dma;

	page = page_pool_alloc_pages(priv->rx_page_pool, gfp);
	if (!page)
		return NULL;
	dma = page_pool_get_dma_addr(page) + RVB_ETH_RX_HEADROOM;
	if (upper_32_bits(dma) || !IS_ALIGNED(dma, 4))
		goto err_recycle;

	return page;

err_recycle:
	page_pool_put_full_page(priv->rx_page_pool, page, false);
	return NULL;
}

static int rvb_eth_rx_poll(struct rvb_eth *priv, int budget)
{
	struct net_device *ndev = priv->ndev;
	u32 poll_start = rvb_eth_profile_start();
	u32 head = readl(priv->base + RVB_ETH_RX_HEAD_REG_OFFSET);
	int work = 0;

	dma_rmb();
	while (work < budget) {
		u32 slot = priv->rx_cons & (RVB_ETH_RING_SIZE - 1);
		struct rvb_eth_desc *desc = &priv->rx_desc[slot];
		u32 status;
		u32 len;
		u32 start;

		if (priv->rx_cons == head) {
			head = readl(priv->base + RVB_ETH_RX_HEAD_REG_OFFSET);
			dma_rmb();
			if (priv->rx_cons == head)
				break;
		}
		start = rvb_eth_profile_start();
		dma_sync_single_range_for_cpu(priv->dev, priv->rx_desc_dma,
				slot * sizeof(*priv->rx_desc),
				sizeof(*priv->rx_desc), DMA_BIDIRECTIONAL);
		dma_rmb();
		status = READ_ONCE(desc->status);
		len = status & RVB_ETH_DESC_STATUS_LEN;
		rvb_eth_profile_end(&priv->profile.rx_desc, start);
		if (!(status & RVB_ETH_DESC_STATUS_DONE) ||
		    (status & RVB_ETH_DESC_STATUS_ERROR) ||
		    len > RVB_ETH_MAX_FRAME) {
			ndev->stats.rx_errors++;
		} else {
			struct page *new_page;
			struct page *page = priv->rx_page[slot];
			struct sk_buff *skb;

			start = rvb_eth_profile_start();
			new_page = rvb_eth_alloc_rx_page(priv, GFP_ATOMIC);
			rvb_eth_profile_end(&priv->profile.rx_page_alloc, start);
			if (!new_page) {
				ndev->stats.rx_dropped++;
			} else {
				start = rvb_eth_profile_start();
				priv->rx_page[slot] = new_page;
				page_pool_dma_sync_for_cpu(priv->rx_page_pool,
							   page, 0, len);
				skb = napi_build_skb(page_address(page),
						     RVB_ETH_RX_BUF_SIZE);
				if (!skb) {
					page_pool_recycle_direct(
						priv->rx_page_pool, page);
					ndev->stats.rx_dropped++;
					goto refill;
				}
				skb_reserve(skb, RVB_ETH_RX_HEADROOM);
				skb_put(skb, len);
				skb_mark_for_recycle(skb);
				skb->ip_summed = CHECKSUM_NONE;
				if ((ndev->features & NETIF_F_RXCSUM) &&
				    (status &
				     RVB_ETH_DESC_STATUS_TCP_CHKSUM_CHECKED) &&
				    !(status &
				      RVB_ETH_DESC_STATUS_TCP_CHKSUM_BAD))
					skb->ip_summed = CHECKSUM_UNNECESSARY;
				skb->protocol = eth_type_trans(skb, ndev);
				rvb_eth_profile_end(&priv->profile.rx_skb_prepare,
						    start);
				start = rvb_eth_profile_start();
				napi_gro_receive(&priv->napi, skb);
				rvb_eth_profile_end(&priv->profile.rx_stack,
						    start);
				ndev->stats.rx_packets++;
				ndev->stats.rx_bytes += len;
			}
		}

refill:
		start = rvb_eth_profile_start();
		rvb_eth_refill_rx(priv, slot);
		rvb_eth_profile_end(&priv->profile.rx_refill, start);
		priv->rx_cons++;
		priv->rx_tail++;
		work++;
	}
	if (work) {
		u32 start = rvb_eth_profile_start();

		dma_wmb();
		writel(priv->rx_tail, priv->base + RVB_ETH_RX_TAIL_REG_OFFSET);
		rvb_eth_profile_end(&priv->profile.rx_tail, start);
	}
	rvb_eth_profile_end(&priv->profile.rx_poll, poll_start);
	return work;
}

static int rvb_eth_poll(struct napi_struct *napi, int budget)
{
	struct rvb_eth *priv = container_of(napi, struct rvb_eth, napi);
	struct sk_buff *completed;
	unsigned long flags;
	u32 poll_start = rvb_eth_profile_start();
	u32 start;
	int work;

	start = rvb_eth_profile_start();
	spin_lock_irqsave(&priv->tx_lock, flags);
	completed = rvb_eth_tx_clean(priv);
	spin_unlock_irqrestore(&priv->tx_lock, flags);
	rvb_eth_profile_end(&priv->profile.tx_clean, start);
	start = rvb_eth_profile_start();
	rvb_eth_consume_tx(completed, budget);
	rvb_eth_profile_end(&priv->profile.tx_consume, start);
	work = rvb_eth_rx_poll(priv, budget);
	if (work < budget) {
		start = rvb_eth_profile_start();
		if (napi_complete_done(napi, work))
			rvb_eth_enable_irqs(priv);
		rvb_eth_profile_end(&priv->profile.napi_complete, start);
	}
	rvb_eth_profile_end(&priv->profile.napi_poll, poll_start);
	return work;
}

static irqreturn_t rvb_eth_irq(int irq, void *data)
{
	struct rvb_eth *priv = data;
	u32 start = rvb_eth_profile_start();
	u32 status = readl(priv->base + RVB_ETH_IRQ_STATUS_REG_OFFSET);

	if (!status) {
		rvb_eth_profile_end(&priv->profile.irq, start);
		return IRQ_NONE;
	}
	rvb_eth_disable_irqs(priv);
	writel(status, priv->base + RVB_ETH_IRQ_STATUS_REG_OFFSET);
	if (status & RVB_ETH_IRQ_STATUS_REG_ERROR_MASK)
		priv->ndev->stats.rx_errors++;
	if (status & RVB_ETH_IRQ_STATUS_REG_RX_DROP_MASK)
		priv->ndev->stats.rx_dropped++;
	if (status & RVB_ETH_IRQ_STATUS_REG_LINK_MASK)
		rvb_eth_update_link(priv);
	if (status & RVB_ETH_IRQ_NAPI_MASK)
		napi_schedule_irqoff(&priv->napi);
	else
		rvb_eth_enable_irqs(priv);
	rvb_eth_profile_end(&priv->profile.irq, start);
	return IRQ_HANDLED;
}

static netdev_tx_t rvb_eth_start_xmit(struct sk_buff *skb,
				      struct net_device *ndev)
{
	struct rvb_eth *priv = netdev_priv(ndev);
	struct rvb_eth_desc *desc;
	unsigned long flags;
	u32 start = rvb_eth_profile_start();
	u32 slot;

	if (skb_put_padto(skb, ETH_ZLEN)) {
		ndev->stats.tx_dropped++;
		rvb_eth_profile_end(&priv->profile.tx_xmit, start);
		return NETDEV_TX_OK;
	}
	if (skb_is_nonlinear(skb) && skb_linearize(skb)) {
		ndev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
		rvb_eth_profile_end(&priv->profile.tx_xmit, start);
		return NETDEV_TX_OK;
	}
	if (skb->len > RVB_ETH_MAX_FRAME) {
		ndev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
		rvb_eth_profile_end(&priv->profile.tx_xmit, start);
		return NETDEV_TX_OK;
	}

	spin_lock_irqsave(&priv->tx_lock, flags);
	if (priv->tx_prod - priv->tx_cons == RVB_ETH_RING_SIZE) {
		netif_stop_queue(ndev);
		spin_unlock_irqrestore(&priv->tx_lock, flags);
		rvb_eth_profile_end(&priv->profile.tx_xmit, start);
		return NETDEV_TX_BUSY;
	}
	slot = priv->tx_prod & (RVB_ETH_RING_SIZE - 1);
	desc = &priv->tx_desc[slot];
	priv->tx_skb[slot] = skb;
	memcpy(priv->tx_buffer[slot], skb->data, skb->len);
	dma_sync_single_range_for_device(priv->dev,
			priv->tx_buffer_dma[slot], 0, skb->len,
			DMA_TO_DEVICE);
	WRITE_ONCE(desc->addr, lower_32_bits(priv->tx_buffer_dma[slot]));
	WRITE_ONCE(desc->ctrl, skb->len | RVB_ETH_DESC_CTRL_IRQ);
	WRITE_ONCE(desc->status, 0);
	WRITE_ONCE(desc->user, 0);
	dma_sync_single_range_for_device(priv->dev, priv->tx_desc_dma,
			slot * sizeof(*priv->tx_desc), sizeof(*priv->tx_desc),
			DMA_BIDIRECTIONAL);
	dma_wmb();
	priv->tx_prod++;
	writel(priv->tx_prod, priv->base + RVB_ETH_TX_TAIL_REG_OFFSET);
	netif_trans_update(ndev);
	if (priv->tx_prod - priv->tx_cons == RVB_ETH_RING_SIZE)
		netif_stop_queue(ndev);
	spin_unlock_irqrestore(&priv->tx_lock, flags);
	rvb_eth_profile_end(&priv->profile.tx_xmit, start);
	return NETDEV_TX_OK;
}

static void rvb_eth_free_buffers(struct rvb_eth *priv)
{
	size_t ring_bytes = sizeof(*priv->tx_desc) * RVB_ETH_RING_SIZE;

	for (u32 i = 0; i < RVB_ETH_RING_SIZE; i++) {
		if (priv->tx_skb[i]) {
			dev_kfree_skb_any(priv->tx_skb[i]);
			priv->tx_skb[i] = NULL;
		}
		if (priv->tx_buffer_mapped[i]) {
			dma_unmap_single(priv->dev, priv->tx_buffer_dma[i],
					 RVB_ETH_MAX_FRAME, DMA_TO_DEVICE);
			priv->tx_buffer_mapped[i] = false;
		}
		if (priv->tx_buffer[i]) {
			kfree(priv->tx_buffer[i]);
			priv->tx_buffer[i] = NULL;
		}
		if (priv->rx_page[i]) {
			page_pool_put_full_page(priv->rx_page_pool,
						priv->rx_page[i], false);
			priv->rx_page[i] = NULL;
		}
	}
	if (priv->tx_desc_mapped) {
		dma_unmap_single(priv->dev, priv->tx_desc_dma, ring_bytes,
				 DMA_BIDIRECTIONAL);
		priv->tx_desc_mapped = false;
	}
	kfree(priv->tx_desc);
	priv->tx_desc = NULL;
	if (priv->rx_desc_mapped) {
		dma_unmap_single(priv->dev, priv->rx_desc_dma, ring_bytes,
				 DMA_BIDIRECTIONAL);
		priv->rx_desc_mapped = false;
	}
	kfree(priv->rx_desc);
	priv->rx_desc = NULL;
	if (priv->rx_page_pool) {
		page_pool_destroy(priv->rx_page_pool);
		priv->rx_page_pool = NULL;
	}
}

static int rvb_eth_alloc_buffers(struct rvb_eth *priv)
{
	struct page_pool_params pp_params = {
		.flags = PP_FLAG_DMA_MAP | PP_FLAG_DMA_SYNC_DEV,
		.order = 0,
		.pool_size = RVB_ETH_RING_SIZE,
		.nid = dev_to_node(priv->dev),
		.dev = priv->dev,
		.napi = &priv->napi,
		.dma_dir = DMA_FROM_DEVICE,
		.max_len = RVB_ETH_MAX_FRAME,
		.offset = RVB_ETH_RX_HEADROOM,
		.netdev = priv->ndev,
		.queue_idx = 0,
	};
	size_t ring_bytes = sizeof(*priv->tx_desc) * RVB_ETH_RING_SIZE;
	int ret;

	BUILD_BUG_ON(RVB_ETH_RX_HEADROOM + RVB_ETH_MAX_FRAME >
		     SKB_WITH_OVERHEAD(RVB_ETH_RX_BUF_SIZE));
	priv->rx_page_pool = page_pool_create(&pp_params);
	if (IS_ERR(priv->rx_page_pool)) {
		ret = PTR_ERR(priv->rx_page_pool);
		priv->rx_page_pool = NULL;
		return ret;
	}
	priv->tx_desc = kzalloc(ring_bytes, GFP_KERNEL);
	priv->rx_desc = kzalloc(ring_bytes, GFP_KERNEL);
	if (!priv->tx_desc || !priv->rx_desc)
		goto err;
	priv->tx_desc_dma = dma_map_single(priv->dev, priv->tx_desc,
			ring_bytes, DMA_BIDIRECTIONAL);
	if (dma_mapping_error(priv->dev, priv->tx_desc_dma))
		goto err;
	priv->tx_desc_mapped = true;
	priv->rx_desc_dma = dma_map_single(priv->dev, priv->rx_desc,
			ring_bytes, DMA_BIDIRECTIONAL);
	if (dma_mapping_error(priv->dev, priv->rx_desc_dma))
		goto err;
	priv->rx_desc_mapped = true;
	if (upper_32_bits(priv->tx_desc_dma) ||
	    upper_32_bits(priv->rx_desc_dma) ||
	    !IS_ALIGNED(priv->tx_desc_dma, RVB_ETH_DESC_STRIDE) ||
	    !IS_ALIGNED(priv->rx_desc_dma, RVB_ETH_DESC_STRIDE))
		goto err;
	dma_sync_single_for_cpu(priv->dev, priv->tx_desc_dma, ring_bytes,
				DMA_BIDIRECTIONAL);
	dma_sync_single_for_cpu(priv->dev, priv->rx_desc_dma, ring_bytes,
				DMA_BIDIRECTIONAL);

	for (u32 i = 0; i < RVB_ETH_RING_SIZE; i++) {
		priv->tx_buffer[i] = kmalloc(RVB_ETH_MAX_FRAME, GFP_KERNEL);
		if (!priv->tx_buffer[i])
			goto err;
		priv->tx_buffer_dma[i] = dma_map_single(priv->dev,
			priv->tx_buffer[i], RVB_ETH_MAX_FRAME, DMA_TO_DEVICE);
		if (dma_mapping_error(priv->dev, priv->tx_buffer_dma[i]))
			goto err;
		priv->tx_buffer_mapped[i] = true;
		priv->rx_page[i] = rvb_eth_alloc_rx_page(priv, GFP_KERNEL);
		if (!priv->rx_page[i])
			goto err;
		if (upper_32_bits(priv->tx_buffer_dma[i]) ||
		    !IS_ALIGNED(priv->tx_buffer_dma[i], 4))
			goto err;
		dma_sync_single_for_cpu(priv->dev, priv->tx_buffer_dma[i],
					RVB_ETH_MAX_FRAME, DMA_TO_DEVICE);
	}
	return 0;

err:
	rvb_eth_free_buffers(priv);
	return -ENOMEM;
}

static int rvb_eth_open(struct net_device *ndev)
{
	struct rvb_eth *priv = netdev_priv(ndev);
	int ret;

	ret = rvb_eth_alloc_buffers(priv);
	if (ret)
		return ret;
	priv->tx_cons = 0;
	priv->tx_prod = 0;
	priv->rx_cons = 0;
	priv->rx_tail = 0;
	for (u32 i = 0; i < RVB_ETH_RING_SIZE; i++) {
		rvb_eth_refill_rx(priv, i);
		priv->rx_tail++;
	}

	writel(RVB_ETH_CTRL_REG_SW_RESET_MASK, priv->base + RVB_ETH_CTRL_REG_OFFSET);
	rvb_eth_set_hw_mac(priv);
	writel(lower_32_bits(priv->tx_desc_dma),
	       priv->base + RVB_ETH_TX_DESC_BASE_REG_OFFSET);
	writel(RVB_ETH_RING_SIZE, priv->base + RVB_ETH_TX_RING_SIZE_REG_OFFSET);
	writel(lower_32_bits(priv->rx_desc_dma),
	       priv->base + RVB_ETH_RX_DESC_BASE_REG_OFFSET);
	writel(RVB_ETH_RING_SIZE, priv->base + RVB_ETH_RX_RING_SIZE_REG_OFFSET);
	dma_wmb();
	writel(priv->rx_tail, priv->base + RVB_ETH_RX_TAIL_REG_OFFSET);
	writel(RVB_ETH_IRQ_STATUS_REG_MASK, priv->base + RVB_ETH_IRQ_STATUS_REG_OFFSET);
	napi_enable(&priv->napi);
	rvb_eth_enable_irqs(priv);
	writel(RVB_ETH_CTRL_REG_ENABLE_MASK, priv->base + RVB_ETH_CTRL_REG_OFFSET);
	rvb_eth_update_link(priv);
	netif_start_queue(ndev);
	return 0;
}

static int rvb_eth_stop(struct net_device *ndev)
{
	struct rvb_eth *priv = netdev_priv(ndev);

	netif_stop_queue(ndev);
	rvb_eth_disable_irqs(priv);
	writel(0, priv->base + RVB_ETH_CTRL_REG_OFFSET);
	napi_disable(&priv->napi);
	rvb_eth_free_buffers(priv);
	netif_carrier_off(ndev);
	return 0;
}

static int rvb_eth_set_mac_address(struct net_device *ndev, void *addr)
{
	struct rvb_eth *priv = netdev_priv(ndev);
	int ret = eth_mac_addr(ndev, addr);

	if (!ret && netif_running(ndev))
		rvb_eth_set_hw_mac(priv);
	return ret;
}

static const struct net_device_ops rvb_eth_netdev_ops = {
	.ndo_open = rvb_eth_open,
	.ndo_stop = rvb_eth_stop,
	.ndo_start_xmit = rvb_eth_start_xmit,
	.ndo_set_mac_address = rvb_eth_set_mac_address,
	.ndo_validate_addr = eth_validate_addr,
};

static int rvb_eth_probe(struct platform_device *pdev)
{
	struct net_device *ndev;
	struct rvb_eth *priv;
	int ret;

	ndev = devm_alloc_etherdev(&pdev->dev, sizeof(*priv));
	if (!ndev)
		return -ENOMEM;
	SET_NETDEV_DEV(ndev, &pdev->dev);
	priv = netdev_priv(ndev);
	priv->ndev = ndev;
	priv->dev = &pdev->dev;
	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);
	priv->irq = platform_get_irq(pdev, 0);
	if (priv->irq < 0)
		return priv->irq;
	if (readl(priv->base + RVB_ETH_VERSION_REG_OFFSET) != RVB_ETH_VERSION_REG_RESET)
		return dev_err_probe(&pdev->dev, -ENODEV,
				     "controller version mismatch\n");

	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	spin_lock_init(&priv->tx_lock);
	netif_napi_add(ndev, &priv->napi, rvb_eth_poll);
	ndev->netdev_ops = &rvb_eth_netdev_ops;
	if (readl(priv->base + RVB_ETH_CAP_REG_OFFSET) &
	    RVB_ETH_CAP_REG_TCP_CHKSUM_MASK) {
		ndev->hw_features |= NETIF_F_RXCSUM;
		ndev->features |= NETIF_F_RXCSUM;
	}
	ndev->min_mtu = ETH_MIN_MTU;
	ndev->max_mtu = ETH_DATA_LEN;
	if (device_get_ethdev_address(&pdev->dev, ndev))
		eth_hw_addr_random(ndev);
	platform_set_drvdata(pdev, ndev);

	ret = devm_request_irq(&pdev->dev, priv->irq, rvb_eth_irq, 0,
			       dev_name(&pdev->dev), priv);
	if (ret)
		goto err_napi;
	ret = register_netdev(ndev);
	if (ret)
		goto err_napi;
	ret = device_create_file(&pdev->dev, &dev_attr_hotpath_profile);
	if (ret)
		goto err_unregister;
	dev_info(&pdev->dev, "RVBucket Ethernet registered as %s\n",
		 ndev->name);
	return 0;

err_unregister:
	unregister_netdev(ndev);
err_napi:
	netif_napi_del(&priv->napi);
	return ret;
}

static void rvb_eth_remove(struct platform_device *pdev)
{
	struct net_device *ndev = platform_get_drvdata(pdev);
	struct rvb_eth *priv = netdev_priv(ndev);

	device_remove_file(&pdev->dev, &dev_attr_hotpath_profile);
	unregister_netdev(ndev);
	netif_napi_del(&priv->napi);
}

static const struct of_device_id rvb_eth_of_match[] = {
	{ .compatible = "rvbucket,eth" },
	{ }
};
MODULE_DEVICE_TABLE(of, rvb_eth_of_match);

static struct platform_driver rvb_eth_driver = {
	.probe = rvb_eth_probe,
	.remove = rvb_eth_remove,
	.driver = {
		.name = "rvbucket-eth",
		.of_match_table = rvb_eth_of_match,
	},
};
module_platform_driver(rvb_eth_driver);

MODULE_DESCRIPTION("RVBucket descriptor DMA Ethernet controller");
MODULE_LICENSE("GPL");
