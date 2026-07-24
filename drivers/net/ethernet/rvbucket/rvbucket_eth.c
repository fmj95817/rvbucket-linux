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

#define RVB_ETH_REG_VERSION		0x00
#define RVB_ETH_REG_CTRL		0x08
#define RVB_ETH_REG_STATUS		0x0c
#define RVB_ETH_REG_MAC_LO		0x10
#define RVB_ETH_REG_MAC_HI		0x14
#define RVB_ETH_REG_TX_DESC_BASE	0x20
#define RVB_ETH_REG_TX_RING_SIZE	0x24
#define RVB_ETH_REG_TX_TAIL		0x28
#define RVB_ETH_REG_TX_HEAD		0x2c
#define RVB_ETH_REG_RX_DESC_BASE	0x30
#define RVB_ETH_REG_RX_RING_SIZE	0x34
#define RVB_ETH_REG_RX_TAIL		0x38
#define RVB_ETH_REG_RX_HEAD		0x3c
#define RVB_ETH_REG_IRQ_STATUS		0x40
#define RVB_ETH_REG_IRQ_ENABLE		0x44

#define RVB_ETH_VERSION			0x00010000
#define RVB_ETH_CTRL_ENABLE		BIT(0)
#define RVB_ETH_CTRL_SW_RESET		BIT(31)
#define RVB_ETH_STATUS_LINK_UP		BIT(1)

#define RVB_ETH_IRQ_TX			BIT(0)
#define RVB_ETH_IRQ_RX			BIT(1)
#define RVB_ETH_IRQ_LINK		BIT(2)
#define RVB_ETH_IRQ_RX_DROP		BIT(3)
#define RVB_ETH_IRQ_ERROR		BIT(4)
#define RVB_ETH_IRQ_MASK		GENMASK(4, 0)

#define RVB_ETH_DESC_CTRL_IRQ		BIT(31)
#define RVB_ETH_DESC_STATUS_LEN		GENMASK(15, 0)
#define RVB_ETH_DESC_STATUS_DONE	BIT(16)
#define RVB_ETH_DESC_STATUS_ERROR	BIT(17)

#define RVB_ETH_RING_SIZE		64
#define RVB_ETH_DESC_STRIDE		64
#define RVB_ETH_MAX_FRAME		1536

struct rvb_eth_desc {
	u32 addr;
	u32 ctrl;
	u32 status;
	u32 user;
	u32 reserved[12];
};

static_assert(sizeof(struct rvb_eth_desc) == RVB_ETH_DESC_STRIDE);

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
	u8 *rx_buffer[RVB_ETH_RING_SIZE];
	dma_addr_t rx_buffer_dma[RVB_ETH_RING_SIZE];
	bool rx_buffer_mapped[RVB_ETH_RING_SIZE];
	u32 rx_cons;
	u32 rx_tail;
};

static void rvb_eth_set_hw_mac(struct rvb_eth *priv)
{
	const u8 *mac = priv->ndev->dev_addr;
	u32 lo = mac[0] | (mac[1] << 8) | (mac[2] << 16) | (mac[3] << 24);
	u32 hi = mac[4] | (mac[5] << 8);

	writel(lo, priv->base + RVB_ETH_REG_MAC_LO);
	writel(hi, priv->base + RVB_ETH_REG_MAC_HI);
}

static void rvb_eth_update_link(struct rvb_eth *priv)
{
	if (readl(priv->base + RVB_ETH_REG_STATUS) & RVB_ETH_STATUS_LINK_UP)
		netif_carrier_on(priv->ndev);
	else
		netif_carrier_off(priv->ndev);
}

static void rvb_eth_tx_clean(struct rvb_eth *priv)
{
	struct net_device *ndev = priv->ndev;
	u32 head = readl(priv->base + RVB_ETH_REG_TX_HEAD);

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
		dev_consume_skb_any(skb);
		priv->tx_skb[slot] = NULL;
		priv->tx_cons++;
	}
	if (netif_queue_stopped(ndev) &&
	    priv->tx_prod - priv->tx_cons < RVB_ETH_RING_SIZE)
		netif_wake_queue(ndev);
}

static void rvb_eth_refill_rx(struct rvb_eth *priv, u32 slot)
{
	dma_addr_t dma = priv->rx_buffer_dma[slot];

	WRITE_ONCE(priv->rx_desc[slot].addr, lower_32_bits(dma));
	WRITE_ONCE(priv->rx_desc[slot].ctrl,
		   RVB_ETH_MAX_FRAME | RVB_ETH_DESC_CTRL_IRQ);
	WRITE_ONCE(priv->rx_desc[slot].status, 0);
	WRITE_ONCE(priv->rx_desc[slot].user, 0);
	dma_sync_single_range_for_device(priv->dev, priv->rx_desc_dma,
			slot * sizeof(*priv->rx_desc),
			sizeof(*priv->rx_desc), DMA_BIDIRECTIONAL);
}

static int rvb_eth_rx_poll(struct rvb_eth *priv, int budget)
{
	struct net_device *ndev = priv->ndev;
	u32 head = readl(priv->base + RVB_ETH_REG_RX_HEAD);
	int work = 0;

	dma_rmb();
	while (priv->rx_cons != head && work < budget) {
		u32 slot = priv->rx_cons & (RVB_ETH_RING_SIZE - 1);
		struct rvb_eth_desc *desc = &priv->rx_desc[slot];
		struct sk_buff *skb;
		u32 status;
		u32 len;

		dma_sync_single_range_for_cpu(priv->dev, priv->rx_desc_dma,
				slot * sizeof(*priv->rx_desc),
				sizeof(*priv->rx_desc), DMA_BIDIRECTIONAL);
		dma_rmb();
		status = READ_ONCE(desc->status);
		len = status & RVB_ETH_DESC_STATUS_LEN;
		dma_sync_single_for_cpu(priv->dev, priv->rx_buffer_dma[slot],
					RVB_ETH_MAX_FRAME, DMA_FROM_DEVICE);
		if (!(status & RVB_ETH_DESC_STATUS_DONE) ||
		    (status & RVB_ETH_DESC_STATUS_ERROR) ||
		    len > RVB_ETH_MAX_FRAME) {
			ndev->stats.rx_errors++;
		} else {
			skb = netdev_alloc_skb_ip_align(ndev, len);
			if (!skb) {
				ndev->stats.rx_dropped++;
			} else {
				skb_put_data(skb, priv->rx_buffer[slot], len);
				skb->protocol = eth_type_trans(skb, ndev);
				napi_gro_receive(&priv->napi, skb);
				ndev->stats.rx_packets++;
				ndev->stats.rx_bytes += len;
			}
		}

		dma_sync_single_for_device(priv->dev, priv->rx_buffer_dma[slot],
					   RVB_ETH_MAX_FRAME, DMA_FROM_DEVICE);
		rvb_eth_refill_rx(priv, slot);
		dma_wmb();
		priv->rx_cons++;
		priv->rx_tail++;
		writel(priv->rx_tail, priv->base + RVB_ETH_REG_RX_TAIL);
		work++;
	}
	return work;
}

static int rvb_eth_poll(struct napi_struct *napi, int budget)
{
	struct rvb_eth *priv = container_of(napi, struct rvb_eth, napi);
	unsigned long flags;
	int work;

	spin_lock_irqsave(&priv->tx_lock, flags);
	rvb_eth_tx_clean(priv);
	spin_unlock_irqrestore(&priv->tx_lock, flags);
	work = rvb_eth_rx_poll(priv, budget);
	rvb_eth_update_link(priv);
	if (work < budget)
		napi_complete_done(napi, work);
	return work;
}

static irqreturn_t rvb_eth_irq(int irq, void *data)
{
	struct rvb_eth *priv = data;
	u32 status = readl(priv->base + RVB_ETH_REG_IRQ_STATUS);

	if (!status)
		return IRQ_NONE;
	writel(status, priv->base + RVB_ETH_REG_IRQ_STATUS);
	if (status & RVB_ETH_IRQ_ERROR)
		priv->ndev->stats.rx_errors++;
	if (status & RVB_ETH_IRQ_RX_DROP)
		priv->ndev->stats.rx_dropped++;
	if (status & RVB_ETH_IRQ_MASK)
		napi_schedule_irqoff(&priv->napi);
	return IRQ_HANDLED;
}

static netdev_tx_t rvb_eth_start_xmit(struct sk_buff *skb,
				      struct net_device *ndev)
{
	struct rvb_eth *priv = netdev_priv(ndev);
	struct rvb_eth_desc *desc;
	unsigned long flags;
	u32 slot;

	if (skb_put_padto(skb, ETH_ZLEN)) {
		ndev->stats.tx_dropped++;
		return NETDEV_TX_OK;
	}
	if (skb_is_nonlinear(skb) && skb_linearize(skb)) {
		ndev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}
	if (skb->len > RVB_ETH_MAX_FRAME) {
		ndev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}

	spin_lock_irqsave(&priv->tx_lock, flags);
	rvb_eth_tx_clean(priv);
	if (priv->tx_prod - priv->tx_cons == RVB_ETH_RING_SIZE) {
		netif_stop_queue(ndev);
		spin_unlock_irqrestore(&priv->tx_lock, flags);
		return NETDEV_TX_BUSY;
	}
	slot = priv->tx_prod & (RVB_ETH_RING_SIZE - 1);
	desc = &priv->tx_desc[slot];
	priv->tx_skb[slot] = skb;
	memcpy(priv->tx_buffer[slot], skb->data, skb->len);
	dma_sync_single_for_device(priv->dev, priv->tx_buffer_dma[slot],
					   RVB_ETH_MAX_FRAME, DMA_TO_DEVICE);
	WRITE_ONCE(desc->addr, lower_32_bits(priv->tx_buffer_dma[slot]));
	WRITE_ONCE(desc->ctrl, skb->len | RVB_ETH_DESC_CTRL_IRQ);
	WRITE_ONCE(desc->status, 0);
	WRITE_ONCE(desc->user, 0);
	dma_sync_single_range_for_device(priv->dev, priv->tx_desc_dma,
			slot * sizeof(*priv->tx_desc), sizeof(*priv->tx_desc),
			DMA_BIDIRECTIONAL);
	dma_wmb();
	priv->tx_prod++;
	writel(priv->tx_prod, priv->base + RVB_ETH_REG_TX_TAIL);
	netif_trans_update(ndev);
	if (priv->tx_prod - priv->tx_cons == RVB_ETH_RING_SIZE)
		netif_stop_queue(ndev);
	spin_unlock_irqrestore(&priv->tx_lock, flags);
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
		if (priv->rx_buffer_mapped[i]) {
			dma_unmap_single(priv->dev, priv->rx_buffer_dma[i],
					 RVB_ETH_MAX_FRAME, DMA_FROM_DEVICE);
			priv->rx_buffer_mapped[i] = false;
		}
		if (priv->rx_buffer[i]) {
			kfree(priv->rx_buffer[i]);
			priv->rx_buffer[i] = NULL;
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
}

static int rvb_eth_alloc_buffers(struct rvb_eth *priv)
{
	size_t ring_bytes = sizeof(*priv->tx_desc) * RVB_ETH_RING_SIZE;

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
		priv->rx_buffer[i] = kmalloc(RVB_ETH_MAX_FRAME, GFP_KERNEL);
		if (!priv->tx_buffer[i] || !priv->rx_buffer[i])
			goto err;
		priv->tx_buffer_dma[i] = dma_map_single(priv->dev,
			priv->tx_buffer[i], RVB_ETH_MAX_FRAME, DMA_TO_DEVICE);
		if (dma_mapping_error(priv->dev, priv->tx_buffer_dma[i]))
			goto err;
		priv->tx_buffer_mapped[i] = true;
		priv->rx_buffer_dma[i] = dma_map_single(priv->dev,
			priv->rx_buffer[i], RVB_ETH_MAX_FRAME, DMA_FROM_DEVICE);
		if (dma_mapping_error(priv->dev, priv->rx_buffer_dma[i]))
			goto err;
		priv->rx_buffer_mapped[i] = true;
		if (upper_32_bits(priv->tx_buffer_dma[i]) ||
		    upper_32_bits(priv->rx_buffer_dma[i]) ||
		    !IS_ALIGNED(priv->tx_buffer_dma[i], 4) ||
		    !IS_ALIGNED(priv->rx_buffer_dma[i], 4))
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

	writel(RVB_ETH_CTRL_SW_RESET, priv->base + RVB_ETH_REG_CTRL);
	rvb_eth_set_hw_mac(priv);
	writel(lower_32_bits(priv->tx_desc_dma),
	       priv->base + RVB_ETH_REG_TX_DESC_BASE);
	writel(RVB_ETH_RING_SIZE, priv->base + RVB_ETH_REG_TX_RING_SIZE);
	writel(lower_32_bits(priv->rx_desc_dma),
	       priv->base + RVB_ETH_REG_RX_DESC_BASE);
	writel(RVB_ETH_RING_SIZE, priv->base + RVB_ETH_REG_RX_RING_SIZE);
	dma_wmb();
	writel(priv->rx_tail, priv->base + RVB_ETH_REG_RX_TAIL);
	writel(RVB_ETH_IRQ_MASK, priv->base + RVB_ETH_REG_IRQ_STATUS);
	writel(RVB_ETH_IRQ_MASK, priv->base + RVB_ETH_REG_IRQ_ENABLE);
	napi_enable(&priv->napi);
	netif_carrier_off(ndev);
	writel(RVB_ETH_CTRL_ENABLE, priv->base + RVB_ETH_REG_CTRL);
	netif_start_queue(ndev);
	return 0;
}

static int rvb_eth_stop(struct net_device *ndev)
{
	struct rvb_eth *priv = netdev_priv(ndev);

	netif_stop_queue(ndev);
	writel(0, priv->base + RVB_ETH_REG_IRQ_ENABLE);
	writel(0, priv->base + RVB_ETH_REG_CTRL);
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
	if (readl(priv->base + RVB_ETH_REG_VERSION) != RVB_ETH_VERSION)
		return dev_err_probe(&pdev->dev, -ENODEV,
				     "controller version mismatch\n");

	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	spin_lock_init(&priv->tx_lock);
	netif_napi_add(ndev, &priv->napi, rvb_eth_poll);
	ndev->netdev_ops = &rvb_eth_netdev_ops;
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
	dev_info(&pdev->dev, "RVBucket Ethernet registered as %s\n",
		 ndev->name);
	return 0;

err_napi:
	netif_napi_del(&priv->napi);
	return ret;
}

static void rvb_eth_remove(struct platform_device *pdev)
{
	struct net_device *ndev = platform_get_drvdata(pdev);
	struct rvb_eth *priv = netdev_priv(ndev);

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
