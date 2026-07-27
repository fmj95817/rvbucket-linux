// SPDX-License-Identifier: GPL-2.0
/* RVBucket protocol-level SD-over-SPI host controller. */

#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#include <linux/mmc/host.h>
#include <linux/mmc/sd.h>
#include "soc/rvbucket/regs/sdspi.h"

#define RVB_SDSPI_MAX_REQ_SIZE \
	(RVB_SDSPI_CAP_REG_MAX_BLOCKS_RESET * 512)
#define RVB_SDSPI_TIMEOUT_MS		5000

struct rvb_sdspi_host {
	struct mmc_host *mmc;
	void __iomem *base;
	struct completion done;
	unsigned int clock;
};

static u32 rvb_sdspi_response_type(const struct mmc_command *cmd)
{
	if (!(cmd->flags & MMC_RSP_SPI_S1))
		return RVB_SDSPI_CMD_CTRL_REG_RSP_TYPE_NONE;
	if (cmd->flags & MMC_RSP_SPI_B4)
		return cmd->opcode == SD_SEND_IF_COND ? RVB_SDSPI_CMD_CTRL_REG_RSP_TYPE_R7 :
			RVB_SDSPI_CMD_CTRL_REG_RSP_TYPE_R3;
	if (cmd->flags & MMC_RSP_SPI_S2)
		return RVB_SDSPI_CMD_CTRL_REG_RSP_TYPE_R2;
	if (cmd->flags & MMC_RSP_SPI_BUSY)
		return RVB_SDSPI_CMD_CTRL_REG_RSP_TYPE_R1B;
	return RVB_SDSPI_CMD_CTRL_REG_RSP_TYPE_R1;
}

static int rvb_sdspi_status_error(struct rvb_sdspi_host *host,
				  struct mmc_command *cmd,
				  struct mmc_data *data)
{
	u32 cmd_status = readl(host->base + RVB_SDSPI_CMD_STATUS_REG_OFFSET);
	u32 data_status = readl(host->base + RVB_SDSPI_DATA_STATUS_REG_OFFSET);

	if (!(cmd_status & RVB_SDSPI_CMD_STATUS_REG_ERROR_MASK) &&
	    (!data || !(data_status & RVB_SDSPI_DATA_STATUS_REG_ERROR_MASK)))
		return 0;
	if (cmd_status & RVB_SDSPI_CMD_STATUS_REG_TIMEOUT_MASK)
		return -ETIMEDOUT;
	if (cmd_status & RVB_SDSPI_CMD_STATUS_REG_ILLEGAL_MASK)
		return -EOPNOTSUPP;
	return -EIO;
}

static int rvb_sdspi_exec(struct rvb_sdspi_host *host,
			  struct mmc_command *cmd, struct mmc_data *data,
			  dma_addr_t dma_addr)
{
	unsigned long timeout;
	u32 ctrl;
	int ret;

	reinit_completion(&host->done);
	writel(RVB_SDSPI_IRQ_STATUS_REG_MASK,
	       host->base + RVB_SDSPI_IRQ_STATUS_REG_OFFSET);
	writel(cmd->arg, host->base + RVB_SDSPI_CMD_ARG_REG_OFFSET);

	ctrl = cmd->opcode |
	       (rvb_sdspi_response_type(cmd) << RVB_SDSPI_CMD_CTRL_REG_RSP_TYPE_SHIFT);
	if (data) {
		writel(lower_32_bits(dma_addr),
		       host->base + RVB_SDSPI_DMA_ADDR_REG_OFFSET);
		writel(data->blksz, host->base + RVB_SDSPI_BLOCK_SIZE_REG_OFFSET);
		writel(data->blocks, host->base + RVB_SDSPI_BLOCK_COUNT_REG_OFFSET);
		ctrl |= RVB_SDSPI_CMD_CTRL_REG_DATA_MASK;
		if (data->flags & MMC_DATA_WRITE)
			ctrl |= RVB_SDSPI_CMD_CTRL_REG_WRITE_MASK;
	}

	writel(ctrl | RVB_SDSPI_CMD_CTRL_REG_START_MASK,
	       host->base + RVB_SDSPI_CMD_CTRL_REG_OFFSET);
	timeout = wait_for_completion_timeout(&host->done,
		msecs_to_jiffies(RVB_SDSPI_TIMEOUT_MS));
	if (!timeout)
		return -ETIMEDOUT;

	ret = rvb_sdspi_status_error(host, cmd, data);
	cmd->resp[0] = readl(host->base + RVB_SDSPI_RESP0_REG_OFFSET);
	cmd->resp[1] = readl(host->base + RVB_SDSPI_RESP1_REG_OFFSET);
	return ret;
}

static int rvb_sdspi_run_cmd(struct rvb_sdspi_host *host,
			     struct mmc_command *cmd, struct mmc_data *data)
{
	struct device *dev = mmc_dev(host->mmc);
	enum dma_data_direction dir;
	dma_addr_t dma_addr = 0;
	void *bounce = NULL;
	size_t bounce_len = 0;
	unsigned int data_len = 0;
	int mapped = 0;
	bool bounce_mapped = false;
	int ret;

	if (data) {
		unsigned int cache_align = dma_get_cache_alignment();

		data_len = data->blksz * data->blocks;
		dir = mmc_get_dma_dir(data);
		if (!IS_ALIGNED(sg_phys(data->sg), cache_align) ||
		    !IS_ALIGNED(data_len, cache_align)) {
			bounce_len = ALIGN(data_len, cache_align);
			bounce = kmalloc(bounce_len, GFP_KERNEL);
			if (!bounce) {
				ret = -ENOMEM;
				goto out_unmap;
			}
			if (!IS_ALIGNED((uintptr_t)bounce, cache_align)) {
				ret = -EINVAL;
				goto out_unmap;
			}
			if (dir == DMA_TO_DEVICE &&
			    sg_copy_to_buffer(data->sg, data->sg_len, bounce,
					      data_len) != data_len) {
				ret = -EFAULT;
				goto out_unmap;
			}
			dma_addr = dma_map_single(dev, bounce, bounce_len, dir);
			if (dma_mapping_error(dev, dma_addr)) {
				ret = -ENOMEM;
				goto out_unmap;
			}
			bounce_mapped = true;
			goto mapped_ok;
		}

		mapped = dma_map_sg(dev, data->sg, data->sg_len, dir);
		if (mapped != 1) {
			ret = mapped > 0 ? -EINVAL : -ENOMEM;
			goto out_unmap;
		}
		dma_addr = sg_dma_address(data->sg);
		if (upper_32_bits(dma_addr) ||
		    sg_dma_len(data->sg) < data_len) {
			ret = -E2BIG;
			goto out_unmap;
		}

mapped_ok:
		if (upper_32_bits(dma_addr)) {
			ret = -E2BIG;
			goto out_unmap;
		}
	}

	ret = rvb_sdspi_exec(host, cmd, data, dma_addr);

out_unmap:
	if (bounce_mapped) {
		dma_unmap_single(dev, dma_addr, bounce_len,
				 mmc_get_dma_dir(data));
		if (!ret && mmc_get_dma_dir(data) == DMA_FROM_DEVICE &&
		    sg_copy_from_buffer(data->sg, data->sg_len, bounce,
					data_len) != data_len)
			ret = -EFAULT;
	}
	if (mapped > 0)
		dma_unmap_sg(dev, data->sg, data->sg_len,
			     mmc_get_dma_dir(data));
	kfree(bounce);
	if (data) {
		data->error = ret;
		if (!ret)
			data->bytes_xfered = data_len;
	}
	cmd->error = ret;
	return ret;
}

static void rvb_sdspi_request(struct mmc_host *mmc, struct mmc_request *mrq)
{
	struct rvb_sdspi_host *host = mmc_priv(mmc);

	if (!(readl(host->base + RVB_SDSPI_STATUS_REG_OFFSET) &
	      RVB_SDSPI_STATUS_REG_CARD_PRESENT_MASK)) {
		mrq->cmd->error = -ENOMEDIUM;
		mmc_request_done(mmc, mrq);
		return;
	}

	if (mrq->sbc && rvb_sdspi_run_cmd(host, mrq->sbc, NULL))
		goto done;

	rvb_sdspi_run_cmd(host, mrq->cmd, mrq->data);
	if (mrq->stop && (mrq->cmd->error || !mrq->sbc))
		rvb_sdspi_run_cmd(host, mrq->stop, NULL);

done:
	mmc_request_done(mmc, mrq);
}

static void rvb_sdspi_set_ios(struct mmc_host *mmc, struct mmc_ios *ios)
{
	struct rvb_sdspi_host *host = mmc_priv(mmc);
	u32 div = 0;

	if (ios->clock && ios->clock != host->clock) {
		div = DIV_ROUND_UP(100000000U, ios->clock);
		writel(div, host->base + RVB_SDSPI_CLOCK_REG_OFFSET);
		host->clock = ios->clock;
	}
	writel(ios->power_mode == MMC_POWER_OFF ? 0 : RVB_SDSPI_CTRL_REG_ENABLE_MASK,
	       host->base + RVB_SDSPI_CTRL_REG_OFFSET);
}

static int rvb_sdspi_get_cd(struct mmc_host *mmc)
{
	struct rvb_sdspi_host *host = mmc_priv(mmc);

	return !!(readl(host->base + RVB_SDSPI_STATUS_REG_OFFSET) &
		  RVB_SDSPI_STATUS_REG_CARD_PRESENT_MASK);
}

static int rvb_sdspi_get_ro(struct mmc_host *mmc)
{
	struct rvb_sdspi_host *host = mmc_priv(mmc);

	return !!(readl(host->base + RVB_SDSPI_STATUS_REG_OFFSET) &
		  RVB_SDSPI_STATUS_REG_CARD_RO_MASK);
}

static const struct mmc_host_ops rvb_sdspi_ops = {
	.request = rvb_sdspi_request,
	.set_ios = rvb_sdspi_set_ios,
	.get_cd = rvb_sdspi_get_cd,
	.get_ro = rvb_sdspi_get_ro,
};

static irqreturn_t rvb_sdspi_irq(int irq, void *data)
{
	struct rvb_sdspi_host *host = data;
	u32 status = readl(host->base + RVB_SDSPI_IRQ_STATUS_REG_OFFSET);

	if (!status)
		return IRQ_NONE;
	writel(status, host->base + RVB_SDSPI_IRQ_STATUS_REG_OFFSET);
	if (status & (RVB_SDSPI_IRQ_STATUS_REG_CMD_DONE_MASK |
		      RVB_SDSPI_IRQ_STATUS_REG_ERROR_MASK))
		complete(&host->done);
	return IRQ_HANDLED;
}

static void rvb_sdspi_free_host(void *data)
{
	mmc_free_host(data);
}

static int rvb_sdspi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct rvb_sdspi_host *host;
	struct mmc_host *mmc;
	int irq;
	int ret;

	mmc = mmc_alloc_host(sizeof(*host), dev);
	if (!mmc)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, rvb_sdspi_free_host, mmc);
	if (ret)
		return ret;

	host = mmc_priv(mmc);
	host->mmc = mmc;
	host->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(host->base))
		return PTR_ERR(host->base);
	if (readl(host->base + RVB_SDSPI_VERSION_REG_OFFSET) != RVB_SDSPI_VERSION_REG_RESET)
		return dev_err_probe(dev, -ENODEV,
				     "unsupported controller version\n");

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	init_completion(&host->done);
	ret = devm_request_irq(dev, irq, rvb_sdspi_irq, 0,
			       dev_name(dev), host);
	if (ret)
		return ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	mmc->ops = &rvb_sdspi_ops;
	mmc->caps = MMC_CAP_SPI;
	mmc->caps2 = MMC_CAP2_NO_SDIO | MMC_CAP2_NO_MMC |
		     MMC_CAP2_NO_WRITE_PROTECT;
	mmc->ocr_avail = MMC_VDD_32_33 | MMC_VDD_33_34;
	mmc->f_min = 400000;
	mmc->f_max = 25000000;
	mmc->max_blk_size = 512;
	mmc->max_blk_count = RVB_SDSPI_CAP_REG_MAX_BLOCKS_RESET;
	mmc->max_req_size = RVB_SDSPI_MAX_REQ_SIZE;
	mmc->max_seg_size = RVB_SDSPI_MAX_REQ_SIZE;
	mmc->max_segs = 1;

	ret = mmc_of_parse(mmc);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, host);
	writel(RVB_SDSPI_IRQ_STATUS_REG_MASK,
	       host->base + RVB_SDSPI_IRQ_STATUS_REG_OFFSET);
	writel(RVB_SDSPI_IRQ_ENABLE_REG_CMD_DONE_MASK |
	       RVB_SDSPI_IRQ_ENABLE_REG_DATA_DONE_MASK |
	       RVB_SDSPI_IRQ_ENABLE_REG_ERROR_MASK,
	       host->base + RVB_SDSPI_IRQ_ENABLE_REG_OFFSET);

	ret = mmc_add_host(mmc);
	if (ret)
		return ret;
	dev_info(dev, "RVBucket SD-SPI host initialized\n");
	return 0;
}

static void rvb_sdspi_remove(struct platform_device *pdev)
{
	struct rvb_sdspi_host *host = platform_get_drvdata(pdev);

	mmc_remove_host(host->mmc);
}

static const struct of_device_id rvb_sdspi_of_match[] = {
	{ .compatible = "rvbucket,sdspi" },
	{ }
};
MODULE_DEVICE_TABLE(of, rvb_sdspi_of_match);

static struct platform_driver rvb_sdspi_driver = {
	.probe = rvb_sdspi_probe,
	.remove = rvb_sdspi_remove,
	.driver = {
		.name = "rvbucket-sdspi",
		.of_match_table = rvb_sdspi_of_match,
	},
};
module_platform_driver(rvb_sdspi_driver);

MODULE_DESCRIPTION("RVBucket SD-over-SPI host controller");
MODULE_LICENSE("GPL");
