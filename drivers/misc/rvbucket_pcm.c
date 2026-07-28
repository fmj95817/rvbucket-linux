// SPDX-License-Identifier: GPL-2.0

#include <linux/anon_inodes.h>
#include <linux/dma-mapping.h>
#include <linux/fdtable.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/highmem.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irqreturn.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/uio.h>
#include <linux/workqueue.h>

#include <linux/rvbucket_pcm.h>
#include <soc/rvbucket/regs/pcm_sample.h>
#include <dt-bindings/soc/rvbucket-mmap.h>

#define RVB_PCM_RING_SIZE		0x04000000U
#define RVB_PCM_RING_ENTRIES		(RVB_PCM_RING_SIZE / \
					 RVBUCKET_PCM_RECORD_SIZE)
#define RVB_PCM_TIMESTAMP_PERIOD	100U
#define RVB_PCM_IRQ_BATCH		64U
#define RVB_PCM_STOP_TIMEOUT_US		1000000U

enum rvb_pcm_mode {
	RVB_PCM_IDLE,
	RVB_PCM_BOOT,
	RVB_PCM_STREAM,
	RVB_PCM_MEMORY,
};

struct rvb_pcm;

struct rvb_pcm_stream {
	struct rvb_pcm *pcm;
	wait_queue_head_t waitq;
	size_t record_offset;
	u32 wake_seq;
	bool record_cpu_owned;
	bool active;
	int error;
};

struct rvb_pcm_session {
	struct rvb_pcm *pcm;
	wait_queue_head_t waitq;
	struct page **pages;
	unsigned long user_addr;
	unsigned int nr_pages;
	u32 requested;
	u32 copied;
	bool active;
	bool done;
	int error;
};

struct rvb_pcm {
	struct device *dev;
	void __iomem *regs;
	phys_addr_t ring_phys;
	void *ring;
	u32 ring_entries;
	int irq;
	bool irq_disabled;

	struct mutex lock;
	struct work_struct drain_work;
	enum rvb_pcm_mode mode;
	u16 local_rptr;

	struct rvb_pcm_stream *stream;
	struct rvb_pcm_session *memory;

	struct miscdevice miscdev;
};

static inline void __iomem *rvb_pcm_reg(struct rvb_pcm *pcm, u32 offset)
{
	return pcm->regs + RVB_PCM_PCM_SAMPLE_OFFSET + offset;
}

static u32 rvb_pcm_read(struct rvb_pcm *pcm, u32 offset)
{
	return readl(rvb_pcm_reg(pcm, offset));
}

static void rvb_pcm_write(struct rvb_pcm *pcm, u32 offset, u32 value)
{
	writel(value, rvb_pcm_reg(pcm, offset));
}

static u16 rvb_pcm_wptr(struct rvb_pcm *pcm)
{
	return (u16)rvb_pcm_read(pcm, RVB_PCM_SAMPLE_WPTR_REG_OFFSET);
}

static u16 rvb_pcm_used(struct rvb_pcm *pcm)
{
	return (u16)(rvb_pcm_wptr(pcm) - pcm->local_rptr);
}

static int rvb_pcm_hw_stop(struct rvb_pcm *pcm)
{
	u32 status;
	int ret;

	rvb_pcm_write(pcm, RVB_PCM_SAMPLE_CONTROL_REG_OFFSET,
		      RVB_PCM_SAMPLE_CONTROL_REG_STOP_MASK);
	ret = readl_poll_timeout(rvb_pcm_reg(pcm,
				     RVB_PCM_SAMPLE_STATUS_REG_OFFSET),
				 status,
				 !(status &
				   RVB_PCM_SAMPLE_STATUS_REG_BUSY_MASK),
				 10, RVB_PCM_STOP_TIMEOUT_US);
	if (!ret)
		rvb_pcm_write(pcm, RVB_PCM_SAMPLE_IRQ_THRESHOLD_REG_OFFSET, 0);
	return ret;
}

static void rvb_pcm_enable_irq(struct rvb_pcm *pcm)
{
	if (pcm->irq_disabled) {
		enable_irq(pcm->irq);
		pcm->irq_disabled = false;
	}
}

static int rvb_pcm_hw_start(struct rvb_pcm *pcm, u32 period,
			    u16 irq_threshold)
{
	u32 status;

	if (!period || !irq_threshold ||
	    irq_threshold >= pcm->ring_entries)
		return -EINVAL;

	rvb_pcm_write(pcm, RVB_PCM_SAMPLE_SAMPLE_PERIOD_REG_OFFSET, period);
	rvb_pcm_write(pcm, RVB_PCM_SAMPLE_TIMESTAMP_PERIOD_REG_OFFSET,
		      RVB_PCM_TIMESTAMP_PERIOD);
	rvb_pcm_write(pcm, RVB_PCM_SAMPLE_RING_BASE_REG_OFFSET,
		      (u32)pcm->ring_phys);
	rvb_pcm_write(pcm, RVB_PCM_SAMPLE_RING_ENTRIES_REG_OFFSET,
		      pcm->ring_entries);
	rvb_pcm_write(pcm, RVB_PCM_SAMPLE_IRQ_THRESHOLD_REG_OFFSET,
		      irq_threshold);
	rvb_pcm_write(pcm, RVB_PCM_SAMPLE_CONTROL_REG_OFFSET,
		      RVB_PCM_SAMPLE_CONTROL_REG_START_MASK);
	status = rvb_pcm_read(pcm, RVB_PCM_SAMPLE_STATUS_REG_OFFSET);
	if (!(status & RVB_PCM_SAMPLE_STATUS_REG_RUNNING_MASK))
		return -EIO;

	rvb_pcm_enable_irq(pcm);
	pcm->local_rptr = 0;
	return 0;
}

static void rvb_pcm_disable_error_irq(struct rvb_pcm *pcm)
{
	if (!pcm->irq_disabled) {
		disable_irq_nosync(pcm->irq);
		pcm->irq_disabled = true;
	}
}

static void *rvb_pcm_slot(struct rvb_pcm *pcm, u16 ptr,
			  dma_addr_t *dma_addr)
{
	u32 slot = ptr & (pcm->ring_entries - 1);
	u32 offset = slot * RVBUCKET_PCM_RECORD_SIZE;

	*dma_addr = pcm->ring_phys + offset;
	return pcm->ring + offset;
}

static int rvb_pcm_write_file_one(struct file *file, loff_t *pos,
				  const void *record)
{
	ssize_t written;

	written = kernel_write(file, record, RVBUCKET_PCM_RECORD_SIZE, pos);
	if (written < 0)
		return written;
	if (written != RVBUCKET_PCM_RECORD_SIZE)
		return -EIO;
	return 0;
}

static int rvb_pcm_session_copy(struct rvb_pcm_session *session,
				const void *record)
{
	size_t dst = (session->user_addr & ~PAGE_MASK) +
		(size_t)session->copied * RVBUCKET_PCM_RECORD_SIZE;
	size_t left = RVBUCKET_PCM_RECORD_SIZE;
	const u8 *src = record;

	while (left) {
		unsigned int page_idx = dst >> PAGE_SHIFT;
		size_t page_off = dst & ~PAGE_MASK;
		size_t chunk = min_t(size_t, left, PAGE_SIZE - page_off);
		void *page_addr;

		if (page_idx >= session->nr_pages)
			return -EFAULT;
		page_addr = kmap_local_page(session->pages[page_idx]);
		memcpy(page_addr + page_off, src, chunk);
		kunmap_local(page_addr);
		dst += chunk;
		src += chunk;
		left -= chunk;
	}
	return 0;
}

static void rvb_pcm_advance_rptr(struct rvb_pcm *pcm)
{
	pcm->local_rptr++;
	rvb_pcm_write(pcm, RVB_PCM_SAMPLE_RPTR_REG_OFFSET,
		      pcm->local_rptr);
}

static int rvb_pcm_memory_consume_one(struct rvb_pcm *pcm)
{
	struct rvb_pcm_session *session = pcm->memory;
	dma_addr_t dma_addr;
	void *record = rvb_pcm_slot(pcm, pcm->local_rptr, &dma_addr);
	int ret;

	dma_sync_single_for_cpu(pcm->dev, dma_addr,
				RVBUCKET_PCM_RECORD_SIZE, DMA_FROM_DEVICE);
	ret = rvb_pcm_session_copy(session, record);
	dma_sync_single_for_device(pcm->dev, dma_addr,
				   RVBUCKET_PCM_RECORD_SIZE, DMA_FROM_DEVICE);
	if (ret)
		return ret;

	rvb_pcm_advance_rptr(pcm);
	session->copied++;
	return 0;
}

static int rvb_pcm_memory_drain_locked(struct rvb_pcm *pcm)
{
	int ret = 0;

	while (rvb_pcm_used(pcm) &&
	       pcm->memory->copied != pcm->memory->requested) {
		ret = rvb_pcm_memory_consume_one(pcm);
		if (ret)
			break;
	}
	return ret;
}

static int rvb_pcm_file_drain_locked(struct rvb_pcm *pcm,
				     struct file *file)
{
	loff_t pos = 0;
	int ret = 0;

	while (rvb_pcm_used(pcm)) {
		dma_addr_t dma_addr;
		void *record = rvb_pcm_slot(pcm, pcm->local_rptr,
					    &dma_addr);

		dma_sync_single_for_cpu(pcm->dev, dma_addr,
					RVBUCKET_PCM_RECORD_SIZE,
					DMA_FROM_DEVICE);
		ret = rvb_pcm_write_file_one(file, &pos, record);
		dma_sync_single_for_device(pcm->dev, dma_addr,
					   RVBUCKET_PCM_RECORD_SIZE,
					   DMA_FROM_DEVICE);
		if (ret)
			break;
		rvb_pcm_advance_rptr(pcm);
	}
	return ret;
}

static void rvb_pcm_finish_memory_locked(struct rvb_pcm *pcm, int error)
{
	struct rvb_pcm_session *session = pcm->memory;

	if (!session)
		return;
	rvb_pcm_hw_stop(pcm);
	session->error = error;
	session->done = true;
	session->active = false;
	pcm->memory = NULL;
	pcm->mode = RVB_PCM_IDLE;
	wake_up_interruptible(&session->waitq);
}

static void rvb_pcm_wake_stream_locked(struct rvb_pcm_stream *stream)
{
	stream->wake_seq++;
	wake_up_interruptible(&stream->waitq);
}

static void rvb_pcm_fail_stream_locked(struct rvb_pcm *pcm, int error)
{
	struct rvb_pcm_stream *stream = pcm->stream;

	if (!stream)
		return;
	rvb_pcm_disable_error_irq(pcm);
	rvb_pcm_hw_stop(pcm);
	stream->error = error;
	stream->active = false;
	rvb_pcm_wake_stream_locked(stream);
}

static void rvb_pcm_drain_work(struct work_struct *work)
{
	struct rvb_pcm *pcm = container_of(work, struct rvb_pcm, drain_work);
	u32 status;
	int ret;

	mutex_lock(&pcm->lock);
	if (pcm->mode != RVB_PCM_STREAM && pcm->mode != RVB_PCM_MEMORY)
		goto out;

	status = rvb_pcm_read(pcm, RVB_PCM_SAMPLE_STATUS_REG_OFFSET);
	if (status & RVB_PCM_SAMPLE_STATUS_REG_DMA_ERROR_MASK) {
		ret = -EIO;
		goto error;
	}
	if (pcm->mode == RVB_PCM_STREAM) {
		rvb_pcm_wake_stream_locked(pcm->stream);
		if (rvb_pcm_used(pcm) < RVB_PCM_IRQ_BATCH)
			rvb_pcm_enable_irq(pcm);
		goto out;
	}

	ret = rvb_pcm_memory_drain_locked(pcm);
	if (ret)
		goto error;

	{
		u32 remaining = pcm->memory->requested -
				pcm->memory->copied;

		if (!remaining) {
			rvb_pcm_finish_memory_locked(pcm, 0);
			goto out;
		}
		rvb_pcm_write(pcm, RVB_PCM_SAMPLE_IRQ_THRESHOLD_REG_OFFSET,
			      min_t(u32, remaining, RVB_PCM_IRQ_BATCH));
	}
	rvb_pcm_enable_irq(pcm);
	goto out;

error:
	if (pcm->mode == RVB_PCM_MEMORY) {
		rvb_pcm_disable_error_irq(pcm);
		rvb_pcm_finish_memory_locked(pcm, ret);
	} else {
		rvb_pcm_fail_stream_locked(pcm, ret);
	}
out:
	mutex_unlock(&pcm->lock);
}

static irqreturn_t rvb_pcm_irq(int irq, void *data)
{
	struct rvb_pcm *pcm = data;

	if (!pcm->irq_disabled) {
		disable_irq_nosync(irq);
		pcm->irq_disabled = true;
	}
	schedule_work(&pcm->drain_work);
	return IRQ_HANDLED;
}

static int rvb_pcm_stream_stop_session(struct rvb_pcm_stream *stream)
{
	struct rvb_pcm *pcm = stream->pcm;
	int ret;

	mutex_lock(&pcm->lock);
	if (pcm->mode != RVB_PCM_STREAM || pcm->stream != stream) {
		ret = -EINVAL;
		goto unlock;
	}
	if (!stream->active) {
		ret = stream->error;
		goto unlock;
	}
	ret = rvb_pcm_hw_stop(pcm);
	stream->active = false;
	if (ret) {
		rvb_pcm_disable_error_irq(pcm);
		if (!stream->error)
			stream->error = ret;
	}
	rvb_pcm_wake_stream_locked(stream);
unlock:
	mutex_unlock(&pcm->lock);
	if (ret == -EINVAL)
		return ret;

	synchronize_irq(pcm->irq);
	cancel_work_sync(&pcm->drain_work);
	mutex_lock(&pcm->lock);
	if (!ret)
		ret = stream->error;
	rvb_pcm_wake_stream_locked(stream);
	mutex_unlock(&pcm->lock);
	return ret;
}

static ssize_t rvb_pcm_stream_read_iter(struct kiocb *iocb,
					struct iov_iter *to)
{
	struct file *file = iocb->ki_filp;
	struct rvb_pcm_stream *stream = file->private_data;
	struct rvb_pcm *pcm = stream->pcm;
	ssize_t copied = 0;

	while (iov_iter_count(to)) {
		size_t requested;
		size_t n;
		u32 wake_seq;
		int error;
		bool active;

		mutex_lock(&pcm->lock);
		if (pcm->stream != stream ||
		    pcm->mode != RVB_PCM_STREAM) {
			mutex_unlock(&pcm->lock);
			return copied ? copied : -EIO;
		}
		if (rvb_pcm_used(pcm)) {
			dma_addr_t dma_addr;
			void *record = rvb_pcm_slot(pcm, pcm->local_rptr,
						    &dma_addr);

			if (!stream->record_cpu_owned) {
				dma_sync_single_for_cpu(pcm->dev, dma_addr,
						RVBUCKET_PCM_RECORD_SIZE,
						DMA_FROM_DEVICE);
				stream->record_cpu_owned = true;
			}
			requested = min_t(size_t, iov_iter_count(to),
					  RVBUCKET_PCM_RECORD_SIZE -
					  stream->record_offset);
			n = copy_to_iter((u8 *)record + stream->record_offset,
					 requested, to);
			stream->record_offset += n;
			copied += n;
			iocb->ki_pos += n;
			if (stream->record_offset ==
			    RVBUCKET_PCM_RECORD_SIZE) {
				dma_sync_single_for_device(pcm->dev, dma_addr,
						RVBUCKET_PCM_RECORD_SIZE,
						DMA_FROM_DEVICE);
				stream->record_offset = 0;
				stream->record_cpu_owned = false;
				rvb_pcm_advance_rptr(pcm);
				if (stream->active && pcm->irq_disabled &&
				    rvb_pcm_used(pcm) < RVB_PCM_IRQ_BATCH)
					rvb_pcm_enable_irq(pcm);
			}
			mutex_unlock(&pcm->lock);
			if (!n)
				return copied ? copied : -EFAULT;
			if (n != requested)
				return copied;
			continue;
		}

		error = stream->error;
		active = stream->active;
		wake_seq = stream->wake_seq;
		mutex_unlock(&pcm->lock);
		if (copied)
			return copied;
		if (error)
			return error;
		if (!active)
			return 0;
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		error = wait_event_interruptible(stream->waitq,
				READ_ONCE(stream->wake_seq) != wake_seq ||
				!READ_ONCE(stream->active) ||
				READ_ONCE(stream->error));
		if (error)
			return error;
	}
	return copied;
}

static __poll_t rvb_pcm_stream_poll(struct file *file, poll_table *wait)
{
	struct rvb_pcm_stream *stream = file->private_data;
	struct rvb_pcm *pcm = stream->pcm;
	__poll_t mask = 0;

	poll_wait(file, &stream->waitq, wait);
	mutex_lock(&pcm->lock);
	if (pcm->stream != stream || pcm->mode != RVB_PCM_STREAM) {
		mask = EPOLLERR | EPOLLHUP;
		goto out;
	}
	if (rvb_pcm_used(pcm))
		mask |= EPOLLIN | EPOLLRDNORM;
	if (stream->error)
		mask |= EPOLLERR;
	if (!stream->active && !rvb_pcm_used(pcm))
		mask |= EPOLLHUP;
out:
	mutex_unlock(&pcm->lock);
	return mask;
}

static long rvb_pcm_stream_ioctl(struct file *file, unsigned int cmd,
				 unsigned long arg)
{
	struct rvb_pcm_stream *stream = file->private_data;

	if (cmd != RVBUCKET_PCM_IOC_STREAM_STOP)
		return -ENOTTY;
	return rvb_pcm_stream_stop_session(stream);
}

static int rvb_pcm_stream_release(struct inode *inode, struct file *file)
{
	struct rvb_pcm_stream *stream = file->private_data;
	struct rvb_pcm *pcm = stream->pcm;

	if (READ_ONCE(stream->active))
		rvb_pcm_stream_stop_session(stream);
	synchronize_irq(pcm->irq);
	cancel_work_sync(&pcm->drain_work);

	mutex_lock(&pcm->lock);
	if (pcm->stream == stream) {
		if (stream->record_cpu_owned) {
			dma_addr_t dma_addr;

			rvb_pcm_slot(pcm, pcm->local_rptr, &dma_addr);
			dma_sync_single_for_device(pcm->dev, dma_addr,
					RVBUCKET_PCM_RECORD_SIZE,
					DMA_FROM_DEVICE);
		}
		pcm->stream = NULL;
		pcm->mode = RVB_PCM_IDLE;
	}
	mutex_unlock(&pcm->lock);
	kfree(stream);
	return 0;
}

static const struct file_operations rvb_pcm_stream_fops = {
	.owner = THIS_MODULE,
	.read_iter = rvb_pcm_stream_read_iter,
	.poll = rvb_pcm_stream_poll,
	.unlocked_ioctl = rvb_pcm_stream_ioctl,
	.splice_read = copy_splice_read,
	.release = rvb_pcm_stream_release,
	.llseek = noop_llseek,
};

static int rvb_pcm_stream_start(struct rvb_pcm *pcm,
				const struct rvbucket_pcm_stream_start *args)
{
	struct rvb_pcm_stream *stream;
	struct file *file;
	int fd;
	int ret;

	if (!args->period_cycles)
		return -EINVAL;
	stream = kzalloc(sizeof(*stream), GFP_KERNEL);
	if (!stream)
		return -ENOMEM;
	stream->pcm = pcm;
	init_waitqueue_head(&stream->waitq);

	fd = get_unused_fd_flags(O_CLOEXEC);
	if (fd < 0) {
		kfree(stream);
		return fd;
	}
	file = anon_inode_getfile("rvbucket-pcm-stream",
				  &rvb_pcm_stream_fops, stream, O_RDONLY);
	if (IS_ERR(file)) {
		ret = PTR_ERR(file);
		put_unused_fd(fd);
		kfree(stream);
		return ret;
	}
	stream_open(file_inode(file), file);

	mutex_lock(&pcm->lock);
	if (pcm->mode != RVB_PCM_IDLE) {
		ret = -EBUSY;
		goto unlock;
	}
	ret = rvb_pcm_hw_start(pcm, args->period_cycles,
			       RVB_PCM_IRQ_BATCH);
	if (ret)
		goto unlock;
	stream->active = true;
	pcm->stream = stream;
	pcm->mode = RVB_PCM_STREAM;
	mutex_unlock(&pcm->lock);

	fd_install(fd, file);
	return fd;

unlock:
	mutex_unlock(&pcm->lock);
	fput(file);
	put_unused_fd(fd);
	return ret;
}

static int rvb_pcm_boot_sample_stop(struct rvb_pcm *pcm,
				    const char *path)
{
	struct file *file = NULL;
	u32 status;
	int ret;

	if (!path[0])
		return -EINVAL;

	mutex_lock(&pcm->lock);
	if (pcm->mode != RVB_PCM_BOOT) {
		ret = -EINVAL;
		goto out;
	}
	file = filp_open(path, O_WRONLY | O_CREAT | O_TRUNC, 0600);
	if (IS_ERR(file)) {
		ret = PTR_ERR(file);
		file = NULL;
		goto out;
	}

	ret = rvb_pcm_hw_stop(pcm);
	if (ret)
		goto idle;
	status = rvb_pcm_read(pcm, RVB_PCM_SAMPLE_STATUS_REG_OFFSET);
	if (status & RVB_PCM_SAMPLE_STATUS_REG_DMA_ERROR_MASK) {
		ret = -EIO;
		goto idle;
	}

	ret = rvb_pcm_file_drain_locked(pcm, file);
idle:
	pcm->mode = RVB_PCM_IDLE;
out:
	mutex_unlock(&pcm->lock);

	if (file && !ret)
		ret = vfs_fsync(file, 0);
	if (file)
		filp_close(file, NULL);
	return ret;
}

static void rvb_pcm_unpin_session(struct rvb_pcm_session *session)
{
	if (session->pages) {
		unpin_user_pages_dirty_lock(session->pages,
					    session->nr_pages, true);
		kvfree(session->pages);
	}
	kfree(session);
}

static __poll_t rvb_pcm_session_poll(struct file *file, poll_table *wait)
{
	struct rvb_pcm_session *session = file->private_data;
	__poll_t mask = 0;

	poll_wait(file, &session->waitq, wait);
	if (READ_ONCE(session->done))
		mask |= EPOLLIN | EPOLLRDNORM;
	if (READ_ONCE(session->error))
		mask |= EPOLLERR;
	return mask;
}

static int rvb_pcm_session_flush(struct file *file, fl_owner_t id)
{
	struct rvb_pcm_session *session = file->private_data;

	return READ_ONCE(session->done) ? 0 : -EBUSY;
}

static int rvb_pcm_session_release(struct inode *inode, struct file *file)
{
	struct rvb_pcm_session *session = file->private_data;
	struct rvb_pcm *pcm = session->pcm;

	if (session->active) {
		mutex_lock(&pcm->lock);
		if (pcm->memory == session) {
			rvb_pcm_hw_stop(pcm);
			pcm->memory = NULL;
			pcm->mode = RVB_PCM_IDLE;
			session->active = false;
			session->error = -ECANCELED;
			session->done = true;
		}
		mutex_unlock(&pcm->lock);
		synchronize_irq(pcm->irq);
		cancel_work_sync(&pcm->drain_work);
	}
	rvb_pcm_unpin_session(session);
	return 0;
}

static const struct file_operations rvb_pcm_session_fops = {
	.owner = THIS_MODULE,
	.poll = rvb_pcm_session_poll,
	.flush = rvb_pcm_session_flush,
	.release = rvb_pcm_session_release,
	.llseek = noop_llseek,
};

static int rvb_pcm_pin_session(struct rvb_pcm_session *session,
			       const struct rvbucket_pcm_sample_start *args)
{
	unsigned long start = (unsigned long)args->data;
	size_t length;
	unsigned long first;
	unsigned long last;
	long pinned;

	if (!args->record_count || args->record_count > RVB_PCM_RING_ENTRIES ||
	    check_mul_overflow((size_t)args->record_count,
			       (size_t)RVBUCKET_PCM_RECORD_SIZE, &length))
		return -EINVAL;
	if (!access_ok((void __user *)start, length))
		return -EFAULT;

	first = start & PAGE_MASK;
	if (check_add_overflow(start, length - 1, &last))
		return -EINVAL;
	session->nr_pages = ((last & PAGE_MASK) - first) / PAGE_SIZE + 1;
	session->pages = kvmalloc_array(session->nr_pages,
					sizeof(*session->pages), GFP_KERNEL);
	if (!session->pages)
		return -ENOMEM;
	pinned = pin_user_pages_fast(first, session->nr_pages,
				     FOLL_WRITE | FOLL_LONGTERM,
				     session->pages);
	if (pinned != session->nr_pages) {
		if (pinned > 0)
			unpin_user_pages(session->pages, pinned);
		kvfree(session->pages);
		session->pages = NULL;
		return pinned < 0 ? pinned : -EFAULT;
	}
	session->user_addr = start;
	session->requested = args->record_count;
	return 0;
}

static int rvb_pcm_sample_start(struct rvb_pcm *pcm,
				const struct rvbucket_pcm_sample_start *args)
{
	struct rvb_pcm_session *session;
	struct file *file;
	u16 threshold;
	int fd;
	int ret;

	if (!args->period_cycles)
		return -EINVAL;
	session = kzalloc(sizeof(*session), GFP_KERNEL);
	if (!session)
		return -ENOMEM;
	session->pcm = pcm;
	init_waitqueue_head(&session->waitq);
	ret = rvb_pcm_pin_session(session, args);
	if (ret)
		goto free_session;

	fd = get_unused_fd_flags(O_CLOEXEC);
	if (fd < 0) {
		ret = fd;
		goto unpin_session;
	}
	file = anon_inode_getfile("rvbucket-pcm", &rvb_pcm_session_fops,
				  session, O_RDONLY);
	if (IS_ERR(file)) {
		ret = PTR_ERR(file);
		goto put_fd;
	}

	mutex_lock(&pcm->lock);
	if (pcm->mode != RVB_PCM_IDLE) {
		ret = -EBUSY;
		goto unlock;
	}
	threshold = min_t(u32, args->record_count, RVB_PCM_IRQ_BATCH);
	ret = rvb_pcm_hw_start(pcm, args->period_cycles, threshold);
	if (ret)
		goto unlock;
	session->active = true;
	pcm->memory = session;
	pcm->mode = RVB_PCM_MEMORY;
	mutex_unlock(&pcm->lock);

	fd_install(fd, file);
	return fd;

unlock:
	mutex_unlock(&pcm->lock);
	fput(file);
	put_unused_fd(fd);
	return ret;
put_fd:
	put_unused_fd(fd);
unpin_session:
	rvb_pcm_unpin_session(session);
	return ret;
free_session:
	kfree(session);
	return ret;
}

static long rvb_pcm_ioctl(struct file *file, unsigned int cmd,
			  unsigned long arg)
{
	struct rvb_pcm *pcm = container_of(file->private_data,
					   struct rvb_pcm, miscdev);

	switch (cmd) {
	case RVBUCKET_PCM_IOC_STREAM_START: {
		struct rvbucket_pcm_stream_start args;

		if (copy_from_user(&args, (void __user *)arg, sizeof(args)))
			return -EFAULT;
		return rvb_pcm_stream_start(pcm, &args);
	}
	case RVBUCKET_PCM_IOC_SAMPLE_START: {
		struct rvbucket_pcm_sample_start args;

		if (copy_from_user(&args, (void __user *)arg, sizeof(args)))
			return -EFAULT;
		return rvb_pcm_sample_start(pcm, &args);
	}
	case RVBUCKET_PCM_IOC_BOOT_SAMPLE_STOP: {
		struct rvbucket_pcm_boot_sample_stop args;

		if (copy_from_user(&args, (void __user *)arg, sizeof(args)))
			return -EFAULT;
		args.path[RVBUCKET_PCM_PATH_MAX - 1] = '\0';
		return rvb_pcm_boot_sample_stop(pcm, args.path);
	}
	default:
		return -ENOTTY;
	}
}

static const struct file_operations rvb_pcm_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = rvb_pcm_ioctl,
	.llseek = noop_llseek,
};

static int rvb_pcm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *mem_np;
	struct resource mem_res;
	struct rvb_pcm *pcm;
	u32 status;
	int ret;

	pcm = devm_kzalloc(dev, sizeof(*pcm), GFP_KERNEL);
	if (!pcm)
		return -ENOMEM;
	pcm->dev = dev;
	pcm->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(pcm->regs))
		return PTR_ERR(pcm->regs);

	mem_np = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!mem_np)
		return dev_err_probe(dev, -EINVAL,
				     "missing memory-region\n");
	ret = of_address_to_resource(mem_np, 0, &mem_res);
	of_node_put(mem_np);
	if (ret)
		return dev_err_probe(dev, ret, "invalid memory-region\n");
	if (resource_size(&mem_res) != RVB_PCM_RING_SIZE)
		return dev_err_probe(dev, -EINVAL,
				     "ring must be 64 MiB\n");
	pcm->ring_phys = mem_res.start;
	pcm->ring = phys_to_virt(pcm->ring_phys);
	pcm->ring_entries = RVB_PCM_RING_ENTRIES;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	mutex_init(&pcm->lock);
	INIT_WORK(&pcm->drain_work, rvb_pcm_drain_work);

	pcm->irq = platform_get_irq(pdev, 0);
	if (pcm->irq < 0)
		return pcm->irq;
	ret = devm_request_irq(dev, pcm->irq, rvb_pcm_irq, 0,
			       dev_name(dev), pcm);
	if (ret)
		return ret;

	pcm->miscdev.minor = MISC_DYNAMIC_MINOR;
	pcm->miscdev.name = "rvbucket-pcm";
	pcm->miscdev.fops = &rvb_pcm_fops;
	pcm->miscdev.parent = dev;
	ret = misc_register(&pcm->miscdev);
	if (ret)
		return ret;

	status = rvb_pcm_read(pcm, RVB_PCM_SAMPLE_STATUS_REG_OFFSET);
	if (status & RVB_PCM_SAMPLE_STATUS_REG_RUNNING_MASK) {
		u32 base = rvb_pcm_read(pcm,
				RVB_PCM_SAMPLE_RING_BASE_REG_OFFSET);
		u32 entries = rvb_pcm_read(pcm,
				RVB_PCM_SAMPLE_RING_ENTRIES_REG_OFFSET);

		if (base == pcm->ring_phys && entries == pcm->ring_entries) {
			pcm->local_rptr = (u16)rvb_pcm_read(pcm,
					RVB_PCM_SAMPLE_RPTR_REG_OFFSET);
			pcm->mode = RVB_PCM_BOOT;
		} else {
			rvb_pcm_hw_stop(pcm);
		}
	}
	platform_set_drvdata(pdev, pcm);
	return 0;
}

static void rvb_pcm_remove(struct platform_device *pdev)
{
	struct rvb_pcm *pcm = platform_get_drvdata(pdev);

	rvb_pcm_hw_stop(pcm);
	synchronize_irq(pcm->irq);
	cancel_work_sync(&pcm->drain_work);
	misc_deregister(&pcm->miscdev);
}

static const struct of_device_id rvb_pcm_of_match[] = {
	{ .compatible = "rvbucket,pcm" },
	{ }
};
MODULE_DEVICE_TABLE(of, rvb_pcm_of_match);

static struct platform_driver rvb_pcm_driver = {
	.probe = rvb_pcm_probe,
	.remove = rvb_pcm_remove,
	.driver = {
		.name = "rvbucket-pcm",
		.of_match_table = rvb_pcm_of_match,
	},
};
module_platform_driver(rvb_pcm_driver);

MODULE_DESCRIPTION("RVBucket performance counter monitor");
MODULE_LICENSE("GPL");
