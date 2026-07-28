/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_RVBUCKET_PCM_H
#define _UAPI_LINUX_RVBUCKET_PCM_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define RVBUCKET_PCM_DEVICE_PATH "/dev/rvbucket-pcm"
#define RVBUCKET_PCM_RECORD_SIZE 2048U
#define RVBUCKET_PCM_PATH_MAX 256U

struct rvbucket_pcm_stream_start {
	__u32 period_cycles;
};

struct rvbucket_pcm_sample_start {
	__u32 period_cycles;
	__u32 record_count;
	__u64 data;
};

struct rvbucket_pcm_boot_sample_stop {
	char path[RVBUCKET_PCM_PATH_MAX];
};

#define RVBUCKET_PCM_IOC_MAGIC 'P'
#define RVBUCKET_PCM_IOC_STREAM_START \
	_IOW(RVBUCKET_PCM_IOC_MAGIC, 0, struct rvbucket_pcm_stream_start)
#define RVBUCKET_PCM_IOC_STREAM_STOP \
	_IO(RVBUCKET_PCM_IOC_MAGIC, 1)
#define RVBUCKET_PCM_IOC_SAMPLE_START \
	_IOW(RVBUCKET_PCM_IOC_MAGIC, 2, struct rvbucket_pcm_sample_start)
#define RVBUCKET_PCM_IOC_BOOT_SAMPLE_STOP \
	_IOW(RVBUCKET_PCM_IOC_MAGIC, 3, struct rvbucket_pcm_boot_sample_stop)

#endif
