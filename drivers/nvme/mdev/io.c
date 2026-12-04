// SPDX-License-Identifier: GPL-2.0+
/*
 * NVMe IO command translation and polling IO thread
 * Copyright (c) 2019 - Maxim Levitsky
 */
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/slab.h>
#include <linux/nvme.h>
#include <linux/timekeeping.h>
#include <linux/ktime.h>
#include "priv.h"


struct io_ctx {
	struct nvme_mdev_hctrl *hctrl;
	struct nvme_mdev_vctrl *vctrl;

	const struct nvme_command *in;	/* points to in_cmd */
	struct nvme_command in_cmd;	/* the command, copied from the guest */
	struct nvme_mdev_vns *ns;
	struct nvme_ext_data_iter udatait;

	struct nvme_command out;
	struct nvme_ext_data_iter *kdatait;
};

/* Check if we need to read a command from the admin queue */
static bool nvme_mdev_adm_needs_processing(struct nvme_mdev_vctrl *vctrl)
{
	if (!timeout(vctrl->last_admin_poll_time, vctrl->now,
		     admin_poll_rate_ms))
		return false;

	if (nvme_mdev_vsq_has_data(vctrl, &vctrl->vsqs[0]))
		return true;

	vctrl->last_admin_poll_time = vctrl->now;
	return false;
}

/* Handle read/write command.*/
static int nvme_mdev_io_translate_rw(struct io_ctx *ctx)
{
	int ret;
	const struct nvme_rw_command *in = &ctx->in->rw;

	u64 slba = le64_to_cpu(in->slba);
	u64 length = le16_to_cpu(in->length) + 1;
	u16 control = le16_to_cpu(in->control);

	_DBG(ctx->vctrl, "IOQ: READ/WRITE\n");

	if (!check_reserved_dwords(nvme_mdev_cmd_dwords(ctx->in), 16,
				   RSRV_DW23 | RSRV_MPTR | RSRV_DW14_15))
		return DNR(NVME_SC_INVALID_FIELD);

	if (!check_reserved_dwords(nvme_mdev_cmd_dwords(ctx->in), 16, 0b1100000000111100))
		return DNR(NVME_SC_INVALID_FIELD);

	if (in->opcode == nvme_cmd_write && ctx->ns->readonly)
		return DNR(NVME_SC_READ_ONLY);

	if (!check_range(slba, length, ctx->ns->ns_size))
		return DNR(NVME_SC_LBA_RANGE);

#ifndef CONFIG_NVME_MDEV_VFIO_GENERIC_IO
	ctx->out.rw.slba = cpu_to_le64(slba + ctx->ns->host_lba_offset);
#else
	ctx->out.rw.slba = in->slba;
#endif
	ctx->out.rw.length = in->length;

	/* data transfer direction: opcode bit 1, controller to host */
	ret = nvme_mdev_udata_iter_set_dptr(&ctx->udatait, &in->dptr,
					    length << ctx->ns->blksize_shift,
					    in->opcode & 2);
	if (ret)
		return nvme_mdev_translate_error(ret);

	ctx->kdatait = &ctx->udatait;
	if (control & ~(NVME_RW_LR | NVME_RW_FUA))
		return DNR(NVME_SC_INVALID_FIELD);

	ctx->out.rw.control = in->control;
	return -1;
}

/*Handle flush command */
static int nvme_mdev_io_translate_flush(struct io_ctx *ctx)
{
	ctx->kdatait = NULL;

	_DBG(ctx->vctrl, "IOQ: FLUSH\n");

	if (!check_reserved_dwords(nvme_mdev_cmd_dwords(ctx->in), 16,
				   RSRV_DW23 | RSRV_DPTR |
				   RSRV_MPTR | RSRV_DW10_15))
		return DNR(NVME_SC_INVALID_FIELD);

	if (ctx->ns->readonly)
		return DNR(NVME_SC_READ_ONLY);

	return -1;
}

/* Handle write zeros command */
static int nvme_mdev_io_translate_write_zeros(struct io_ctx *ctx)
{
	const struct nvme_write_zeroes_cmd *in = &ctx->in->write_zeroes;
	u64 slba = le64_to_cpu(in->slba);
	u64 length = le16_to_cpu(in->length) + 1;
	u16 control = le16_to_cpu(in->control);

	_DBG(ctx->vctrl, "IOQ: WRITE_ZEROS\n");

	if (!check_reserved_dwords(nvme_mdev_cmd_dwords(ctx->in), 16,
				   RSRV_DW23 | RSRV_DPTR |
				   RSRV_MPTR | RSRV_DW13_15))
		return DNR(NVME_SC_INVALID_FIELD);

	if (!nvme_mdev_hctrl_hq_check_op(ctx->hctrl, in->opcode))
		return DNR(NVME_SC_INVALID_OPCODE);

	if (ctx->ns->readonly)
		return DNR(NVME_SC_READ_ONLY);
	ctx->kdatait = NULL;

	if (!check_range(slba, length, ctx->ns->ns_size))
		return DNR(NVME_SC_LBA_RANGE);

	ctx->out.write_zeroes.slba =
		cpu_to_le64(slba + ctx->ns->host_lba_offset);
	ctx->out.write_zeroes.length = in->length;

	if (control & ~(NVME_RW_LR | NVME_RW_FUA | NVME_WZ_DEAC))
		return DNR(NVME_SC_INVALID_FIELD);

	ctx->out.write_zeroes.control = in->control;
	return -1;
}

/* Handle dataset management command */
static int nvme_mdev_io_translate_dsm(struct io_ctx *ctx)
{
	unsigned int size, i, nr;
	int ret;
	const struct nvme_dsm_cmd *in = &ctx->in->dsm;
	struct nvme_dsm_range *data_ptr;

	_DBG(ctx->vctrl, "IOQ: DSM_MANAGEMENT\n");

	if (!check_reserved_dwords(nvme_mdev_cmd_dwords(ctx->in), 16,
				   RSRV_DW23 | RSRV_MPTR | RSRV_DW12_15))
		return DNR(NVME_SC_INVALID_FIELD);

	if (le32_to_cpu(in->nr) & 0xFFFFFF00)
		return DNR(NVME_SC_INVALID_FIELD);

	if (!nvme_mdev_hctrl_hq_check_op(ctx->hctrl, in->opcode))
		return DNR(NVME_SC_INVALID_OPCODE);

	if (ctx->ns->readonly)
		return DNR(NVME_SC_READ_ONLY);

	nr = le32_to_cpu(in->nr) + 1;
	size = nr * sizeof(struct nvme_dsm_range);

	ctx->out.dsm.nr = in->nr;
	ret = nvme_mdev_udata_iter_set_dptr(&ctx->udatait, &in->dptr, size,
					    false);
	if (ret)
		goto error;

	ctx->kdatait = nvme_mdev_kdata_iter_alloc(&ctx->vctrl->viommu, size);
	if (!ctx->kdatait)
		return NVME_SC_INTERNAL;

	_DBG(ctx->vctrl, "IOQ: DSM_MANAGEMENT: NR=%d\n", nr);

	ret = nvme_mdev_read_from_udata(ctx->kdatait->kmem.data, &ctx->udatait,
					size);
	if (ret)
		goto error2;

	data_ptr = (struct nvme_dsm_range *)ctx->kdatait->kmem.data;

	for (i = 0 ; i < nr; i++) {
		u64 slba = le64_to_cpu(data_ptr[i].slba);
		/* looks like not zero based value*/
		u32 nlb = le32_to_cpu(data_ptr[i].nlb);

		if (!check_range(slba, nlb, ctx->ns->ns_size))
			goto error2;

		_DBG(ctx->vctrl, "IOQ: DSM_MANAGEMENT: RANGE 0x%llx-0x%x\n",
		     slba, nlb);

#ifndef CONFIG_NVME_MDEV_VFIO_GENERIC_IO
		data_ptr[i].slba = cpu_to_le64(slba + ctx->ns->host_lba_offset);
#endif
	}

	ctx->out.dsm.attributes = in->attributes;
	return -1;
error2:
	ctx->kdatait->release(ctx->kdatait);
error:
	return nvme_mdev_translate_error(ret);
}

/* Process one new command in the io queue*/
static int nvme_mdev_io_translate_cmd(struct io_ctx *ctx)
{
	memset(&ctx->out, 0, sizeof(ctx->out));
	/* translate opcode */
	ctx->out.common.opcode = ctx->in->common.opcode;

	/* check flags */
	if (ctx->in->common.flags != 0)
		return DNR(NVME_SC_INVALID_FIELD);

	/* namespace*/
	ctx->ns = nvme_mdev_vns_from_vnsid(ctx->vctrl,
					   le32_to_cpu(ctx->in->rw.nsid));
	if (!ctx->ns || READ_ONCE(ctx->ns->dead)) {
		_DBG(ctx->vctrl, "IOQ: invalid NSID\n");
		return DNR(NVME_SC_INVALID_NS);
	}

	if (!ctx->ns->readonly && bdev_read_only(ctx->ns->host_part))
		ctx->ns->readonly = true;

	ctx->out.common.nsid = cpu_to_le32(ctx->ns->host_nsid);

	switch (ctx->in->common.opcode) {
	case nvme_cmd_flush:
		return nvme_mdev_io_translate_flush(ctx);
	case nvme_cmd_read:
		return nvme_mdev_io_translate_rw(ctx);
	case nvme_cmd_write:
		return nvme_mdev_io_translate_rw(ctx);
	case nvme_cmd_write_zeroes:
		return nvme_mdev_io_translate_write_zeros(ctx);
	case nvme_cmd_dsm:
		return nvme_mdev_io_translate_dsm(ctx);
	default:
		return DNR(NVME_SC_INVALID_OPCODE);
	}
}

/* process a user submission queue */
static bool nvme_mdev_io_process_sq(struct io_ctx *ctx, u16 sqid)
{
	struct nvme_mdev_vctrl *vctrl = ctx->vctrl;
	struct nvme_vsq *vsq = &vctrl->vsqs[sqid];
	u16 ucid;
	int ret;
	unsigned long long c1, c2;
	u64 t_fetch;

	/* LP: a throughput controller over its share of this period */
	if (nvme_mdev_sched_throttled(vctrl)) {
		if (nvme_mdev_vsq_has_data(vctrl, vsq))
			vctrl->throttled++;
		return false;
	}

	c1 = nvme_mdev_cycles();

	/* If host queue is full, we can't process a command
	 * as a command will likely result in passthrough
	 */
	if (!nvme_mdev_hctrl_hq_can_submit(ctx->hctrl, vsq->hsq))
		return false;

	/* read the command */
	if (!nvme_mdev_vsq_get_cmd(vctrl, vsq, &ctx->in_cmd))
		return false;
	t_fetch = ktime_get_ns();
	ctx->in = &ctx->in_cmd;
	ucid = le16_to_cpu(ctx->in->common.command_id);

	/* translate the command */
	ret = nvme_mdev_io_translate_cmd(ctx);
	if (ret != -1) {
		_DBG(vctrl,
		     "IOQ: QID %d CID %d FAILED: status 0x%x (translate)\n",
		     sqid, ucid, ret);
		nvme_mdev_vsq_cmd_done_io(vctrl, sqid, ucid, ret);
		return true;
	}

	/*passthrough*/
	ret = nvme_mdev_hctrl_hq_submit(ctx->hctrl, vctrl,
					ctx->ns,
					vsq->hsq,
					(((u32)vsq->qid) << 16) | ((u32)ucid),
					t_fetch,
					&ctx->out,
					ctx->kdatait);
	if (ret) {
		ret = nvme_mdev_translate_error(ret);

		_DBG(vctrl,
		     "IOQ: QID %d CID %d FAILED: status 0x%x (host submit)\n",
		     sqid, ucid, ret);

		nvme_mdev_vsq_cmd_done_io(vctrl, sqid, ucid, ret);
	} else {
		vctrl->inflight++;
		nvme_mdev_sched_started(vctrl);
	}

	c2 = nvme_mdev_cycles();

	vctrl->perf.cmds_started++;
	vctrl->perf.cycles_send_to_hw += (c2 - c1);

	return true;
}

/*
 * Process the completions of a host queue: they go to the controllers
 * whose commands they were (all of them served by this poller).
 * Returns the number of completions, or -1 if nothing is outstanding.
 */
static int nvme_mdev_io_process_hwq(struct nvme_mdev_poller *p, u16 hwq,
				    ktime_t now)
{
	struct nvme_ext_cmd_result res[16];
	unsigned long long c1, c2;
	u64 t_done;
	int n, i;

	c1 = nvme_mdev_cycles();

	n = nvme_mdev_hctrl_hq_poll(p->hctrl, hwq, res, 16);
	if (n <= 0)
		return n;

	c2 = nvme_mdev_cycles();
	t_done = ktime_get_ns();

	for (i = 0; i < n; i++) {
		struct nvme_mdev_vctrl *vctrl = res[i].vctrl;
		u16 qid = res[i].tag >> 16;
		u16 cid = res[i].tag & 0xFFFF;
		u16 status = res[i].status;

		/* the device was closed before the command completed */
		if (!vctrl)
			continue;
		/*
		 * A command always goes to a host queue of the poller that
		 * serves its controller: no one else writes its completion
		 * queues.
		 */
		if (WARN_ON_ONCE(vctrl->poller != p))
			continue;

		if (status != 0)
			_DBG(vctrl,
			     "IOQ: QID %d CID %d FAILED: status 0x%x (host response)\n",
			     qid, cid, status);

		vctrl->now = now;
		nvme_mdev_vsq_cmd_done_io(vctrl, qid, cid, status);

		/* LP's probe */
		u64_stats_update_begin(&vctrl->lat_sync);
		vctrl->lat_sum_ns += t_done - res[i].t_fetch;
		vctrl->lat_cnt++;
		u64_stats_update_end(&vctrl->lat_sync);

		if (!WARN_ON_ONCE(!vctrl->inflight))
			vctrl->inflight--;
		vctrl->last_io_t = now;
		vctrl->perf.cmds_complete++;
		vctrl->perf.cycles_receive_from_hw += (c2 - c1) / n;
	}
	return n;
}

static bool nvme_mdev_io_host_gone(struct nvme_mdev_vctrl *vctrl)
{
	/*
	 * Nothing to wait for if the host is resetting its controller
	 * (the outstanding commands are completed as aborted once it
	 * is back).  A controller the guest killed waits like any other:
	 * its completions must not reach queues it deleted meanwhile.
	 */
	return READ_ONCE(vctrl->hctrl->host_stopped);
}

/* A member starts polling (again) */
static void nvme_mdev_io_member_start(struct nvme_mdev_vctrl *vctrl,
				      ktime_t now)
{
	vctrl->arb_burst = 1 << vctrl->arb_burst_shift;
	/* can't stop polling when shadow db not enabled */
	vctrl->idle_timeout_ms = vctrl->mmio.shadow_db_en ? poll_timeout_ms : 0;
	vctrl->now = now;
	vctrl->last_admin_poll_time = now;
	vctrl->last_io_t = now;
	vctrl->io_admin_pending = false;
	vctrl->io_active = true;
}

/* Drain all the pending completion interrupts to the guest */
static bool nvme_mdev_io_flush_irqs(struct nvme_mdev_vctrl *vctrl)
{
	bool flushed = false;
	u16 cqid = 1;

	for_each_set_bit_from(cqid, vctrl->vcq_en, MAX_VIRTUAL_QUEUES)
		if (nvme_mdev_vcq_flush(vctrl, cqid))
			flushed = true;
	return flushed;
}

/*
 * The admin queue has commands and shadow doorbells aren't supported: we
 * stopped taking I/O commands of this member; once its host I/O is done,
 * run the admin commands (they may delete queues).
 */
static void nvme_mdev_io_member_admin(struct nvme_mdev_vctrl *vctrl,
				      ktime_t now)
{
	if (vctrl->inflight && !nvme_mdev_io_host_gone(vctrl)) {
		if (!timeout(vctrl->last_io_t, now, io_timeout_ms))
			return;
		_WARN(vctrl, "IO: skipping flush - host IO timeout\n");
	}

	nvme_mdev_io_flush_irqs(vctrl);

	if (!mutex_trylock(&vctrl->lock))
		return;
	nvme_mdev_vcq_process(vctrl, 0, false);
	nvme_mdev_adm_process_sq(vctrl);
	mutex_unlock(&vctrl->lock);

	/* start over: the commands may have changed our settings */
	nvme_mdev_io_member_start(vctrl, now);
}

/* A member had no I/O for a while: let it sleep until a doorbell write */
static void nvme_mdev_io_member_idle(struct nvme_mdev_vctrl *vctrl,
				     ktime_t now)
{
	bool idle = true;
	u16 sqid;

	if (vctrl->inflight) {
		/* the host I/O has to drain first */
		if (nvme_mdev_io_host_gone(vctrl)) {
			vctrl->last_io_t = now;
		} else if (timeout(vctrl->last_io_t, now, io_timeout_ms)) {
			_WARN(vctrl, "IO: skipping flush - host IO timeout\n");
			vctrl->last_io_t = now;
		}
		return;
	}

	if (nvme_mdev_io_flush_irqs(vctrl))
		idle = false;

	/*
	 * don't bother going idle if someone holds the vctrl lock: it might
	 * try to park us, and thus cause a deadlock
	 */
	if (idle && mutex_trylock(&vctrl->lock)) {
		sqid = 1;
		for_each_set_bit_from(sqid, vctrl->vsq_en, MAX_VIRTUAL_QUEUES)
			if (!nvme_mdev_vsq_suspend_io(vctrl, sqid)) {
				idle = false;
				break;
			}

		if (idle) {
			/* sleep in nvme_mdev_poller_thread() until kicked */
			_DBG(vctrl, "IO: going idle\n");
			WRITE_ONCE(vctrl->io_idle, true);
			vctrl->io_active = false;
		}
		mutex_unlock(&vctrl->lock);
	} else {
		idle = false;
	}

	/* not now: another poll_timeout before we try again */
	if (!idle)
		vctrl->last_io_t = now;
}

/*
 * We are asked to park: wait for the host I/O of the members, complete
 * it to the guests and flush their interrupts.
 */
static void nvme_mdev_poller_drain(struct nvme_mdev_poller *p)
{
	struct nvme_mdev_vctrl *vctrl;
	ktime_t last = ktime_get();
	unsigned int i;

	for (;;) {
		ktime_t now = ktime_get();
		bool pending = false;

		list_for_each_entry(vctrl, &p->members, poll_link)
			if (vctrl->inflight && !nvme_mdev_io_host_gone(vctrl))
				pending = true;
		if (!pending)
			break;

		for (i = 0; i < p->nr_hqs; i++)
			if (nvme_mdev_io_process_hwq(p, p->hqs[i], now) > 0)
				last = now;

		cond_resched();

		if (!timeout(last, now, io_timeout_ms))
			continue;

		list_for_each_entry(vctrl, &p->members, poll_link)
			if (vctrl->inflight)
				_WARN(vctrl,
				      "IO: skipping flush - host IO timeout\n");
		break;
	}

	list_for_each_entry(vctrl, &p->members, poll_link) {
		if (vctrl->io_active)
			nvme_mdev_io_flush_irqs(vctrl);
		vctrl->io_active = false;
	}
}

/* Poll the members and our host queues until all are idle, or we park */
static void nvme_mdev_poller_loop(struct nvme_mdev_poller *p,
				  struct io_ctx *ctx)
{
	struct nvme_mdev_vctrl *vctrl;
	unsigned int i;
	u16 sqid, cqid;

	while (!kthread_should_park()) {
		ktime_t now = ktime_get();
		bool busy = false;

		/* requests of the host queue scheduler (sched.c) */
		nvme_mdev_sched_poll(p);

		list_for_each_entry(vctrl, &p->members, poll_link) {
			if (!vctrl->io_active) {
				if (READ_ONCE(vctrl->io_idle))
					continue;
				nvme_mdev_io_member_start(vctrl, now);
			}
			busy = true;
			vctrl->now = now;

			/* check if we have to stop for the admin queue */
			if (!vctrl->mmio.shadow_db_supported &&
			    !vctrl->io_admin_pending &&
			    nvme_mdev_adm_needs_processing(vctrl))
				vctrl->io_admin_pending = true;

			/* process the submission queues */
			if (!vctrl->io_admin_pending && !vctrl->io_hold) {
				ctx->vctrl = vctrl;
				nvme_mdev_udata_iter_setup(&vctrl->viommu,
							   &ctx->udatait);
				sqid = 1;
				for_each_set_bit_from(sqid, vctrl->vsq_en,
						      MAX_VIRTUAL_QUEUES)
					for (i = 0; i < vctrl->arb_burst; i++)
						if (!nvme_mdev_io_process_sq(ctx,
									     sqid))
							break;
			}

			/* process the completions from the guest */
			cqid = 1;
			for_each_set_bit_from(cqid, vctrl->vcq_en,
					      MAX_VIRTUAL_QUEUES)
				nvme_mdev_vcq_process(vctrl, cqid, true);
		}

		/* process the completions from the hardware */
		for (i = 0; i < p->nr_hqs; i++)
			nvme_mdev_io_process_hwq(p, p->hqs[i], now);

		/* the admin queue, and members that had nothing to do */
		list_for_each_entry(vctrl, &p->members, poll_link) {
			if (!vctrl->io_active)
				continue;
			if (vctrl->io_admin_pending)
				nvme_mdev_io_member_admin(vctrl, now);
			else if (vctrl->idle_timeout_ms &&
				 timeout(vctrl->last_io_t, now,
					 vctrl->idle_timeout_ms))
				nvme_mdev_io_member_idle(vctrl, now);
		}

		if (!busy)
			return;
		cond_resched();
	}

	nvme_mdev_poller_drain(p);
}

static bool nvme_mdev_poller_has_work(struct nvme_mdev_poller *p)
{
	struct nvme_mdev_vctrl *vctrl;

	if (!list_empty_careful(&p->mbox))
		return true;

	list_for_each_entry(vctrl, &p->members, poll_link)
		if (!READ_ONCE(vctrl->io_idle) || vctrl->io_active ||
		    vctrl->inflight)
			return true;
	return false;
}

/* the I/O thread */
static int nvme_mdev_poller_thread(void *data)
{
	struct nvme_mdev_poller *p = data;
	struct io_ctx ctx;

	memset(&ctx, 0, sizeof(struct io_ctx));
	ctx.hctrl = p->hctrl;

	for (;;) {
		if (kthread_should_park())
			kthread_parkme();

		if (kthread_should_stop())
			break;

		/*
		 * Idle: sleep until a doorbell write kicks us (or we are parked
		 * or stopped).  io_idle is only cleared under the members'
		 * locks, before they wake us.
		 */
		set_current_state(TASK_INTERRUPTIBLE);
		if (!nvme_mdev_poller_has_work(p) && !kthread_should_park() &&
		    !kthread_should_stop()) {
			schedule();
			continue;
		}
		__set_current_state(TASK_RUNNING);

		nvme_mdev_poller_loop(p, &ctx);
	}
	return 0;
}

/*
 * Park a poller: it finishes the host I/O of its members first.  Counted:
 * it runs again when the last one who parked it lets it go.  Only ever
 * from other threads: kthread_park() on itself leaves the "parked"
 * completion signalled, and a later kthread_park() from another thread
 * then returns before the thread actually parked.
 */
void nvme_mdev_poller_park(struct nvme_mdev_poller *p)
{
	mutex_lock(&p->park_lock);
	if (p->park_count++ == 0)
		kthread_park(p->task);
	mutex_unlock(&p->park_lock);
}

void nvme_mdev_poller_unpark(struct nvme_mdev_poller *p)
{
	mutex_lock(&p->park_lock);
	if (!WARN_ON(!p->park_count) && --p->park_count == 0)
		kthread_unpark(p->task);
	mutex_unlock(&p->park_lock);
}

/* Changing the host queue list: from the thread, or while it is parked */
static void nvme_mdev_poller_assert_owned(struct nvme_mdev_poller *p)
{
	WARN_ON_ONCE(current != p->task && !READ_ONCE(p->park_count));
}

void nvme_mdev_poller_add_hq(struct nvme_mdev_poller *p, u16 hqid)
{
	unsigned int i;

	nvme_mdev_poller_assert_owned(p);
	for (i = 0; i < p->nr_hqs; i++)
		if (p->hqs[i] == hqid)
			return;
	if (WARN_ON(p->nr_hqs == p->max_hqs))
		return;
	p->hqs[p->nr_hqs++] = hqid;
}

void nvme_mdev_poller_del_hq(struct nvme_mdev_poller *p, u16 hqid)
{
	unsigned int i;

	nvme_mdev_poller_assert_owned(p);
	for (i = 0; i < p->nr_hqs; i++)
		if (p->hqs[i] == hqid) {
			p->hqs[i] = p->hqs[--p->nr_hqs];
			return;
		}
	WARN_ON(1);
}

/* how many host queues a poller may have to poll */
unsigned int nvme_mdev_io_max_hqs(struct nvme_mdev_hctrl *hctrl)
{
#ifdef CONFIG_NVME_MDEV_VFIO_HW_QUEUES
	return hctrl->sched->nr_pool;
#else
	return MAX_HOST_QUEUES;
#endif
}

struct nvme_mdev_poller *
nvme_mdev_poller_create(struct nvme_mdev_hctrl *hctrl, unsigned int cpu,
			unsigned int max_hqs)
{
	struct nvme_mdev_poller *p;
	int ret;

	p = kzalloc_node(sizeof(*p), GFP_KERNEL, hctrl->node);
	if (!p)
		return ERR_PTR(-ENOMEM);

	p->hqs = kcalloc_node(max_hqs, sizeof(*p->hqs), GFP_KERNEL,
			      hctrl->node);
	if (!p->hqs) {
		ret = -ENOMEM;
		goto err;
	}
	p->max_hqs = max_hqs;
	p->hctrl = hctrl;
	p->cpu = cpu;
	INIT_LIST_HEAD(&p->members);
	INIT_LIST_HEAD(&p->mbox);
	mutex_init(&p->park_lock);

	/*TODOLATER: IO: Better thread name*/
	p->task = kthread_create_on_node(nvme_mdev_poller_thread, p,
					 hctrl->node, "nvme%d_poll_io",
					 hctrl->id);
	if (IS_ERR(p->task)) {
		ret = PTR_ERR(p->task);
		goto err;
	}
	kthread_bind(p->task, cpu);
	return p;
err:
	kfree(p->hqs);
	kfree(p);
	return ERR_PTR(ret);
}

void nvme_mdev_poller_destroy(struct nvme_mdev_poller *p)
{
	int ret;

	WARN_ON(!list_empty(&p->members));
	WARN_ON(!list_empty(&p->mbox));
	nvme_mdev_sched_poller_gone(p);
	ret = kthread_stop(p->task);
	WARN_ON(ret);
	mutex_destroy(&p->park_lock);
	kfree(p->hqs);
	kfree(p);
}

/*
 * Move a controller to another poller (it has no host I/O in flight).
 * Our park reference, if we hold one, moves along.
 */
void nvme_mdev_io_move(struct nvme_mdev_vctrl *vctrl,
		       struct nvme_mdev_poller *to)
{
	struct nvme_mdev_poller *from = vctrl->poller;

	lockdep_assert_held(&vctrl->lock);
	if (from == to)
		return;

	nvme_mdev_poller_park(from);
	nvme_mdev_poller_park(to);
	WARN_ON(vctrl->inflight);
	if (vctrl->io_parked) {
		nvme_mdev_poller_unpark(from);
		nvme_mdev_poller_park(to);
	}
	list_del(&vctrl->poll_link);
	vctrl->io_active = false;
	list_add_tail(&vctrl->poll_link, &to->members);
	vctrl->poller = to;
	nvme_mdev_poller_unpark(to);
	nvme_mdev_poller_unpark(from);
}

/* Are we the I/O thread of this controller? */
bool nvme_mdev_io_is_poller(struct nvme_mdev_vctrl *vctrl)
{
	return vctrl->poller && current == vctrl->poller->task;
}

/*
 * Undo nvme_mdev_io_pause(), and wake the thread up if we have work (it
 * goes back to sleep by itself if io_idle is still set).
 */
void nvme_mdev_io_resume(struct nvme_mdev_vctrl *vctrl)
{
	lockdep_assert_held(&vctrl->lock);

	if (!vctrl->poller || nvme_mdev_io_is_poller(vctrl) ||
	    vctrl->vctrl_paused)
		return;

	if (vctrl->io_parked) {
		vctrl->io_parked = false;
		nvme_mdev_poller_unpark(vctrl->poller);
	}
	if (!READ_ONCE(vctrl->io_idle))
		wake_up_process(vctrl->poller->task);
}

/* Pause the IO thread (waits until it is parked) */
void nvme_mdev_io_pause(struct nvme_mdev_vctrl *vctrl)
{
	lockdep_assert_held(&vctrl->lock);

	if (!vctrl->poller || nvme_mdev_io_is_poller(vctrl) ||
	    vctrl->io_parked)
		return;

	vctrl->io_parked = true;
	nvme_mdev_poller_park(vctrl->poller);
}

/* setup the main IO thread: our own poller, with us as its member */
int nvme_mdev_io_create(struct nvme_mdev_vctrl *vctrl, unsigned int cpu)
{
	struct nvme_mdev_poller *p;

	_DBG(vctrl, "IO: creating the polling iothread\n");

	if (WARN_ON(vctrl->own_poller))
		return -EINVAL;

	p = nvme_mdev_poller_create(vctrl->hctrl, cpu,
				    nvme_mdev_io_max_hqs(vctrl->hctrl));
	if (IS_ERR(p))
		return PTR_ERR(p);

	vctrl->iothread_cpu = cpu;
	vctrl->io_parked = false;
	WRITE_ONCE(vctrl->io_idle, true);
	vctrl->io_active = false;
	vctrl->inflight = 0;
	list_add_tail(&vctrl->poll_link, &p->members);
	vctrl->own_poller = p;
	vctrl->poller = p;

	/* it goes to sleep right away: io_idle is set */
	wake_up_process(p->task);
	return 0;
}

/* End the main IO thread */
void nvme_mdev_io_free(struct nvme_mdev_vctrl *vctrl)
{
	struct nvme_mdev_poller *p = vctrl->own_poller;

	_DBG(vctrl, "IO: destroying the polling iothread\n");

	lockdep_assert_held(&vctrl->lock);
	if (!p)
		return;
	WARN_ON(vctrl->poller != p);

	nvme_mdev_io_pause(vctrl);
	list_del_init(&vctrl->poll_link);
	vctrl->poller = NULL;
	vctrl->own_poller = NULL;
	vctrl->io_parked = false;
	nvme_mdev_poller_destroy(p);
}

/* Move the I/O thread to another CPU */
void nvme_mdev_io_set_cpu(struct nvme_mdev_vctrl *vctrl, unsigned int cpu)
{
	lockdep_assert_held(&vctrl->lock);

	vctrl->iothread_cpu = cpu;
	if (!vctrl->poller)
		return;
	/* (a shared poller moves for all of its controllers) */
	vctrl->poller->cpu = cpu;
	set_cpus_allowed_ptr(vctrl->poller->task, cpumask_of(cpu));
	if (vctrl->own_poller && vctrl->own_poller != vctrl->poller) {
		vctrl->own_poller->cpu = cpu;
		set_cpus_allowed_ptr(vctrl->own_poller->task, cpumask_of(cpu));
	}
}

/*
 * The I/O thread must not be working on us: parked, or we are idle (it
 * doesn't touch us while io_idle is set, and that is only cleared under
 * the lock), or we are the I/O thread.
 */
void nvme_mdev_assert_io_not_running(struct nvme_mdev_vctrl *vctrl)
{
	if (WARN_ON(vctrl->poller && !nvme_mdev_io_is_poller(vctrl) &&
		    !vctrl->io_parked && !READ_ONCE(vctrl->io_idle)))
		nvme_mdev_io_pause(vctrl);
}
