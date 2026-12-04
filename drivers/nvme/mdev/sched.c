// SPDX-License-Identifier: GPL-2.0+
/*
 * Host queue scheduling of the dedicated hardware queue backend, ported
 * from LP: LPNS ("Scalable and Latency-Predictable Local Storage
 * Virtualization for Unpredictable NVMe SSDs in Clouds", USENIX ATC '23)
 * and the LP-base code it was evaluated with.
 *
 * All host queues reserved for us (nvme.ext_queues) form a pool:
 *
 *  - mdev_device_num 1-N ("home") queues: every open controller has one,
 *    its virtual queues (VQs) that have no queue of their own use it;
 *  - the rest are 1-1 queues, each used by one VQ at a time.
 *
 * Every schd_period ms the scheduler weighs all VQs of all controllers,
 * sorts them and gives the 1-1 queues to the heaviest ones; the VQs of
 * the latency-predictable ("DDL", qos=2) controllers come first.  A VQ
 * that loses its 1-1 queue goes back to its home queue.
 *
 * Switching (sched_switch):
 *  - 1, seamless (the paper): the VQ moves to its home queue at once and
 *    keeps going; the 1-1 queue gets no new commands and goes back to the
 *    pool when the ones it has are done.
 *  - 0, drain (LP-base): the controller's I/O stops until all of its
 *    commands are done, then the VQ moves.
 * Either way the poller that serves the controller makes the change
 * itself (sched_poll, from a request the scheduler queued for it), and a
 * host queue is only ever polled by one poller: a VQ's completions are
 * written by the poller that serves its controller, never by another.
 * (LP-base let one I/O thread complete commands of another controller,
 * into a completion queue that thread was writing at the same time.)
 *
 * Weights (sched_weight):
 *  - 0, LP-base: the commands the VQ completed in the last period;
 *  - 1, the paper: the commands waiting in the VQ (the guest submitted,
 *    we didn't take them yet).
 * DDL VQs weigh the most (with 1, only if they had commands; LP-base
 * meant them to always, but never set their weight: they came last).
 *
 * Polling threads (ivm_shared_poll, LPNS): the throughput and latency
 * controllers (qos 0, 1) share one polling thread, which can drive the
 * whole SSD; each latency-predictable one (qos 2) has its own.  Decided
 * when the device is opened.  The 1-N queues of the shared thread are
 * shared by its controllers when there are more of them than 1-N
 * queues.
 *
 * Throttling (LP's "threshold"): within a period, a throughput (TPT,
 * qos=0) controller takes a command from its guest only while it started
 * at most theta times the commands of the slowest busy DDL controller,
 * theta = Omega / j, j the TPT controllers that had I/O in the last
 * period, Omega = total_threshold (negative: theta = 1 / (-Omega * j)).
 * No DDL I/O in this period: no throttling.
 *
 * The probe (the paper's performance detector): every probe_interval ms
 * the scheduler takes the mean latency of each controller's commands
 * (from the time we take them from the guest to the completion), and
 * per period.  If a DDL controller has a latency target (qos_val, us),
 * Omega follows it (the paper's tenant-defined target): down by a
 * quarter when the period's mean was above the target, up by an eighth
 * (at most to total_threshold) when it was below 90% of it.
 */
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/sort.h>
#include "priv.h"

#define CREATE_TRACE_POINTS
#include "trace.h"

static unsigned int mdev_device_num = 1;
module_param(mdev_device_num, uint, 0444);
MODULE_PARM_DESC(mdev_device_num,
		 "Host queues used as 1-N (home) queues, the rest are 1-1 (LP)");

static unsigned int schd_period = 200;
module_param(schd_period, uint, 0644);
MODULE_PARM_DESC(schd_period,
		 "Period of the host queue scheduler in ms (LP, default 200)");

static unsigned int sched_weight = 1;
module_param(sched_weight, uint, 0644);
MODULE_PARM_DESC(sched_weight,
		 "VQ weight: 0 = completions in the last period (LP-base), 1 = commands waiting (LPNS paper)");

static unsigned int sched_switch = 1;
module_param(sched_switch, uint, 0644);
MODULE_PARM_DESC(sched_switch,
		 "Moving a VQ to another host queue: 0 = stop the controller's I/O until it drained (LP-base), 1 = seamless (LPNS paper)");

static int total_threshold = 40;
module_param(total_threshold, int, 0644);
MODULE_PARM_DESC(total_threshold,
		 "LP threshold Omega: a throughput (qos 0) controller starts at most Omega / (busy ones) times the commands of the slowest deadline (qos 2) one per period; negative: 1 / (-Omega * busy ones); 0: none while a deadline controller is busy (default 40)");

static bool throttle = true;
module_param(throttle, bool, 0644);
MODULE_PARM_DESC(throttle, "LP command throttling (default on)");

static unsigned int probe_interval = 10;
module_param(probe_interval, uint, 0644);
MODULE_PARM_DESC(probe_interval,
		 "Interval of the latency probe in ms (LPNS, default 10)");

static bool ivm_shared_poll = true;
module_param(ivm_shared_poll, bool, 0644);
MODULE_PARM_DESC(ivm_shared_poll,
		 "One polling thread for all throughput/latency (qos 0, 1) controllers of a host controller, from their next open (LPNS, default on)");

static bool sched_rebind = true;
module_param(sched_rebind, bool, 0644);
MODULE_PARM_DESC(sched_rebind,
		 "Give the 1-1 queues to the heaviest VQs every period (else they stay where they are)");

#ifdef CONFIG_NVME_MDEV_VFIO_HW_QUEUES

/* a VQ, as the scheduler saw it in a period */
struct nvme_mdev_sched_unit {
	unsigned int client;
	unsigned int epoch;	/* of the client slot */
	u16 vqid;
	u32 gen;		/* of the VQ */
	u32 weight;
	bool want;		/* should have a 1-1 queue */
};

static struct nvme_mdev_hw_queue *
nvme_mdev_sched_hq(struct nvme_mdev_sched *s, u16 hqid)
{
	return xa_load(&s->hctrl->hw_queues, hqid);
}

/* Wake the scheduler thread up: a 1-1 queue may be free again */
static void nvme_mdev_sched_kick(struct nvme_mdev_sched *s)
{
	WRITE_ONCE(s->kick, true);
	wake_up(&s->wq);
}

/* ------------------------------------------------------------------ */
/* requests to the pollers */

/* Queue a request for the poller of the client (s->lock held) */
static void nvme_mdev_sched_queue_op(struct nvme_mdev_sched *s,
				     struct nvme_mdev_sched_client *c,
				     u16 vqid, u32 gen, u16 hqid, bool bind)
{
	struct nvme_mdev_sched_op *op = &c->ops[vqid];

	lockdep_assert_held(&s->lock);
	if (WARN_ON_ONCE(op->queued))
		return;
	op->vqid = vqid;
	op->gen = gen;
	op->hqid = hqid;
	op->bind = bind;
	op->queued = true;
	list_add_tail(&op->link, &c->poller->mbox);
}

/* Undo a queued request that wasn't carried out (s->lock held) */
static void nvme_mdev_sched_cancel_op(struct nvme_mdev_sched *s,
				      struct nvme_mdev_sched_op *op)
{
	lockdep_assert_held(&s->lock);
	list_del_init(&op->link);
	op->queued = false;
	if (op->bind) {
		struct nvme_mdev_hw_queue *hq = nvme_mdev_sched_hq(s, op->hqid);

		if (!WARN_ON_ONCE(hq->state != NVME_MDEV_HQ_RESERVED))
			hq->state = NVME_MDEV_HQ_FREE;
		nvme_mdev_sched_kick(s);
	}
}

/* A 1-1 queue is done: back to the pool (s->lock held) */
static void nvme_mdev_sched_hq_put(struct nvme_mdev_sched *s,
				   struct nvme_mdev_poller *p,
				   struct nvme_mdev_hw_queue *hq)
{
	lockdep_assert_held(&s->lock);
	if (hq->draining) {
		hq->draining = false;
		p->nr_draining--;
	}
	nvme_mdev_poller_del_hq(p, hq->qid);
	hq->owner = NULL;
	if (hq->one2one) {
		trace_nvme_mdev_sched_bind(s->hctrl->id, hq->client, hq->vqid,
					   hq->qid, "free");
		hq->state = NVME_MDEV_HQ_FREE;
		nvme_mdev_sched_kick(s);
	}
}

/*
 * Carry out a request (s->lock held, by the poller of the client, or with
 * it parked).
 */
static void nvme_mdev_sched_apply(struct nvme_mdev_sched *s,
				  struct nvme_mdev_poller *p,
				  struct nvme_mdev_sched_client *c,
				  struct nvme_mdev_sched_op *op)
{
	struct nvme_mdev_vctrl *vctrl = c->vctrl;
	struct nvme_mdev_hw_queue *hq = nvme_mdev_sched_hq(s, op->hqid);
	struct nvme_vsq *vsq = &vctrl->vsqs[op->vqid];
	unsigned int id = c - s->clients;
	bool vq_ok = test_bit(op->vqid, vctrl->vsq_en) && vsq->gen == op->gen;

	lockdep_assert_held(&s->lock);

	if (op->bind) {
		if (WARN_ON_ONCE(hq->state != NVME_MDEV_HQ_RESERVED ||
				 hq->client != id || hq->vqid != op->vqid))
			return;
		/* the VQ went away or was recreated meanwhile */
		if (!vq_ok || vsq->hsq != vctrl->home_hq) {
			hq->state = NVME_MDEV_HQ_FREE;
			nvme_mdev_sched_kick(s);
			return;
		}
		hq->state = NVME_MDEV_HQ_BOUND;
		hq->owner = p;
		nvme_mdev_poller_add_hq(p, hq->qid);
		vsq->hsq = hq->qid;
		s->nr_binds++;
		trace_nvme_mdev_sched_bind(s->hctrl->id, id, op->vqid, hq->qid,
					   "bind");
		return;
	}

	/* unbind: if the VQ was deleted, deleting it took care of the queue */
	if (!vq_ok || vsq->hsq != hq->qid ||
	    hq->state != NVME_MDEV_HQ_BOUND || hq->client != id ||
	    hq->vqid != op->vqid)
		return;

	vsq->hsq = vctrl->home_hq;
	hq->state = NVME_MDEV_HQ_DRAINING;
	hq->draining = true;
	p->nr_draining++;
	s->nr_unbinds++;
	trace_nvme_mdev_sched_bind(s->hctrl->id, id, op->vqid, hq->qid,
				   "unbind");
}

/*
 * Called by a poller in every round: carry out the scheduler's requests,
 * and give the 1-1 queues that drained back to the pool.
 */
void nvme_mdev_sched_poll(struct nvme_mdev_poller *p)
{
	struct nvme_mdev_sched *s = p->hctrl->sched;
	struct nvme_mdev_sched_op *op, *tmp;
	struct nvme_mdev_vctrl *vctrl;
	unsigned int i;

	/*
	 * A member held for a request that the period took back is let go
	 * here too: the mbox may be empty by then.
	 */
	if (list_empty_careful(&p->mbox) && !p->nr_draining && !p->holding)
		return;

	spin_lock(&s->lock);

	p->holding = false;
	list_for_each_entry(vctrl, &p->members, poll_link)
		vctrl->io_hold = false;

	list_for_each_entry_safe(op, tmp, &p->mbox, link) {
		struct nvme_mdev_sched_client *c = op->client;

		/* LP-base: the controller's I/O stops until it drained */
		if (sched_switch == 0 && c->vctrl->inflight) {
			c->vctrl->io_hold = true;
			p->holding = true;
			continue;
		}
		list_del_init(&op->link);
		op->queued = false;
		nvme_mdev_sched_apply(s, p, c, op);
	}

	for (i = 0; p->nr_draining && i < p->nr_hqs;) {
		struct nvme_mdev_hw_queue *hq = nvme_mdev_sched_hq(s, p->hqs[i]);

		if (hq->draining && !hq->inflight)
			nvme_mdev_sched_hq_put(s, p, hq); /* moves hqs[last] here */
		else
			i++;
	}

	spin_unlock(&s->lock);
}

/* ------------------------------------------------------------------ */
/* controllers and their VQs */

/*
 * The device is opened: a client slot and a home queue.  (vctrl->lock
 * held.)
 */
int nvme_mdev_sched_open(struct nvme_mdev_vctrl *vctrl)
{
	struct nvme_mdev_sched *s = vctrl->hctrl->sched;
	struct nvme_mdev_sched_client *c = NULL;
	struct nvme_mdev_hw_queue *home = NULL, *hq;
	struct nvme_mdev_poller *p;
	bool shared;
	unsigned int i;

	lockdep_assert_held(&vctrl->lock);

	/* our polling thread until we are closed */
	shared = READ_ONCE(ivm_shared_poll) &&
		 READ_ONCE(vctrl->qos) != NVME_MDEV_QOS_DDL;
	mutex_lock(&s->mutex);
	if (shared && !s->shared_poller) {
		p = nvme_mdev_poller_create(s->hctrl, vctrl->iothread_cpu,
					    s->nr_pool);
		if (IS_ERR(p)) {
			mutex_unlock(&s->mutex);
			return PTR_ERR(p);
		}
		wake_up_process(p->task);
		s->shared_poller = p;
	}
	p = shared ? s->shared_poller : vctrl->own_poller;
	mutex_unlock(&s->mutex);
	nvme_mdev_io_move(vctrl, p);

	/* the poller's host queue list changes */
	nvme_mdev_poller_park(p);
	mutex_lock(&s->mutex);
	for (i = 0; i < NVME_MDEV_SCHED_MAX_CLIENTS; i++)
		if (!s->clients[i].vctrl) {
			c = &s->clients[i];
			break;
		}

	/*
	 * A home queue nobody uses, or (the shared poller) the one of the
	 * shared poller with the fewest users
	 */
	spin_lock(&s->lock);
	for (i = 0; i < s->nr_pool && c; i++) {
		hq = nvme_mdev_sched_hq(s, s->pool[i]);
		if (!hq->one2one && !hq->users && !hq->owner) {
			home = hq;
			break;
		}
	}
	for (i = 0; i < s->nr_pool && c && !home && shared; i++) {
		hq = nvme_mdev_sched_hq(s, s->pool[i]);
		if (!hq->one2one && hq->owner == p &&
		    (!home || hq->users < home->users))
			home = hq;
	}
	if (home) {
		if (home->draining) {
			/* it was given up, and isn't empty yet: keep it */
			home->draining = false;
			p->nr_draining--;
		}
		home->users++;
		home->owner = p;
	}
	spin_unlock(&s->lock);

	if (!home) {
		mutex_unlock(&s->mutex);
		nvme_mdev_poller_unpark(p);
		nvme_mdev_io_move(vctrl, vctrl->own_poller);
		_INFO(vctrl, "no free home queue (mdev_device_num=%u)\n",
		      s->nr_home);
		return -EBUSY;
	}

	memset(c->done_snap, 0, sizeof(c->done_snap));
	atomic64_set(&c->started, 0);
	atomic64_set(&c->free, 0);
	c->lat_sum_snap = vctrl->lat_sum_ns;
	c->lat_cnt_snap = vctrl->lat_cnt;
	c->per_lat_sum = 0;
	c->per_lat_cnt = 0;
	c->lat_avg_ns = 0;
	c->lat_cnt = 0;
	memset(c->ring, 0, sizeof(c->ring));
	c->throttled_snap = vctrl->throttled;
	c->throttled = 0;
	c->epoch++;
	c->poller = vctrl->poller;
	c->vctrl = vctrl;
	vctrl->sched_id = c - s->clients;
	vctrl->home_hq = home->qid;
	if (READ_ONCE(vctrl->qos) == NVME_MDEV_QOS_DDL)
		set_bit(vctrl->sched_id, &s->ddl_mask);
	nvme_mdev_poller_add_hq(p, home->qid);
	mutex_unlock(&s->mutex);
	nvme_mdev_poller_unpark(p);

	_INFO(vctrl, "LP: client %d, qos %u, home queue %u (%u users), %s polling thread\n",
	      vctrl->sched_id, vctrl->qos, home->qid, home->users,
	      shared ? "shared" : "own");
	return 0;
}

/*
 * The device is closed (its queues are deleted already): give the home
 * queue back.  (vctrl->lock held.)
 */
void nvme_mdev_sched_release(struct nvme_mdev_vctrl *vctrl)
{
	struct nvme_mdev_sched *s = vctrl->hctrl->sched;
	struct nvme_mdev_sched_client *c;
	struct nvme_mdev_poller *p = vctrl->poller;
	struct nvme_mdev_hw_queue *hq;
	unsigned int i;

	lockdep_assert_held(&vctrl->lock);
	if (vctrl->sched_id < 0)
		return;
	c = &s->clients[vctrl->sched_id];

	/* the poller's host queue list changes */
	nvme_mdev_poller_park(p);
	mutex_lock(&s->mutex);
	spin_lock(&s->lock);
	for (i = 0; i < MAX_VIRTUAL_QUEUES; i++)
		if (c->ops[i].queued)
			nvme_mdev_sched_cancel_op(s, &c->ops[i]);

	/*
	 * Commands that didn't drain (the guest killed the controller, the
	 * host stopped): whoever polls the queue drops their completions.
	 */
	for (i = 0; i < p->nr_hqs; i++)
		nvme_mdev_hctrl_hq_orphan(s->hctrl, p->hqs[i], vctrl);
	vctrl->inflight = 0;
	vctrl->io_hold = false;

	hq = nvme_mdev_sched_hq(s, vctrl->home_hq);
	if (!WARN_ON_ONCE(!hq || !hq->users) && --hq->users == 0) {
		if (hq->inflight) {
			hq->draining = true;
			p->nr_draining++;
		} else {
			nvme_mdev_poller_del_hq(p, hq->qid);
			hq->owner = NULL;
		}
	}
	spin_unlock(&s->lock);

	clear_bit(vctrl->sched_id, &s->ddl_mask);
	c->vctrl = NULL;
	c->poller = NULL;
	vctrl->sched_id = -1;
	vctrl->home_hq = 0;
	mutex_unlock(&s->mutex);
	nvme_mdev_poller_unpark(p);

	/* back to our own polling thread */
	nvme_mdev_io_move(vctrl, vctrl->own_poller);
}

/*
 * The poller goes away (the controller is destroyed): it must not keep
 * host queues.  Commands still on them, if any, are orphans by now; the
 * next owner drops their completions.
 */
void nvme_mdev_sched_poller_gone(struct nvme_mdev_poller *p)
{
	struct nvme_mdev_sched *s = p->hctrl->sched;

	spin_lock(&s->lock);
	while (p->nr_hqs) {
		struct nvme_mdev_hw_queue *hq = nvme_mdev_sched_hq(s, p->hqs[0]);

		pr_warn("nvme-mdev: host queue %u given back with %u commands outstanding\n",
			hq->qid, hq->inflight);
		hq->draining = true;
		p->nr_draining++;
		nvme_mdev_sched_hq_put(s, p, hq);
	}
	spin_unlock(&s->lock);
}

/*
 * A VQ is created: a free 1-1 queue if there is one (LP: as many as
 * possible), else the home queue.  (vctrl->lock held; the I/O thread
 * parked, or it is us.)
 */
u16 nvme_mdev_sched_vq_create(struct nvme_mdev_vctrl *vctrl, u16 qid)
{
	struct nvme_mdev_sched *s = vctrl->hctrl->sched;
	struct nvme_mdev_hw_queue *hq, *one = NULL;
	unsigned int i;

	lockdep_assert_held(&vctrl->lock);
	if (WARN_ON_ONCE(vctrl->sched_id < 0))
		return 0;

	spin_lock(&s->lock);
	for (i = 0; i < s->nr_pool; i++) {
		hq = nvme_mdev_sched_hq(s, s->pool[i]);
		if (hq->one2one && hq->state == NVME_MDEV_HQ_FREE) {
			one = hq;
			break;
		}
	}
	if (one) {
		one->state = NVME_MDEV_HQ_BOUND;
		one->client = vctrl->sched_id;
		one->vqid = qid;
		one->owner = vctrl->poller;
		nvme_mdev_poller_add_hq(vctrl->poller, one->qid);
		trace_nvme_mdev_sched_bind(s->hctrl->id, vctrl->sched_id, qid,
					   one->qid, "create");
	}
	spin_unlock(&s->lock);

	return one ? one->qid : vctrl->home_hq;
}

/*
 * A VQ is deleted: its 1-1 queue goes back to the pool, once its commands
 * are done.  (vctrl->lock held; the I/O thread parked, or it is us.)
 */
void nvme_mdev_sched_vq_delete(struct nvme_mdev_vctrl *vctrl, u16 qid,
			       u16 hsq)
{
	struct nvme_mdev_sched *s = vctrl->hctrl->sched;
	struct nvme_mdev_poller *p = vctrl->poller;
	struct nvme_mdev_hw_queue *hq;

	lockdep_assert_held(&vctrl->lock);
	if (!hsq || hsq == vctrl->home_hq)
		return;

	spin_lock(&s->lock);
	hq = nvme_mdev_sched_hq(s, hsq);
	if (!WARN_ON_ONCE(!hq || hq->state != NVME_MDEV_HQ_BOUND ||
			  hq->client != vctrl->sched_id || hq->vqid != qid)) {
		trace_nvme_mdev_sched_bind(s->hctrl->id, vctrl->sched_id, qid,
					   hq->qid, "delete");
		hq->state = NVME_MDEV_HQ_DRAINING;
		hq->draining = true;
		p->nr_draining++;
		if (!hq->inflight)
			nvme_mdev_sched_hq_put(s, p, hq);
	}
	spin_unlock(&s->lock);
}

/* ------------------------------------------------------------------ */
/* throttling and the probe */

static u32 nvme_mdev_sched_get(atomic64_t *ctr, u32 period)
{
	u64 v = atomic64_read(ctr);

	return (u32)(v >> 32) == period ? (u32)v : 0;
}

/* Commands a client started in a period */
static u32 nvme_mdev_sched_count(struct nvme_mdev_sched_client *c, u32 period)
{
	return nvme_mdev_sched_get(&c->started, period);
}

static void nvme_mdev_sched_inc(atomic64_t *ctr, u32 period)
{
	u64 v = atomic64_read(ctr);

	if ((u32)(v >> 32) != period)
		v = (u64)period << 32;
	atomic64_set(ctr, v + 1);
}

/*
 * A command was started (by the poller that serves @vctrl), after
 * nvme_mdev_sched_throttled() let it: it counts in the period that check
 * looked at
 */
void nvme_mdev_sched_started(struct nvme_mdev_vctrl *vctrl)
{
	struct nvme_mdev_sched *s = vctrl->hctrl->sched;
	struct nvme_mdev_sched_client *c;
	u32 period = vctrl->throttle_period;

	if (vctrl->sched_id < 0)
		return;
	c = &s->clients[vctrl->sched_id];
	nvme_mdev_sched_inc(&c->started, period);
	if (vctrl->throttle_free)
		nvme_mdev_sched_inc(&c->free, period);
}

/* The commands the slowest busy DDL controller started in a period */
static u32 nvme_mdev_sched_ref(struct nvme_mdev_sched *s, u32 period)
{
	unsigned long mask = READ_ONCE(s->ddl_mask);
	u32 ref = 0, n;
	unsigned int i;

	for_each_set_bit(i, &mask, NVME_MDEV_SCHED_MAX_CLIENTS) {
		n = nvme_mdev_sched_count(&s->clients[i], period);
		if (n && (!ref || n < ref))
			ref = n;
	}
	return ref;
}

/* May the poller take another command of this controller now? */
bool nvme_mdev_sched_throttled(struct nvme_mdev_vctrl *vctrl)
{
	struct nvme_mdev_sched *s = vctrl->hctrl->sched;
	u32 period, ref, me;
	u64 theta;

	/* pairs with the release in nvme_mdev_sched_period(): its theta */
	period = smp_load_acquire(&s->period);
	vctrl->throttle_period = period;
	/* (counted as free: the throttling doesn't apply) */
	vctrl->throttle_free = true;
	if (!READ_ONCE(throttle) || vctrl->sched_id < 0 ||
	    READ_ONCE(vctrl->qos) != NVME_MDEV_QOS_TPT)
		return false;

	me = nvme_mdev_sched_count(&s->clients[vctrl->sched_id], period);
	/* LP: no DDL I/O in this period yet, no limit */
	ref = nvme_mdev_sched_ref(s, period);
	if (!ref)
		return false;
	vctrl->throttle_free = false;
	theta = READ_ONCE(s->theta);
	/* me > theta * ref, theta = omega / 1000 / j */
	return (u64)me * (theta & 0xffff) * 1000 > (u64)ref * (theta >> 16);
}

/* A controller's class changed: throttling sees it at once */
void nvme_mdev_sched_set_qos(struct nvme_mdev_vctrl *vctrl, unsigned int qos)
{
	struct nvme_mdev_sched *s = vctrl->hctrl->sched;

	mutex_lock(&s->mutex);
	WRITE_ONCE(vctrl->qos, qos);
	if (vctrl->sched_id >= 0) {
		if (qos == NVME_MDEV_QOS_DDL)
			set_bit(vctrl->sched_id, &s->ddl_mask);
		else
			clear_bit(vctrl->sched_id, &s->ddl_mask);
		/* the throttling check of this period doesn't apply */
		WRITE_ONCE(s->dirty_period, READ_ONCE(s->period));
	}
	mutex_unlock(&s->mutex);
}

/* Omega * 1000, from total_threshold */
static u32 nvme_mdev_sched_omega_cfg(void)
{
	int t = clamp(READ_ONCE(total_threshold), -1000000, 1000000);

	if (t > 0)
		return t * 1000;
	if (t < 0)
		return max(1000 / -t, 1);
	return 0;
}

/* The probe: the mean latency since the last time, for every client */
static void nvme_mdev_sched_probe(struct nvme_mdev_sched *s)
{
	unsigned int i;

	lockdep_assert_held(&s->mutex);
	for (i = 0; i < NVME_MDEV_SCHED_MAX_CLIENTS; i++) {
		struct nvme_mdev_sched_client *c = &s->clients[i];
		struct nvme_mdev_vctrl *vctrl = c->vctrl;
		u64 sum, cnt, dsum, dcnt;
		unsigned int start;

		if (!vctrl)
			continue;
		do {
			start = u64_stats_fetch_begin(&vctrl->lat_sync);
			sum = vctrl->lat_sum_ns;
			cnt = vctrl->lat_cnt;
		} while (u64_stats_fetch_retry(&vctrl->lat_sync, start));

		dsum = sum - c->lat_sum_snap;
		dcnt = cnt - c->lat_cnt_snap;
		c->lat_sum_snap = sum;
		c->lat_cnt_snap = cnt;
		c->per_lat_sum += dsum;
		c->per_lat_cnt += dcnt;
		c->ring[c->ring_pos] = dcnt ? min_t(u64, div64_u64(dsum, dcnt),
						    U32_MAX) : 0;
		c->ring_pos = (c->ring_pos + 1) % NVME_MDEV_PROBE_RING;
	}
}

/*
 * The end of a period: check what the throttling did (trace), the mean
 * latencies, and follow the latency targets (s->mutex held)
 */
static void nvme_mdev_sched_close_period(struct nvme_mdev_sched *s, u32 period)
{
	u32 started[NVME_MDEV_SCHED_MAX_CLIENTS], free[NVME_MDEV_SCHED_MAX_CLIENTS];
	u32 ref;
	u64 theta = READ_ONCE(s->theta), worst = 0;
	u32 cfg = nvme_mdev_sched_omega_cfg();
	bool target = false, measured = false;
	unsigned int i;

	lockdep_assert_held(&s->mutex);

	/*
	 * Each client's count first, then the free ones, then the slowest
	 * DDL one's: a command started later only makes the last two larger
	 */
	for (i = 0; i < NVME_MDEV_SCHED_MAX_CLIENTS; i++) {
		started[i] = nvme_mdev_sched_count(&s->clients[i], period);
		free[i] = nvme_mdev_sched_get(&s->clients[i].free, period);
	}
	ref = nvme_mdev_sched_ref(s, period);

	nvme_mdev_sched_probe(s);

	for (i = 0; i < NVME_MDEV_SCHED_MAX_CLIENTS; i++) {
		struct nvme_mdev_sched_client *c = &s->clients[i];
		struct nvme_mdev_vctrl *vctrl = c->vctrl;
		unsigned int qos, us;
		u64 t;

		if (!vctrl)
			continue;
		qos = READ_ONCE(vctrl->qos);
		us = READ_ONCE(vctrl->qos_val);

		c->lat_avg_ns = c->per_lat_cnt ?
			div64_u64(c->per_lat_sum, c->per_lat_cnt) : 0;
		c->lat_cnt = c->per_lat_cnt;
		c->per_lat_sum = 0;
		c->per_lat_cnt = 0;
		t = READ_ONCE(vctrl->throttled);
		c->throttled = t - c->throttled_snap;
		c->throttled_snap = t;

		trace_nvme_mdev_sched_probe(s->hctrl->id, period, i, qos,
					    c->lat_avg_ns, c->lat_cnt, us,
					    started[i]);
		if (qos == NVME_MDEV_QOS_TPT)
			trace_nvme_mdev_sched_throttle(s->hctrl->id, period, i,
						       started[i], free[i], ref,
						       theta >> 16,
						       theta & 0xffff,
						       READ_ONCE(s->dirty_period) ==
						       period,
						       c->throttled);

		if (qos == NVME_MDEV_QOS_DDL && us) {
			target = true;
			if (c->lat_cnt) {
				measured = true;
				/* latency / target, * 1000 */
				worst = max(worst, div64_u64(c->lat_avg_ns, us));
			}
		}
	}

	if (!target) {
		s->omega = cfg;
	} else if (measured) {
		if (worst > 1000)
			s->omega = s->omega * 3 / 4;
		else if (worst < 900)
			s->omega += max(s->omega / 8, 1U);
		s->omega = clamp(s->omega, min(cfg, 1U), cfg);
	}
}

/* ------------------------------------------------------------------ */
/* the scheduler */

static int nvme_mdev_sched_unit_cmp(const void *a, const void *b)
{
	const struct nvme_mdev_sched_unit *ua = a, *ub = b;

	if (ua->weight != ub->weight)
		return ua->weight > ub->weight ? -1 : 1;
	if (ua->client != ub->client)
		return ua->client < ub->client ? -1 : 1;
	return ua->vqid < ub->vqid ? -1 : (ua->vqid > ub->vqid);
}

/* The 1-1 queue of a VQ, bound or on its way (s->lock held) */
static struct nvme_mdev_hw_queue *
nvme_mdev_sched_find_one(struct nvme_mdev_sched *s, unsigned int client,
			 u16 vqid)
{
	struct nvme_mdev_hw_queue *hq;
	unsigned int i;

	for (i = s->nr_home; i < s->nr_pool; i++) {
		hq = nvme_mdev_sched_hq(s, s->pool[i]);
		if ((hq->state == NVME_MDEV_HQ_BOUND ||
		     hq->state == NVME_MDEV_HQ_RESERVED) &&
		    hq->client == client && hq->vqid == vqid)
			return hq;
	}
	return NULL;
}

/*
 * Give free 1-1 queues to the VQs of the last plan that should have one
 * and don't (s->mutex and s->lock held).  Returns true if it asked a
 * poller for something.
 */
static bool nvme_mdev_sched_fill(struct nvme_mdev_sched *s)
{
	struct nvme_mdev_hw_queue *hq;
	bool queued = false;
	unsigned int i, j = s->nr_home;

	lockdep_assert_held(&s->mutex);
	lockdep_assert_held(&s->lock);

	for (i = 0; i < s->nr_units; i++) {
		struct nvme_mdev_sched_unit *u = &s->units[i];
		struct nvme_mdev_sched_client *c = &s->clients[u->client];

		if (!u->want || !c->vctrl || c->epoch != u->epoch ||
		    c->ops[u->vqid].queued ||
		    nvme_mdev_sched_find_one(s, u->client, u->vqid))
			continue;

		for (; j < s->nr_pool; j++) {
			hq = nvme_mdev_sched_hq(s, s->pool[j]);
			if (hq->state == NVME_MDEV_HQ_FREE)
				break;
		}
		if (j == s->nr_pool)
			break;

		hq->state = NVME_MDEV_HQ_RESERVED;
		hq->client = u->client;
		hq->vqid = u->vqid;
		nvme_mdev_sched_queue_op(s, c, u->vqid, u->gen, hq->qid, true);
		queued = true;
	}
	return queued;
}

static void nvme_mdev_sched_wake_pollers(struct nvme_mdev_sched *s)
{
	unsigned int i;

	lockdep_assert_held(&s->mutex);
	for (i = 0; i < NVME_MDEV_SCHED_MAX_CLIENTS; i++) {
		struct nvme_mdev_sched_client *c = &s->clients[i];

		if (c->vctrl && !list_empty_careful(&c->poller->mbox))
			wake_up_process(c->poller->task);
	}
}

/* Weigh, sort and rebind all VQs (once per period) */
static void nvme_mdev_sched_period(struct nvme_mdev_sched *s)
{
	unsigned int i, n = 0, want, busy_tpt = 0;
	unsigned long ddl_mask = 0;
	bool queued = false;
	u32 period;
	u16 qid;

	mutex_lock(&s->mutex);
	period = s->period;
	nvme_mdev_sched_close_period(s, period);

	for (i = 0; i < NVME_MDEV_SCHED_MAX_CLIENTS; i++) {
		struct nvme_mdev_sched_client *c = &s->clients[i];
		struct nvme_mdev_vctrl *vctrl = c->vctrl;
		unsigned int qos;
		u64 completed = 0;

		if (!vctrl)
			continue;
		qos = READ_ONCE(vctrl->qos);
		if (qos == NVME_MDEV_QOS_DDL)
			__set_bit(i, &ddl_mask);

		for (qid = 1; qid < MAX_VIRTUAL_QUEUES; qid++) {
			struct nvme_vsq *vsq = &vctrl->vsqs[qid];
			struct nvme_mdev_sched_unit *u = &s->units[n];
			u64 done = READ_ONCE(vsq->done);
			u32 delta = done - c->done_snap[qid];
			u16 size, backlog;

			c->done_snap[qid] = done;
			completed += delta;
			if (!test_bit(qid, vctrl->vsq_en))
				continue;

			/* commands the guest submitted that we didn't take */
			size = READ_ONCE(vsq->size);
			backlog = READ_ONCE(vsq->tail_seen) - READ_ONCE(vsq->head);
			if (size && backlog >= size)
				backlog += size;	/* tail wrapped */

			if (qos == NVME_MDEV_QOS_DDL)
				u->weight = (sched_weight == 0 || delta ||
					     backlog) ? U32_MAX - qid : 0;
			else
				u->weight = sched_weight == 0 ? delta : backlog;

			u->client = i;
			u->epoch = c->epoch;
			u->vqid = qid;
			u->gen = READ_ONCE(vsq->gen);
			u->want = false;
			n++;
		}
		/* LP: the throughput controllers that had I/O */
		if (qos == NVME_MDEV_QOS_TPT && completed)
			busy_tpt++;
	}
	s->nr_units = n;

	/* the next period: its theta first, then its number */
	WRITE_ONCE(s->theta, ((u64)s->omega << 16) | max(busy_tpt, 1U));
	WRITE_ONCE(s->ddl_mask, ddl_mask);
	/* who sees the new period sees its theta (nvme_mdev_sched_throttled) */
	smp_store_release(&s->period, period + 1);

	sort(s->units, n, sizeof(*s->units), nvme_mdev_sched_unit_cmp, NULL);
	want = min_t(unsigned int, n, s->nr_pool - s->nr_home);

	spin_lock(&s->lock);
	for (i = 0; i < n; i++) {
		struct nvme_mdev_sched_unit *u = &s->units[i];
		struct nvme_mdev_sched_client *c = &s->clients[u->client];
		struct nvme_mdev_sched_op *op = &c->ops[u->vqid];
		struct nvme_mdev_hw_queue *hq;

		u->want = i < want;
		trace_nvme_mdev_sched_vq(s->hctrl->id, period, u->client,
					 u->vqid, READ_ONCE(c->vctrl->qos),
					 u->weight, i, u->want);
		if (u->want || !sched_rebind)
			continue;

		/* not among the heaviest: give up the 1-1 queue */
		if (op->queued) {
			if (op->bind)
				nvme_mdev_sched_cancel_op(s, op);
			continue;
		}
		hq = nvme_mdev_sched_find_one(s, u->client, u->vqid);
		if (hq && hq->state == NVME_MDEV_HQ_BOUND) {
			nvme_mdev_sched_queue_op(s, c, u->vqid, u->gen,
						 hq->qid, false);
			queued = true;
		}
	}
	if (sched_rebind && nvme_mdev_sched_fill(s))
		queued = true;
	spin_unlock(&s->lock);

	trace_nvme_mdev_sched_period(s->hctrl->id, period, n,
				     s->nr_pool - s->nr_home, s->nr_binds,
				     s->nr_unbinds, s->omega, max(busy_tpt, 1U));
	if (queued)
		nvme_mdev_sched_wake_pollers(s);
	mutex_unlock(&s->mutex);
}

static int nvme_mdev_sched_thread(void *data)
{
	struct nvme_mdev_sched *s = data;
	unsigned long next_period = jiffies, next_probe = jiffies;

	while (!kthread_should_stop()) {
		long wait = (long)(min_t(long, next_period - jiffies,
					 next_probe - jiffies));

		if (wait > 0)
			wait_event_interruptible_timeout(s->wq,
							 READ_ONCE(s->kick) ||
							 kthread_should_stop(),
							 wait);
		if (kthread_should_stop())
			break;

		if (time_after_eq(jiffies, next_probe)) {
			mutex_lock(&s->mutex);
			nvme_mdev_sched_probe(s);
			mutex_unlock(&s->mutex);
			next_probe = jiffies +
				msecs_to_jiffies(max(READ_ONCE(probe_interval), 1U));
		}

		if (time_after_eq(jiffies, next_period)) {
			nvme_mdev_sched_period(s);
			next_period = jiffies +
				msecs_to_jiffies(max(READ_ONCE(schd_period), 1U));
		}

		if (xchg(&s->kick, false) && sched_rebind) {
			bool queued;

			mutex_lock(&s->mutex);
			spin_lock(&s->lock);
			queued = nvme_mdev_sched_fill(s);
			spin_unlock(&s->lock);
			if (queued)
				nvme_mdev_sched_wake_pollers(s);
			mutex_unlock(&s->mutex);
		}
	}
	return 0;
}

/* ------------------------------------------------------------------ */
/* the pool */

/* Take all the host queues reserved for us, start the scheduler */
int nvme_mdev_sched_create(struct nvme_mdev_hctrl *hctrl)
{
	struct nvme_mdev_sched *s;
	unsigned int nr, i;
	int ret;

	nr = nvme_pci_ext_queues_available(hctrl->nvme_ctrl);
	if (!nr)
		return -ENOSPC;

	s = kzalloc_node(sizeof(*s), GFP_KERNEL, hctrl->node);
	if (!s)
		return -ENOMEM;
	s->hctrl = hctrl;
	s->omega = nvme_mdev_sched_omega_cfg();
	s->theta = ((u64)s->omega << 16) | 1;
	mutex_init(&s->mutex);
	spin_lock_init(&s->lock);
	init_waitqueue_head(&s->wq);
	for (i = 0; i < NVME_MDEV_SCHED_MAX_CLIENTS; i++) {
		unsigned int q;

		for (q = 0; q < MAX_VIRTUAL_QUEUES; q++) {
			INIT_LIST_HEAD(&s->clients[i].ops[q].link);
			s->clients[i].ops[q].client = &s->clients[i];
		}
	}

	ret = -ENOMEM;
	s->pool = kcalloc_node(nr, sizeof(*s->pool), GFP_KERNEL, hctrl->node);
	s->units = kcalloc_node(NVME_MDEV_SCHED_MAX_CLIENTS * MAX_VIRTUAL_QUEUES,
				sizeof(*s->units), GFP_KERNEL, hctrl->node);
	if (!s->pool || !s->units)
		goto err;
	hctrl->sched = s;

	while (s->nr_pool < nr) {
		ret = nvme_mdev_hctrl_hq_alloc(hctrl);
		if (ret < 0)
			break;
		s->pool[s->nr_pool++] = ret;
	}
	if (!s->nr_pool)
		goto err;

	s->nr_home = clamp(mdev_device_num, 1U, s->nr_pool);
	for (i = 0; i < s->nr_pool; i++) {
		struct nvme_mdev_hw_queue *hq = nvme_mdev_sched_hq(s, s->pool[i]);

		hq->one2one = i >= s->nr_home;
		hq->state = hq->one2one ? NVME_MDEV_HQ_FREE : NVME_MDEV_HQ_HOME;
	}

	s->task = kthread_run(nvme_mdev_sched_thread, s, "nvme%d_lp_sched",
			      hctrl->id);
	if (IS_ERR(s->task)) {
		ret = PTR_ERR(s->task);
		goto err;
	}

	dev_info(hctrl->nvme_ctrl->device,
		 "LP queue pool: %u host queues, %u of them 1-N (home), %u 1-1\n",
		 s->nr_pool, s->nr_home, s->nr_pool - s->nr_home);
	return 0;
err:
	while (s->nr_pool)
		nvme_mdev_hctrl_hq_free(hctrl, s->pool[--s->nr_pool]);
	hctrl->sched = NULL;
	kfree(s->units);
	kfree(s->pool);
	kfree(s);
	return ret < 0 ? ret : -ENOSPC;
}

/* All the controllers are gone: free the pool */
void nvme_mdev_sched_destroy(struct nvme_mdev_hctrl *hctrl)
{
	struct nvme_mdev_sched *s = hctrl->sched;

	if (!s)
		return;
	kthread_stop(s->task);
	if (s->shared_poller) {
		nvme_mdev_poller_park(s->shared_poller);
		nvme_mdev_poller_destroy(s->shared_poller);
	}
	while (s->nr_pool)
		nvme_mdev_hctrl_hq_free(hctrl, s->pool[--s->nr_pool]);
	hctrl->sched = NULL;
	kfree(s->units);
	kfree(s->pool);
	kfree(s);
}

/* the scheduler's view of one controller, for its qos_stats attribute */
int nvme_mdev_sched_show(struct nvme_mdev_vctrl *vctrl, char *buf)
{
	struct nvme_mdev_sched *s = vctrl->hctrl->sched;
	struct nvme_mdev_hw_queue *hq;
	int len, i;

	mutex_lock(&s->mutex);
	len = sysfs_emit(buf, "client %d qos %u home %u period %u binds %llu unbinds %llu omega %u j %llu poller %s\n",
			 vctrl->sched_id, READ_ONCE(vctrl->qos),
			 vctrl->home_hq, s->period, s->nr_binds,
			 s->nr_unbinds, s->omega, s->theta & 0xffff,
			 vctrl->poller == s->shared_poller ? "shared" : "own");
	if (vctrl->sched_id >= 0) {
		struct nvme_mdev_sched_client *c = &s->clients[vctrl->sched_id];

		len += sysfs_emit_at(buf, len,
				     "lat_avg_ns %llu lat_cnt %llu throttled %llu started %u (last period)\n",
				     c->lat_avg_ns, c->lat_cnt, c->throttled,
				     nvme_mdev_sched_count(c, s->period - 1));
	}
	spin_lock(&s->lock);
	for (i = s->nr_home; i < s->nr_pool && vctrl->sched_id >= 0; i++) {
		hq = nvme_mdev_sched_hq(s, s->pool[i]);
		if (hq->state == NVME_MDEV_HQ_BOUND &&
		    hq->client == vctrl->sched_id)
			len += sysfs_emit_at(buf, len, "vq %u hq %u\n",
					     hq->vqid, hq->qid);
	}
	spin_unlock(&s->lock);
	mutex_unlock(&s->mutex);
	return len;
}

#endif /* CONFIG_NVME_MDEV_VFIO_HW_QUEUES */
