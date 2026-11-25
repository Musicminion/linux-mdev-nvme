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

	if (list_empty_careful(&p->mbox) && !p->nr_draining)
		return;

	spin_lock(&s->lock);

	list_for_each_entry(vctrl, &p->members, poll_link)
		vctrl->io_hold = false;

	list_for_each_entry_safe(op, tmp, &p->mbox, link) {
		struct nvme_mdev_sched_client *c = op->client;

		/* LP-base: the controller's I/O stops until it drained */
		if (sched_switch == 0 && c->vctrl->inflight) {
			c->vctrl->io_hold = true;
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
	unsigned int i;

	lockdep_assert_held(&vctrl->lock);

	/* the poller's host queue list changes */
	nvme_mdev_poller_park(vctrl->poller);
	mutex_lock(&s->mutex);
	for (i = 0; i < NVME_MDEV_SCHED_MAX_CLIENTS; i++)
		if (!s->clients[i].vctrl) {
			c = &s->clients[i];
			break;
		}

	/* a home queue nobody uses */
	spin_lock(&s->lock);
	for (i = 0; i < s->nr_pool && c; i++) {
		hq = nvme_mdev_sched_hq(s, s->pool[i]);
		if (!hq->one2one && !hq->users && !hq->owner) {
			home = hq;
			break;
		}
	}
	if (home) {
		home->users = 1;
		home->owner = vctrl->poller;
	}
	spin_unlock(&s->lock);

	if (!home) {
		mutex_unlock(&s->mutex);
		nvme_mdev_poller_unpark(vctrl->poller);
		_INFO(vctrl, "no free home queue (mdev_device_num=%u)\n",
		      s->nr_home);
		return -EBUSY;
	}

	memset(c->done_snap, 0, sizeof(c->done_snap));
	c->epoch++;
	c->poller = vctrl->poller;
	c->vctrl = vctrl;
	vctrl->sched_id = c - s->clients;
	vctrl->home_hq = home->qid;
	nvme_mdev_poller_add_hq(vctrl->poller, home->qid);
	mutex_unlock(&s->mutex);
	nvme_mdev_poller_unpark(vctrl->poller);

	_INFO(vctrl, "LP: client %d, qos %u, home queue %u\n",
	      vctrl->sched_id, vctrl->qos, home->qid);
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

	c->vctrl = NULL;
	c->poller = NULL;
	vctrl->sched_id = -1;
	vctrl->home_hq = 0;
	mutex_unlock(&s->mutex);
	nvme_mdev_poller_unpark(p);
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
	unsigned int i, n = 0, want;
	bool queued = false;
	u16 qid;

	mutex_lock(&s->mutex);
	s->period++;

	for (i = 0; i < NVME_MDEV_SCHED_MAX_CLIENTS; i++) {
		struct nvme_mdev_sched_client *c = &s->clients[i];
		struct nvme_mdev_vctrl *vctrl = c->vctrl;
		unsigned int qos;

		if (!vctrl)
			continue;
		qos = READ_ONCE(vctrl->qos);

		for (qid = 1; qid < MAX_VIRTUAL_QUEUES; qid++) {
			struct nvme_vsq *vsq = &vctrl->vsqs[qid];
			struct nvme_mdev_sched_unit *u = &s->units[n];
			u64 done = READ_ONCE(vsq->done);
			u32 delta = done - c->done_snap[qid];
			u16 size, backlog;

			c->done_snap[qid] = done;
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
	}
	s->nr_units = n;

	sort(s->units, n, sizeof(*s->units), nvme_mdev_sched_unit_cmp, NULL);
	want = min_t(unsigned int, n, s->nr_pool - s->nr_home);

	spin_lock(&s->lock);
	for (i = 0; i < n; i++) {
		struct nvme_mdev_sched_unit *u = &s->units[i];
		struct nvme_mdev_sched_client *c = &s->clients[u->client];
		struct nvme_mdev_sched_op *op = &c->ops[u->vqid];
		struct nvme_mdev_hw_queue *hq;

		u->want = i < want;
		trace_nvme_mdev_sched_vq(s->hctrl->id, s->period, u->client,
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

	trace_nvme_mdev_sched_period(s->hctrl->id, s->period, n,
				     s->nr_pool - s->nr_home, s->nr_binds,
				     s->nr_unbinds);
	if (queued)
		nvme_mdev_sched_wake_pollers(s);
	mutex_unlock(&s->mutex);
}

static int nvme_mdev_sched_thread(void *data)
{
	struct nvme_mdev_sched *s = data;
	unsigned long next_period = jiffies;

	while (!kthread_should_stop()) {
		long wait = (long)(next_period - jiffies);

		if (wait > 0)
			wait_event_interruptible_timeout(s->wq,
				READ_ONCE(s->kick) || kthread_should_stop(),
				wait);
		if (kthread_should_stop())
			break;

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
	len = sysfs_emit(buf, "client %d qos %u home %u period %u binds %llu unbinds %llu\n",
			 vctrl->sched_id, READ_ONCE(vctrl->qos),
			 vctrl->home_hq, s->period, s->nr_binds,
			 s->nr_unbinds);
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
