/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Tracepoints of the NVMe mediated device: what the host queue scheduler
 * (sched.c) decides and does.
 */
#undef TRACE_SYSTEM
#define TRACE_SYSTEM nvme_mdev

#if !defined(_TRACE_NVME_MDEV_H) || defined(TRACE_HEADER_MULTI_READ)
#define _TRACE_NVME_MDEV_H

#include <linux/tracepoint.h>

/* a VQ got or lost a 1-1 host queue */
TRACE_EVENT(nvme_mdev_sched_bind,
	TP_PROTO(unsigned int hctrl, unsigned int client, u16 vqid, u16 hq,
		 const char *what),
	TP_ARGS(hctrl, client, vqid, hq, what),
	TP_STRUCT__entry(
		__field(unsigned int, hctrl)
		__field(unsigned int, client)
		__field(u16, vqid)
		__field(u16, hq)
		__string(what, what)
	),
	TP_fast_assign(
		__entry->hctrl = hctrl;
		__entry->client = client;
		__entry->vqid = vqid;
		__entry->hq = hq;
		__assign_str(what);
	),
	TP_printk("hctrl=%u client=%u vq=%u hq=%u %s", __entry->hctrl,
		  __entry->client, __entry->vqid, __entry->hq, __get_str(what))
);

/* a VQ as the scheduler weighed it, rank 0 is the heaviest */
TRACE_EVENT(nvme_mdev_sched_vq,
	TP_PROTO(unsigned int hctrl, u32 period, unsigned int client, u16 vqid,
		 unsigned int qos, u32 weight, unsigned int rank, bool want),
	TP_ARGS(hctrl, period, client, vqid, qos, weight, rank, want),
	TP_STRUCT__entry(
		__field(unsigned int, hctrl)
		__field(u32, period)
		__field(unsigned int, client)
		__field(u16, vqid)
		__field(unsigned int, qos)
		__field(u32, weight)
		__field(unsigned int, rank)
		__field(bool, want)
	),
	TP_fast_assign(
		__entry->hctrl = hctrl;
		__entry->period = period;
		__entry->client = client;
		__entry->vqid = vqid;
		__entry->qos = qos;
		__entry->weight = weight;
		__entry->rank = rank;
		__entry->want = want;
	),
	TP_printk("hctrl=%u period=%u client=%u vq=%u qos=%u weight=%u rank=%u want=%d",
		  __entry->hctrl, __entry->period, __entry->client,
		  __entry->vqid, __entry->qos, __entry->weight, __entry->rank,
		  __entry->want)
);

/* the end of a scheduling period; omega and j for the next one */
TRACE_EVENT(nvme_mdev_sched_period,
	TP_PROTO(unsigned int hctrl, u32 period, unsigned int vqs,
		 unsigned int one2one, u64 binds, u64 unbinds, u32 omega,
		 unsigned int j),
	TP_ARGS(hctrl, period, vqs, one2one, binds, unbinds, omega, j),
	TP_STRUCT__entry(
		__field(unsigned int, hctrl)
		__field(u32, period)
		__field(unsigned int, vqs)
		__field(unsigned int, one2one)
		__field(u64, binds)
		__field(u64, unbinds)
		__field(u32, omega)
		__field(unsigned int, j)
	),
	TP_fast_assign(
		__entry->hctrl = hctrl;
		__entry->period = period;
		__entry->vqs = vqs;
		__entry->one2one = one2one;
		__entry->binds = binds;
		__entry->unbinds = unbinds;
		__entry->omega = omega;
		__entry->j = j;
	),
	TP_printk("hctrl=%u period=%u vqs=%u one2one=%u binds=%llu unbinds=%llu omega=%u j=%u",
		  __entry->hctrl, __entry->period, __entry->vqs,
		  __entry->one2one, __entry->binds, __entry->unbinds,
		  __entry->omega, __entry->j)
);

/*
 * A throughput controller in the period that ended: it started @started
 * commands, @free of them while the throttling didn't apply (off, or no
 * DDL I/O yet in the period), the slowest busy DDL one @ref; theta was
 * omega / 1000 / j.  @dirty: a class changed during the period.
 */
TRACE_EVENT(nvme_mdev_sched_throttle,
	TP_PROTO(unsigned int hctrl, u32 period, unsigned int client,
		 u32 started, u32 free, u32 ref, u32 omega, unsigned int j,
		 bool dirty, u64 held),
	TP_ARGS(hctrl, period, client, started, free, ref, omega, j, dirty,
		held),
	TP_STRUCT__entry(
		__field(unsigned int, hctrl)
		__field(u32, period)
		__field(unsigned int, client)
		__field(u32, started)
		__field(u32, free)
		__field(u32, ref)
		__field(u32, omega)
		__field(unsigned int, j)
		__field(bool, dirty)
		__field(u64, held)
	),
	TP_fast_assign(
		__entry->hctrl = hctrl;
		__entry->period = period;
		__entry->client = client;
		__entry->started = started;
		__entry->free = free;
		__entry->ref = ref;
		__entry->omega = omega;
		__entry->j = j;
		__entry->dirty = dirty;
		__entry->held = held;
	),
	TP_printk("hctrl=%u period=%u client=%u started=%u free=%u ref=%u omega=%u j=%u dirty=%d held=%llu",
		  __entry->hctrl, __entry->period, __entry->client,
		  __entry->started, __entry->free, __entry->ref, __entry->omega,
		  __entry->j, __entry->dirty, __entry->held)
);

/* the probe: a controller's mean command latency in the period that ended */
TRACE_EVENT(nvme_mdev_sched_probe,
	TP_PROTO(unsigned int hctrl, u32 period, unsigned int client,
		 unsigned int qos, u64 lat_ns, u64 cnt, unsigned int target_us,
		 u32 started),
	TP_ARGS(hctrl, period, client, qos, lat_ns, cnt, target_us, started),
	TP_STRUCT__entry(
		__field(unsigned int, hctrl)
		__field(u32, period)
		__field(unsigned int, client)
		__field(unsigned int, qos)
		__field(u64, lat_ns)
		__field(u64, cnt)
		__field(unsigned int, target_us)
		__field(u32, started)
	),
	TP_fast_assign(
		__entry->hctrl = hctrl;
		__entry->period = period;
		__entry->client = client;
		__entry->qos = qos;
		__entry->lat_ns = lat_ns;
		__entry->cnt = cnt;
		__entry->target_us = target_us;
		__entry->started = started;
	),
	TP_printk("hctrl=%u period=%u client=%u qos=%u lat_ns=%llu cnt=%llu target_us=%u started=%u",
		  __entry->hctrl, __entry->period, __entry->client,
		  __entry->qos, __entry->lat_ns, __entry->cnt,
		  __entry->target_us, __entry->started)
);

#endif /* _TRACE_NVME_MDEV_H */

#undef TRACE_INCLUDE_PATH
#define TRACE_INCLUDE_PATH .
#undef TRACE_INCLUDE_FILE
#define TRACE_INCLUDE_FILE trace
#include <trace/define_trace.h>
