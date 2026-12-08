// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015, Sony Mobile Communications Inc.
 * Copyright (c) 2013, The Linux Foundation. All rights reserved.
 */

#include <linux/list.h>
#include <linux/module.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/rpmsg.h>
#include <linux/workqueue.h>

#include "qrtr.h"

struct qrtr_smd_dev {
	struct qrtr_endpoint ep;
	struct rpmsg_endpoint *channel;
	struct device *dev;
	bool ready;	/* endpoint registered and early packets posted */
	bool removed;	/* being removed: drop what still arrives */
	bool rx_seen;	/* a packet came from the remote */
	struct delayed_work hello_check;
};

/*
 * The rpmsg core opens the channel, with qcom_smd_qrtr_callback() as its callback,
 * before qcom_smd_qrtr_probe() runs, so the remote can send before the endpoint is
 * registered. A remote that sends its HELLO right away, in an intent it requested
 * (the QCS6490 ADSP does), would lose it, and the link would then have no handshake:
 * the remote never announces its services. Packets that arrive before the probe has
 * registered the endpoint are kept and posted, in order, once it has.
 */
#define QRTR_SMD_MAX_EARLY	32

struct qrtr_smd_early {
	struct list_head node;
	struct rpmsg_device *rpdev;
	int len;
	u8 data[];
};

static LIST_HEAD(qrtr_smd_early_list);
static unsigned int qrtr_smd_early_count;
static DEFINE_SPINLOCK(qrtr_smd_lock);

/*
 * The rpmsg core destroys the endpoint only after the probe has failed or the
 * remove has returned, so the callback can still run in between. Until then the
 * device's drvdata points to a device marked removed (its own, or this one when
 * the probe failed), never to NULL, which would queue the packet as an early one
 * for a channel that is going away. The driver core clears drvdata afterwards.
 */
static struct qrtr_smd_dev qrtr_smd_gone = { .removed = true };

/*
 * The packet can also be lost before the callback is in place: the glink core opens
 * a channel the remote opened first, and grants the intents it asks for, before it
 * sets the endpoint's callback, and drops what arrives meanwhile. The remote does not
 * resend its HELLO, and Linux's name service only answers one. A remote sends its
 * HELLO within milliseconds of the channel opening, so if nothing has come one second
 * after the probe, release the channel: the remote closes and reopens it and says
 * hello again. At most QRTR_SMD_MAX_RESETS times per glink edge.
 */
#define QRTR_SMD_HELLO_TIMEOUT_MS	1000
#define QRTR_SMD_MAX_RESETS		3
#define QRTR_SMD_MAX_EDGES		4

static struct {
	struct device *edge;
	unsigned int resets;
} qrtr_smd_edges[QRTR_SMD_MAX_EDGES];

/* resets done on @edge so far; call with qrtr_smd_lock held */
static unsigned int qrtr_smd_edge_resets(struct device *edge)
{
	int i;

	for (i = 0; i < QRTR_SMD_MAX_EDGES; i++)
		if (qrtr_smd_edges[i].edge == edge)
			return qrtr_smd_edges[i].resets;
	return 0;
}

/* counts a reset of @edge; false if the table is full; call with qrtr_smd_lock held */
static bool qrtr_smd_edge_count_reset(struct device *edge)
{
	int i, free = -1;

	for (i = 0; i < QRTR_SMD_MAX_EDGES; i++) {
		if (qrtr_smd_edges[i].edge == edge) {
			qrtr_smd_edges[i].resets++;
			return true;
		}
		if (!qrtr_smd_edges[i].edge && free < 0)
			free = i;
	}
	if (free < 0)
		return false;
	qrtr_smd_edges[free].edge = edge;
	qrtr_smd_edges[free].resets = 1;
	return true;
}

static struct workqueue_struct *qrtr_smd_wq;

struct qrtr_smd_reset {
	struct work_struct work;
	struct device *dev;
};

static void qrtr_smd_reset_work(struct work_struct *work)
{
	struct qrtr_smd_reset *r = container_of(work, struct qrtr_smd_reset, work);

	device_release_driver(r->dev);
	put_device(r->dev);
	kfree(r);
}

/* frees the early packets of @rpdev; call with qrtr_smd_lock held */
static unsigned int qrtr_smd_purge_early(struct rpmsg_device *rpdev)
{
	struct qrtr_smd_early *e, *tmp;
	unsigned int n = 0;

	list_for_each_entry_safe(e, tmp, &qrtr_smd_early_list, node) {
		if (e->rpdev != rpdev)
			continue;
		list_del(&e->node);
		qrtr_smd_early_count--;
		kfree(e);
		n++;
	}
	return n;
}

/* from smd to qrtr */
static int qcom_smd_qrtr_callback(struct rpmsg_device *rpdev,
				  void *data, int len, void *priv, u32 addr)
{
	struct qrtr_smd_dev *qdev;
	unsigned long flags;
	int rc;

	spin_lock_irqsave(&qrtr_smd_lock, flags);
	qdev = dev_get_drvdata(&rpdev->dev);
	if (qdev && qdev->removed) {
		spin_unlock_irqrestore(&qrtr_smd_lock, flags);
		return 0;
	}
	if (!qdev || !qdev->ready) {
		struct qrtr_smd_early *e = NULL;

		if (qrtr_smd_early_count < QRTR_SMD_MAX_EARLY)
			e = kmalloc(struct_size(e, data, len), GFP_ATOMIC);
		if (e) {
			if (qdev)
				qdev->rx_seen = true;
			e->rpdev = rpdev;
			e->len = len;
			memcpy(e->data, data, len);
			list_add_tail(&e->node, &qrtr_smd_early_list);
			qrtr_smd_early_count++;
		}
		spin_unlock_irqrestore(&qrtr_smd_lock, flags);
		if (!e)
			dev_err_ratelimited(&rpdev->dev, "dropped a packet that arrived before probe\n");
		return 0;
	}
	qdev->rx_seen = true;
	spin_unlock_irqrestore(&qrtr_smd_lock, flags);

	rc = qrtr_endpoint_post(&qdev->ep, data, len);
	if (rc == -EINVAL) {
		dev_err(qdev->dev, "invalid ipcrouter packet\n");
		/* return 0 to let smd drop the packet */
		rc = 0;
	}

	return rc;
}

/* from qrtr to smd */
static int qcom_smd_qrtr_send(struct qrtr_endpoint *ep, struct sk_buff *skb)
{
	struct qrtr_smd_dev *qdev = container_of(ep, struct qrtr_smd_dev, ep);
	int rc;

	rc = skb_linearize(skb);
	if (rc)
		goto out;

	rc = rpmsg_send(qdev->channel, skb->data, skb->len);

out:
	if (rc)
		kfree_skb(skb);
	else
		consume_skb(skb);
	return rc;
}

static void qcom_smd_qrtr_hello_check(struct work_struct *work)
{
	struct qrtr_smd_dev *qdev = container_of(to_delayed_work(work), struct qrtr_smd_dev,
						 hello_check);
	struct device *edge = qdev->dev->parent;
	struct qrtr_smd_reset *r;
	unsigned long flags;
	unsigned int resets;

	spin_lock_irqsave(&qrtr_smd_lock, flags);
	if (qdev->rx_seen || qdev->removed) {
		spin_unlock_irqrestore(&qrtr_smd_lock, flags);
		return;
	}
	resets = qrtr_smd_edge_resets(edge);
	if (resets < QRTR_SMD_MAX_RESETS && !qrtr_smd_edge_count_reset(edge))
		resets = QRTR_SMD_MAX_RESETS;
	spin_unlock_irqrestore(&qrtr_smd_lock, flags);

	if (resets >= QRTR_SMD_MAX_RESETS) {
		dev_err(qdev->dev, "no packet from the remote %d ms after probe, %u resets done, giving up\n",
			QRTR_SMD_HELLO_TIMEOUT_MS, resets);
		return;
	}

	r = kzalloc(sizeof(*r), GFP_KERNEL);
	if (!r)
		return;
	dev_warn(qdev->dev, "no packet from the remote %d ms after probe (lost HELLO?), reopening the channel\n",
		 QRTR_SMD_HELLO_TIMEOUT_MS);
	INIT_WORK(&r->work, qrtr_smd_reset_work);
	r->dev = get_device(qdev->dev);
	queue_work(qrtr_smd_wq, &r->work);
}

static int qcom_smd_qrtr_probe(struct rpmsg_device *rpdev)
{
	struct qrtr_smd_early *e, *tmp;
	struct qrtr_smd_dev *qdev;
	unsigned long flags;
	unsigned int n = 0;
	int rc;

	qdev = devm_kzalloc(&rpdev->dev, sizeof(*qdev), GFP_KERNEL);
	if (!qdev) {
		rc = -ENOMEM;
		goto err_purge;
	}

	qdev->channel = rpdev->ept;
	qdev->dev = &rpdev->dev;
	qdev->ep.xmit = qcom_smd_qrtr_send;
	INIT_DELAYED_WORK(&qdev->hello_check, qcom_smd_qrtr_hello_check);

	rc = qrtr_endpoint_register(&qdev->ep, QRTR_EP_NID_AUTO);
	if (rc)
		goto err_purge;

	/*
	 * Post the early packets and mark the device ready under the lock, so a packet
	 * the callback gets meanwhile can neither overtake them nor be left behind.
	 */
	spin_lock_irqsave(&qrtr_smd_lock, flags);
	dev_set_drvdata(&rpdev->dev, qdev);
	list_for_each_entry_safe(e, tmp, &qrtr_smd_early_list, node) {
		if (e->rpdev != rpdev)
			continue;
		list_del(&e->node);
		qrtr_smd_early_count--;
		if (qrtr_endpoint_post(&qdev->ep, e->data, e->len) == -EINVAL)
			dev_err(qdev->dev, "invalid ipcrouter packet\n");
		kfree(e);
		n++;
	}
	if (n)
		qdev->rx_seen = true;
	qdev->ready = true;
	spin_unlock_irqrestore(&qrtr_smd_lock, flags);

	schedule_delayed_work(&qdev->hello_check, msecs_to_jiffies(QRTR_SMD_HELLO_TIMEOUT_MS));

	if (n)
		dev_info(&rpdev->dev, "posted %u packet(s) that arrived before probe\n", n);

	dev_dbg(&rpdev->dev, "Qualcomm SMD QRTR driver probed\n");

	return 0;

err_purge:
	spin_lock_irqsave(&qrtr_smd_lock, flags);
	dev_set_drvdata(&rpdev->dev, &qrtr_smd_gone);
	qrtr_smd_purge_early(rpdev);
	spin_unlock_irqrestore(&qrtr_smd_lock, flags);
	return rc;
}

static void qcom_smd_qrtr_remove(struct rpmsg_device *rpdev)
{
	struct qrtr_smd_dev *qdev = dev_get_drvdata(&rpdev->dev);
	unsigned long flags;

	spin_lock_irqsave(&qrtr_smd_lock, flags);
	qdev->ready = false;
	qdev->removed = true;
	qrtr_smd_purge_early(rpdev);
	spin_unlock_irqrestore(&qrtr_smd_lock, flags);

	cancel_delayed_work_sync(&qdev->hello_check);
	qrtr_endpoint_unregister(&qdev->ep);
}

static const struct rpmsg_device_id qcom_smd_qrtr_smd_match[] = {
	{ "IPCRTR" },
	{}
};

static struct rpmsg_driver qcom_smd_qrtr_driver = {
	.probe = qcom_smd_qrtr_probe,
	.remove = qcom_smd_qrtr_remove,
	.callback = qcom_smd_qrtr_callback,
	.id_table = qcom_smd_qrtr_smd_match,
	.drv = {
		.name = "qcom_smd_qrtr",
	},
};

static int __init qcom_smd_qrtr_init(void)
{
	int rc;

	qrtr_smd_wq = alloc_workqueue("qrtr_smd", 0, 0);
	if (!qrtr_smd_wq)
		return -ENOMEM;

	rc = register_rpmsg_driver(&qcom_smd_qrtr_driver);
	if (rc)
		destroy_workqueue(qrtr_smd_wq);
	return rc;
}
module_init(qcom_smd_qrtr_init);

static void __exit qcom_smd_qrtr_exit(void)
{
	unregister_rpmsg_driver(&qcom_smd_qrtr_driver);
	destroy_workqueue(qrtr_smd_wq);
}
module_exit(qcom_smd_qrtr_exit);

MODULE_ALIAS("rpmsg:IPCRTR");
MODULE_DESCRIPTION("Qualcomm IPC-Router SMD interface driver");
MODULE_LICENSE("GPL v2");
