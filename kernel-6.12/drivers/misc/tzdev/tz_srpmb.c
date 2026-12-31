// SPDX-License-Identifier: GPL-2.0

#include <linux/arm-smccc.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/slab.h>
#if IS_BUILTIN(CONFIG_RPMB)
#include <linux/rpmb.h>
#else
#include <linux/unaligned.h>
#include <scsi/scsi_cmnd.h>
#include <scsi/scsi_device.h>
#include <scsi/scsi_host.h>
#include <scsi/scsi_proto.h>
#define UFS_UPIU_RPMB_WLUN	0xc144
#define UFS_SECU_PROT_RPMB	0xec
#define UFS_SECU_PROT_SPEC_RPMB	0x0001
#define RPMB_RESULT_READ	0x5
struct rpmb_frame {
	u8     stuff[196];
	u8     key_mac[32];
	u8     data[256];
	u8     nonce[16];
	__be32 write_counter;
	__be16 addr;
	__be16 block_count;
	__be16 result;
	__be16 req_resp;
};
#endif

#include "tz_iwsock.h"

#define SMC_SRPMB_WSM		0x82003811
#define RPMB_SOCKET_NAME	"rpmb_socket"
#define RPMB_REQUEST_MAGIC	0x44444444
#define RPMB_REPLY_MAGIC	0x66666666

#define GET_WRITE_COUNTER	1
#define WRITE_DATA		2
#define READ_DATA		3
#define RPMB_PACKET_SIZE	512
#define RPMB_BUF_MAX_SIZE	(32 * 1024)

#define WRITE_COUTNER_DATA_LEN_ERROR		0x601
#define WRITE_COUTNER_SECURITY_OUT_ERROR	0x602
#define WRITE_DATA_LEN_ERROR			0x604
#define WRITE_DATA_SECURITY_OUT_ERROR		0x605
#define READ_LEN_ERROR				0x608
#define READ_DATA_SECURITY_OUT_ERROR		0x609
#define RPMB_PASSED				0xBABA

struct srpmb_req {
	u32 cmd;
	volatile u32 status_flag;
	u32 type;
	u32 data_len;
	u32 inlen;
	u32 outlen;
	u8 rpmb_data[];
};

struct tz_srpmb {
	struct device *dev;
	struct srpmb_req *req;
	dma_addr_t wsm_phys;
	size_t wsm_size;
	u8 *resp;
	struct wakeup_source *ws;
	struct task_struct *thread;
#if IS_BUILTIN(CONFIG_RPMB)
	struct rpmb_dev *rdev;
	struct completion rdev_ready;
	struct class_interface intf;
#else
	struct scsi_device *sdev;
#endif
};

static struct tz_srpmb *tz_srpmb;

#if IS_BUILTIN(CONFIG_RPMB)
static int tz_srpmb_add_rdev(struct device *dev)
{
	struct rpmb_dev *rdev = to_rpmb_dev(dev);

	if (rdev->descr.type != RPMB_TYPE_UFS || tz_srpmb->rdev)
		return 0;

	tz_srpmb->rdev = rpmb_dev_get(rdev);
	complete_all(&tz_srpmb->rdev_ready);
	dev_info(tz_srpmb->dev, "using %s\n", dev_name(dev));
	return 0;
}

static void tz_srpmb_remove_rdev(struct device *dev)
{
	struct rpmb_dev *rdev = to_rpmb_dev(dev);

	if (tz_srpmb->rdev != rdev)
		return;
	tz_srpmb->rdev = NULL;
	rpmb_dev_put(rdev);
}
#else
static struct scsi_device *tz_srpmb_find_ufs_wlun(void)
{
	struct Scsi_Host *shost;
	struct scsi_device *sdev, *found = NULL;
	int h;

	for (h = 0; h < 4 && !found; h++) {
		shost = scsi_host_lookup(h);
		if (!shost)
			continue;
		shost_for_each_device(sdev, shost) {
			if (sdev->lun == UFS_UPIU_RPMB_WLUN) {
				if (!scsi_device_get(sdev))
					found = sdev;
				scsi_device_put(sdev);
				break;
			}
		}
		scsi_host_put(shost);
	}
	return found;
}

static int tz_srpmb_scsi_cmd(struct scsi_device *sdev, bool out, u8 *buf,
			     unsigned int len)
{
	u8 cdb[12] = {
		out ? SECURITY_PROTOCOL_OUT : SECURITY_PROTOCOL_IN,
		UFS_SECU_PROT_RPMB,
		UFS_SECU_PROT_SPEC_RPMB >> 8, UFS_SECU_PROT_SPEC_RPMB & 0xff,
	};
	struct scsi_sense_hdr sshdr;
	const struct scsi_exec_args args = { .sshdr = &sshdr };
	int ret, i;

	put_unaligned_be32(len, &cdb[6]);

	for (i = 0; i < 3; i++) {
		ret = scsi_execute_cmd(sdev, cdb,
				       out ? REQ_OP_DRV_OUT : REQ_OP_DRV_IN,
				       buf, len, 30 * HZ, 0, &args);
		if (ret > 0 && scsi_sense_valid(&sshdr) &&
		    sshdr.sense_key == UNIT_ATTENTION)
			continue;
		break;
	}
	if (ret > 0)
		return -EIO;
	return ret;
}

static int tz_srpmb_scsi_route(struct scsi_device *sdev, u8 *req,
			       unsigned int req_len, u8 *resp,
			       unsigned int resp_len, bool write)
{
	u8 *buf;
	int ret;

	buf = kmalloc(max(req_len, resp_len), GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	memcpy(buf, req, req_len);
	ret = tz_srpmb_scsi_cmd(sdev, true, buf, req_len);
	if (ret)
		goto out;

	if (write) {
		struct rpmb_frame *result = (struct rpmb_frame *)buf;

		memset(result, 0, RPMB_PACKET_SIZE);
		result->req_resp = cpu_to_be16(RPMB_RESULT_READ);
		ret = tz_srpmb_scsi_cmd(sdev, true, buf, RPMB_PACKET_SIZE);
		if (ret)
			goto out;
	}

	ret = tz_srpmb_scsi_cmd(sdev, false, buf, resp_len);
	if (!ret)
		memcpy(resp, buf, resp_len);
out:
	kfree(buf);
	return ret;
}
#endif

static void tz_srpmb_handle(struct tz_srpmb *ctx)
{
	struct srpmb_req *req = ctx->req;
	unsigned int len = req->data_len, req_len, resp_len;
	u32 len_err, io_err;
	int ret;

	switch (req->type) {
	case GET_WRITE_COUNTER:
		len_err = WRITE_COUTNER_DATA_LEN_ERROR;
		io_err = WRITE_COUTNER_SECURITY_OUT_ERROR;
		if (len != RPMB_PACKET_SIZE)
			goto bad_len;
		req_len = resp_len = RPMB_PACKET_SIZE;
		break;
	case WRITE_DATA:
		len_err = WRITE_DATA_LEN_ERROR;
		io_err = WRITE_DATA_SECURITY_OUT_ERROR;
		if (len < RPMB_PACKET_SIZE || len > RPMB_PACKET_SIZE * 64)
			goto bad_len;
		req_len = len;
		resp_len = RPMB_PACKET_SIZE;
		break;
	default:
		len_err = READ_LEN_ERROR;
		io_err = READ_DATA_SECURITY_OUT_ERROR;
		if (len < RPMB_PACKET_SIZE || len > RPMB_PACKET_SIZE * 64)
			goto bad_len;
		req_len = RPMB_PACKET_SIZE;
		resp_len = len;
		break;
	}

	__pm_stay_awake(ctx->ws);
#if IS_BUILTIN(CONFIG_RPMB)
	ret = ctx->rdev ? rpmb_route_frames(ctx->rdev, req->rpmb_data, req_len,
					    ctx->resp, resp_len) : -ENODEV;
#else
	if (!ctx->sdev)
		ctx->sdev = tz_srpmb_find_ufs_wlun();
	ret = ctx->sdev ? tz_srpmb_scsi_route(ctx->sdev, req->rpmb_data, req_len,
					      ctx->resp, resp_len,
					      req->type == WRITE_DATA) : -ENODEV;
#endif
	if (ret) {
		dev_err(ctx->dev, "request %u (%u bytes) failed: %d\n",
			req->type, len, ret);
		req->status_flag = io_err;
	} else {
		memset(req->rpmb_data, 0, len);
		memcpy(req->rpmb_data, ctx->resp, resp_len);
		req->status_flag = RPMB_PASSED;
	}
	__pm_relax(ctx->ws);
	return;

bad_len:
	dev_err(ctx->dev, "request %u with invalid length %u\n", req->type, len);
	req->status_flag = len_err;
}

static int tz_srpmb_thread(void *data)
{
	struct tz_srpmb *ctx = data;
	struct sock_desc *listen, *conn;
	u32 magic;
	ssize_t len;
	int ret = 0;

	listen = tz_iwsock_socket(1);
	if (IS_ERR(listen))
		return PTR_ERR(listen);

	ret = tz_iwsock_listen(listen, RPMB_SOCKET_NAME);
	if (ret) {
		tz_iwsock_release(listen);
		return ret;
	}

	conn = tz_iwsock_accept(listen);
	tz_iwsock_release(listen);
	if (IS_ERR(conn))
		return PTR_ERR(conn);
	dev_info(ctx->dev, "TEEGRIS connected\n");

#if IS_BUILTIN(CONFIG_RPMB)
	if (!wait_for_completion_timeout(&ctx->rdev_ready, 30 * HZ))
		dev_err(ctx->dev, "no UFS RPMB device, requests will fail\n");
#else
	if (!ctx->sdev)
		ctx->sdev = tz_srpmb_find_ufs_wlun();
	if (ctx->sdev)
		dev_info(ctx->dev, "using %s (direct SCSI)\n",
			 dev_name(&ctx->sdev->sdev_gendev));
	else
		dev_err(ctx->dev, "no UFS RPMB W-LUN found\n");
#endif

	while (!kthread_should_stop()) {
		len = tz_iwsock_read(conn, &magic, sizeof(magic), 0);
		if (len != sizeof(magic)) {
			dev_err(ctx->dev, "connection lost: %zd\n", len);
			ret = len < 0 ? len : -ECONNRESET;
			break;
		}
		if (magic != RPMB_REQUEST_MAGIC) {
			dev_err(ctx->dev, "invalid request magic %#x\n", magic);
			continue;
		}

		if (ctx->req->type != GET_WRITE_COUNTER &&
		    ctx->req->type != WRITE_DATA &&
		    ctx->req->type != READ_DATA) {
			dev_err(ctx->dev, "unsupported request %u\n", ctx->req->type);
			continue;
		}

		tz_srpmb_handle(ctx);

		magic = RPMB_REPLY_MAGIC;
		len = tz_iwsock_write(conn, &magic, sizeof(magic), 0);
		if (len != sizeof(magic))
			dev_err(ctx->dev, "failed to send reply: %zd\n", len);
	}

	tz_iwsock_release(conn);
	return ret;
}

static irqreturn_t tz_srpmb_irq(int irq, void *data)
{
	return IRQ_HANDLED;
}

static int tz_srpmb_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct arm_smccc_res res;
	struct tz_srpmb *ctx;
	int irq, ret;

	ctx = devm_kzalloc(dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	ctx->dev = dev;
#if IS_BUILTIN(CONFIG_RPMB)
	init_completion(&ctx->rdev_ready);
#endif

	ctx->resp = devm_kmalloc(dev, RPMB_BUF_MAX_SIZE, GFP_KERNEL);
	if (!ctx->resp)
		return -ENOMEM;

	ctx->wsm_size = sizeof(*ctx->req) + RPMB_BUF_MAX_SIZE;
	ctx->req = dmam_alloc_coherent(dev, ctx->wsm_size, &ctx->wsm_phys,
				       GFP_KERNEL);
	if (!ctx->req)
		return -ENOMEM;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	ret = devm_request_irq(dev, irq, tz_srpmb_irq, 0, dev_name(dev), ctx);
	if (ret)
		return ret;

	ctx->ws = wakeup_source_register(dev, "srpmb");
	if (!ctx->ws)
		return -ENOMEM;

	arm_smccc_smc(SMC_SRPMB_WSM, ctx->wsm_phys,
		      irqd_to_hwirq(irq_get_irq_data(irq)), 0, 0, 0, 0, 0, &res);
	if (res.a0) {
		dev_err(dev, "SMC_SRPMB_WSM failed: %ld\n", (long)res.a0);
		ret = -EIO;
		goto err_ws;
	}

	tz_srpmb = ctx;
#if IS_BUILTIN(CONFIG_RPMB)
	ctx->intf.add_dev = tz_srpmb_add_rdev;
	ctx->intf.remove_dev = tz_srpmb_remove_rdev;
	ret = rpmb_interface_register(&ctx->intf);
	if (ret)
		goto err_ws;
#endif

	ctx->thread = kthread_run(tz_srpmb_thread, ctx, "tz_srpmb");
	if (IS_ERR(ctx->thread)) {
		ret = PTR_ERR(ctx->thread);
		goto err_intf;
	}

	platform_set_drvdata(pdev, ctx);
	dev_info(dev, "shared memory at %pad published\n", &ctx->wsm_phys);
	return 0;

err_intf:
#if IS_BUILTIN(CONFIG_RPMB)
	rpmb_interface_unregister(&ctx->intf);
#endif
err_ws:
	tz_srpmb = NULL;
	wakeup_source_unregister(ctx->ws);
	return ret;
}

static void tz_srpmb_remove(struct platform_device *pdev)
{
	struct tz_srpmb *ctx = platform_get_drvdata(pdev);

	kthread_stop(ctx->thread);
#if IS_BUILTIN(CONFIG_RPMB)
	rpmb_interface_unregister(&ctx->intf);
#else
	if (ctx->sdev)
		scsi_device_put(ctx->sdev);
#endif
	wakeup_source_unregister(ctx->ws);
	tz_srpmb = NULL;
}

static const struct of_device_id tz_srpmb_of_match[] = {
	{ .compatible = "samsung,ufs-srpmb" },
	{ }
};
MODULE_DEVICE_TABLE(of, tz_srpmb_of_match);

struct platform_driver tz_srpmb_driver = {
	.probe = tz_srpmb_probe,
	.remove = tz_srpmb_remove,
	.driver = {
		.name = "tz-srpmb",
		.of_match_table = tz_srpmb_of_match,
	},
};
#ifndef MODULE
module_platform_driver(tz_srpmb_driver);
#endif

MODULE_DESCRIPTION("TEEGRIS secure RPMB bridge over rpmb-core");
MODULE_LICENSE("GPL");
