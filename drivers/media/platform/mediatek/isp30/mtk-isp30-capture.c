// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek ISP 3.0 raw camera capture: the sensor interface (SENINF) and the
 * capture engines (CAMSV) of the MT6765
 *
 * Each D-PHY port has a SENINF input with a CSI-2 receiver. A mux with a FIFO
 * takes the pixels of an input to a camera output, and a CAMSV writes them to
 * memory. The hardware can route any input to any engine; this driver gives
 * each port its own mux and engine, so that all the sensors can stream at the
 * same time:
 *
 *   sensor -> D-PHY -> SENINF input -> mux n -> camera output n + 2 -> CAMSV n
 *
 * The register names follow the drivers of the MT8183 and MT8365, which have
 * the same sensor interface.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/units.h>
#include <media/media-device.h>
#include <media/v4l2-async.h>
#include <media/v4l2-common.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mc.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-dma-contig.h>

/* SENINF, common registers */
#define SENINF_TOP_CTRL				0x0000
#define  SENINF_TOP_PCLK_EN			GENMASK(11, 10)
#define SENINF_TOP_MUX_CTRL			0x0008
#define SENINF_TOP_CAM_MUX_CTRL			0x0010
#define  SENINF_TOP_MUX_FIELD(n)		(0xf << (4 * (n)))
#define SENINF_TOP_PHY_CTL(port)		(0x001c + 4 * (port))
#define  SENINF_TOP_PHY_2D1C			BIT(0)
#define  SENINF_TOP_PHY_CK_SEL_1		GENMASK(10, 8)
#define  SENINF_TOP_PHY_CK_SEL_2		GENMASK(13, 12)
#define  SENINF_TOP_PHY_LANE_MUX_EN		BIT(31)

/* SENINF, one block per input */
#define SENINF_CTRL				0x0200
#define  SENINF_CTRL_EN				BIT(0)
#define  SENINF_CTRL_CSI2_SW_RST		BIT(7)
#define SENINF_CTRL_EXT				0x0204
#define  SENINF_CTRL_EXT_CSI2_IP_EN		BIT(6)
#define SENINF_TG1_SEN_CK			0x0604
#define SENINF_RX_CON24				0x0824
#define  SENINF_RX_CON24_LANE_MUX(n)		(0x3 << (24 + 2 * (n)))
#define SENINF_CSI2_CTL				0x0a00
#define  SENINF_CSI2_CTL_DATA_LANES		GENMASK(3, 0)
#define  SENINF_CSI2_CTL_CLOCK_LANE		BIT(4)
#define  SENINF_CSI2_CTL_HSRX_DET_EN		BIT(7)
#define  SENINF_CSI2_CTL_ED_SEL			BIT(16)
#define  SENINF_CSI2_CTL_HS_TRAIL_EN		BIT(25)
#define  SENINF_CSI2_CTL_CLOCK_HS_OPTION	BIT(27)
#define SENINF_CSI2_LNRD_TIMING			0x0a08
#define  SENINF_CSI2_LNRD_TIMING_SETTLE		GENMASK(15, 8)
#define SENINF_CSI2_DPCM			0x0a0c
#define  SENINF_CSI2_DPCM_DI_30_EN		BIT(7)
#define SENINF_CSI2_SPARE0			0x0a20
#define SENINF_CSI2_HS_TRAIL			0x0a40
#define  SENINF_CSI2_HS_TRAIL_PARAMETER		GENMASK(7, 0)
#define SENINF_CSI2_RESYNC_MERGE_CTL		0x0a74
#define  SENINF_CSI2_RESYNC_CPHY_CNT		GENMASK(2, 0)
#define  SENINF_CSI2_RESYNC_BYPASS		BIT(10)
#define  SENINF_CSI2_RESYNC_CDPHY_SEL		BIT(11)
#define SENINF_CSI2_MODE			0x0ae8
#define  SENINF_CSI2_MODE_MASK			GENMASK(10, 0)
#define SENINF_CSI2_DPHY_SYNC			0x0b20
#define  SENINF_CSI2_DPHY_SYNC_PATTERN		0x001dff00

/* SENINF, one block per mux */
#define SENINF_MUX_CTRL				0x0d00
#define  SENINF_MUX_CTRL_SW_RST			GENMASK(1, 0)
#define  SENINF_MUX_CTRL_HSYNC_MASK		BIT(7)
#define  SENINF_MUX_CTRL_SRC_SEL		GENMASK(15, 12)
#define  SENINF_MUX_CTRL_SRC_SEL_MIPI		8
#define  SENINF_MUX_CTRL_FIFO_PUSH_EN		GENMASK(21, 16)
#define  SENINF_MUX_CTRL_FIFO_FLUSH_EN		GENMASK(27, 22)
#define  SENINF_MUX_CTRL_FIFO_FULL_WR_EN	GENMASK(29, 28)
#define  SENINF_MUX_CTRL_EN			BIT(31)
#define SENINF_MUX_SPARE			0x0d2c
#define  SENINF_MUX_SPARE_FIFO_FULL_SEL		BIT(13)
#define  SENINF_MUX_SPARE_MAGIC			GENMASK(19, 18)
#define SENINF_MUX_CTRL_EXT			0x0d3c
#define  SENINF_MUX_CTRL_EXT_NORMAL		1

/* CAMSV */
#define CAMSV_MODULE_EN				0x0010
#define  CAMSV_MODULE_EN_TG			BIT(0)
#define  CAMSV_MODULE_EN_PAK			BIT(2)
#define  CAMSV_MODULE_EN_IMGO			BIT(4)
#define  CAMSV_MODULE_EN_DB			BIT(30)
#define CAMSV_FMT_SEL				0x0014
#define  CAMSV_FMT_SEL_RAW10			1
#define CAMSV_INT_EN				0x0018
#define CAMSV_INT_STATUS			0x001c
#define  CAMSV_INT_SOF				BIT(7)
#define  CAMSV_INT_PASS1_DONE			BIT(10)
#define  CAMSV_INT_IMGO_ERR			BIT(16)
#define CAMSV_SW_CTL				0x0020
#define  CAMSV_SW_CTL_IMGO_RST_TRIG		BIT(0)
#define  CAMSV_SW_CTL_IMGO_RST_ST		BIT(1)
#define  CAMSV_SW_CTL_SW_RST			BIT(2)
#define CAMSV_CLK_EN				0x0030
#define  CAMSV_CLK_EN_TG			BIT(0)
#define  CAMSV_CLK_EN_PAK			BIT(2)
#define  CAMSV_CLK_EN_DMA			BIT(15)
#define CAMSV_PAK				0x004c
#define  CAMSV_PAK_UNPACKED_10			5	/* bits 9 to 0 */
#define  CAMSV_PAK_UNPACKED_14			7	/* bits 13 to 4 */
#define CAMSV_IMGO_BASE_ADDR			0x0220
#define CAMSV_IMGO_OFST_ADDR			0x0228
#define CAMSV_IMGO_XSIZE			0x0230
#define CAMSV_IMGO_YSIZE			0x0234
#define CAMSV_IMGO_STRIDE			0x0238
#define  CAMSV_IMGO_STRIDE_BUS_SIZE_16		BIT(16)
#define CAMSV_IMGO_CON				0x023c
#define  CAMSV_IMGO_CON_BURST_FIFO		0x80000080
#define CAMSV_IMGO_ERR_STAT			0x0444
#define CAMSV_TG_SEN_MODE			0x0500
#define  CAMSV_TG_SEN_MODE_CMOS_EN		BIT(0)
#define CAMSV_TG_VF_CON				0x0504
#define  CAMSV_TG_VF_CON_VFDATA_EN		BIT(0)
#define CAMSV_TG_SEN_GRAB_PXL			0x0508
#define CAMSV_TG_SEN_GRAB_LIN			0x050c
#define CAMSV_TG_PATH_CFG			0x0510
#define  CAMSV_TG_PATH_CFG_YUV_U2S_DIS		BIT(12)

/* SMI larb, the memory ports of the CAMSVs */
#define SMI_LARB_NONSEC_CON(port)		(0x380 + 4 * (port))
#define  SMI_LARB_MMU_EN			BIT(0)
#define SMI_LARB_PORT_CAMSV_1_2			12
#define SMI_LARB_PORT_CAMSV_3_4			13

#define ISP30_BLOCK_SIZE			0x1000
#define ISP30_NUM_PIPES				3
#define ISP30_CAM_MUX_FIRST			2
#define ISP30_CLOCK_LANE			2
#define ISP30_MAX_LANES				4
#define ISP30_SETTLE_NS				85

#define ISP30_MIN_WIDTH				80
#define ISP30_MIN_HEIGHT			60
#define ISP30_MAX_WIDTH				5376
#define ISP30_MAX_HEIGHT			4032
#define ISP30_DEF_WIDTH				1920
#define ISP30_DEF_HEIGHT			1080

/* braun, the camera service of Denial, knows the graph by this name */
#define ISP30_MEDIA_DRIVER_NAME			"mtk-seninf"

enum isp30_pad {
	ISP30_PAD_SINK,
	ISP30_PAD_SOURCE,
	ISP30_NUM_PADS,
};

struct isp30_format {
	u32 fourcc;
	u32 code;
	u32 pak;
};

struct isp30_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

/* A D-PHY port with its SENINF input, its mux and its CAMSV */
struct isp30_pipe {
	struct isp30 *isp;
	unsigned int index;
	void __iomem *input;
	void __iomem *mux;
	void __iomem *camsv;
	int irq;

	struct phy *phy;
	struct v4l2_mbus_config_mipi_csi2 bus;

	struct device_link *link;
	struct media_pad *source;	/* of the sensor */

	struct v4l2_subdev seninf_sd;
	struct media_pad seninf_pads[ISP30_NUM_PADS];
	struct v4l2_subdev camsv_sd;
	struct media_pad camsv_pads[ISP30_NUM_PADS];

	struct video_device vdev;
	struct media_pad vdev_pad;
	struct vb2_queue queue;
	struct mutex lock;		/* the video device and its queue */
	struct v4l2_pix_format_mplane pix;
	const struct isp30_format *format;
	struct media_pipeline pipeline;

	spinlock_t buffers_lock;	/* buffers, current_buffer, sequence */
	struct list_head buffers;
	struct isp30_buffer *current_buffer;
	unsigned int sequence;
	bool streaming;
	bool fast;			/* it holds the faster MM clock */
};

/* On while a sensor streams */
static const char * const isp30_clocks[] = {
	"seninf", "mm", "seninf-cg", "camtg", "camsv1", "camsv2", "camsv3",
};

struct isp30 {
	struct device *dev;
	void __iomem *seninf;
	void __iomem *larb;
	struct clk_bulk_data clks[ARRAY_SIZE(isp30_clocks)];
	struct clk *clk_seninf;
	struct clk *clk_mm;
	struct clk *clk_mm_fast;	/* parent for clk_mm */

	struct mutex lock;		/* the shared registers, the MM clock */
	unsigned int fast_users;
	struct clk *mm_parent;

	struct media_device mdev;
	struct v4l2_device v4l2_dev;
	struct v4l2_async_notifier notifier;
	struct isp30_pipe pipes[ISP30_NUM_PIPES];
};

struct isp30_async_connection {
	struct v4l2_async_connection asc;
	struct isp30_pipe *pipe;
};

/* The SENINF input of each D-PHY port; inputs 1 and 3 are for split ports */
static const u8 isp30_port_to_input[ISP30_NUM_PIPES] = { 0, 2, 4 };

/* The formats that applications choose from; the first is the default */
static const struct isp30_format isp30_formats[] = {
	{ V4L2_PIX_FMT_SBGGR10, MEDIA_BUS_FMT_SBGGR10_1X10, CAMSV_PAK_UNPACKED_10 },
	{ V4L2_PIX_FMT_SGBRG10, MEDIA_BUS_FMT_SGBRG10_1X10, CAMSV_PAK_UNPACKED_10 },
	{ V4L2_PIX_FMT_SGRBG10, MEDIA_BUS_FMT_SGRBG10_1X10, CAMSV_PAK_UNPACKED_10 },
	{ V4L2_PIX_FMT_SRGGB10, MEDIA_BUS_FMT_SRGGB10_1X10, CAMSV_PAK_UNPACKED_10 },
	{ V4L2_PIX_FMT_SBGGR14, MEDIA_BUS_FMT_SBGGR10_1X10, CAMSV_PAK_UNPACKED_14 },
	{ V4L2_PIX_FMT_SGBRG14, MEDIA_BUS_FMT_SGBRG10_1X10, CAMSV_PAK_UNPACKED_14 },
	{ V4L2_PIX_FMT_SGRBG14, MEDIA_BUS_FMT_SGRBG10_1X10, CAMSV_PAK_UNPACKED_14 },
	{ V4L2_PIX_FMT_SRGGB14, MEDIA_BUS_FMT_SRGGB10_1X10, CAMSV_PAK_UNPACKED_14 },
};

/* The first ones carry each media bus code once */
#define ISP30_NUM_CODES		4

static const struct isp30_format *isp30_find_fourcc(u32 fourcc)
{
	for (unsigned int i = 0; i < ARRAY_SIZE(isp30_formats); i++)
		if (isp30_formats[i].fourcc == fourcc)
			return &isp30_formats[i];

	return NULL;
}

static bool isp30_code_supported(u32 code)
{
	for (unsigned int i = 0; i < ISP30_NUM_CODES; i++)
		if (isp30_formats[i].code == code)
			return true;

	return false;
}

static struct isp30_buffer *to_isp30_buffer(struct vb2_buffer *vb)
{
	return container_of(to_vb2_v4l2_buffer(vb), struct isp30_buffer, vb);
}

static void isp30_update(void __iomem *reg, u32 mask, u32 value)
{
	writel((readl(reg) & ~mask) | (value & mask), reg);
}

/* ---- Hardware ---- */

static int isp30_seninf_start(struct isp30_pipe *pipe)
{
	struct isp30 *isp = pipe->isp;
	void __iomem *input = pipe->input;
	void __iomem *mux = pipe->mux;
	unsigned int lanes = pipe->bus.num_data_lanes;
	unsigned int n = pipe->index;
	u32 value, settle;
	int ret;

	ret = phy_power_on(pipe->phy);
	if (ret)
		return ret;

	mutex_lock(&isp->lock);
	/* After reset the muxes are in a low power mode and pass nothing */
	writel(SENINF_TOP_PCLK_EN, isp->seninf + SENINF_TOP_CTRL);
	isp30_update(isp->seninf + SENINF_TOP_PHY_CTL(n),
		     SENINF_TOP_PHY_2D1C | SENINF_TOP_PHY_CK_SEL_1 |
		     SENINF_TOP_PHY_CK_SEL_2 | SENINF_TOP_PHY_LANE_MUX_EN,
		     FIELD_PREP(SENINF_TOP_PHY_CK_SEL_1, ISP30_CLOCK_LANE) |
		     FIELD_PREP(SENINF_TOP_PHY_CK_SEL_2, 2) |
		     SENINF_TOP_PHY_LANE_MUX_EN);
	isp30_update(isp->seninf + SENINF_TOP_MUX_CTRL, SENINF_TOP_MUX_FIELD(n),
		     isp30_port_to_input[n] << (4 * n));
	isp30_update(isp->seninf + SENINF_TOP_CAM_MUX_CTRL,
		     SENINF_TOP_MUX_FIELD(ISP30_CAM_MUX_FIRST + n),
		     n << (4 * (ISP30_CAM_MUX_FIRST + n)));
	mutex_unlock(&isp->lock);

	/* The lane mux counts the data lanes only */
	for (unsigned int i = 0; i < lanes; i++) {
		unsigned int lane = pipe->bus.data_lanes[i];

		if (lane > ISP30_CLOCK_LANE)
			lane--;
		isp30_update(input + SENINF_RX_CON24, SENINF_RX_CON24_LANE_MUX(i),
			     lane << (24 + 2 * i));
	}

	writel(1, input + SENINF_TG1_SEN_CK);
	writel(SENINF_CTRL_EN, input + SENINF_CTRL);
	writel(SENINF_CTRL_EXT_CSI2_IP_EN, input + SENINF_CTRL_EXT);
	writel(SENINF_CSI2_DPCM_DI_30_EN, input + SENINF_CSI2_DPCM);

	settle = DIV_ROUND_UP(clk_get_rate(isp->clk_seninf) / HZ_PER_KHZ *
			      ISP30_SETTLE_NS, USEC_PER_SEC);
	isp30_update(input + SENINF_CSI2_LNRD_TIMING, SENINF_CSI2_LNRD_TIMING_SETTLE,
		     FIELD_PREP(SENINF_CSI2_LNRD_TIMING_SETTLE, settle));
	isp30_update(input + SENINF_CSI2_CTL,
		     SENINF_CSI2_CTL_DATA_LANES | SENINF_CSI2_CTL_CLOCK_LANE |
		     SENINF_CSI2_CTL_HSRX_DET_EN | SENINF_CSI2_CTL_ED_SEL |
		     SENINF_CSI2_CTL_HS_TRAIL_EN | SENINF_CSI2_CTL_CLOCK_HS_OPTION,
		     GENMASK(lanes - 1, 0) | SENINF_CSI2_CTL_CLOCK_LANE |
		     SENINF_CSI2_CTL_ED_SEL | SENINF_CSI2_CTL_HS_TRAIL_EN);
	isp30_update(input + SENINF_CSI2_RESYNC_MERGE_CTL,
		     SENINF_CSI2_RESYNC_CPHY_CNT | SENINF_CSI2_RESYNC_BYPASS |
		     SENINF_CSI2_RESYNC_CDPHY_SEL,
		     FIELD_PREP(SENINF_CSI2_RESYNC_CPHY_CNT, 3));
	isp30_update(input + SENINF_CSI2_MODE, SENINF_CSI2_MODE_MASK, 0);
	writel(SENINF_CSI2_DPHY_SYNC_PATTERN, input + SENINF_CSI2_DPHY_SYNC);
	isp30_update(input + SENINF_CSI2_HS_TRAIL, SENINF_CSI2_HS_TRAIL_PARAMETER,
		     FIELD_PREP(SENINF_CSI2_HS_TRAIL_PARAMETER, 8));
	writel(0xfffffffe, input + SENINF_CSI2_SPARE0);

	/* The receiver takes its settings on reset */
	isp30_update(input + SENINF_CTRL, SENINF_CTRL_CSI2_SW_RST, SENINF_CTRL_CSI2_SW_RST);
	udelay(1);
	isp30_update(input + SENINF_CTRL, SENINF_CTRL_CSI2_SW_RST, 0);

	writel(SENINF_MUX_CTRL_EXT_NORMAL, mux + SENINF_MUX_CTRL_EXT);
	value = SENINF_MUX_CTRL_EN | SENINF_MUX_CTRL_HSYNC_MASK |
		FIELD_PREP(SENINF_MUX_CTRL_SRC_SEL, SENINF_MUX_CTRL_SRC_SEL_MIPI) |
		FIELD_PREP(SENINF_MUX_CTRL_FIFO_PUSH_EN, 0x1f) |
		FIELD_PREP(SENINF_MUX_CTRL_FIFO_FLUSH_EN, 0x1b) |
		FIELD_PREP(SENINF_MUX_CTRL_FIFO_FULL_WR_EN, 2);
	writel(value | SENINF_MUX_CTRL_SW_RST, mux + SENINF_MUX_CTRL);
	writel(value, mux + SENINF_MUX_CTRL);
	writel(SENINF_MUX_SPARE_FIFO_FULL_SEL | SENINF_MUX_SPARE_MAGIC,
	       mux + SENINF_MUX_SPARE);

	return 0;
}

static void isp30_seninf_stop(struct isp30_pipe *pipe)
{
	isp30_update(pipe->mux + SENINF_MUX_CTRL, SENINF_MUX_CTRL_EN, 0);
	isp30_update(pipe->input + SENINF_CSI2_CTL,
		     SENINF_CSI2_CTL_DATA_LANES | SENINF_CSI2_CTL_CLOCK_LANE, 0);
	writel(0, pipe->input + SENINF_CTRL);
	phy_power_off(pipe->phy);
}

static void isp30_camsv_set_buffer(struct isp30_pipe *pipe, struct isp30_buffer *buffer)
{
	pipe->current_buffer = buffer;
	writel(vb2_dma_contig_plane_dma_addr(&buffer->vb.vb2_buf, 0),
	       pipe->camsv + CAMSV_IMGO_BASE_ADDR);
}

static struct isp30_buffer *isp30_next_buffer(struct isp30_pipe *pipe)
{
	struct isp30_buffer *buffer;

	lockdep_assert_held(&pipe->buffers_lock);

	buffer = list_first_entry_or_null(&pipe->buffers, struct isp30_buffer, list);
	if (buffer)
		list_del(&buffer->list);

	return buffer;
}

static int isp30_camsv_reset(struct isp30_pipe *pipe)
{
	void __iomem *camsv = pipe->camsv;
	u32 value;
	int ret;

	writel(CAMSV_SW_CTL_SW_RST, camsv + CAMSV_SW_CTL);
	writel(0, camsv + CAMSV_SW_CTL);
	writel(CAMSV_SW_CTL_IMGO_RST_TRIG, camsv + CAMSV_SW_CTL);
	ret = readl_poll_timeout(camsv + CAMSV_SW_CTL, value,
				 value & CAMSV_SW_CTL_IMGO_RST_ST, 10, 10000);
	writel(0, camsv + CAMSV_SW_CTL);

	return ret;
}

static int isp30_camsv_start(struct isp30_pipe *pipe)
{
	const struct v4l2_pix_format_mplane *pix = &pipe->pix;
	u32 stride = pix->plane_fmt[0].bytesperline;
	void __iomem *camsv = pipe->camsv;
	u32 module_en;
	int ret;

	ret = isp30_camsv_reset(pipe);
	if (ret) {
		dev_err(pipe->isp->dev, "CAMSV%u does not reset\n", pipe->index + 1);
		return ret;
	}

	writel(0, camsv + CAMSV_TG_SEN_MODE);
	writel(pix->width << 16, camsv + CAMSV_TG_SEN_GRAB_PXL);
	writel(pix->height << 16, camsv + CAMSV_TG_SEN_GRAB_LIN);
	writel(CAMSV_TG_PATH_CFG_YUV_U2S_DIS, camsv + CAMSV_TG_PATH_CFG);

	module_en = CAMSV_MODULE_EN_DB | CAMSV_MODULE_EN_TG | CAMSV_MODULE_EN_PAK;
	writel(module_en, camsv + CAMSV_MODULE_EN);
	writel(CAMSV_FMT_SEL_RAW10, camsv + CAMSV_FMT_SEL);
	writel(pipe->format->pak, camsv + CAMSV_PAK);

	writel(0, camsv + CAMSV_IMGO_OFST_ADDR);
	writel(pix->width * 2 - 1, camsv + CAMSV_IMGO_XSIZE);
	writel(pix->height - 1, camsv + CAMSV_IMGO_YSIZE);
	writel(CAMSV_IMGO_STRIDE_BUS_SIZE_16 | stride, camsv + CAMSV_IMGO_STRIDE);
	writel(CAMSV_IMGO_CON_BURST_FIFO, camsv + CAMSV_IMGO_CON);

	scoped_guard(spinlock_irq, &pipe->buffers_lock)
		isp30_camsv_set_buffer(pipe, isp30_next_buffer(pipe));

	readl(camsv + CAMSV_INT_STATUS);
	writel(CAMSV_INT_SOF | CAMSV_INT_PASS1_DONE, camsv + CAMSV_INT_EN);
	writel(CAMSV_CLK_EN_TG | CAMSV_CLK_EN_PAK | CAMSV_CLK_EN_DMA, camsv + CAMSV_CLK_EN);
	writel(CAMSV_TG_SEN_MODE_CMOS_EN, camsv + CAMSV_TG_SEN_MODE);
	writel(module_en | CAMSV_MODULE_EN_IMGO, camsv + CAMSV_MODULE_EN);
	writel(CAMSV_TG_VF_CON_VFDATA_EN, camsv + CAMSV_TG_VF_CON);

	return 0;
}

static void isp30_camsv_stop(struct isp30_pipe *pipe)
{
	void __iomem *camsv = pipe->camsv;

	writel(0, camsv + CAMSV_INT_EN);
	synchronize_irq(pipe->irq);
	writel(0, camsv + CAMSV_TG_VF_CON);
	writel(0, camsv + CAMSV_TG_SEN_MODE);
	isp30_update(camsv + CAMSV_MODULE_EN, CAMSV_MODULE_EN_IMGO, 0);
	if (isp30_camsv_reset(pipe))
		dev_warn(pipe->isp->dev, "CAMSV%u does not reset\n", pipe->index + 1);
}

static irqreturn_t isp30_irq(int irq, void *data)
{
	struct isp30_pipe *pipe = data;
	u32 status = readl(pipe->camsv + CAMSV_INT_STATUS);
	struct isp30_buffer *done, *next;

	if (!status)
		return IRQ_NONE;

	if (!(status & CAMSV_INT_PASS1_DONE))
		return IRQ_HANDLED;

	guard(spinlock)(&pipe->buffers_lock);

	pipe->sequence++;

	/*
	 * The engine takes the address at the start of a frame. When the next
	 * frame has started already, it goes to the same buffer: keep it. Keep
	 * it too when there is no other one.
	 */
	if (status & CAMSV_INT_SOF)
		return IRQ_HANDLED;

	next = isp30_next_buffer(pipe);
	if (!next)
		return IRQ_HANDLED;

	done = pipe->current_buffer;
	isp30_camsv_set_buffer(pipe, next);

	done->vb.sequence = pipe->sequence - 1;
	done->vb.field = V4L2_FIELD_NONE;
	done->vb.vb2_buf.timestamp = ktime_get_ns();
	vb2_buffer_done(&done->vb.vb2_buf, status & CAMSV_INT_IMGO_ERR ?
			VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);

	return IRQ_HANDLED;
}

/*
 * The engines take one pixel per cycle of the MM clock, which the display and
 * others share. Raise it while a sensor sends more than that.
 */
static int isp30_mm_clock_get(struct isp30 *isp, u64 pixel_rate, bool *raised)
{
	int ret;

	guard(mutex)(&isp->lock);

	*raised = false;
	if (!isp->fast_users) {
		if (pixel_rate <= clk_get_rate(isp->clk_mm))
			return 0;
		isp->mm_parent = clk_get_parent(isp->clk_mm);
		ret = clk_set_parent(isp->clk_mm, isp->clk_mm_fast);
		if (ret)
			return ret;
	}
	isp->fast_users++;
	*raised = true;

	return 0;
}

static void isp30_mm_clock_put(struct isp30 *isp)
{
	guard(mutex)(&isp->lock);

	if (!--isp->fast_users)
		clk_set_parent(isp->clk_mm, isp->mm_parent);
}

static int isp30_pipe_start(struct isp30_pipe *pipe)
{
	struct isp30 *isp = pipe->isp;
	struct v4l2_subdev *sensor = media_entity_to_v4l2_subdev(pipe->source->entity);
	unsigned int lanes = pipe->bus.num_data_lanes;
	s64 link_freq;
	int ret;

	link_freq = v4l2_get_link_freq(pipe->source, 10, 2 * lanes);
	if (link_freq < 0)
		return link_freq;

	ret = pm_runtime_resume_and_get(isp->dev);
	if (ret)
		return ret;

	ret = isp30_mm_clock_get(isp, div_u64(link_freq * 2 * lanes, 10), &pipe->fast);
	if (ret)
		goto err_pm;

	ret = isp30_camsv_start(pipe);
	if (ret)
		goto err_clock;

	/* The receiver has to see the clock lane start: the sensor comes last */
	ret = isp30_seninf_start(pipe);
	if (ret)
		goto err_camsv;

	ret = v4l2_subdev_enable_streams(sensor, pipe->source->index, BIT(0));
	if (ret) {
		dev_err(isp->dev, "%s does not start: %d\n", sensor->name, ret);
		goto err_seninf;
	}

	return 0;

err_seninf:
	isp30_seninf_stop(pipe);
err_camsv:
	isp30_camsv_stop(pipe);
err_clock:
	if (pipe->fast)
		isp30_mm_clock_put(isp);
err_pm:
	pm_runtime_put(isp->dev);
	return ret;
}

static void isp30_pipe_stop(struct isp30_pipe *pipe)
{
	struct isp30 *isp = pipe->isp;
	struct v4l2_subdev *sensor = media_entity_to_v4l2_subdev(pipe->source->entity);
	int ret;

	ret = v4l2_subdev_disable_streams(sensor, pipe->source->index, BIT(0));
	if (ret)
		dev_warn(isp->dev, "%s does not stop: %d\n", sensor->name, ret);

	isp30_camsv_stop(pipe);
	isp30_seninf_stop(pipe);
	if (pipe->fast)
		isp30_mm_clock_put(isp);
	pm_runtime_put(isp->dev);
}

/* ---- Buffers ---- */

static int isp30_queue_setup(struct vb2_queue *queue, unsigned int *num_buffers,
			     unsigned int *num_planes, unsigned int sizes[],
			     struct device *alloc_devs[])
{
	struct isp30_pipe *pipe = vb2_get_drv_priv(queue);
	u32 size = pipe->pix.plane_fmt[0].sizeimage;

	if (*num_planes)
		return *num_planes != 1 || sizes[0] < size ? -EINVAL : 0;

	*num_planes = 1;
	sizes[0] = size;

	return 0;
}

static int isp30_buf_prepare(struct vb2_buffer *vb)
{
	struct isp30_pipe *pipe = vb2_get_drv_priv(vb->vb2_queue);
	u32 size = pipe->pix.plane_fmt[0].sizeimage;

	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;

	vb2_set_plane_payload(vb, 0, size);

	return 0;
}

static void isp30_buf_queue(struct vb2_buffer *vb)
{
	struct isp30_pipe *pipe = vb2_get_drv_priv(vb->vb2_queue);

	guard(spinlock_irqsave)(&pipe->buffers_lock);
	list_add_tail(&to_isp30_buffer(vb)->list, &pipe->buffers);
}

/* Puts the buffer that the engine had back first in the list */
static void isp30_take_back_buffer(struct isp30_pipe *pipe)
{
	guard(spinlock_irq)(&pipe->buffers_lock);

	if (pipe->current_buffer)
		list_add(&pipe->current_buffer->list, &pipe->buffers);
	pipe->current_buffer = NULL;
}

static void isp30_return_buffers(struct isp30_pipe *pipe, enum vb2_buffer_state state)
{
	struct isp30_buffer *buffer, *next;

	isp30_take_back_buffer(pipe);

	guard(spinlock_irq)(&pipe->buffers_lock);
	list_for_each_entry_safe(buffer, next, &pipe->buffers, list) {
		list_del(&buffer->list);
		vb2_buffer_done(&buffer->vb.vb2_buf, state);
	}
}

static int isp30_start_streaming(struct vb2_queue *queue, unsigned int count)
{
	struct isp30_pipe *pipe = vb2_get_drv_priv(queue);
	int ret;

	ret = video_device_pipeline_start(&pipe->vdev, &pipe->pipeline);
	if (ret)
		goto err_buffers;

	pipe->source = media_pad_remote_pad_first(&pipe->seninf_pads[ISP30_PAD_SINK]);
	if (!pipe->source) {
		ret = -ENOLINK;
		goto err_pipeline;
	}

	pipe->sequence = 0;
	ret = isp30_pipe_start(pipe);
	if (ret)
		goto err_pipeline;
	pipe->streaming = true;

	return 0;

err_pipeline:
	video_device_pipeline_stop(&pipe->vdev);
err_buffers:
	isp30_return_buffers(pipe, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void isp30_stop_streaming(struct vb2_queue *queue)
{
	struct isp30_pipe *pipe = vb2_get_drv_priv(queue);

	pipe->streaming = false;
	isp30_pipe_stop(pipe);
	video_device_pipeline_stop(&pipe->vdev);
	isp30_return_buffers(pipe, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops isp30_queue_ops = {
	.queue_setup = isp30_queue_setup,
	.buf_prepare = isp30_buf_prepare,
	.buf_queue = isp30_buf_queue,
	.start_streaming = isp30_start_streaming,
	.stop_streaming = isp30_stop_streaming,
};

/* ---- Video devices ---- */

static void isp30_fill_pix(struct v4l2_pix_format_mplane *pix)
{
	struct v4l2_plane_pix_format *plane = &pix->plane_fmt[0];

	if (!isp30_find_fourcc(pix->pixelformat))
		pix->pixelformat = isp30_formats[0].fourcc;

	v4l_bound_align_image(&pix->width, ISP30_MIN_WIDTH, ISP30_MAX_WIDTH, 3,
			      &pix->height, ISP30_MIN_HEIGHT, ISP30_MAX_HEIGHT, 1, 0);
	pix->num_planes = 1;
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_RAW;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	pix->quantization = V4L2_QUANTIZATION_DEFAULT;
	pix->xfer_func = V4L2_XFER_FUNC_DEFAULT;
	pix->flags = 0;
	memset(pix->reserved, 0, sizeof(pix->reserved));

	memset(plane, 0, sizeof(*plane));
	plane->bytesperline = pix->width * 2;
	plane->sizeimage = plane->bytesperline * pix->height;
}

static int isp30_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	strscpy(cap->driver, KBUILD_MODNAME, sizeof(cap->driver));
	strscpy(cap->card, "MediaTek ISP 3.0 capture", sizeof(cap->card));

	return 0;
}

static int isp30_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	unsigned int index = f->index;

	for (unsigned int i = 0; i < ARRAY_SIZE(isp30_formats); i++) {
		if (f->mbus_code && f->mbus_code != isp30_formats[i].code)
			continue;
		if (!index--) {
			f->pixelformat = isp30_formats[i].fourcc;
			return 0;
		}
	}

	return -EINVAL;
}

static int isp30_enum_framesizes(struct file *file, void *fh, struct v4l2_frmsizeenum *f)
{
	if (f->index || !isp30_find_fourcc(f->pixel_format))
		return -EINVAL;

	f->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	f->stepwise.min_width = ISP30_MIN_WIDTH;
	f->stepwise.max_width = ISP30_MAX_WIDTH;
	f->stepwise.step_width = 8;
	f->stepwise.min_height = ISP30_MIN_HEIGHT;
	f->stepwise.max_height = ISP30_MAX_HEIGHT;
	f->stepwise.step_height = 2;

	return 0;
}

static int isp30_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct isp30_pipe *pipe = video_drvdata(file);

	f->fmt.pix_mp = pipe->pix;

	return 0;
}

static int isp30_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	isp30_fill_pix(&f->fmt.pix_mp);

	return 0;
}

static int isp30_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct isp30_pipe *pipe = video_drvdata(file);

	if (vb2_is_busy(&pipe->queue))
		return -EBUSY;

	isp30_fill_pix(&f->fmt.pix_mp);
	pipe->pix = f->fmt.pix_mp;
	pipe->format = isp30_find_fourcc(pipe->pix.pixelformat);

	return 0;
}

static const struct v4l2_ioctl_ops isp30_ioctl_ops = {
	.vidioc_querycap = isp30_querycap,
	.vidioc_enum_fmt_vid_cap = isp30_enum_fmt,
	.vidioc_enum_framesizes = isp30_enum_framesizes,
	.vidioc_g_fmt_vid_cap_mplane = isp30_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane = isp30_try_fmt,
	.vidioc_s_fmt_vid_cap_mplane = isp30_s_fmt,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations isp30_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
	.poll = vb2_fop_poll,
};

static int isp30_video_link_validate(struct media_link *link)
{
	struct video_device *vdev = media_entity_to_video_device(link->sink->entity);
	struct isp30_pipe *pipe = video_get_drvdata(vdev);
	struct v4l2_mbus_framefmt format;
	struct v4l2_subdev_state *state;

	state = v4l2_subdev_lock_and_get_active_state(&pipe->camsv_sd);
	format = *v4l2_subdev_state_get_format(state, ISP30_PAD_SOURCE);
	v4l2_subdev_unlock_state(state);

	if (format.code == pipe->format->code && format.width == pipe->pix.width &&
	    format.height == pipe->pix.height)
		return 0;

	dev_dbg(pipe->isp->dev, "%s: %ux%u code 0x%04x comes in, set to %ux%u code 0x%04x\n",
		vdev->name, format.width, format.height, format.code,
		pipe->pix.width, pipe->pix.height, pipe->format->code);

	return -EPIPE;
}

static const struct media_entity_operations isp30_video_entity_ops = {
	.link_validate = isp30_video_link_validate,
};

static int isp30_video_register(struct isp30_pipe *pipe)
{
	struct video_device *vdev = &pipe->vdev;
	struct vb2_queue *queue = &pipe->queue;
	struct isp30 *isp = pipe->isp;
	int ret;

	pipe->pix.width = ISP30_DEF_WIDTH;
	pipe->pix.height = ISP30_DEF_HEIGHT;
	isp30_fill_pix(&pipe->pix);
	pipe->format = isp30_find_fourcc(pipe->pix.pixelformat);

	queue->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	queue->io_modes = VB2_MMAP | VB2_DMABUF;
	queue->dev = isp->dev;
	queue->ops = &isp30_queue_ops;
	queue->mem_ops = &vb2_dma_contig_memops;
	queue->buf_struct_size = sizeof(struct isp30_buffer);
	queue->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	queue->min_queued_buffers = 2;
	queue->allow_cache_hints = 1;
	queue->drv_priv = pipe;
	queue->lock = &pipe->lock;
	ret = vb2_queue_init(queue);
	if (ret)
		return ret;

	pipe->vdev_pad.flags = MEDIA_PAD_FL_SINK | MEDIA_PAD_FL_MUST_CONNECT;
	vdev->entity.ops = &isp30_video_entity_ops;
	ret = media_entity_pads_init(&vdev->entity, 1, &pipe->vdev_pad);
	if (ret)
		return ret;

	snprintf(vdev->name, sizeof(vdev->name), "mtk-camsv%u-video", pipe->index + 1);
	vdev->v4l2_dev = &isp->v4l2_dev;
	vdev->fops = &isp30_fops;
	vdev->ioctl_ops = &isp30_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->lock = &pipe->lock;
	vdev->queue = queue;
	vdev->vfl_dir = VFL_DIR_RX;
	vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE_MPLANE | V4L2_CAP_STREAMING | V4L2_CAP_IO_MC;
	video_set_drvdata(vdev, pipe);

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_entity;

	ret = media_create_pad_link(&pipe->camsv_sd.entity, ISP30_PAD_SOURCE, &vdev->entity, 0,
				    MEDIA_LNK_FL_IMMUTABLE | MEDIA_LNK_FL_ENABLED);
	if (ret)
		goto err_unregister;

	return 0;

err_unregister:
	vb2_video_unregister_device(vdev);
err_entity:
	media_entity_cleanup(&vdev->entity);
	return ret;
}

/* ---- Subdevices: the frames go through both unchanged ---- */

static int isp30_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	static const struct v4l2_mbus_framefmt format = {
		.code = MEDIA_BUS_FMT_SBGGR10_1X10,
		.width = ISP30_DEF_WIDTH,
		.height = ISP30_DEF_HEIGHT,
		.field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_RAW,
	};

	for (unsigned int pad = 0; pad < ISP30_NUM_PADS; pad++)
		*v4l2_subdev_state_get_format(state, pad) = format;

	return 0;
}

static int isp30_enum_mbus_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->pad == ISP30_PAD_SOURCE) {
		if (code->index)
			return -EINVAL;
		code->code = v4l2_subdev_state_get_format(state, ISP30_PAD_SINK)->code;
		return 0;
	}

	if (code->index >= ISP30_NUM_CODES)
		return -EINVAL;
	code->code = isp30_formats[code->index].code;

	return 0;
}

static int isp30_enum_frame_size(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				 struct v4l2_subdev_frame_size_enum *size)
{
	if (size->index || !isp30_code_supported(size->code))
		return -EINVAL;

	size->min_width = ISP30_MIN_WIDTH;
	size->max_width = ISP30_MAX_WIDTH;
	size->min_height = ISP30_MIN_HEIGHT;
	size->max_height = ISP30_MAX_HEIGHT;

	return 0;
}

static int isp30_set_fmt(struct v4l2_subdev *sd,
			 const struct v4l2_subdev_client_info *ci,
			 struct v4l2_subdev_state *state,
			 struct v4l2_subdev_format *fmt)
{
	struct v4l2_mbus_framefmt *format = &fmt->format;

	if (fmt->pad == ISP30_PAD_SOURCE)
		return v4l2_subdev_get_fmt(sd, state, fmt);

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && media_entity_is_streaming(&sd->entity))
		return -EBUSY;

	if (!isp30_code_supported(format->code))
		format->code = isp30_formats[0].code;
	v4l_bound_align_image(&format->width, ISP30_MIN_WIDTH, ISP30_MAX_WIDTH, 3,
			      &format->height, ISP30_MIN_HEIGHT, ISP30_MAX_HEIGHT, 1, 0);
	format->field = V4L2_FIELD_NONE;

	*v4l2_subdev_state_get_format(state, ISP30_PAD_SINK) = *format;
	*v4l2_subdev_state_get_format(state, ISP30_PAD_SOURCE) = *format;

	return 0;
}

static const struct v4l2_subdev_pad_ops isp30_pad_ops = {
	.enum_mbus_code = isp30_enum_mbus_code,
	.enum_frame_size = isp30_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = isp30_set_fmt,
	.link_validate = v4l2_subdev_link_validate_default,
};

static const struct v4l2_subdev_ops isp30_subdev_ops = {
	.pad = &isp30_pad_ops,
};

static const struct v4l2_subdev_internal_ops isp30_internal_ops = {
	.init_state = isp30_init_state,
};

static const struct media_entity_operations isp30_subdev_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int isp30_subdev_register(struct isp30 *isp, struct v4l2_subdev *sd,
				 struct media_pad *pads, u32 function,
				 const char *name, unsigned int number)
{
	int ret;

	v4l2_subdev_init(sd, &isp30_subdev_ops);
	snprintf(sd->name, sizeof(sd->name), name, number);
	sd->internal_ops = &isp30_internal_ops;
	sd->dev = isp->dev;
	sd->owner = THIS_MODULE;
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sd->entity.function = function;
	sd->entity.ops = &isp30_subdev_entity_ops;

	pads[ISP30_PAD_SINK].flags = MEDIA_PAD_FL_SINK | MEDIA_PAD_FL_MUST_CONNECT;
	pads[ISP30_PAD_SOURCE].flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sd->entity, ISP30_NUM_PADS, pads);
	if (ret)
		return ret;

	ret = v4l2_subdev_init_finalize(sd);
	if (ret)
		goto err_entity;

	ret = v4l2_device_register_subdev(&isp->v4l2_dev, sd);
	if (ret)
		goto err_subdev;

	return 0;

err_subdev:
	v4l2_subdev_cleanup(sd);
err_entity:
	media_entity_cleanup(&sd->entity);
	return ret;
}

static void isp30_subdev_unregister(struct v4l2_subdev *sd)
{
	v4l2_device_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
}

static int isp30_pipe_register(struct isp30_pipe *pipe)
{
	struct isp30 *isp = pipe->isp;
	int ret;

	ret = isp30_subdev_register(isp, &pipe->seninf_sd, pipe->seninf_pads,
				    MEDIA_ENT_F_VID_IF_BRIDGE, "mtk-seninf%u",
				    isp30_port_to_input[pipe->index] + 1);
	if (ret)
		return ret;

	ret = isp30_subdev_register(isp, &pipe->camsv_sd, pipe->camsv_pads,
				    MEDIA_ENT_F_PROC_VIDEO_PIXEL_FORMATTER, "mtk-camsv%u",
				    pipe->index + 1);
	if (ret)
		goto err_seninf;

	/* Not immutable: braun enables the links of the camera that it opens */
	ret = media_create_pad_link(&pipe->seninf_sd.entity, ISP30_PAD_SOURCE,
				    &pipe->camsv_sd.entity, ISP30_PAD_SINK,
				    MEDIA_LNK_FL_ENABLED);
	if (ret)
		goto err_camsv;

	ret = isp30_video_register(pipe);
	if (ret)
		goto err_camsv;

	return 0;

err_camsv:
	isp30_subdev_unregister(&pipe->camsv_sd);
err_seninf:
	isp30_subdev_unregister(&pipe->seninf_sd);
	return ret;
}

static void isp30_pipe_unregister(struct isp30_pipe *pipe)
{
	vb2_video_unregister_device(&pipe->vdev);
	media_entity_cleanup(&pipe->vdev.entity);
	isp30_subdev_unregister(&pipe->camsv_sd);
	isp30_subdev_unregister(&pipe->seninf_sd);
}

/* ---- Sensors ---- */

static int isp30_notifier_bound(struct v4l2_async_notifier *notifier, struct v4l2_subdev *sd,
				struct v4l2_async_connection *asc)
{
	struct isp30_pipe *pipe = container_of(asc, struct isp30_async_connection, asc)->pipe;
	struct isp30 *isp = pipe->isp;
	int ret;

	/* Sleep before the sensors and wake after them */
	pipe->link = device_link_add(isp->dev, sd->dev, DL_FLAG_STATELESS);
	if (!pipe->link)
		return -EINVAL;

	ret = v4l2_create_fwnode_links_to_pad(sd, &pipe->seninf_pads[ISP30_PAD_SINK],
					      MEDIA_LNK_FL_ENABLED);
	if (ret)
		goto err_link;

	/* Not on completion: a sensor that is missing must not stop the others */
	ret = v4l2_device_register_subdev_nodes(&isp->v4l2_dev);
	if (ret)
		goto err_link;

	return 0;

err_link:
	device_link_del(pipe->link);
	return ret;
}

static void isp30_notifier_unbind(struct v4l2_async_notifier *notifier, struct v4l2_subdev *sd,
				  struct v4l2_async_connection *asc)
{
	struct isp30_pipe *pipe = container_of(asc, struct isp30_async_connection, asc)->pipe;

	device_link_del(pipe->link);
}

/* The lenses of the sensors come after them */
static int isp30_notifier_complete(struct v4l2_async_notifier *notifier)
{
	struct isp30 *isp = container_of(notifier, struct isp30, notifier);

	return v4l2_device_register_subdev_nodes(&isp->v4l2_dev);
}

static const struct v4l2_async_notifier_operations isp30_notifier_ops = {
	.bound = isp30_notifier_bound,
	.complete = isp30_notifier_complete,
	.unbind = isp30_notifier_unbind,
};

static int isp30_parse_port(struct isp30 *isp, unsigned int port)
{
	struct v4l2_fwnode_endpoint vep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct isp30_pipe *pipe = &isp->pipes[port];
	struct isp30_async_connection *connection;
	struct fwnode_handle *endpoint;
	char name[8];
	int ret;

	endpoint = fwnode_graph_get_endpoint_by_id(dev_fwnode(isp->dev), port, 0, 0);
	if (!endpoint)
		return 0;

	ret = v4l2_fwnode_endpoint_parse(endpoint, &vep);
	if (ret) {
		dev_err_probe(isp->dev, ret, "port %u: bad endpoint\n", port);
		goto out;
	}

	pipe->bus = vep.bus.mipi_csi2;
	if (!pipe->bus.num_data_lanes || pipe->bus.num_data_lanes > ISP30_MAX_LANES ||
	    pipe->bus.clock_lane != ISP30_CLOCK_LANE) {
		ret = dev_err_probe(isp->dev, -EINVAL, "port %u: unsupported lanes\n", port);
		goto out;
	}

	snprintf(name, sizeof(name), "csi%u", port);
	pipe->phy = devm_phy_get(isp->dev, name);
	if (IS_ERR(pipe->phy)) {
		ret = dev_err_probe(isp->dev, PTR_ERR(pipe->phy), "port %u: no PHY\n", port);
		goto out;
	}

	connection = v4l2_async_nf_add_fwnode_remote(&isp->notifier, endpoint,
						     struct isp30_async_connection);
	if (IS_ERR(connection)) {
		ret = PTR_ERR(connection);
		goto out;
	}
	connection->pipe = pipe;
	pipe->isp = isp;

out:
	fwnode_handle_put(endpoint);
	return ret;
}

/* ---- Device ---- */

static int isp30_runtime_suspend(struct device *dev)
{
	struct isp30 *isp = dev_get_drvdata(dev);

	clk_bulk_disable_unprepare(ARRAY_SIZE(isp->clks), isp->clks);

	return 0;
}

static int isp30_runtime_resume(struct device *dev)
{
	struct isp30 *isp = dev_get_drvdata(dev);
	int ret;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(isp->clks), isp->clks);
	if (ret)
		return ret;

	/* Power-up sends the engines through the IOMMU, which nothing sets up */
	isp30_update(isp->larb + SMI_LARB_NONSEC_CON(SMI_LARB_PORT_CAMSV_1_2),
		     SMI_LARB_MMU_EN, 0);
	isp30_update(isp->larb + SMI_LARB_NONSEC_CON(SMI_LARB_PORT_CAMSV_3_4),
		     SMI_LARB_MMU_EN, 0);

	return 0;
}

static int isp30_suspend(struct device *dev)
{
	struct isp30 *isp = dev_get_drvdata(dev);

	for (unsigned int i = 0; i < ISP30_NUM_PIPES; i++) {
		if (!isp->pipes[i].streaming)
			continue;
		isp30_pipe_stop(&isp->pipes[i]);
		isp30_take_back_buffer(&isp->pipes[i]);
	}

	return pm_runtime_force_suspend(dev);
}

static int isp30_resume(struct device *dev)
{
	struct isp30 *isp = dev_get_drvdata(dev);
	int ret;

	ret = pm_runtime_force_resume(dev);
	if (ret)
		return ret;

	for (unsigned int i = 0; i < ISP30_NUM_PIPES; i++) {
		struct isp30_pipe *pipe = &isp->pipes[i];

		if (!pipe->streaming)
			continue;
		ret = isp30_pipe_start(pipe);
		if (ret) {
			dev_err(dev, "CAMSV%u does not start again: %d\n", i + 1, ret);
			pipe->streaming = false;
			vb2_queue_error(&pipe->queue);
		}
	}

	return 0;
}

static void isp30_unregister(struct isp30 *isp)
{
	v4l2_async_nf_unregister(&isp->notifier);
	for (unsigned int i = 0; i < ISP30_NUM_PIPES; i++)
		if (isp->pipes[i].isp)
			isp30_pipe_unregister(&isp->pipes[i]);
}

static int isp30_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	void __iomem *camsv;
	struct isp30 *isp;
	unsigned int i;
	int ret;

	isp = devm_kzalloc(dev, sizeof(*isp), GFP_KERNEL);
	if (!isp)
		return -ENOMEM;

	isp->dev = dev;
	platform_set_drvdata(pdev, isp);
	ret = devm_mutex_init(dev, &isp->lock);
	if (ret)
		return ret;

	isp->seninf = devm_platform_ioremap_resource_byname(pdev, "seninf");
	if (IS_ERR(isp->seninf))
		return PTR_ERR(isp->seninf);
	camsv = devm_platform_ioremap_resource_byname(pdev, "camsv");
	if (IS_ERR(camsv))
		return PTR_ERR(camsv);
	isp->larb = devm_platform_ioremap_resource_byname(pdev, "larb");
	if (IS_ERR(isp->larb))
		return PTR_ERR(isp->larb);

	for (i = 0; i < ARRAY_SIZE(isp->clks); i++)
		isp->clks[i].id = isp30_clocks[i];
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(isp->clks), isp->clks);
	if (ret)
		return dev_err_probe(dev, ret, "no clocks\n");
	isp->clk_seninf = devm_clk_get(dev, "seninf");
	if (IS_ERR(isp->clk_seninf))
		return dev_err_probe(dev, PTR_ERR(isp->clk_seninf), "no SENINF clock\n");
	isp->clk_mm = devm_clk_get(dev, "mm");
	if (IS_ERR(isp->clk_mm))
		return dev_err_probe(dev, PTR_ERR(isp->clk_mm), "no MM clock\n");

	/* Only wanted now and then, so not in the list */
	isp->clk_mm_fast = devm_clk_get(dev, "mm-fast");
	if (IS_ERR(isp->clk_mm_fast))
		return dev_err_probe(dev, PTR_ERR(isp->clk_mm_fast), "no fast MM clock\n");

	/* The engines take 32-bit addresses */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	vb2_dma_contig_set_max_seg_size(dev, DMA_BIT_MASK(32));

	for (i = 0; i < ISP30_NUM_PIPES; i++) {
		struct isp30_pipe *pipe = &isp->pipes[i];

		pipe->index = i;
		pipe->input = isp->seninf + ISP30_BLOCK_SIZE * isp30_port_to_input[i];
		pipe->mux = isp->seninf + ISP30_BLOCK_SIZE * i;
		pipe->camsv = camsv + ISP30_BLOCK_SIZE * i;
		spin_lock_init(&pipe->buffers_lock);
		INIT_LIST_HEAD(&pipe->buffers);
		ret = devm_mutex_init(dev, &pipe->lock);
		if (ret)
			return ret;

		pipe->irq = platform_get_irq(pdev, i);
		if (pipe->irq < 0)
			return pipe->irq;
		ret = devm_request_irq(dev, pipe->irq, isp30_irq, 0, dev_name(dev), pipe);
		if (ret)
			return dev_err_probe(dev, ret, "no interrupt %d\n", pipe->irq);
	}

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	isp->mdev.dev = dev;
	strscpy(isp->mdev.model, "MediaTek ISP 3.0", sizeof(isp->mdev.model));
	strscpy(isp->mdev.driver_name, ISP30_MEDIA_DRIVER_NAME, sizeof(isp->mdev.driver_name));
	media_device_init(&isp->mdev);
	isp->v4l2_dev.mdev = &isp->mdev;
	ret = v4l2_device_register(dev, &isp->v4l2_dev);
	if (ret)
		goto err_media;

	v4l2_async_nf_init(&isp->notifier, &isp->v4l2_dev);
	isp->notifier.ops = &isp30_notifier_ops;
	for (i = 0; i < ISP30_NUM_PIPES; i++) {
		ret = isp30_parse_port(isp, i);
		if (ret)
			goto err_notifier;
	}

	for (i = 0; i < ISP30_NUM_PIPES; i++) {
		if (!isp->pipes[i].isp)
			continue;
		ret = isp30_pipe_register(&isp->pipes[i]);
		if (ret)
			goto err_pipes;
	}

	ret = v4l2_async_nf_register(&isp->notifier);
	if (ret)
		goto err_pipes;

	ret = media_device_register(&isp->mdev);
	if (ret) {
		v4l2_async_nf_unregister(&isp->notifier);
		goto err_pipes;
	}

	return 0;

err_pipes:
	while (i--)
		if (isp->pipes[i].isp)
			isp30_pipe_unregister(&isp->pipes[i]);
err_notifier:
	v4l2_async_nf_cleanup(&isp->notifier);
	v4l2_device_unregister(&isp->v4l2_dev);
err_media:
	media_device_cleanup(&isp->mdev);
	return ret;
}

static void isp30_remove(struct platform_device *pdev)
{
	struct isp30 *isp = platform_get_drvdata(pdev);

	media_device_unregister(&isp->mdev);
	isp30_unregister(isp);
	v4l2_async_nf_cleanup(&isp->notifier);
	v4l2_device_unregister(&isp->v4l2_dev);
	media_device_cleanup(&isp->mdev);
}

static const struct dev_pm_ops isp30_pm_ops = {
	RUNTIME_PM_OPS(isp30_runtime_suspend, isp30_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(isp30_suspend, isp30_resume)
};

static const struct of_device_id isp30_of_match[] = {
	{ .compatible = "mediatek,mt6765-camera-capture" },
	{ }
};
MODULE_DEVICE_TABLE(of, isp30_of_match);

static struct platform_driver isp30_driver = {
	.probe = isp30_probe,
	.remove = isp30_remove,
	.driver = {
		.name = "mtk-isp30-capture",
		.of_match_table = isp30_of_match,
		.pm = pm_ptr(&isp30_pm_ops),
	},
};
module_platform_driver(isp30_driver);

MODULE_DESCRIPTION("MediaTek ISP 3.0 raw camera capture driver");
MODULE_LICENSE("GPL");
