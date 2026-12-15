// SPDX-License-Identifier: GPL-2.0
/* Realtek SMI subdriver for the RTL8366S/SR Ethernet switch
 *
 * Register map and VLAN handling are from the OpenWrt swconfig driver, the
 * DSA glue follows rtl8366rb.c.
 *
 * The chip has no port isolation register, so ports are isolated with VLANs:
 * one per port outside a bridge (port + CPU), one per offloaded bridge, all
 * untagged on egress. VLAN aware bridges are refused.
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/etherdevice.h>
#include <linux/if_bridge.h>
#include <linux/if_vlan.h>
#include <linux/regmap.h>
#include "realtek.h"
#include "realtek-smi.h"
#include "realtek-mdio.h"
#include "rtl83xx.h"

#define RTL8366S_PORT_NUM_CPU		5
#define RTL8366S_NUM_PORTS		6
#define RTL8366S_NUM_VLANS		16
#define RTL8366S_NUM_VIDS		4096
#define RTL8366S_PHY_NO_MAX		4
#define RTL8366S_PRIORITYMAX		7
#define RTL8366S_FIDMAX			7
#define RTL8366S_MAX_BRIDGES		3
#define RTL8366S_CPU_TAG_SIZE		4

#define RTL8366S_SGCR			0x0000
#define RTL8366S_SGCR_MAX_LENGTH_MASK	(0x3 << 4)
#define RTL8366S_SGCR_MAX_LENGTH_1522	(0x0 << 4)
#define RTL8366S_SGCR_MAX_LENGTH_1536	(0x1 << 4)
#define RTL8366S_SGCR_MAX_LENGTH_1552	(0x2 << 4)
#define RTL8366S_SGCR_MAX_LENGTH_16000	(0x3 << 4)
#define RTL8366S_SGCR_EN_VLAN		BIT(13)
#define RTL8366S_PECR			0x0001
#define RTL8366S_SSCR0			0x0002
#define RTL8366S_SSCR1			0x0003
#define RTL8366S_SSCR2			0x0004
#define RTL8366S_SSCR2_DROP_UNKNOWN_DA	BIT(0)
#define RTL8366S_CPU_CTRL_REG		0x004f
#define RTL8366S_CPU_DROP_UNDA		BIT(14)
#define RTL8366S_CPU_NO_TAG		BIT(15)
#define RTL8366S_CHIP_ID_DETECT_REG	0x005c
#define RTL8366S_CHIP_ID_DETECT		0x6027
#define RTL8366S_RESET_CTRL_REG		0x0100
#define RTL8366S_CHIP_CTRL_RESET_HW	BIT(0)
#define RTL8366S_CHIP_VERSION_CTRL_REG	0x0104
#define RTL8366S_CHIP_VERSION_MASK	0xf
#define RTL8366S_CHIP_ID_REG		0x0105
#define RTL8366S_CHIP_ID_8366		0x8366

#define RTL8366S_PHY_ACCESS_CTRL_REG	0x8028
#define RTL8366S_PHY_ACCESS_DATA_REG	0x8029
#define RTL8366S_PHY_CTRL_READ		1
#define RTL8366S_PHY_CTRL_WRITE		0
#define RTL8366S_PHY_NO_OFFSET		9

/* Port 4 and 5 force register (port 5 in the high byte) */
#define RTL8366S_MAC_FORCE_REG		0x0013
#define RTL8366S_MAC_FORCE_P5_MASK	0xff00
#define RTL8366S_MAC_FORCE_SPEED_10	0
#define RTL8366S_MAC_FORCE_SPEED_100	1
#define RTL8366S_MAC_FORCE_SPEED_1000	2
#define RTL8366S_MAC_FORCE_FULL_DUPLEX	BIT(2)
#define RTL8366S_MAC_FORCE_LINK		BIT(4)
/* Force enable: read 0x0f04, write 0x0f05 with the port 5 bit set */
#define RTL8366S_MAC_FORCE_EN_RD_REG	0x0f04
#define RTL8366S_MAC_FORCE_EN_WR_REG	0x0f05
#define RTL8366S_MAC_FORCE_EN_P5	BIT(5)

#define RTL8366S_MIB_COUNTER_BASE	0x1000
#define RTL8366S_MIB_COUNTER_PORT_OFFSET 0x0040
#define RTL8366S_MIB_COUNTER_BASE2	0x1180
#define RTL8366S_MIB_COUNTER_PORT_OFFSET2 0x0008
#define RTL8366S_MIB_CTRL_REG		0x11f0
#define RTL8366S_MIB_CTRL_BUSY_MASK	BIT(0)
#define RTL8366S_MIB_CTRL_RESET_MASK	BIT(1)

#define RTL8366S_PORT_VLAN_CTRL_BASE	0x0058
#define RTL8366S_PORT_VLAN_CTRL_REG(_p)	\
		(RTL8366S_PORT_VLAN_CTRL_BASE + (_p) / 4)
#define RTL8366S_PORT_VLAN_CTRL_MASK	0xf
#define RTL8366S_PORT_VLAN_CTRL_SHIFT(_p) (4 * ((_p) % 4))
#define RTL8366S_VLAN_TABLE_READ_BASE	0x018b
#define RTL8366S_VLAN_TABLE_WRITE_BASE	0x0185
#define RTL8366S_VLAN_TB_CTRL_REG	0x010f
#define RTL8366S_TABLE_ACCESS_CTRL_REG	0x0180
#define RTL8366S_TABLE_VLAN_READ_CTRL	0x0e01
#define RTL8366S_TABLE_VLAN_WRITE_CTRL	0x0f01
#define RTL8366S_VLAN_MC_BASE(_x)	(0x0016 + (_x) * 2)
#define RTL8366S_VLAN_MEMBERINGRESS_REG	0x0379

#define RTL8366S_VLAN_VID_MASK		0xfff
#define RTL8366S_VLAN_PRIORITY_SHIFT	12
#define RTL8366S_VLAN_PRIORITY_MASK	0x7
#define RTL8366S_VLAN_MEMBER_MASK	0x3f
#define RTL8366S_VLAN_UNTAG_SHIFT	6
#define RTL8366S_VLAN_UNTAG_MASK	0x3f
#define RTL8366S_VLAN_FID_SHIFT		12
#define RTL8366S_VLAN_FID_MASK		0x7

#define RTL8366S_PORT_ALL		GENMASK(5, 0)

/* VLAN member config slots, VIDs and filtering databases of our own */
#define RTL8366S_MC_ISO(_p)		(_p)		/* 0..4 */
#define RTL8366S_MC_BR(_n)		(5 + (_n))	/* 5..7 */
#define RTL8366S_MC_ALL			8
#define RTL8366S_VID_ISO(_p)		(4090 + (_p))
#define RTL8366S_VID_BR(_n)		(4080 + (_n))
#define RTL8366S_VID_ALL		4000
#define RTL8366S_FID_ISO(_p)		(_p)
#define RTL8366S_FID_BR(_n)		(5 + (_n))
#define RTL8366S_FID_ALL		0

struct rtl8366s {
	struct net_device *bridge[RTL8366S_MAX_BRIDGES];
	int port_slot[RTL8366S_NUM_PORTS];	/* bridge slot or -1 */
	unsigned int max_mtu[RTL8366S_NUM_PORTS];
};

static struct rtl8366_mib_counter rtl8366s_mib_counters[] = {
	{ 0,  0, 4, "IfInOctets"				},
	{ 0,  4, 4, "EtherStatsOctets"				},
	{ 0,  8, 2, "EtherStatsUnderSizePkts"			},
	{ 0, 10, 2, "EtherFragments"				},
	{ 0, 12, 2, "EtherStatsPkts64Octets"			},
	{ 0, 14, 2, "EtherStatsPkts65to127Octets"		},
	{ 0, 16, 2, "EtherStatsPkts128to255Octets"		},
	{ 0, 18, 2, "EtherStatsPkts256to511Octets"		},
	{ 0, 20, 2, "EtherStatsPkts512to1023Octets"		},
	{ 0, 22, 2, "EtherStatsPkts1024to1518Octets"		},
	{ 0, 24, 2, "EtherOversizeStats"			},
	{ 0, 26, 2, "EtherStatsJabbers"				},
	{ 0, 28, 2, "IfInUcastPkts"				},
	{ 0, 30, 2, "EtherStatsMulticastPkts"			},
	{ 0, 32, 2, "EtherStatsBroadcastPkts"			},
	{ 0, 34, 2, "EtherStatsDropEvents"			},
	{ 0, 36, 2, "Dot3StatsFCSErrors"			},
	{ 0, 38, 2, "Dot3StatsSymbolErrors"			},
	{ 0, 40, 2, "Dot3InPauseFrames"				},
	{ 0, 42, 2, "Dot3ControlInUnknownOpcodes"		},
	{ 0, 44, 4, "IfOutOctets"				},
	{ 0, 48, 2, "Dot3StatsSingleCollisionFrames"		},
	{ 0, 50, 2, "Dot3StatMultipleCollisionFrames"		},
	{ 0, 52, 2, "Dot3sDeferredTransmissions"		},
	{ 0, 54, 2, "Dot3StatsLateCollisions"			},
	{ 0, 56, 2, "EtherStatsCollisions"			},
	{ 0, 58, 2, "Dot3StatsExcessiveCollisions"		},
	{ 0, 60, 2, "Dot3OutPauseFrames"			},
	{ 0, 62, 2, "Dot1dBasePortDelayExceededDiscards"	},
	/* The following counters are at a different base address */
	{ 1,  0, 2, "Dot1dTpPortInDiscards"			},
	{ 1,  2, 2, "IfOutUcastPkts"				},
	{ 1,  4, 2, "IfOutMulticastPkts"			},
	{ 1,  6, 2, "IfOutBroadcastPkts"			},
};

/* Chip initialisation table: (register, value) pairs. Every write to a
 * 0xbexx register is preceded by a write of 0 to 0x8028 (PHY access control).
 */
struct rtl8366s_jam_entry {
	u16 reg;
	u16 val;
};

static const struct rtl8366s_jam_entry rtl8366s_init_jam[] = {
	{ 0x0000, 0x0038 }, { 0x8100, 0x1b37 }, { 0x8028, 0x0000 },
	{ 0xbe2e, 0x7b9f }, { 0x8028, 0x0000 }, { 0xbe2b, 0xa4c8 },
	{ 0x8028, 0x0000 }, { 0xbe74, 0xad14 }, { 0x8028, 0x0000 },
	{ 0xbe2c, 0xdc00 }, { 0x8028, 0x0000 }, { 0xbe69, 0xd20f },
	{ 0x8028, 0x0000 }, { 0xbe3b, 0xb414 }, { 0x8028, 0x0000 },
	{ 0xbe24, 0x0000 }, { 0x8028, 0x0000 }, { 0xbe23, 0x00a1 },
	{ 0x8028, 0x0000 }, { 0xbe22, 0x0008 }, { 0x8028, 0x0000 },
	{ 0xbe21, 0x0120 }, { 0x8028, 0x0000 }, { 0xbe20, 0x1000 },
	{ 0x8028, 0x0000 }, { 0xbe24, 0x0800 }, { 0x8028, 0x0000 },
	{ 0xbe24, 0x0000 }, { 0x8028, 0x0000 }, { 0xbe24, 0xf000 },
	{ 0x8028, 0x0000 }, { 0xbe23, 0xdf01 }, { 0x8028, 0x0000 },
	{ 0xbe22, 0xdf20 }, { 0x8028, 0x0000 }, { 0xbe21, 0x101a },
	{ 0x8028, 0x0000 }, { 0xbe20, 0xa0ff }, { 0x8028, 0x0000 },
	{ 0xbe24, 0xf800 }, { 0x8028, 0x0000 }, { 0xbe24, 0xf000 },
	{ 0x0242, 0x02bf }, { 0x0245, 0x02bf }, { 0x0248, 0x02bf },
	{ 0x024b, 0x02bf }, { 0x024e, 0x02bf }, { 0x0251, 0x02bf },
	{ 0x0230, 0x0a32 }, { 0x0233, 0x0a32 }, { 0x0236, 0x0a32 },
	{ 0x0239, 0x0a32 }, { 0x023c, 0x0a32 }, { 0x023f, 0x0a32 },
	{ 0x0254, 0x0a3f }, { 0x0255, 0x0064 }, { 0x0256, 0x0a3f },
	{ 0x0257, 0x0064 }, { 0x0258, 0x0a3f }, { 0x0259, 0x0064 },
	{ 0x025a, 0x0a3f }, { 0x025b, 0x0064 }, { 0x025c, 0x0a3f },
	{ 0x025d, 0x0064 }, { 0x025e, 0x0a3f }, { 0x025f, 0x0064 },
	{ 0x0260, 0x0178 }, { 0x0261, 0x01f4 }, { 0x0262, 0x0320 },
	{ 0x0263, 0x0014 }, { 0x021d, 0x9249 }, { 0x021e, 0x0000 },
	{ 0x0100, 0x0004 }, { 0x8028, 0x0000 }, { 0xbe4a, 0xa0b4 },
	{ 0x8028, 0x0000 }, { 0xbe40, 0x9c00 }, { 0x8028, 0x0000 },
	{ 0xbe41, 0x501d }, { 0x8028, 0x0000 }, { 0xbe48, 0x3602 },
	{ 0x8028, 0x0000 }, { 0xbe47, 0x8051 }, { 0x8028, 0x0000 },
	{ 0xbe4c, 0x6465 }, { 0x8000, 0x1f00 }, { 0x8001, 0x000c },
	{ 0x8008, 0x0000 }, { 0x8007, 0x0000 }, { 0x800c, 0x00a5 },
	{ 0x8101, 0x02bc }, { 0x8028, 0x0000 }, { 0xbe53, 0x0005 },
	{ 0x8e45, 0xafe8 }, { 0x8013, 0x0005 }, { 0x8028, 0x0000 },
	{ 0xbe4b, 0x6700 }, { 0x800b, 0x7000 }, { 0x8028, 0x0000 },
	{ 0xbe09, 0x0e00 },
};

static int rtl8366s_get_mib_counter(struct realtek_priv *priv, int port,
				    struct rtl8366_mib_counter *mib,
				    u64 *mibvalue)
{
	u32 addr, val;
	int ret;
	int i;

	switch (mib->base) {
	case 0:
		addr = RTL8366S_MIB_COUNTER_BASE +
		       RTL8366S_MIB_COUNTER_PORT_OFFSET * port;
		break;
	case 1:
		addr = RTL8366S_MIB_COUNTER_BASE2 +
		       RTL8366S_MIB_COUNTER_PORT_OFFSET2 * port;
		break;
	default:
		return -EINVAL;
	}
	addr += mib->offset;

	/* Writing the counter address makes the ASIC latch the value */
	ret = regmap_write(priv->map, addr, 0);
	if (ret)
		return ret;

	ret = regmap_read(priv->map, RTL8366S_MIB_CTRL_REG, &val);
	if (ret)
		return -EIO;

	if (val & RTL8366S_MIB_CTRL_BUSY_MASK)
		return -EBUSY;
	if (val & RTL8366S_MIB_CTRL_RESET_MASK)
		return -EIO;

	*mibvalue = 0;
	for (i = mib->length; i > 0; i--) {
		ret = regmap_read(priv->map, addr + (i - 1), &val);
		if (ret)
			return ret;
		*mibvalue = (*mibvalue << 16) | (val & 0xffff);
	}

	return 0;
}

static int rtl8366s_get_vlan_4k(struct realtek_priv *priv, u32 vid,
				struct rtl8366_vlan_4k *vlan4k)
{
	u32 data[2];
	int ret;
	int i;

	memset(vlan4k, 0, sizeof(*vlan4k));

	if (vid >= RTL8366S_NUM_VIDS)
		return -EINVAL;

	ret = regmap_write(priv->map, RTL8366S_VLAN_TABLE_WRITE_BASE,
			   vid & RTL8366S_VLAN_VID_MASK);
	if (ret)
		return ret;

	ret = regmap_write(priv->map, RTL8366S_TABLE_ACCESS_CTRL_REG,
			   RTL8366S_TABLE_VLAN_READ_CTRL);
	if (ret)
		return ret;

	for (i = 0; i < 2; i++) {
		ret = regmap_read(priv->map, RTL8366S_VLAN_TABLE_READ_BASE + i,
				  &data[i]);
		if (ret)
			return ret;
	}

	vlan4k->vid = vid;
	vlan4k->untag = (data[1] >> RTL8366S_VLAN_UNTAG_SHIFT) &
			RTL8366S_VLAN_UNTAG_MASK;
	vlan4k->member = data[1] & RTL8366S_VLAN_MEMBER_MASK;
	vlan4k->fid = (data[1] >> RTL8366S_VLAN_FID_SHIFT) &
		      RTL8366S_VLAN_FID_MASK;

	return 0;
}

static int rtl8366s_set_vlan_4k(struct realtek_priv *priv,
				const struct rtl8366_vlan_4k *vlan4k)
{
	u32 data[2];
	int ret;
	int i;

	if (vlan4k->vid >= RTL8366S_NUM_VIDS ||
	    vlan4k->member > RTL8366S_VLAN_MEMBER_MASK ||
	    vlan4k->untag > RTL8366S_VLAN_UNTAG_MASK ||
	    vlan4k->fid > RTL8366S_FIDMAX)
		return -EINVAL;

	data[0] = vlan4k->vid & RTL8366S_VLAN_VID_MASK;
	data[1] = (vlan4k->member & RTL8366S_VLAN_MEMBER_MASK) |
		  ((vlan4k->untag & RTL8366S_VLAN_UNTAG_MASK) <<
		   RTL8366S_VLAN_UNTAG_SHIFT) |
		  ((vlan4k->fid & RTL8366S_VLAN_FID_MASK) <<
		   RTL8366S_VLAN_FID_SHIFT);

	for (i = 0; i < 2; i++) {
		ret = regmap_write(priv->map,
				   RTL8366S_VLAN_TABLE_WRITE_BASE + i,
				   data[i]);
		if (ret)
			return ret;
	}

	return regmap_write(priv->map, RTL8366S_TABLE_ACCESS_CTRL_REG,
			    RTL8366S_TABLE_VLAN_WRITE_CTRL);
}

static int rtl8366s_get_vlan_mc(struct realtek_priv *priv, u32 index,
				struct rtl8366_vlan_mc *vlanmc)
{
	u32 data[2];
	int ret;
	int i;

	memset(vlanmc, 0, sizeof(*vlanmc));

	if (index >= RTL8366S_NUM_VLANS)
		return -EINVAL;

	for (i = 0; i < 2; i++) {
		ret = regmap_read(priv->map,
				  RTL8366S_VLAN_MC_BASE(index) + i, &data[i]);
		if (ret)
			return ret;
	}

	vlanmc->vid = data[0] & RTL8366S_VLAN_VID_MASK;
	vlanmc->priority = (data[0] >> RTL8366S_VLAN_PRIORITY_SHIFT) &
			   RTL8366S_VLAN_PRIORITY_MASK;
	vlanmc->untag = (data[1] >> RTL8366S_VLAN_UNTAG_SHIFT) &
			RTL8366S_VLAN_UNTAG_MASK;
	vlanmc->member = data[1] & RTL8366S_VLAN_MEMBER_MASK;
	vlanmc->fid = (data[1] >> RTL8366S_VLAN_FID_SHIFT) &
		      RTL8366S_VLAN_FID_MASK;

	return 0;
}

static int rtl8366s_set_vlan_mc(struct realtek_priv *priv, u32 index,
				const struct rtl8366_vlan_mc *vlanmc)
{
	u32 data[2];
	int ret;
	int i;

	if (index >= RTL8366S_NUM_VLANS ||
	    vlanmc->vid >= RTL8366S_NUM_VIDS ||
	    vlanmc->priority > RTL8366S_PRIORITYMAX ||
	    vlanmc->member > RTL8366S_VLAN_MEMBER_MASK ||
	    vlanmc->untag > RTL8366S_VLAN_UNTAG_MASK ||
	    vlanmc->fid > RTL8366S_FIDMAX)
		return -EINVAL;

	data[0] = (vlanmc->vid & RTL8366S_VLAN_VID_MASK) |
		  ((vlanmc->priority & RTL8366S_VLAN_PRIORITY_MASK) <<
		   RTL8366S_VLAN_PRIORITY_SHIFT);
	data[1] = (vlanmc->member & RTL8366S_VLAN_MEMBER_MASK) |
		  ((vlanmc->untag & RTL8366S_VLAN_UNTAG_MASK) <<
		   RTL8366S_VLAN_UNTAG_SHIFT) |
		  ((vlanmc->fid & RTL8366S_VLAN_FID_MASK) <<
		   RTL8366S_VLAN_FID_SHIFT);

	for (i = 0; i < 2; i++) {
		ret = regmap_write(priv->map,
				   RTL8366S_VLAN_MC_BASE(index) + i, data[i]);
		if (ret)
			return ret;
	}

	return 0;
}

static int rtl8366s_get_mc_index(struct realtek_priv *priv, int port, int *val)
{
	u32 data;
	int ret;

	if (port >= RTL8366S_NUM_PORTS)
		return -EINVAL;

	ret = regmap_read(priv->map, RTL8366S_PORT_VLAN_CTRL_REG(port), &data);
	if (ret)
		return ret;

	*val = (data >> RTL8366S_PORT_VLAN_CTRL_SHIFT(port)) &
	       RTL8366S_PORT_VLAN_CTRL_MASK;

	return 0;
}

static int rtl8366s_set_mc_index(struct realtek_priv *priv, int port,
				 int index)
{
	if (port >= RTL8366S_NUM_PORTS || index >= RTL8366S_NUM_VLANS)
		return -EINVAL;

	return regmap_update_bits(priv->map, RTL8366S_PORT_VLAN_CTRL_REG(port),
				  RTL8366S_PORT_VLAN_CTRL_MASK <<
				  RTL8366S_PORT_VLAN_CTRL_SHIFT(port),
				  (index & RTL8366S_PORT_VLAN_CTRL_MASK) <<
				  RTL8366S_PORT_VLAN_CTRL_SHIFT(port));
}

static bool rtl8366s_is_vlan_valid(struct realtek_priv *priv,
				   unsigned int vlan)
{
	unsigned int max = RTL8366S_NUM_VLANS;

	if (priv->vlan4k_enabled)
		max = RTL8366S_NUM_VIDS - 1;

	return vlan != 0 && vlan < max;
}

static int rtl8366s_enable_vlan(struct realtek_priv *priv, bool enable)
{
	return regmap_update_bits(priv->map, RTL8366S_SGCR,
				  RTL8366S_SGCR_EN_VLAN,
				  enable ? RTL8366S_SGCR_EN_VLAN : 0);
}

static int rtl8366s_enable_vlan4k(struct realtek_priv *priv, bool enable)
{
	return regmap_update_bits(priv->map, RTL8366S_VLAN_TB_CTRL_REG, 1,
				  enable ? 1 : 0);
}

/* Write one VLAN of ours to both the 4k table and a member config slot.
 * All members are untagged on egress, the CPU tag carries the port.
 */
static int rtl8366s_write_vlan(struct realtek_priv *priv, int mc, u16 vid,
			       u16 member, u8 fid)
{
	struct rtl8366_vlan_4k vlan4k = {
		.vid = vid, .member = member, .untag = member, .fid = fid,
	};
	struct rtl8366_vlan_mc vlanmc = {
		.vid = vid, .member = member, .untag = member, .fid = fid,
	};
	int ret;

	ret = rtl8366s_set_vlan_4k(priv, &vlan4k);
	if (ret)
		return ret;

	return rtl8366s_set_vlan_mc(priv, mc, &vlanmc);
}

static int rtl8366s_phy_read(struct realtek_priv *priv, int phy, int regnum)
{
	u32 val;
	u32 reg;
	int ret;

	if (phy > RTL8366S_PHY_NO_MAX)
		return -EINVAL;

	rtl83xx_lock(priv);

	ret = regmap_write(priv->map_nolock, RTL8366S_PHY_ACCESS_CTRL_REG,
			   RTL8366S_PHY_CTRL_READ);
	if (ret)
		goto out;

	reg = 0x8000 | (1 << (phy + RTL8366S_PHY_NO_OFFSET)) | (regnum & 0x1f);

	ret = regmap_write(priv->map_nolock, reg, 0);
	if (ret)
		goto out;

	ret = regmap_read(priv->map_nolock, RTL8366S_PHY_ACCESS_DATA_REG,
			  &val);
	if (ret)
		goto out;

	ret = val;
out:
	rtl83xx_unlock(priv);

	return ret;
}

static int rtl8366s_phy_write(struct realtek_priv *priv, int phy, int regnum,
			      u16 val)
{
	u32 reg;
	int ret;

	if (phy > RTL8366S_PHY_NO_MAX)
		return -EINVAL;

	rtl83xx_lock(priv);

	ret = regmap_write(priv->map_nolock, RTL8366S_PHY_ACCESS_CTRL_REG,
			   RTL8366S_PHY_CTRL_WRITE);
	if (ret)
		goto out;

	reg = 0x8000 | (1 << (phy + RTL8366S_PHY_NO_OFFSET)) | (regnum & 0x1f);

	ret = regmap_write(priv->map_nolock, reg, val);
out:
	rtl83xx_unlock(priv);

	return ret;
}

static int rtl8366s_reset_chip(struct realtek_priv *priv)
{
	int timeout = 10;
	u32 val;
	int ret;

	priv->write_reg_noack(priv, RTL8366S_RESET_CTRL_REG,
			      RTL8366S_CHIP_CTRL_RESET_HW);
	do {
		usleep_range(1000, 2000);
		ret = regmap_read(priv->map, RTL8366S_RESET_CTRL_REG, &val);
		if (ret)
			return ret;

		if (!(val & RTL8366S_CHIP_CTRL_RESET_HW))
			break;
	} while (--timeout);

	if (!timeout) {
		dev_err(priv->dev, "timeout waiting for the switch to reset\n");
		return -EIO;
	}

	return 0;
}

static int rtl8366s_detect(struct realtek_priv *priv)
{
	struct device *dev = priv->dev;
	u32 val;
	int ret;

	ret = regmap_read(priv->map, RTL8366S_CHIP_ID_DETECT_REG, &val);
	if (ret) {
		dev_err(dev, "can't get chip ID (%d)\n", ret);
		return ret;
	}

	if (val != RTL8366S_CHIP_ID_DETECT) {
		dev_err(dev, "unsupported chip (id=0x%04x)\n", val);
		return -ENODEV;
	}

	dev_info(dev, "found an RTL8366S switch\n");
	priv->cpu_port = RTL8366S_PORT_NUM_CPU;
	priv->num_ports = RTL8366S_NUM_PORTS;
	priv->num_vlan_mc = RTL8366S_NUM_VLANS;
	priv->mib_counters = rtl8366s_mib_counters;
	priv->num_mib_counters = ARRAY_SIZE(rtl8366s_mib_counters);

	return rtl8366s_reset_chip(priv);
}

static int rtl8366s_apply_init_jam(struct realtek_priv *priv)
{
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(rtl8366s_init_jam); i++) {
		ret = regmap_write(priv->map, rtl8366s_init_jam[i].reg,
				   rtl8366s_init_jam[i].val);
		if (ret)
			return ret;
	}

	return 0;
}

static int rtl8366s_update_bridge(struct realtek_priv *priv, int slot)
{
	struct rtl8366s *rtl = priv->chip_data;
	u16 member = BIT(priv->cpu_port);
	int p;

	for (p = 0; p < priv->num_ports; p++)
		if (p != priv->cpu_port && rtl->port_slot[p] == slot)
			member |= BIT(p);

	return rtl8366s_write_vlan(priv, RTL8366S_MC_BR(slot),
				   RTL8366S_VID_BR(slot), member,
				   RTL8366S_FID_BR(slot));
}

static int rtl8366s_setup(struct dsa_switch *ds)
{
	struct realtek_priv *priv = ds->priv;
	struct rtl8366s *rtl = priv->chip_data;
	u32 chip_id = 0, chip_ver = 0;
	int ret;
	int i;

	ret = regmap_read(priv->map, RTL8366S_CHIP_ID_REG, &chip_id);
	if (ret) {
		dev_err(priv->dev, "unable to read chip id\n");
		return ret;
	}
	if (chip_id != RTL8366S_CHIP_ID_8366) {
		dev_err(priv->dev, "unknown chip id (%04x)\n", chip_id);
		return -ENODEV;
	}

	ret = regmap_read(priv->map, RTL8366S_CHIP_VERSION_CTRL_REG,
			  &chip_ver);
	if (ret)
		return ret;
	dev_info(priv->dev, "RTL%04x ver %u chip found\n", chip_id,
		 chip_ver & RTL8366S_CHIP_VERSION_MASK);

	for (i = 0; i < RTL8366S_NUM_PORTS; i++) {
		rtl->port_slot[i] = -1;
		/* The CPU port also has to accept the tag */
		rtl->max_mtu[i] = ETH_DATA_LEN;
		if (i == priv->cpu_port)
			rtl->max_mtu[i] += RTL8366S_CPU_TAG_SIZE;
	}

	ret = rtl8366s_apply_init_jam(priv);
	if (ret)
		return ret;

	/* Maximum packet length 1536: 1500 + header + VLAN + CPU tag */
	ret = regmap_update_bits(priv->map, RTL8366S_SGCR,
				 RTL8366S_SGCR_MAX_LENGTH_MASK,
				 RTL8366S_SGCR_MAX_LENGTH_1536);
	if (ret)
		return ret;

	/* Enable learning and auto ageing for all ports */
	ret = regmap_write(priv->map, RTL8366S_SSCR0, 0);
	if (ret)
		return ret;
	ret = regmap_write(priv->map, RTL8366S_SSCR1, 0);
	if (ret)
		return ret;

	/* Drop tagged frames if the port is not a member of the VLAN */
	ret = regmap_write(priv->map, RTL8366S_VLAN_MEMBERINGRESS_REG,
			   RTL8366S_PORT_ALL);
	if (ret)
		return ret;

	/* Do not drop packets whose DA has not been learned */
	ret = regmap_update_bits(priv->map, RTL8366S_SSCR2,
				 RTL8366S_SSCR2_DROP_UNKNOWN_DA, 0);
	if (ret)
		return ret;

	/* CPU port with the custom DSA tag (EtherType 0x8899): the port mask
	 * selects the CPU port, clearing NO_TAG leaves tag insertion on.
	 */
	ret = regmap_write(priv->map, RTL8366S_CPU_CTRL_REG,
			   BIT(priv->cpu_port));
	if (ret)
		return ret;

	/* Port isolation by VLAN: start from clean tables */
	ret = rtl8366_reset_vlan(priv);
	if (ret)
		return ret;

	for (i = 0; i < RTL8366S_PORT_NUM_CPU; i++) {
		ret = rtl8366s_write_vlan(priv, RTL8366S_MC_ISO(i),
					  RTL8366S_VID_ISO(i),
					  BIT(i) | BIT(priv->cpu_port),
					  RTL8366S_FID_ISO(i));
		if (ret)
			return ret;
		ret = rtl8366s_set_mc_index(priv, i, RTL8366S_MC_ISO(i));
		if (ret)
			return ret;
	}

	for (i = 0; i < RTL8366S_MAX_BRIDGES; i++) {
		ret = rtl8366s_update_bridge(priv, i);
		if (ret)
			return ret;
	}

	/* The CPU port may send to every port */
	ret = rtl8366s_write_vlan(priv, RTL8366S_MC_ALL, RTL8366S_VID_ALL,
				  RTL8366S_PORT_ALL, RTL8366S_FID_ALL);
	if (ret)
		return ret;
	ret = rtl8366s_set_mc_index(priv, priv->cpu_port, RTL8366S_MC_ALL);
	if (ret)
		return ret;

	ret = rtl8366_enable_vlan4k(priv, true);
	if (ret)
		return ret;

	ret = rtl83xx_setup_user_mdio(ds);
	if (ret) {
		dev_err(priv->dev, "could not set up MDIO bus\n");
		return -ENODEV;
	}

	return 0;
}

static enum dsa_tag_protocol rtl8366s_get_tag_protocol(struct dsa_switch *ds,
						       int port,
						       enum dsa_tag_protocol mp)
{
	return DSA_TAG_PROTO_RTL8366S;
}

static void rtl8366s_phylink_get_caps(struct dsa_switch *ds, int port,
				      struct phylink_config *config)
{
	unsigned long *interfaces = config->supported_interfaces;
	struct realtek_priv *priv = ds->priv;

	if (port == priv->cpu_port) {
		__set_bit(PHY_INTERFACE_MODE_MII, interfaces);
		__set_bit(PHY_INTERFACE_MODE_GMII, interfaces);
		__set_bit(PHY_INTERFACE_MODE_REVMII, interfaces);
		phy_interface_set_rgmii(interfaces);
		config->mac_capabilities = MAC_10 | MAC_100 | MAC_1000FD |
					   MAC_SYM_PAUSE;
	} else {
		__set_bit(PHY_INTERFACE_MODE_GMII, interfaces);
		config->mac_capabilities = MAC_10 | MAC_100 | MAC_1000 |
					   MAC_SYM_PAUSE | MAC_ASYM_PAUSE;
	}
}

static void rtl8366s_mac_config(struct phylink_config *config,
				unsigned int mode,
				const struct phylink_link_state *state)
{
}

static void rtl8366s_mac_link_up(struct phylink_config *config,
				 struct phy_device *phydev, unsigned int mode,
				 phy_interface_t interface, int speed,
				 int duplex, bool tx_pause, bool rx_pause)
{
	struct dsa_port *dp = dsa_phylink_to_port(config);
	struct realtek_priv *priv = dp->ds->priv;
	u32 bits, force;
	int ret;

	/* Only the CPU port is forced, the PHY ports autonegotiate */
	if (dp->index != priv->cpu_port)
		return;

	switch (speed) {
	case SPEED_10:
		bits = RTL8366S_MAC_FORCE_SPEED_10;
		break;
	case SPEED_100:
		bits = RTL8366S_MAC_FORCE_SPEED_100;
		break;
	default:
		bits = RTL8366S_MAC_FORCE_SPEED_1000;
		break;
	}

	bits |= RTL8366S_MAC_FORCE_LINK;
	if (duplex == DUPLEX_FULL)
		bits |= RTL8366S_MAC_FORCE_FULL_DUPLEX;

	/* The port 5 force bits are the high byte */
	ret = regmap_update_bits(priv->map, RTL8366S_MAC_FORCE_REG,
				 RTL8366S_MAC_FORCE_P5_MASK, bits << 8);
	if (ret)
		goto err;

	ret = regmap_read(priv->map, RTL8366S_MAC_FORCE_EN_RD_REG, &force);
	if (ret)
		goto err;

	ret = regmap_write(priv->map, RTL8366S_MAC_FORCE_EN_WR_REG,
			   force | RTL8366S_MAC_FORCE_EN_P5);
	if (ret)
		goto err;

	/* Make sure the CPU port is enabled */
	ret = regmap_update_bits(priv->map, RTL8366S_PECR,
				 BIT(priv->cpu_port), 0);
	if (ret)
		goto err;

	dev_info(priv->dev, "CPU port forced to %d Mbit/s %s duplex\n", speed,
		 duplex == DUPLEX_FULL ? "full" : "half");
	return;
err:
	dev_err(priv->dev, "failed to force the CPU port (%d)\n", ret);
}

static void rtl8366s_mac_link_down(struct phylink_config *config,
				   unsigned int mode, phy_interface_t interface)
{
}

static int rtl8366s_port_enable(struct dsa_switch *ds, int port,
				struct phy_device *phy)
{
	struct realtek_priv *priv = ds->priv;

	return regmap_update_bits(priv->map, RTL8366S_PECR, BIT(port), 0);
}

static void rtl8366s_port_disable(struct dsa_switch *ds, int port)
{
	struct realtek_priv *priv = ds->priv;

	regmap_update_bits(priv->map, RTL8366S_PECR, BIT(port), BIT(port));
}

static int rtl8366s_port_bridge_join(struct dsa_switch *ds, int port,
				     struct dsa_bridge bridge,
				     bool *tx_fwd_offload,
				     struct netlink_ext_ack *extack)
{
	struct realtek_priv *priv = ds->priv;
	struct rtl8366s *rtl = priv->chip_data;
	int slot = -1;
	int ret;
	int i;

	for (i = 0; i < RTL8366S_MAX_BRIDGES; i++) {
		if (rtl->bridge[i] == bridge.dev) {
			slot = i;
			break;
		}
		if (slot < 0 && !rtl->bridge[i])
			slot = i;
	}
	if (slot < 0) {
		NL_SET_ERR_MSG_MOD(extack, "no free hardware bridge");
		return -EOPNOTSUPP;
	}

	rtl->bridge[slot] = bridge.dev;
	rtl->port_slot[port] = slot;

	ret = rtl8366s_update_bridge(priv, slot);
	if (ret)
		goto err;

	ret = rtl8366s_set_mc_index(priv, port, RTL8366S_MC_BR(slot));
	if (ret)
		goto err;

	return 0;
err:
	rtl->port_slot[port] = -1;
	rtl8366s_update_bridge(priv, slot);
	return ret;
}

static void rtl8366s_port_bridge_leave(struct dsa_switch *ds, int port,
				       struct dsa_bridge bridge)
{
	struct realtek_priv *priv = ds->priv;
	struct rtl8366s *rtl = priv->chip_data;
	int slot = rtl->port_slot[port];
	bool used = false;
	int i;

	if (slot < 0)
		return;

	rtl->port_slot[port] = -1;
	rtl8366s_update_bridge(priv, slot);
	rtl8366s_set_mc_index(priv, port, RTL8366S_MC_ISO(port));

	for (i = 0; i < priv->num_ports; i++)
		if (rtl->port_slot[i] == slot)
			used = true;
	if (!used)
		rtl->bridge[slot] = NULL;
}

static int rtl8366s_vlan_filtering(struct dsa_switch *ds, int port,
				   bool vlan_filtering,
				   struct netlink_ext_ack *extack)
{
	/* The DSA core silently accepts a VLAN aware bridge if this operation
	 * is missing, which would bridge the ports without any filtering.
	 * Refuse it instead.
	 */
	if (vlan_filtering) {
		NL_SET_ERR_MSG_MOD(extack, "VLAN filtering is not supported");
		return -EINVAL;
	}

	return 0;
}

static int rtl8366s_change_mtu(struct dsa_switch *ds, int port, int new_mtu)
{
	struct realtek_priv *priv = ds->priv;
	struct rtl8366s *rtl = priv->chip_data;
	unsigned int max_mtu = ETH_DATA_LEN;
	u32 len;
	int i;

	/* Cache the per-port setting and use the biggest one for the switch */
	rtl->max_mtu[port] = new_mtu;
	for (i = 0; i < RTL8366S_NUM_PORTS; i++)
		max_mtu = max(max_mtu, rtl->max_mtu[i]);

	/* Translate to the layer 2 size: Ethernet and VLAN headers and FCS */
	max_mtu += VLAN_ETH_HLEN + ETH_FCS_LEN;

	if (max_mtu <= 1522)
		len = RTL8366S_SGCR_MAX_LENGTH_1522;
	else if (max_mtu <= 1536)
		len = RTL8366S_SGCR_MAX_LENGTH_1536;
	else if (max_mtu <= 1552)
		len = RTL8366S_SGCR_MAX_LENGTH_1552;
	else
		len = RTL8366S_SGCR_MAX_LENGTH_16000;

	return regmap_update_bits(priv->map, RTL8366S_SGCR,
				  RTL8366S_SGCR_MAX_LENGTH_MASK, len);
}

static int rtl8366s_max_mtu(struct dsa_switch *ds, int port)
{
	/* 16000 bytes less headers and FCS. The CPU tag is added by the DSA
	 * core on top of the requested MTU.
	 */
	return 16000 - VLAN_ETH_HLEN - ETH_FCS_LEN;
}

static const struct dsa_switch_ops rtl8366s_switch_ops = {
	.get_tag_protocol = rtl8366s_get_tag_protocol,
	.setup = rtl8366s_setup,
	.phylink_get_caps = rtl8366s_phylink_get_caps,
	.get_strings = rtl8366_get_strings,
	.get_ethtool_stats = rtl8366_get_ethtool_stats,
	.get_sset_count = rtl8366_get_sset_count,
	.port_bridge_join = rtl8366s_port_bridge_join,
	.port_bridge_leave = rtl8366s_port_bridge_leave,
	.port_vlan_filtering = rtl8366s_vlan_filtering,
	.port_enable = rtl8366s_port_enable,
	.port_disable = rtl8366s_port_disable,
	.port_change_mtu = rtl8366s_change_mtu,
	.port_max_mtu = rtl8366s_max_mtu,
};

static const struct phylink_mac_ops rtl8366s_phylink_mac_ops = {
	.mac_config = rtl8366s_mac_config,
	.mac_link_down = rtl8366s_mac_link_down,
	.mac_link_up = rtl8366s_mac_link_up,
};

static const struct realtek_ops rtl8366s_ops = {
	.detect		= rtl8366s_detect,
	.get_vlan_mc	= rtl8366s_get_vlan_mc,
	.set_vlan_mc	= rtl8366s_set_vlan_mc,
	.get_vlan_4k	= rtl8366s_get_vlan_4k,
	.set_vlan_4k	= rtl8366s_set_vlan_4k,
	.get_mc_index	= rtl8366s_get_mc_index,
	.set_mc_index	= rtl8366s_set_mc_index,
	.get_mib_counter = rtl8366s_get_mib_counter,
	.is_vlan_valid	= rtl8366s_is_vlan_valid,
	.enable_vlan	= rtl8366s_enable_vlan,
	.enable_vlan4k	= rtl8366s_enable_vlan4k,
	.phy_read	= rtl8366s_phy_read,
	.phy_write	= rtl8366s_phy_write,
};

static const struct realtek_variant rtl8366s_variant = {
	.ds_ops = &rtl8366s_switch_ops,
	.ops = &rtl8366s_ops,
	.phylink_mac_ops = &rtl8366s_phylink_mac_ops,
	.clk_delay = 10,
	.cmd_read = 0xa9,
	.cmd_write = 0xa8,
	.chip_data_sz = sizeof(struct rtl8366s),
};

static const struct of_device_id rtl8366s_of_match[] = {
	{ .compatible = "realtek,rtl8366s", .data = &rtl8366s_variant, },
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(of, rtl8366s_of_match);

static struct platform_driver rtl8366s_smi_driver = {
	.driver = {
		.name = "rtl8366s-smi",
		.of_match_table = rtl8366s_of_match,
	},
	.probe  = realtek_smi_probe,
	.remove = realtek_smi_remove,
	.shutdown = realtek_smi_shutdown,
};

static struct mdio_driver rtl8366s_mdio_driver = {
	.mdiodrv.driver = {
		.name = "rtl8366s-mdio",
		.of_match_table = rtl8366s_of_match,
	},
	.probe  = realtek_mdio_probe,
	.remove = realtek_mdio_remove,
	.shutdown = realtek_mdio_shutdown,
};

static int rtl8366s_init(void)
{
	int ret;

	ret = realtek_mdio_driver_register(&rtl8366s_mdio_driver);
	if (ret)
		return ret;

	ret = realtek_smi_driver_register(&rtl8366s_smi_driver);
	if (ret) {
		realtek_mdio_driver_unregister(&rtl8366s_mdio_driver);
		return ret;
	}

	return 0;
}
module_init(rtl8366s_init);

static void __exit rtl8366s_exit(void)
{
	realtek_smi_driver_unregister(&rtl8366s_smi_driver);
	realtek_mdio_driver_unregister(&rtl8366s_mdio_driver);
}
module_exit(rtl8366s_exit);

MODULE_DESCRIPTION("Driver for RTL8366S ethernet switch");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("REALTEK_DSA");
