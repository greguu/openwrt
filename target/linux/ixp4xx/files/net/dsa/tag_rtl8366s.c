// SPDX-License-Identifier: GPL-2.0
/*
 * Handler for the Realtek RTL8366S/SR 4 byte DSA switch tag
 *
 * The tag has the same layout as the one of the RTL8366RB (see tag_rtl4_a.c)
 * but the protocol nibble is 9 instead of 0xa:
 *
 * -------------------------------------------------
 * | MAC DA | MAC SA | 0x8899 | 2 bytes tag | Type |
 * -------------------------------------------------
 *
 * The tag is a 16 bit big endian word. On transmit the upper four bits hold
 * the protocol (9) and the lower bits the destination port mask. On receive
 * the lower bits hold the source port number. This driver ignores the
 * protocol nibble on receive.
 */

#include <linux/etherdevice.h>
#include <linux/bits.h>

#include "tag.h"

#define RTL8366S_NAME		"rtl8366s"

#define RTL8366S_HDR_LEN	4
#define RTL8366S_PROTOCOL_SHIFT	12
#define RTL8366S_PROTOCOL	0x9
#define RTL8366S_RX_PORT_MASK	GENMASK(5, 0)

static struct sk_buff *rtl8366s_tag_xmit(struct sk_buff *skb,
					 struct net_device *dev)
{
	struct dsa_port *dp = dsa_user_to_port(dev);
	__be16 *p;
	u8 *tag;
	u16 out;

	/* Pad out to at least 60 bytes */
	if (unlikely(__skb_put_padto(skb, ETH_ZLEN, false)))
		return NULL;

	skb_push(skb, RTL8366S_HDR_LEN);

	dsa_alloc_etype_header(skb, RTL8366S_HDR_LEN);
	tag = dsa_etype_header_pos_tx(skb);

	/* Set Ethertype */
	p = (__be16 *)tag;
	*p = htons(ETH_P_REALTEK);

	/* The lower bits are the mask of the destination ports */
	out = (RTL8366S_PROTOCOL << RTL8366S_PROTOCOL_SHIFT) | BIT(dp->index);

	p = (__be16 *)(tag + 2);
	*p = htons(out);

	return skb;
}

static struct sk_buff *rtl8366s_tag_rcv(struct sk_buff *skb,
					struct net_device *dev)
{
	u16 protport;
	__be16 *p;
	u16 etype;
	u8 *tag;
	u8 port;

	if (unlikely(!pskb_may_pull(skb, RTL8366S_HDR_LEN)))
		return NULL;

	tag = dsa_etype_header_pos_rx(skb);
	p = (__be16 *)tag;
	etype = ntohs(*p);
	if (etype != ETH_P_REALTEK) {
		/* Untagged frames must not pass through: the DSA core
		 * re-injects them as ETH_P_XDSA and they would loop back
		 * into this handler forever.
		 */
		netdev_dbg(dev, "non-realtek ethertype 0x%04x, drop\n", etype);
		return NULL;
	}

	p = (__be16 *)(tag + 2);
	protport = ntohs(*p);
	port = protport & RTL8366S_RX_PORT_MASK;

	skb->dev = dsa_conduit_find_user(dev, 0, port);
	if (!skb->dev) {
		netdev_dbg(dev, "could not find user for port %d\n", port);
		return NULL;
	}

	/* Remove the tag and recalculate the checksum */
	skb_pull_rcsum(skb, RTL8366S_HDR_LEN);

	dsa_strip_etype_header(skb, RTL8366S_HDR_LEN);

	dsa_default_offload_fwd_mark(skb);

	return skb;
}

static const struct dsa_device_ops rtl8366s_netdev_ops = {
	.name	= RTL8366S_NAME,
	.proto	= DSA_TAG_PROTO_RTL8366S,
	.xmit	= rtl8366s_tag_xmit,
	.rcv	= rtl8366s_tag_rcv,
	.needed_headroom = RTL8366S_HDR_LEN,
};
module_dsa_tag_driver(rtl8366s_netdev_ops);

MODULE_DESCRIPTION("DSA tag driver for the Realtek RTL8366S 4 byte protocol 9 tags");
MODULE_LICENSE("GPL");
MODULE_ALIAS_DSA_TAG_DRIVER(DSA_TAG_PROTO_RTL8366S, RTL8366S_NAME);
