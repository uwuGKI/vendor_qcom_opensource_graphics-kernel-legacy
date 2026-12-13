/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Module-local add/delete from Linux 5.15 lib/plist.c.
 * (C) 2002-2003 Intel Corp, Inaky Perez-Gonzalez
 * (C) 2001-2005 MontaVista Software, Inc., Daniel Walker
 * (C) 2005 Thomas Gleixner
 * Simplifications by Oleg Nesterov
 */
#ifndef __KGSL_PLIST_H
#define __KGSL_PLIST_H

#include <linux/plist.h>

static inline void kgsl_plist_add(struct plist_node *node,
		struct plist_head *head)
{
	struct plist_node *first, *iter, *prev = NULL;
	struct list_head *node_next = &head->node_list;

	WARN_ON(!plist_node_empty(node));
	WARN_ON(!list_empty(&node->prio_list));
	if (plist_head_empty(head))
		goto ins_node;
	first = iter = plist_first(head);
	do {
		if (node->prio < iter->prio) {
			node_next = &iter->node_list;
			break;
		}
		prev = iter;
		iter = list_entry(iter->prio_list.next, struct plist_node,
				prio_list);
	} while (iter != first);
	if (!prev || prev->prio != node->prio)
		list_add_tail(&node->prio_list, &iter->prio_list);
ins_node:
	list_add_tail(&node->node_list, node_next);
}

static inline void kgsl_plist_del(struct plist_node *node,
		struct plist_head *head)
{
	if (!list_empty(&node->prio_list)) {
		if (node->node_list.next != &head->node_list) {
			struct plist_node *next = list_entry(node->node_list.next,
					struct plist_node, node_list);

			if (list_empty(&next->prio_list))
				list_add(&next->prio_list, &node->prio_list);
		}
		list_del_init(&node->prio_list);
	}
	list_del_init(&node->node_list);
}

#endif /* __KGSL_PLIST_H */
