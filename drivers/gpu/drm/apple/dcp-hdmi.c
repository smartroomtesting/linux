// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Native HDMI ports: an external display coprocessor driving a DisplayPort
 * PHY into an on-board DP-to-HDMI converter, as on the M1 and later Pro/Max
 * MacBook Pros, the Mac minis and the Mac Studios. Power, hotplug and the
 * fixed route use the hdmi-hpd, hdmi-pwren and dp2hdmi-pwren GPIOs (see
 * dcp.c and dcp-fabric.c).
 *
 * Like any DisplayPort sink, the converter asks the source for service by
 * pulsing HPD low for 0.5 to 1 ms (IRQ_HPD). It does that on link status
 * changes, on HDMI-CEC TX completion and RX frame arrival, and while it trains
 * an HDMI FRL link to the display, which the modes beyond HDMI 2.0 rates need.
 * The DPTX firmware services a request only once it is told that the sink
 * raised one. This file tells it:
 *
 *  - for every short low pulse on the HPD GPIO while the HDMI link is up,
 *    handling the falling edge in hard IRQ context with a 2 ms hrtimer so an
 *    IRQF_ONESHOT threaded handler does not mask the rising edge for 500 ms,
 *    and waking the threaded HPD handler via irq_wake_thread() if HPD stays
 *    low past 2 ms;
 *  - every 100 ms for a while after the firmware configured an HBR3 link,
 *    the rate those modes use, because not every request of the converter
 *    shows up as a pulse on the GPIO.
 *
 * It also holds the unplug the firmware reports after the converter's HPD
 * blinked as it powered up, while HPD is high again (see struct
 * dcp_hdmi_blink): that display never went away.
 *
 * Every coprocessor with a fixed HDMI-A connector and an HDMI HPD GPIO in
 * its DT node uses this: IRQ_HPD is DisplayPort protocol, and the converter
 * sits behind the same DPTX port on every such board. A firmware that does
 * not take the request answers it with an error; that stops the polling.
 */

#include <linux/atomic.h>
#include <linux/cleanup.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/hrtimer.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include <drm/drm_mode.h>

#include "afk.h"
#include "av.h"
#include "connector.h"
#include "dcp-fabric.h"
#include "dcp-fabric-effects.h"
#include "dcp-hdmi.h"
#include "dcp-internal.h"
#include "dptxep.h"

/* Requests are polled this long after an HBR3 link configuration ... */
#define DCP_HDMI_SERVICE_WINDOW_MS	10000
/* ... at this period. */
#define DCP_HDMI_SERVICE_PERIOD_MS	100

/* DPTX remote port call: the sink raised an IRQ_HPD service request. */
#define DPTX_GROUP_HOTPLUG		8
#define DPTX_CMD_SINK_IRQ		9
#define DPTX_SINK_IRQ_PAD		16

struct dcp_hdmi {
	struct apple_dcp *dcp;
	struct delayed_work work;
	struct hrtimer pulse_timer;
	/* Protects falling_ns, late_rising, claimed_ns, and enabled. */
	spinlock_t lock;
	/* Time of the last falling HPD edge while link is up, or 0. */
	u64 falling_ns;
	/* Time when 2 ms timer counted a high pulse, bounding double-count skip. */
	u64 claimed_ns;
	/* True after 2 ms timer expired low, so the next rising edge wakes HPD. */
	bool late_rising;
	/* True if pulse_timer woke the threaded HPD IRQ handler since enable. */
	bool thread_woken;
	/* True between dcp_hdmi_enable() and dcp_hdmi_disable(). */
	bool enabled;
	/* Set if DPTX firmware refuses DPTX_CMD_SINK_IRQ. */
	bool unsupported;
	/* Short pulses seen and not yet passed on. */
	atomic_t pulses;
	/* Poll requests until this time (jiffies); 0 when not polling. */
	unsigned long poll_until;
	/* The HPD GPIO can be read from hard IRQ context. */
	bool timed_edges;
	/* Work context only. */
	bool announced;
	/* Under lock. */
	struct dcp_hdmi_blink blink;
	struct dcp_hdmi_zero_modes zero_modes;
	/* Orders a held unplug's report against the firmware's replug. */
	struct mutex unplug_lock;
	struct delayed_work unplug_work;
	struct delayed_work zero_modes_work;
};

/*
 * Desktop 26.x keeps dptxport[0] connected while idle and marks the DRM
 * connector connected only after mode export, seconds into the HBR3 polling
 * window. In process context, check the HPD GPIO directly once DCP has booted
 * so the converter's FRL service requests are forwarded before mode export.
 */
static bool dcp_hdmi_early(struct apple_dcp *dcp, bool poll)
{
	struct apple_connector *con = READ_ONCE(dcp->connector);

	return poll && dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP &&
	       READ_ONCE(dcp->active) &&
	       (!con || !READ_ONCE(con->connected)) &&
	       dcp_hdmi_port_attached(dcp);
}

static bool dcp_hdmi_link_up(struct apple_dcp *dcp, bool early)
{
	struct apple_connector *con = READ_ONCE(dcp->connector);

	/*
	 * Desktop 26.x keeps dptxport[0] connected while idle so its firmware
	 * is ready for hotplug; only an attached sink raises IRQ_HPD pulses.
	 */
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP && !early &&
	    (!con || !READ_ONCE(con->connected)))
		return false;

	/* A Type-C display that borrowed this pipeline has its own HPD. */
	return !READ_ONCE(dcp->crashed) && !READ_ONCE(dcp->active_typec_route) &&
	       READ_ONCE(dcp->dptxport[0].enabled) &&
	       READ_ONCE(dcp->dptxport[0].connected);
}

/*
 * No hpd_mutex: the firmware may be waiting for this request while another
 * DPTX call made under that lock is still outstanding. AFK runs concurrent
 * service calls on one endpoint.
 */
static int dcp_hdmi_sink_irq(struct apple_dcp *dcp)
{
	struct apple_epic_service *service = READ_ONCE(dcp->dptxport[0].service);

	if (!service)
		return -ENODEV;
	return afk_service_call(service, DPTX_GROUP_HOTPLUG, DPTX_CMD_SINK_IRQ,
				NULL, 0, DPTX_SINK_IRQ_PAD, NULL, 0,
				DPTX_SINK_IRQ_PAD);
}

static void dcp_hdmi_work(struct work_struct *work)
{
	struct dcp_hdmi *hdmi = container_of(to_delayed_work(work),
					     struct dcp_hdmi, work);
	struct apple_dcp *dcp = hdmi->dcp;
	unsigned long until = READ_ONCE(hdmi->poll_until);
	bool pulse = atomic_xchg(&hdmi->pulses, 0) > 0;
	bool poll = until && time_before(jiffies, until);
	bool early;
	int ret;

	if ((!pulse && !poll) || READ_ONCE(hdmi->unsupported))
		return;
	early = dcp_hdmi_early(dcp, poll);
	/* The link rate can be set before the connection is marked up. */
	if (!dcp_hdmi_link_up(dcp, early))
		goto next;

	ret = dcp_hdmi_sink_irq(dcp);
	if (ret && early) {
		/* Never let a refusal before mode export stop forwarding. */
		dev_dbg(dcp->dev, "HDMI: early converter service request: %d\n", ret);
		goto next;
	}
	if (ret) {
		dev_warn_ratelimited(dcp->dev,
				     "HDMI: converter service request not delivered: %d\n",
				     ret);
		/*
		 * Stop this poll window. A failed allocation or full command
		 * queue does not mean the firmware refused sink IRQs. Allow
		 * a fresh pulse or link configuration to request service.
		 */
		cmpxchg(&hdmi->poll_until, until, 0);
		if (ret != -ENODEV && ret != -ETIMEDOUT &&
		    ret != -ENOMEM && ret != -ENOSPC)
			WRITE_ONCE(hdmi->unsupported, true);
		return;
	}
	if (!hdmi->announced) {
		hdmi->announced = true;
		dev_info(dcp->dev, "HDMI: forwarding converter service requests (%s)\n",
			 pulse ? "HPD pulse" :
			 early ? "HBR3 link, before mode export" : "HBR3 link");
	} else {
		dev_dbg(dcp->dev, "HDMI: converter service request (%s)\n",
			pulse ? "HPD pulse" : early ? "early poll" : "poll");
	}

next:
	if (poll)
		mod_delayed_work(system_freezable_wq, &hdmi->work,
				 msecs_to_jiffies(DCP_HDMI_SERVICE_PERIOD_MS));
}

static enum hrtimer_restart dcp_hdmi_pulse_timer(struct hrtimer *timer)
{
	struct dcp_hdmi *hdmi = container_of(timer, struct dcp_hdmi, pulse_timer);
	struct apple_dcp *dcp = hdmi->dcp;
	bool real_unplug = false;
	bool short_pulse = false;
	unsigned long flags;
	u64 now;
	int level;

	now = ktime_get_ns();
	level = gpiod_get_value(dcp->hdmi_hpd);

	spin_lock_irqsave(&hdmi->lock, flags);
	if (hdmi->enabled && hdmi->falling_ns) {
		hdmi->falling_ns = 0;
		if (level <= 0) {
			hdmi->late_rising = true;
			hdmi->claimed_ns = 0;
			hdmi->thread_woken = dcp->hdmi_hpd_irq > 0;
			real_unplug = true;
		} else {
			hdmi->late_rising = false;
			hdmi->claimed_ns = now ?: 1;
			short_pulse = true;
		}
	}
	spin_unlock_irqrestore(&hdmi->lock, flags);

	if (real_unplug) {
		dcp_dp2hdmi_record_edge(dcp);
		if (dcp->hdmi_hpd_irq > 0)
			irq_wake_thread(dcp->hdmi_hpd_irq, dcp);
	} else if (short_pulse && !READ_ONCE(hdmi->unsupported)) {
		atomic_inc(&hdmi->pulses);
		mod_delayed_work(system_freezable_wq, &hdmi->work, 0);
	}

	return HRTIMER_NORESTART;
}

/*
 * Hard IRQ context, from the HPD GPIO's edge handler, on every edge.
 * Returns true when handled as short-pulse tracking (keeping the IRQF_ONESHOT
 * GPIO edge detector armed), or false when the threaded HPD handler should run.
 */
bool dcp_hdmi_hpd_edge(struct apple_dcp *dcp)
{
	struct dcp_hdmi *hdmi = READ_ONCE(dcp->hdmi);
	enum dcp_hdmi_pulse_action action;
	bool cancel_timer = false;
	unsigned long flags;
	u64 now;
	int level;

	if (!hdmi || !hdmi->timed_edges || READ_ONCE(hdmi->unsupported))
		return false;

	if (!dcp_hdmi_link_up(dcp, false)) {
		spin_lock_irqsave(&hdmi->lock, flags);
		if (hdmi->falling_ns || hdmi->late_rising || hdmi->claimed_ns) {
			hdmi->falling_ns = 0;
			hdmi->late_rising = false;
			hdmi->claimed_ns = 0;
			cancel_timer = true;
		}
		spin_unlock_irqrestore(&hdmi->lock, flags);
		if (cancel_timer)
			hrtimer_try_to_cancel(&hdmi->pulse_timer);
		return false;
	}

	now = ktime_get_ns();
	level = gpiod_get_value(dcp->hdmi_hpd);

	spin_lock_irqsave(&hdmi->lock, flags);
	if (!hdmi->enabled) {
		spin_unlock_irqrestore(&hdmi->lock, flags);
		return false;
	}
	action = dcp_hdmi_classify_edge(&hdmi->falling_ns, &hdmi->late_rising,
					&hdmi->claimed_ns, now, level);
	if (action == DCP_HDMI_PULSE_ARM_TIMER)
		hrtimer_start(&hdmi->pulse_timer,
			      ns_to_ktime(DCP_HDMI_IRQ_HPD_MAX_NS),
			      HRTIMER_MODE_REL);
	spin_unlock_irqrestore(&hdmi->lock, flags);

	switch (action) {
	case DCP_HDMI_PULSE_ARM_TIMER:
		return true;
	case DCP_HDMI_PULSE_CLAIMED:
		return true;
	case DCP_HDMI_PULSE_SHORT:
		hrtimer_try_to_cancel(&hdmi->pulse_timer);
		atomic_inc(&hdmi->pulses);
		mod_delayed_work(system_freezable_wq, &hdmi->work, 0);
		return true;
	case DCP_HDMI_PULSE_PASS:
	default:
		hrtimer_try_to_cancel(&hdmi->pulse_timer);
		return false;
	}
}

void dcp_hdmi_powered_on(struct apple_dcp *dcp)
{
	struct dcp_hdmi *hdmi = READ_ONCE(dcp->hdmi);

	if (!hdmi)
		return;
	scoped_guard(spinlock_irqsave, &hdmi->lock)
		dcp_hdmi_blink_poweron(&hdmi->blink, jiffies);
}

/* From the threaded HPD handler: HPD fell, or rose and held (@debounced). */
void dcp_hdmi_hpd_observed(struct apple_dcp *dcp, bool high, bool debounced)
{
	struct dcp_hdmi *hdmi = READ_ONCE(dcp->hdmi);

	if (!hdmi || (high && !debounced))
		return;
	scoped_guard(spinlock_irqsave, &hdmi->lock) {
		dcp_hdmi_blink_hpd(&hdmi->blink, high, jiffies);
		if (!high) {
			bool cancelled = cancel_delayed_work(&hdmi->zero_modes_work);

			dcp_hdmi_zero_modes_cancel(&hdmi->zero_modes, cancelled);
		} else if (!hdmi->zero_modes.probing) {
			hdmi->zero_modes.auto_probes = 0;
			hdmi->zero_modes.forced_probes = 0;
			hdmi->zero_modes.restore_retries = 0;
		}
	}
}

/*
 * What the DCP drives now: its fixed HDMI connector, on its attachment
 * generation, or no HDMI display (sink NULL) while the HDMI display yields
 * or a Type-C display has the pipeline.
 */
static void dcp_hdmi_attachment(struct apple_dcp *dcp,
				struct dcp_hdmi_attachment *cur)
{
	struct apple_connector *connector = READ_ONCE(dcp->connector);

	*cur = (struct dcp_hdmi_attachment){};
	if (READ_ONCE(dcp->active_typec_route) || READ_ONCE(dcp->hdmi_yielded) ||
	    !connector || connector != dcp->fixed_connector)
		return;
	scoped_guard(mutex, &dcp->modes_lock)
		cur->generation = dcp->modes_generation;
	cur->sink = connector;
}

/*
 * The firmware's unplug of @connector, as dcpep_cb_hotplug() reports it:
 * the display's mode goes, its connector does, and DRM hears of it.
 */
static void dcp_hdmi_report_unplug(struct apple_dcp *dcp,
				   struct apple_connector *connector)
{
	unsigned int action;

	WRITE_ONCE(dcp->ext_backlight, false);
	av_service_unplug(dcp);
	dcp_firmware_metadata_hotplug(dcp, false);
	apple_connector_edid_set_live(connector, false);
	action = dcp_mode_hotplug(&dcp->mode_state, false, &connector->connected);
	dcp_handle_hotplug_actions(dcp, action);
}

static void dcp_hdmi_unplug_work(struct work_struct *work)
{
	struct dcp_hdmi *hdmi = container_of(to_delayed_work(work),
					     struct dcp_hdmi, unplug_work);
	struct apple_dcp *dcp = hdmi->dcp;
	enum dcp_hdmi_blink_action action;
	struct dcp_hdmi_attachment cur;
	int level;

	guard(mutex)(&hdmi->unplug_lock);
	dcp_hdmi_attachment(dcp, &cur);
	level = gpiod_get_value_cansleep(dcp->hdmi_hpd);
	scoped_guard(spinlock_irqsave, &hdmi->lock)
		action = dcp_hdmi_blink_check(&hdmi->blink, level, jiffies, &cur);

	switch (action) {
	case DCP_HDMI_BLINK_WAIT:
		mod_delayed_work(system_freezable_wq, &hdmi->unplug_work,
				 msecs_to_jiffies(DCP_HDMI_HPD_DEBOUNCE_MS));
		break;
	case DCP_HDMI_BLINK_REPORT:
		dev_info(dcp->dev, "HDMI: reporting the held unplug (HPD %s)\n",
			 level > 0 ? "high, no replug" : "low");
		/* Still the attachment the unplug was held for. */
		dcp_hdmi_report_unplug(dcp, cur.sink);
		break;
	case DCP_HDMI_BLINK_NONE:
		break;
	}
}

/*
 * From dcpep_cb_hotplug(), for an unplug of the fixed HDMI display. True:
 * the unplug is held, the caller only lets the display's mode go.
 */
bool dcp_hdmi_hold_unplug(struct apple_dcp *dcp)
{
	struct dcp_hdmi *hdmi = READ_ONCE(dcp->hdmi);
	struct dcp_hdmi_attachment cur;
	bool held, again;

	if (!hdmi)
		return false;

	guard(mutex)(&hdmi->unplug_lock);
	/* A Type-C display that borrowed this pipeline has its own HPD. */
	dcp_hdmi_attachment(dcp, &cur);
	if (cur.sink && !READ_ONCE(cur.sink->connected))
		cur.sink = NULL;
	scoped_guard(spinlock_irqsave, &hdmi->lock) {
		again = hdmi->blink.held;
		held = dcp_hdmi_blink_unplug(&hdmi->blink, jiffies, &cur);
		again &= held;
	}
	if (held && !again) {
		dev_info(dcp->dev, "HDMI: DCP dropped the display after its converter's power-up HPD blink, holding the unplug\n");
		mod_delayed_work(system_freezable_wq, &hdmi->unplug_work,
				 msecs_to_jiffies(DCP_HDMI_HPD_DEBOUNCE_MS));
	}
	return held;
}

/*
 * From dcpep_cb_hotplug(), for a plug. True: it ends a held unplug of the
 * same attachment, so the display's connector never left and the caller
 * must retrain its mode.
 */
bool dcp_hdmi_replugged(struct apple_dcp *dcp)
{
	struct dcp_hdmi *hdmi = READ_ONCE(dcp->hdmi);
	struct dcp_hdmi_attachment cur;
	bool held;

	if (!hdmi)
		return false;

	guard(mutex)(&hdmi->unplug_lock);
	dcp_hdmi_attachment(dcp, &cur);
	scoped_guard(spinlock_irqsave, &hdmi->lock)
		held = dcp_hdmi_blink_replug(&hdmi->blink, &cur);
	if (held) {
		cancel_delayed_work(&hdmi->unplug_work);
		dev_info(dcp->dev, "HDMI: DCP plugged the display again, its unplug is dropped\n");
	}
	return held;
}

/*
 * The DCP leaves its HDMI attachment (@why): the HDMI display yields, or a
 * Type-C display or any other attachment takes the pipeline. A held unplug
 * is dropped without a report, as the yield reports the HDMI display gone
 * itself; nothing of it may reach the next sink.
 */
void dcp_hdmi_drop_hold(struct apple_dcp *dcp, const char *why)
{
	struct dcp_hdmi *hdmi = READ_ONCE(dcp->hdmi);
	bool held;

	/* The unplug held for a powered-off HDMI output (dcpep_cb_hotplug()) ends too. */
	dcp_hdmi_off_hold_end(dcp);
	if (!hdmi)
		return;

	guard(mutex)(&hdmi->unplug_lock);
	scoped_guard(spinlock_irqsave, &hdmi->lock) {
		bool cancelled = cancel_delayed_work(&hdmi->zero_modes_work);

		held = dcp_hdmi_blink_drop(&hdmi->blink);
		dcp_hdmi_zero_modes_cancel(&hdmi->zero_modes, cancelled);
	}
	cancel_delayed_work(&hdmi->unplug_work);
	if (held)
		dev_info(dcp->dev, "HDMI: held unplug dropped, %s\n", why);
}

/*
 * Drop any power-up blink hold without cancelling zero-mode recovery. Called
 * from dcp_fabric_hdmi_reprobe() under dcp_typec_fabric_lock (matching
 * dcp_hdmi_drop_hold()'s fabric_lock -> unplug_lock -> lock order) only once
 * a re-probe is about to disturb the link.
 */
void dcp_hdmi_drop_blink(struct apple_dcp *dcp)
{
	struct dcp_hdmi *hdmi = READ_ONCE(dcp->hdmi);

	if (!hdmi)
		return;

	guard(mutex)(&hdmi->unplug_lock);
	scoped_guard(spinlock_irqsave, &hdmi->lock)
		dcp_hdmi_blink_drop(&hdmi->blink);
	cancel_delayed_work(&hdmi->unplug_work);
}

static bool dcp_hdmi_zero_modes_supported(struct apple_dcp *dcp)
{
	if (dcp->external || dcp_is_retained_external(dcp) || iomfb_is_m4(dcp))
		return false;

	switch (dcp->fw_compat) {
	case DCP_FIRMWARE_V_13_5:
	case DCP_FIRMWARE_V_14_7_TEMPLATE:
	case DCP_FIRMWARE_V_26_6_DESKTOP:
	case DCP_FIRMWARE_V_27_0:
		return true;
	default:
		return false;
	}
}

static bool dcp_hdmi_zero_modes_blocked(struct apple_dcp *dcp)
{
	return READ_ONCE(dcp->crashed) || READ_ONCE(dcp->quiescing) ||
	       READ_ONCE(dcp->active_typec_route) ||
	       READ_ONCE(dcp->hdmi_yielded);
}

static void dcp_hdmi_zero_modes_work(struct work_struct *work)
{
	struct dcp_hdmi *hdmi = container_of(to_delayed_work(work),
					     struct dcp_hdmi, zero_modes_work);
	struct apple_dcp *dcp = hdmi->dcp;
	unsigned int delay_ms = 0;
	u64 gen = 0;
	u32 attempt = 0;
	bool run, is_auto = false, is_restore = false;
	bool link_down = false, again = false, recovered = false;
	int ret;

	scoped_guard(spinlock_irqsave, &hdmi->lock)
		run = dcp_hdmi_zero_modes_probe_start(&hdmi->zero_modes,
						      hdmi->enabled, &gen,
						      &attempt, &is_auto,
						      &is_restore);
	if (!run)
		return;

	if (READ_ONCE(dcp->nr_modes)) {
		ret = -EALREADY;
		goto done;
	}
	if (dcp_hdmi_zero_modes_blocked(dcp)) {
		ret = -ENODEV;
		goto done;
	}

	if (is_restore)
		dev_info(dcp->dev,
			 "HDMI: restoring link on sink with 0 valid modes (retry %u/%u)\n",
			 attempt, DCP_HDMI_ZERO_MODES_RESTORE_RETRIES);
	else if (is_auto)
		dev_info(dcp->dev,
			 "HDMI: re-probing sink with 0 valid modes (probe %u/%u)\n",
			 attempt, DCP_HDMI_ZERO_MODES_PROBES);
	else
		dev_info(dcp->dev,
			 "HDMI: re-probing sink with 0 valid modes (forced detect)\n");

	ret = dcp_fabric_hdmi_reprobe(dcp, &link_down);
	if (is_restore && ret)
		link_down = true;
	if (ret && ret != -EALREADY && ret != -ENOLINK && ret != -ENODEV)
		dev_dbg(dcp->dev, "HDMI: zero-modes re-probe returned %d\n", ret);

done:
	scoped_guard(spinlock_irqsave, &hdmi->lock) {
		if (hdmi->zero_modes.generation == gen &&
		    (ret == -EALREADY || ret == -ENOLINK || ret == -ENODEV)) {
			recovered = dcp_hdmi_zero_modes_cancel(&hdmi->zero_modes,
							       true) &&
				    ret == -EALREADY;
		} else {
			again = dcp_hdmi_zero_modes_probe_end(&hdmi->zero_modes,
							      hdmi->enabled,
							      jiffies,
							      link_down,
							      &delay_ms);
			if (again)
				mod_delayed_work(system_freezable_wq,
						 &hdmi->zero_modes_work,
						 msecs_to_jiffies(delay_ms));
		}
	}
	if (recovered) {
		struct apple_connector *con = READ_ONCE(dcp->connector);

		dev_info(dcp->dev, "HDMI: recovered valid modes (%u modes)\n",
			 READ_ONCE(dcp->nr_modes));
		if (con && con == dcp->fixed_connector &&
		    !READ_ONCE(dcp->active_typec_route))
			dcp_queue_hotplug(con);
	}
	if (again)
		dev_dbg(dcp->dev,
			"HDMI: next zero-modes re-probe armed in %u ms\n",
			delay_ms);
}

/*
 * From dcp_hotplug(), for the fixed HDMI connector. Arms bounded re-probing if
 * DCP reported the sink connected with zero valid modes while HPD stays high,
 * and clears recovery state once valid modes arrive or HPD drops.
 *
 * Lifetime: dcp_comp_unbind() drains connector->hotplug_wq and disables
 * dcp_hdmi before devm runs dcp_hdmi_release(), so READ_ONCE(dcp->hdmi) stays
 * valid across hotplug, modes_replace, and connector detect callbacks.
 */
void dcp_hdmi_hotplug(struct apple_dcp *dcp, bool connected)
{
	struct dcp_hdmi *hdmi = READ_ONCE(dcp->hdmi);
	unsigned int delay_ms = 0;
	bool arm = false;

	if (!hdmi || !dcp_hdmi_zero_modes_supported(dcp) ||
	    READ_ONCE(dcp->active_typec_route))
		return;

	if (!connected) {
		/*
		 * Only clear when HPD actually dropped: a disconnect emitted
		 * during our own DPTX re-probe keeps its bounded retry count
		 * intact while HPD stays high.
		 */
		if (dcp->hdmi_hpd && gpiod_get_value_cansleep(dcp->hdmi_hpd) == 0) {
			scoped_guard(spinlock_irqsave, &hdmi->lock) {
				bool cancelled = cancel_delayed_work(&hdmi->zero_modes_work);

				dcp_hdmi_zero_modes_cancel(&hdmi->zero_modes,
							   cancelled);
			}
		}
		return;
	}

	if (READ_ONCE(dcp->nr_modes)) {
		scoped_guard(spinlock_irqsave, &hdmi->lock) {
			bool cancelled = cancel_delayed_work(&hdmi->zero_modes_work);

			dcp_hdmi_zero_modes_cancel(&hdmi->zero_modes, cancelled);
		}
		return;
	}

	if (dcp_hdmi_zero_modes_blocked(dcp))
		return;
	if (!dcp->hdmi_hpd || gpiod_get_value_cansleep(dcp->hdmi_hpd) <= 0)
		return;

	/*
	 * Recheck nr_modes and state flags under hdmi->lock so a concurrent
	 * dcp_modes_replace() -> dcp_hdmi_modes_ready() is totally ordered
	 * with arming.
	 */
	scoped_guard(spinlock_irqsave, &hdmi->lock) {
		if (!READ_ONCE(dcp->nr_modes) &&
		    !dcp_hdmi_zero_modes_blocked(dcp))
			arm = dcp_hdmi_zero_modes_arm(&hdmi->zero_modes,
						      hdmi->enabled, jiffies,
						      &delay_ms);
		if (arm)
			mod_delayed_work(system_freezable_wq,
					 &hdmi->zero_modes_work,
					 msecs_to_jiffies(delay_ms));
	}
	if (arm)
		dev_info(dcp->dev,
			 "HDMI: connected with 0 valid modes while HPD high, re-probing in %u ms\n",
			 delay_ms);
}

/*
 * From dcp_modes_replace(), when a mode catalog is published on the fixed HDMI
 * connector.
 * - @nr_modes > 0: cancels pending zero-modes re-probes and returns true if
 *   this catalog recovered a wedged fixed HDMI sink so the caller queues a
 *   hotplug update even when connector->connected stayed true.
 * - @nr_modes == 0: returns true if an already-connected supported fixed HDMI
 *   sink has not yet armed recovery (for example, after a DPMS-off standby
 *   blink held connector->connected true and returned with 0 valid modes), so
 *   dcp_hotplug() runs dcp_hdmi_hotplug() and arms bounded recovery.
 */
bool dcp_hdmi_modes_ready(struct apple_dcp *dcp, unsigned int nr_modes)
{
	struct dcp_hdmi *hdmi = READ_ONCE(dcp->hdmi);
	struct apple_connector *con;
	bool recovered;

	if (!hdmi || !dcp_hdmi_zero_modes_supported(dcp) ||
	    READ_ONCE(dcp->active_typec_route))
		return false;

	con = READ_ONCE(dcp->connector);
	if (!con || con != dcp->fixed_connector)
		return false;

	if (!nr_modes) {
		bool need_arm;

		if (!READ_ONCE(con->connected) ||
		    dcp_hdmi_zero_modes_blocked(dcp))
			return false;
		scoped_guard(spinlock_irqsave, &hdmi->lock)
			need_arm = hdmi->enabled && !hdmi->zero_modes.wedged;
		return need_arm;
	}

	scoped_guard(spinlock_irqsave, &hdmi->lock) {
		bool cancelled = cancel_delayed_work(&hdmi->zero_modes_work);

		recovered = dcp_hdmi_zero_modes_cancel(&hdmi->zero_modes,
						       cancelled);
	}
	if (recovered)
		dev_info(dcp->dev, "HDMI: recovered valid modes (%u modes)\n",
			 nr_modes);
	return recovered;
}

/*
 * Called from forced DRM connector detection: if a fixed HDMI sink is wedged
 * with 0 valid modes while HPD stays high (including if a previous probe's
 * reconnect failed and left the connector disconnected while wedged), queue an
 * asynchronous rate-limited recovery re-probe without blocking under DRM
 * modeset locks.
 */
void dcp_hdmi_probe_zero_modes(struct apple_connector *connector,
			       bool connected)
{
	struct platform_device *pdev = READ_ONCE(connector->dcp);
	struct apple_dcp *dcp;
	struct dcp_hdmi *hdmi;
	bool queue = false;

	if (!pdev)
		return;
	dcp = platform_get_drvdata(pdev);
	if (!dcp || !dcp_hdmi_zero_modes_supported(dcp) ||
	    connector != dcp->fixed_connector)
		return;
	hdmi = READ_ONCE(dcp->hdmi);
	if (!hdmi)
		return;
	if (dcp_hdmi_zero_modes_blocked(dcp) || READ_ONCE(dcp->nr_modes))
		return;

	scoped_guard(spinlock_irqsave, &hdmi->lock) {
		if (!READ_ONCE(dcp->nr_modes) &&
		    (connected || hdmi->zero_modes.wedged))
			queue = dcp_hdmi_zero_modes_probe(&hdmi->zero_modes,
							  hdmi->enabled,
							  jiffies);
		if (queue)
			mod_delayed_work(system_freezable_wq,
					 &hdmi->zero_modes_work, 0);
	}
	if (queue)
		dev_info(dcp->dev,
			 "HDMI: forced detect on sink with 0 valid modes, probing recovery\n");
}

/* From DPTX DidChangeLinkConfiguration, with the rate that is now set. */
void dcp_hdmi_link_configured(struct apple_dcp *dcp, u32 link_rate)
{
	struct dcp_hdmi *hdmi = READ_ONCE(dcp->hdmi);
	unsigned long until;

	if (!hdmi || READ_ONCE(hdmi->unsupported))
		return;
	if (link_rate != LINK_RATE_HBR3) {
		WRITE_ONCE(hdmi->poll_until, 0);
		return;
	}
	/*
	 * Desktop 26.x configures a pre-boot HBR3 link before DCP finishes
	 * booting and tears it down ~500 ms later before re-enumerating the
	 * converter and configuring the real HBR3 link. Ignore the pre-boot
	 * configuration so early polling starts only on the post-boot link.
	 */
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP &&
	    !READ_ONCE(dcp->active))
		return;

	until = jiffies + msecs_to_jiffies(DCP_HDMI_SERVICE_WINDOW_MS);
	WRITE_ONCE(hdmi->poll_until, until ?: 1);
	mod_delayed_work(system_freezable_wq, &hdmi->work, 0);
}

void dcp_hdmi_enable(struct apple_dcp *dcp)
{
	struct dcp_hdmi *hdmi = READ_ONCE(dcp->hdmi);

	if (!hdmi)
		return;

	enable_delayed_work(&hdmi->work);
	enable_delayed_work(&hdmi->unplug_work);
	enable_delayed_work(&hdmi->zero_modes_work);
	scoped_guard(spinlock_irqsave, &hdmi->lock) {
		hdmi->falling_ns = 0;
		hdmi->claimed_ns = 0;
		hdmi->late_rising = false;
		hdmi->thread_woken = false;
		hdmi->enabled = true;
	}
}

/* Returns with no request in flight; later edges queue nothing. */
void dcp_hdmi_disable(struct apple_dcp *dcp)
{
	struct dcp_hdmi *hdmi = READ_ONCE(dcp->hdmi);
	bool wait_irq = false;

	if (!hdmi)
		return;

	scoped_guard(spinlock_irqsave, &hdmi->lock) {
		hdmi->enabled = false;
		hdmi->falling_ns = 0;
		hdmi->claimed_ns = 0;
		hdmi->late_rising = false;
	}
	hrtimer_cancel(&hdmi->pulse_timer);
	scoped_guard(spinlock_irqsave, &hdmi->lock) {
		wait_irq = hdmi->thread_woken;
		hdmi->thread_woken = false;
	}
	if (wait_irq && dcp->hdmi_hpd_irq > 0)
		synchronize_irq(dcp->hdmi_hpd_irq);
	disable_delayed_work_sync(&hdmi->work);
	/* An unplug still held stays unreported: the connector keeps its state. */
	disable_delayed_work_sync(&hdmi->unplug_work);
	disable_delayed_work_sync(&hdmi->zero_modes_work);
	scoped_guard(spinlock_irqsave, &hdmi->lock) {
		dcp_hdmi_blink_reset(&hdmi->blink);
		dcp_hdmi_zero_modes_reset(&hdmi->zero_modes);
	}
}

static void dcp_hdmi_release(void *data)
{
	struct dcp_hdmi *hdmi = data;

	/* The HPD IRQ was requested later, so it is already freed. */
	WRITE_ONCE(hdmi->dcp->hdmi, NULL);
	scoped_guard(spinlock_irqsave, &hdmi->lock) {
		hdmi->enabled = false;
		hdmi->falling_ns = 0;
		hdmi->claimed_ns = 0;
		hdmi->late_rising = false;
	}
	hrtimer_cancel(&hdmi->pulse_timer);
	disable_delayed_work_sync(&hdmi->work);
	disable_delayed_work_sync(&hdmi->unplug_work);
	disable_delayed_work_sync(&hdmi->zero_modes_work);
}

/*
 * Called from probe once the HPD GPIO is known and before its IRQ is
 * requested, so that the IRQ is released before this state on unbind.
 */
int dcp_hdmi_init(struct apple_dcp *dcp)
{
	struct dcp_hdmi *hdmi;
	int ret;

	if (!dcp->hdmi_hpd ||
	    dcp->fixed_connector_type != DRM_MODE_CONNECTOR_HDMIA)
		return 0;

	hdmi = devm_kzalloc(dcp->dev, sizeof(*hdmi), GFP_KERNEL);
	if (!hdmi)
		return -ENOMEM;

	hdmi->dcp = dcp;
	spin_lock_init(&hdmi->lock);
	atomic_set(&hdmi->pulses, 0);
	hdmi->timed_edges = !gpiod_cansleep(dcp->hdmi_hpd);
	hrtimer_setup(&hdmi->pulse_timer, dcp_hdmi_pulse_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);
	INIT_DELAYED_WORK(&hdmi->work, dcp_hdmi_work);
	mutex_init(&hdmi->unplug_lock);
	INIT_DELAYED_WORK(&hdmi->unplug_work, dcp_hdmi_unplug_work);
	INIT_DELAYED_WORK(&hdmi->zero_modes_work, dcp_hdmi_zero_modes_work);
	/* Balanced by dcp_hdmi_enable() once the DPTX endpoint may be used. */
	disable_delayed_work(&hdmi->work);
	disable_delayed_work(&hdmi->unplug_work);
	disable_delayed_work(&hdmi->zero_modes_work);

	ret = devm_add_action_or_reset(dcp->dev, dcp_hdmi_release, hdmi);
	if (ret)
		return ret;

	WRITE_ONCE(dcp->hdmi, hdmi);
	if (!hdmi->timed_edges)
		dev_info(dcp->dev, "HDMI: HPD GPIO can sleep, converter requests are polled only\n");
	return 0;
}
