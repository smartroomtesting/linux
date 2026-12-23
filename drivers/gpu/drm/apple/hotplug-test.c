// SPDX-License-Identifier: GPL-2.0-only OR MIT
#include <kunit/test.h>
#include <linux/platform_device.h>

#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_client.h>
#include <drm/drm_edid.h>
#include <drm/drm_kunit_helpers.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_modeset_lock.h>

#include "connector.h"

struct hotplug_fixture {
	struct drm_device *drm;
	struct apple_connector connector;
	struct apple_dcp dcp;
	struct platform_device pipeline;
	struct drm_client_dev observer;
	enum drm_connector_status observed_status;
	u64 observed_link_status;
	unsigned int notifications;
	unsigned int detects;
	unsigned int mode_probes;
	bool notification_locked;
};

static enum drm_connector_status hotplug_detect(struct drm_connector *connector, bool force)
{
	struct hotplug_fixture *fixture = container_of(to_apple_connector(connector),
							    struct hotplug_fixture, connector);

	fixture->detects++;
	return apple_connector_detect(connector, force);
}

static int hotplug_get_modes(struct drm_connector *connector)
{
	struct hotplug_fixture *fixture = container_of(to_apple_connector(connector),
							    struct hotplug_fixture, connector);

	fixture->mode_probes++;
	return 0;
}

static const struct drm_connector_funcs hotplug_connector_funcs = {
	.detect = hotplug_detect,
	.reset = drm_atomic_helper_connector_reset,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_connector_helper_funcs hotplug_connector_helper_funcs = {
	.get_modes = hotplug_get_modes,
};

static int hotplug_observe(struct drm_client_dev *client)
{
	struct hotplug_fixture *fixture = container_of(client, struct hotplug_fixture, observer);

	fixture->notifications++;
	fixture->observed_status = fixture->connector.base.status;
	fixture->observed_link_status = fixture->connector.base.state->link_status;
	fixture->notification_locked = mutex_is_locked(&client->dev->mode_config.mutex) ||
		drm_modeset_is_locked(&client->dev->mode_config.connection_mutex);
	return 0;
}

static const struct drm_client_funcs hotplug_observer_funcs = {
	.hotplug = hotplug_observe,
};

static void hotplug_cleanup(void *data)
{
	struct hotplug_fixture *fixture = data;

	mutex_lock(&fixture->drm->clientlist_mutex);
	list_del_init(&fixture->observer.list);
	mutex_unlock(&fixture->drm->clientlist_mutex);
	cancel_work_sync(&fixture->connector.hotplug_wq);
	cancel_work_sync(&fixture->connector.bl_sync_wq);
	cancel_work_sync(&fixture->connector.bl_commit_wq);
	cancel_delayed_work_sync(&fixture->dcp.hotplug_retrain_retry_wq);
	apple_connector_invalidate_edid(&fixture->connector);
	mutex_destroy(&fixture->connector.bl_lock);
}

static void hotplug_retry_noop(struct work_struct *work)
{
}

static int hotplug_test_init(struct kunit *test)
{
	struct hotplug_fixture *fixture;
	struct drm_connector *connector;
	struct device *dev;
	int ret;

	fixture = kunit_kzalloc(test, sizeof(*fixture), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, fixture);
	test->priv = fixture;
	dev = drm_kunit_helper_alloc_device(test);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	fixture->drm = __drm_kunit_helper_alloc_drm_device(test, dev,
							   sizeof(*fixture->drm), 0,
							   DRIVER_MODESET | DRIVER_ATOMIC);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, fixture->drm);
	connector = &fixture->connector.base;
	ret = drmm_connector_init(fixture->drm, connector, &hotplug_connector_funcs,
				  DRM_MODE_CONNECTOR_DisplayPort, NULL);
	KUNIT_ASSERT_EQ(test, ret, 0);
	drm_connector_helper_add(connector, &hotplug_connector_helper_funcs);
	connector->polled = DRM_CONNECTOR_POLL_HPD;
	drm_atomic_helper_connector_reset(connector);
	KUNIT_ASSERT_NOT_NULL(test, connector->state);
	apple_connector_edid_init(&fixture->connector);
	apple_connector_backlight_init(&fixture->connector);
	INIT_WORK(&fixture->connector.hotplug_wq, dcp_hotplug);
	INIT_DELAYED_WORK(&fixture->dcp.hotplug_retrain_retry_wq, hotplug_retry_noop);
	fixture->dcp.dev = dev;
	fixture->dcp.connector = &fixture->connector;
	fixture->dcp.nr_modes = 1;
	spin_lock_init(&fixture->dcp.mode_state.lock);
	fixture->dcp.mode_state.valid = true;
	platform_set_drvdata(&fixture->pipeline, &fixture->dcp);
	apple_connector_set_pipeline(&fixture->connector, &fixture->pipeline);
	fixture->observer.dev = fixture->drm;
	fixture->observer.name = "apple-hotplug-observer";
	fixture->observer.funcs = &hotplug_observer_funcs;
	mutex_lock(&fixture->drm->clientlist_mutex);
	list_add(&fixture->observer.list, &fixture->drm->clientlist);
	mutex_unlock(&fixture->drm->clientlist_mutex);
	return kunit_add_action_or_reset(test, hotplug_cleanup, fixture);
}

static void hotplug_expect_notification(struct kunit *test,
					enum drm_connector_status status)
{
	struct hotplug_fixture *fixture = test->priv;

	KUNIT_EXPECT_EQ(test, fixture->connector.base.status, status);
	KUNIT_EXPECT_EQ(test, fixture->observed_status, status);
	KUNIT_EXPECT_EQ(test, fixture->notifications, 1U);
	KUNIT_EXPECT_EQ(test, fixture->detects, 1U);
	KUNIT_EXPECT_EQ(test, fixture->mode_probes, 0U);
	KUNIT_EXPECT_FALSE(test, fixture->notification_locked);
}

static void hotplug_connected(struct kunit *test)
{
	struct hotplug_fixture *fixture = test->priv;

	fixture->connector.base.status = connector_status_disconnected;
	fixture->connector.connected = true;
	dcp_hotplug(&fixture->connector.hotplug_wq);
	hotplug_expect_notification(test, connector_status_connected);
}

static void hotplug_disconnected(struct kunit *test)
{
	struct hotplug_fixture *fixture = test->priv;

	fixture->connector.base.status = connector_status_connected;
	fixture->connector.connected = false;
	dcp_hotplug(&fixture->connector.hotplug_wq);
	hotplug_expect_notification(test, connector_status_disconnected);
}

static void hotplug_retrain(struct kunit *test)
{
	struct hotplug_fixture *fixture = test->priv;

	fixture->connector.base.status = connector_status_connected;
	fixture->connector.connected = true;
	fixture->dcp.mode_state.valid = false;
	dcp_hotplug(&fixture->connector.hotplug_wq);
	hotplug_expect_notification(test, connector_status_connected);
	KUNIT_EXPECT_EQ(test, fixture->observed_link_status, (u64)DRM_MODE_LINK_STATUS_BAD);
}

static void hotplug_hdmi_before_modeset(struct kunit *test)
{
	struct hotplug_fixture *fixture = test->priv;
	struct apple_connector *connector = &fixture->connector;

	fixture->dcp.fixed_connector = connector;
	fixture->dcp.fixed_connector_type = DRM_MODE_CONNECTOR_HDMIA;
	fixture->dcp.mode_state.valid = false;
	connector->base.status = connector_status_disconnected;
	connector->connected = true;
	KUNIT_ASSERT_NULL(test, connector->base.state->crtc);

	dcp_hotplug(&connector->hotplug_wq);
	hotplug_expect_notification(test, connector_status_connected);
	KUNIT_EXPECT_EQ(test, fixture->observed_link_status, (u64)DRM_MODE_LINK_STATUS_GOOD);
	KUNIT_EXPECT_EQ(test, fixture->dcp.hotplug_retrains, 0U);

	/* A later notification must not clear an existing failure either. */
	drm_connector_set_link_status_property(&connector->base, DRM_MODE_LINK_STATUS_BAD);
	dcp_hotplug(&connector->hotplug_wq);
	KUNIT_EXPECT_EQ(test, fixture->notifications, 2U);
	KUNIT_EXPECT_EQ(test, fixture->observed_link_status, (u64)DRM_MODE_LINK_STATUS_BAD);
	KUNIT_EXPECT_EQ(test, fixture->dcp.hotplug_retrains, 0U);
}

static void hotplug_unrouted(struct kunit *test)
{
	struct hotplug_fixture *fixture = test->priv;

	fixture->connector.base.status = connector_status_connected;
	fixture->connector.connected = false;
	apple_connector_set_pipeline(&fixture->connector, NULL);
	dcp_hotplug(&fixture->connector.hotplug_wq);
	hotplug_expect_notification(test, connector_status_disconnected);
}

static void hotplug_forced_on(struct kunit *test)
{
	struct hotplug_fixture *fixture = test->priv;

	fixture->connector.base.force = DRM_FORCE_ON;
	fixture->connector.base.status = connector_status_connected;
	fixture->connector.connected = false;
	dcp_hotplug(&fixture->connector.hotplug_wq);
	hotplug_expect_notification(test, connector_status_connected);
}

static void hotplug_forced_digital(struct kunit *test)
{
	struct hotplug_fixture *fixture = test->priv;

	fixture->connector.base.force = DRM_FORCE_ON_DIGITAL;
	fixture->connector.base.status = connector_status_connected;
	fixture->connector.connected = false;
	dcp_hotplug(&fixture->connector.hotplug_wq);
	hotplug_expect_notification(test, connector_status_connected);
}

static void hotplug_forced_off(struct kunit *test)
{
	struct hotplug_fixture *fixture = test->priv;

	fixture->connector.base.force = DRM_FORCE_OFF;
	fixture->connector.base.status = connector_status_disconnected;
	fixture->connector.connected = true;
	dcp_hotplug(&fixture->connector.hotplug_wq);
	hotplug_expect_notification(test, connector_status_disconnected);
}

static void hotplug_without_hpd(struct kunit *test)
{
	struct hotplug_fixture *fixture = test->priv;

	fixture->connector.base.polled = 0;
	fixture->connector.base.status = connector_status_disconnected;
	fixture->connector.connected = true;
	dcp_hotplug(&fixture->connector.hotplug_wq);
	KUNIT_EXPECT_EQ(test, fixture->connector.base.status, connector_status_disconnected);
	KUNIT_EXPECT_EQ(test, fixture->observed_status, connector_status_disconnected);
	KUNIT_EXPECT_EQ(test, fixture->notifications, 1U);
	KUNIT_EXPECT_EQ(test, fixture->detects, 0U);
	KUNIT_EXPECT_EQ(test, fixture->mode_probes, 0U);
	KUNIT_EXPECT_FALSE(test, fixture->notification_locked);
}

static void hotplug_route_failure_notify(struct kunit *test)
{
	struct hotplug_fixture *fixture = test->priv;

	fixture->connector.connected = true;
	WRITE_ONCE(fixture->dcp.mode_state.valid, false);
	dcp_route_failure_notify(&fixture->connector);
	flush_work(&fixture->connector.hotplug_wq);
	KUNIT_EXPECT_EQ(test, fixture->notifications, 1U);
	KUNIT_EXPECT_EQ(test, atomic_read(&fixture->connector.hotplug_reasons), 0);
	KUNIT_EXPECT_FALSE(test, work_pending(&fixture->connector.hotplug_wq));
}

static void hotplug_route_failure_typec_active_crtc(struct kunit *test)
{
	struct hotplug_fixture *fixture = test->priv;
	struct drm_crtc crtc = {};
	struct apple_dcp_typec_route route = {};

	fixture->connector.connected = true;
	fixture->dcp.active_typec_route = &route;
	fixture->connector.base.state->crtc = &crtc;
	fixture->connector.base.state->link_status = DRM_MODE_LINK_STATUS_GOOD;
	WRITE_ONCE(fixture->dcp.mode_state.valid, false);

	dcp_route_failure_notify(&fixture->connector);
	flush_work(&fixture->connector.hotplug_wq);
	KUNIT_EXPECT_EQ(test, fixture->notifications, 1U);
	KUNIT_EXPECT_EQ(test, fixture->observed_link_status,
			(u64)DRM_MODE_LINK_STATUS_BAD);
	KUNIT_EXPECT_EQ(test, fixture->dcp.hotplug_retrains, 0U);
	KUNIT_EXPECT_TRUE(test,
			  delayed_work_pending(&fixture->dcp.hotplug_retrain_retry_wq));
	KUNIT_EXPECT_FALSE(test, work_pending(&fixture->connector.hotplug_wq));
	fixture->connector.base.state->crtc = NULL;
}

static void hotplug_coalesced_ready(struct kunit *test)
{
	struct hotplug_fixture *fixture = test->priv;
	unsigned int order;

	fixture->connector.connected = true;
	WRITE_ONCE(fixture->dcp.mode_state.valid, false);
	for (order = 0; order < 2; order++) {
		/* Hold the work so both reasons are pending before consumption. */
		disable_work_sync(&fixture->connector.hotplug_wq);
		if (order) {
			dcp_queue_hotplug(&fixture->connector);
			dcp_route_failure_notify(&fixture->connector);
		} else {
			dcp_route_failure_notify(&fixture->connector);
			dcp_queue_hotplug(&fixture->connector);
		}
		fixture->connector.base.state->link_status = DRM_MODE_LINK_STATUS_GOOD;
		enable_work(&fixture->connector.hotplug_wq);
		schedule_work(&fixture->connector.hotplug_wq);
		flush_work(&fixture->connector.hotplug_wq);
		KUNIT_EXPECT_EQ(test, fixture->observed_link_status,
				(u64)DRM_MODE_LINK_STATUS_BAD);
		KUNIT_EXPECT_EQ(test, atomic_read(&fixture->connector.hotplug_reasons), 0);
		KUNIT_EXPECT_FALSE(test, work_pending(&fixture->connector.hotplug_wq));
	}
	KUNIT_EXPECT_EQ(test, fixture->notifications, 2U);
}

static void hotplug_disconnected_hpd_invalidates_mode(struct kunit *test)
{
	struct hotplug_fixture *fixture = test->priv;

	fixture->connector.base.status = connector_status_connected;
	fixture->connector.connected = true;
	fixture->dcp.mode_state.valid = true;
	/* Hold hotplug_wq so we inspect state before userspace is notified. */
	disable_work_sync(&fixture->connector.hotplug_wq);
	disconnected_hpd_event(&fixture->connector);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(fixture->connector.connected));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(fixture->dcp.mode_state.valid));
	enable_work(&fixture->connector.hotplug_wq);
	schedule_work(&fixture->connector.hotplug_wq);
	flush_work(&fixture->connector.hotplug_wq);
	hotplug_expect_notification(test, connector_status_disconnected);
}

static void hotplug_disconnected_hpd_invalidates_inflight_modeset(struct kunit *test)
{
	struct hotplug_fixture *fixture = test->priv;

	fixture->connector.base.status = connector_status_connected;
	fixture->connector.connected = true;
	dcp_mode_begin(&fixture->dcp.mode_state);
	disconnected_hpd_event(&fixture->connector);
	dcp_mode_finish(&fixture->dcp.mode_state, true, &fixture->connector.connected);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(fixture->dcp.mode_state.valid));
	flush_work(&fixture->connector.hotplug_wq);
	hotplug_expect_notification(test, connector_status_disconnected);
}

static void hotplug_edid_preserved_while_connected(struct kunit *test)
{
	static const u8 raw_edid[EDID_LENGTH] = {
		0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00,
		0x1e, 0x6d, 0x01, 0x00, 0x01, 0x01, 0x01, 0x01,
		0x01, 0x20, 0x01, 0x03, 0x80, 0x60, 0x36, 0x78,
		0x0a, 0xee, 0x91, 0xa3, 0x54, 0x4c, 0x99, 0x26,
		0x0f, 0x50, 0x54, 0x21, 0x08, 0x00, 0x31, 0x40,
		0x45, 0x40, 0x61, 0x40, 0x71, 0x40, 0x81, 0x80,
		0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x02, 0x3a,
		0x80, 0x18, 0x71, 0x38, 0x2d, 0x40, 0x58, 0x2c,
		0x45, 0x00, 0xc4, 0x8e, 0x21, 0x00, 0x00, 0x1e,
		0x00, 0x00, 0x00, 0xfc, 0x00, 0x4c, 0x47, 0x20,
		0x54, 0x56, 0x0a, 0x20, 0x20, 0x20, 0x20, 0x20,
		0x20, 0x20, 0x00, 0x00, 0x00, 0xfd, 0x00, 0x18,
		0x78, 0x1e, 0x87, 0x1e, 0x00, 0x0a, 0x20, 0x20,
		0x20, 0x20, 0x20, 0x20, 0x00, 0x00, 0x00, 0x10,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x36,
	};
	struct hotplug_fixture *fixture = test->priv;
	const struct drm_edid *edid;

	edid = drm_edid_alloc(raw_edid, sizeof(raw_edid));
	KUNIT_ASSERT_NOT_NULL(test, edid);
	mutex_lock(&fixture->drm->mode_config.mutex);
	KUNIT_ASSERT_EQ(test, drm_edid_connector_update(&fixture->connector.base, edid), 0);
	fixture->connector.drm_edid = edid;
	mutex_unlock(&fixture->drm->mode_config.mutex);

	/* Soft AV-service invalidation keeps EDID blob while connected. */
	fixture->connector.connected = true;
	WRITE_ONCE(fixture->connector.edid_soft_invalidation, true);
	WRITE_ONCE(fixture->connector.edid_invalidation_pending, true);
	dcp_hotplug(&fixture->connector.hotplug_wq);
	KUNIT_EXPECT_NOT_NULL(test, fixture->connector.base.edid_blob_ptr);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(fixture->connector.edid_invalidation_pending));
	KUNIT_EXPECT_TRUE(test, READ_ONCE(fixture->connector.edid_soft_invalidation));

	/*
	 * Hard invalidation (disconnect / KVM swap / route change) clears the
	 * published EDID immediately even if connected is true again before
	 * hotplug_wq runs.
	 */
	apple_connector_invalidate_edid(&fixture->connector);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(fixture->connector.edid_soft_invalidation));
	dcp_hotplug(&fixture->connector.hotplug_wq);
	KUNIT_EXPECT_NULL(test, fixture->connector.base.edid_blob_ptr);
	KUNIT_EXPECT_NULL(test, fixture->connector.drm_edid);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(fixture->connector.edid_invalidation_pending));

	/* True disconnect also clears a pending soft invalidation immediately. */
	edid = drm_edid_alloc(raw_edid, sizeof(raw_edid));
	KUNIT_ASSERT_NOT_NULL(test, edid);
	mutex_lock(&fixture->drm->mode_config.mutex);
	KUNIT_ASSERT_EQ(test, drm_edid_connector_update(&fixture->connector.base, edid), 0);
	fixture->connector.drm_edid = edid;
	mutex_unlock(&fixture->drm->mode_config.mutex);
	WRITE_ONCE(fixture->connector.edid_soft_invalidation, true);
	WRITE_ONCE(fixture->connector.edid_invalidation_pending, true);
	fixture->connector.connected = false;
	dcp_hotplug(&fixture->connector.hotplug_wq);
	KUNIT_EXPECT_NULL(test, fixture->connector.base.edid_blob_ptr);
	KUNIT_EXPECT_NULL(test, fixture->connector.drm_edid);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(fixture->connector.edid_invalidation_pending));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(fixture->connector.edid_soft_invalidation));
}

static struct kunit_case hotplug_test_cases[] = {
	KUNIT_CASE(hotplug_route_failure_notify),
	KUNIT_CASE(hotplug_route_failure_typec_active_crtc),
	KUNIT_CASE(hotplug_coalesced_ready),
	KUNIT_CASE(hotplug_connected),
	KUNIT_CASE(hotplug_disconnected),
	KUNIT_CASE(hotplug_disconnected_hpd_invalidates_mode),
	KUNIT_CASE(hotplug_disconnected_hpd_invalidates_inflight_modeset),
	KUNIT_CASE(hotplug_retrain),
	KUNIT_CASE(hotplug_hdmi_before_modeset),
	KUNIT_CASE(hotplug_unrouted),
	KUNIT_CASE(hotplug_forced_on),
	KUNIT_CASE(hotplug_forced_digital),
	KUNIT_CASE(hotplug_forced_off),
	KUNIT_CASE(hotplug_without_hpd),
	KUNIT_CASE(hotplug_edid_preserved_while_connected),
	{ }
};

static struct kunit_suite hotplug_test_suite = {
	.name = "apple-display-hotplug",
	.init = hotplug_test_init,
	.test_cases = hotplug_test_cases,
};

kunit_test_suite(hotplug_test_suite);

MODULE_LICENSE("Dual MIT/GPL");
