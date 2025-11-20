/*
 * Copyright (c) 2024 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */

/** @file
 *  @brief Channel Sounding Initiator with Ranging Requestor sample
 */

#include <math.h>
#include <stdlib.h>
#include <zephyr/kernel.h>
#include <zephyr/types.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/bluetooth/cs.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/conn.h>
#include <bluetooth/scan.h>
#include <bluetooth/services/ras.h>
#include <bluetooth/gatt_dm.h>
#include <bluetooth/cs_de.h>
#include <dk_buttons_and_leds.h>
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(app_main, LOG_LEVEL_INF);

#define CON_STATUS_LED DK_LED1

#define CS_CONFIG_ID	       0
#define NUM_MODE_0_STEPS       3
#define PROCEDURE_COUNTER_NONE (-1)
#define MAX_AP		       (CONFIG_BT_RAS_MAX_ANTENNA_PATHS)

#define LOCAL_PROCEDURE_MEM                                                                        \
	((BT_RAS_MAX_STEPS_PER_PROCEDURE * sizeof(struct bt_le_cs_subevent_step)) +                \
	 (BT_RAS_MAX_STEPS_PER_PROCEDURE * BT_RAS_MAX_STEP_DATA_LEN))

static K_SEM_DEFINE(sem_remote_capabilities_obtained, 0, 1);
static K_SEM_DEFINE(sem_config_created, 0, 1);
static K_SEM_DEFINE(sem_cs_security_enabled, 0, 1);
static K_SEM_DEFINE(sem_connected, 0, 1);
static K_SEM_DEFINE(sem_discovery_done, 0, 1);
static K_SEM_DEFINE(sem_mtu_exchange_done, 0, 1);
static K_SEM_DEFINE(sem_security, 0, 1);
static K_SEM_DEFINE(sem_ras_features, 0, 1);
static K_SEM_DEFINE(sem_local_steps, 1, 1);
static K_SEM_DEFINE(sem_cycle_done, 0, 1);
static K_SEM_DEFINE(sem_disconnected, 0, 1);

static struct bt_conn *connection;
NET_BUF_SIMPLE_DEFINE_STATIC(latest_local_steps, LOCAL_PROCEDURE_MEM);
NET_BUF_SIMPLE_DEFINE_STATIC(latest_peer_steps, BT_RAS_PROCEDURE_MEM);
static int32_t most_recent_local_ranging_counter = PROCEDURE_COUNTER_NONE;
static int32_t dropped_ranging_counter = PROCEDURE_COUNTER_NONE;
static uint32_t ras_feature_bits;
static int security_status;
static cs_de_dist_estimates_t latest_distance_estimates[MAX_AP];
static uint8_t latest_n_ap;
static bool latest_distance_valid;
static uint8_t rtt_step_count = 0;


static int float_cmp(const void *a, const void *b)
{
	float fa = *(const float *)a;
	float fb = *(const float *)b;

	return (fa > fb) - (fa < fb);
}

/* ============================================================
 *  Dump RAW RTT Step Data (CSV format)
 * ============================================================ */
static bool csv_step_parser(struct bt_le_cs_subevent_step *local_step,
                            struct bt_le_cs_subevent_step *peer_step,
                            void *user_data)
{
    if (local_step->mode != BT_HCI_OP_LE_CS_MAIN_MODE_1) {
        return true;  // ignore non-RTT modes
    }

    struct bt_hci_le_cs_step_data_mode_1 *l =
        (struct bt_hci_le_cs_step_data_mode_1 *)local_step->data;
    struct bt_hci_le_cs_step_data_mode_1 *p =
        (struct bt_hci_le_cs_step_data_mode_1 *)peer_step->data;

    if (l->packet_rssi == BT_HCI_LE_CS_PACKET_RSSI_NOT_AVAILABLE ||
        p->packet_rssi == BT_HCI_LE_CS_PACKET_RSSI_NOT_AVAILABLE)
    {
        return true; // skip invalid
    }

    uint32_t *idx = (uint32_t *)user_data;

    LOG_INF("CSV_ROW,%u,%u,%d,%d,%d,%d,%d,%d",
            (*idx)++,
            local_step->channel,
            l->packet_rssi,
            p->packet_rssi,
            l->toa_tod_initiator,
            l->tod_toa_reflector,
            p->toa_tod_initiator,
            p->tod_toa_reflector);

    return true;
}

static void dump_raw_rtt_steps(struct net_buf_simple *local,
                               struct net_buf_simple *peer)
{
    uint32_t idx = 0;

    LOG_INF("CSV_HEADER,step,channel,rssi_local,rssi_peer,toa_l,tod_l,toa_p,tod_p");

    bt_ras_rreq_rd_subevent_data_parse(peer,
                                       local,
                                       BT_CONN_LE_CS_ROLE_INITIATOR,
                                       NULL,          // header cb not needed
                                       NULL,          // not using subevent-complete cb
                                       csv_step_parser,
                                       &idx);
}



static void ranging_data_cb(struct bt_conn *conn, uint16_t ranging_counter, int err)
{
	ARG_UNUSED(conn);

	if (err) {
		LOG_ERR("Error when receiving ranging data with ranging counter %d (err %d)",
			ranging_counter, err);
		return;
	}

	if (ranging_counter != most_recent_local_ranging_counter) {
		LOG_WRN("Ranging data dropped as peer ranging counter doesn't match local ranging "
			"data counter. (peer: %u, local: %u)",
			ranging_counter, most_recent_local_ranging_counter);
		net_buf_simple_reset(&latest_local_steps);
		k_sem_give(&sem_local_steps);
		return;
	}

	LOG_DBG("Ranging data received for ranging counter %d", ranging_counter);
	dump_raw_rtt_steps(&latest_local_steps, &latest_peer_steps);

	/* This struct is static to avoid putting it on the stack (it's very large) */
	static cs_de_report_t cs_de_report;

	cs_de_populate_report(&latest_local_steps, &latest_peer_steps, BT_CONN_LE_CS_ROLE_INITIATOR,
					&cs_de_report);
	cs_de_report.n_ap = MAX_AP;

	net_buf_simple_reset(&latest_local_steps);

	if (!(ras_feature_bits & RAS_FEAT_REALTIME_RD)) {
		net_buf_simple_reset(&latest_peer_steps);
	}

	k_sem_give(&sem_local_steps);

	cs_de_quality_t quality = cs_de_calc(&cs_de_report);

	if (quality == CS_DE_QUALITY_OK) {
		/* Store only the current burst’s distance estimates */
		latest_n_ap = MIN(cs_de_report.n_ap, MAX_AP);

		for (uint8_t ap = 0; ap < latest_n_ap; ap++) {
			if (cs_de_report.tone_quality[ap] == CS_DE_TONE_QUALITY_OK) {
				latest_distance_estimates[ap] = cs_de_report.distance_estimates[ap];
			} else {
				/* Mark invalid if you like, e.g. NaN */
				latest_distance_estimates[ap].rtt = NAN;
			}
		}

		latest_distance_valid = true;

		/* Signal main loop that one burst is done */
		k_sem_give(&sem_cycle_done);
	}
}

static void subevent_result_cb(struct bt_conn *conn, struct bt_conn_le_cs_subevent_result *result)
{
	if (dropped_ranging_counter == result->header.procedure_counter) {
		return;
	}

	if (most_recent_local_ranging_counter
		!= bt_ras_rreq_get_ranging_counter(result->header.procedure_counter)) {
		int sem_state = k_sem_take(&sem_local_steps, K_NO_WAIT);

		if (sem_state < 0) {
			dropped_ranging_counter = result->header.procedure_counter;
			LOG_DBG("Dropped subevent results. Waiting for ranging data from peer.");
			return;
		}

		most_recent_local_ranging_counter =
			bt_ras_rreq_get_ranging_counter(result->header.procedure_counter);
	}

	if (result->header.subevent_done_status == BT_CONN_LE_CS_SUBEVENT_ABORTED) {
		/* The steps from this subevent will not be used. */
	} else if (result->step_data_buf) {
		if (result->step_data_buf->len <= net_buf_simple_tailroom(&latest_local_steps)) {
			uint16_t len = result->step_data_buf->len;
			uint8_t steps_in_buf = len / sizeof(struct bt_le_cs_subevent_step);
			rtt_step_count += steps_in_buf;
			uint8_t *step_data = net_buf_simple_pull_mem(result->step_data_buf, len);

			net_buf_simple_add_mem(&latest_local_steps, step_data, len);
		} else {
			LOG_ERR("Not enough memory to store step data. (%d > %d)",
				latest_local_steps.len + result->step_data_buf->len,
				latest_local_steps.size);
			net_buf_simple_reset(&latest_local_steps);
			dropped_ranging_counter = result->header.procedure_counter;
			return;
		}
	}

	dropped_ranging_counter = PROCEDURE_COUNTER_NONE;

	if (result->header.procedure_done_status == BT_CONN_LE_CS_PROCEDURE_COMPLETE) {
		most_recent_local_ranging_counter =
			bt_ras_rreq_get_ranging_counter(result->header.procedure_counter);
	} else if (result->header.procedure_done_status == BT_CONN_LE_CS_PROCEDURE_ABORTED) {
		LOG_WRN("Procedure %u aborted", result->header.procedure_counter);
		net_buf_simple_reset(&latest_local_steps);
		k_sem_give(&sem_local_steps);
	}
}

static void ranging_data_ready_cb(struct bt_conn *conn, uint16_t ranging_counter)
{
	LOG_DBG("Ranging data ready %i", ranging_counter);

	if (ranging_counter == most_recent_local_ranging_counter) {
		int err = bt_ras_rreq_cp_get_ranging_data(connection, &latest_peer_steps,
							  ranging_counter,
							  ranging_data_cb);
		if (err) {
			LOG_ERR("Get ranging data failed (err %d)", err);
			net_buf_simple_reset(&latest_local_steps);
			net_buf_simple_reset(&latest_peer_steps);
			k_sem_give(&sem_local_steps);
		}
	}
}

static void ranging_data_overwritten_cb(struct bt_conn *conn, uint16_t ranging_counter)
{
	LOG_DBG("Ranging data overwritten %i", ranging_counter);
}

static void mtu_exchange_cb(struct bt_conn *conn, uint8_t err,
			    struct bt_gatt_exchange_params *params)
{
	if (err) {
		LOG_ERR("MTU exchange failed (err %d)", err);
		return;
	}

	LOG_DBG("MTU exchange success (%u)", bt_gatt_get_mtu(conn));
	k_sem_give(&sem_mtu_exchange_done);
}

static void discovery_completed_cb(struct bt_gatt_dm *dm, void *context)
{
	int err;

	LOG_DBG("The discovery procedure succeeded");

	struct bt_conn *conn = bt_gatt_dm_conn_get(dm);

	bt_gatt_dm_data_print(dm);

	err = bt_ras_rreq_alloc_and_assign_handles(dm, conn);
	if (err) {
		LOG_ERR("RAS RREQ alloc init failed (err %d)", err);
	}

	err = bt_gatt_dm_data_release(dm);
	if (err) {
		LOG_ERR("Could not release the discovery data (err %d)", err);
	}

	k_sem_give(&sem_discovery_done);
}

static void discovery_service_not_found_cb(struct bt_conn *conn, void *context)
{
	LOG_DBG("The service could not be found during the discovery, disconnecting");
	bt_conn_disconnect(connection, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
}

static void discovery_error_found_cb(struct bt_conn *conn, int err, void *context)
{
	LOG_DBG("The discovery procedure failed (err %d)", err);
	bt_conn_disconnect(connection, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
}

static struct bt_gatt_dm_cb discovery_cb = {
	.completed = discovery_completed_cb,
	.service_not_found = discovery_service_not_found_cb,
	.error_found = discovery_error_found_cb,
};

static void security_changed(struct bt_conn *conn, bt_security_t level, enum bt_security_err err)
{
    char addr[BT_ADDR_LE_STR_LEN];

    bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));

    if (err) {
        LOG_ERR("Security failed: %s level %u err %d %s", addr, level, err,
                bt_security_err_to_str(err));
        security_status = -err;   /* non-zero = failure */
    } else {
        LOG_DBG("Security changed: %s level %u", addr, level);
        security_status = 0;
    }

    /* Always wake the main thread so it can decide what to do. */
    k_sem_give(&sem_security);
}


static bool le_param_req(struct bt_conn *conn, struct bt_le_conn_param *param)
{
	/* Ignore peer parameter preferences. */
	return false;
}

static void connected_cb(struct bt_conn *conn, uint8_t err)
{
	char addr[BT_ADDR_LE_STR_LEN];

	(void)bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	LOG_DBG("Connected to %s (err 0x%02X)", addr, err);

	if (err) {
		bt_conn_unref(conn);
		connection = NULL;
	}

	connection = bt_conn_ref(conn);

	k_sem_give(&sem_connected);

	dk_set_led_on(CON_STATUS_LED);
}

static void disconnected_cb(struct bt_conn *conn, uint8_t reason)
{
	LOG_DBG("Disconnected (reason 0x%02X)", reason);

	bt_conn_unref(conn);
	connection = NULL;
	dk_set_led_off(CON_STATUS_LED);
	k_sem_give(&sem_disconnected);

	// sys_reboot(SYS_REBOOT_COLD);
}

static void remote_capabilities_cb(struct bt_conn *conn,
				   uint8_t status,
				   struct bt_conn_le_cs_capabilities *params)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(params);

	if (status == BT_HCI_ERR_SUCCESS) {
		LOG_DBG("CS capability exchange completed.");
		k_sem_give(&sem_remote_capabilities_obtained);
	} else {
		LOG_WRN("CS capability exchange failed. (HCI status 0x%02x)", status);
	}
}

static void config_create_cb(struct bt_conn *conn,
			     uint8_t status,
			     struct bt_conn_le_cs_config *config)
{
	ARG_UNUSED(conn);

	if (status == BT_HCI_ERR_SUCCESS) {
		LOG_DBG("CS config creation complete. ID: %d", config->id);
		k_sem_give(&sem_config_created);
	} else {
		LOG_WRN("CS config creation failed. (HCI status 0x%02x)", status);
	}
}

static void security_enable_cb(struct bt_conn *conn, uint8_t status)
{
	ARG_UNUSED(conn);

	if (status == BT_HCI_ERR_SUCCESS) {
		LOG_DBG("CS security enabled.");
		k_sem_give(&sem_cs_security_enabled);
	} else {
		LOG_WRN("CS security enable failed. (HCI status 0x%02x)", status);
	}
}

static void procedure_enable_cb(struct bt_conn *conn,
				uint8_t status,
				struct bt_conn_le_cs_procedure_enable_complete *params)
{
	ARG_UNUSED(conn);

	if (status == BT_HCI_ERR_SUCCESS) {
		if (params->state == 1) {
			LOG_DBG("CS procedures enabled:\n"
				" - config ID: %u\n"
				" - antenna configuration index: %u\n"
				" - TX power: %d dbm\n"
				" - subevent length: %u us\n"
				" - subevents per event: %u\n"
				" - subevent interval: %u\n"
				" - event interval: %u\n"
				" - procedure interval: %u\n"
				" - procedure count: %u\n"
				" - maximum procedure length: %u",
				params->config_id, params->tone_antenna_config_selection,
				params->selected_tx_power, params->subevent_len,
				params->subevents_per_event, params->subevent_interval,
				params->event_interval, params->procedure_interval,
				params->procedure_count, params->max_procedure_len);
		} else {
			LOG_DBG("CS procedures disabled.");
		}
	} else {
		LOG_WRN("CS procedures enable failed. (HCI status 0x%02x)", status);
	}
}

void ras_features_read_cb(struct bt_conn *conn, uint32_t feature_bits, int err)
{
	if (err) {
		LOG_WRN("Error while reading RAS feature bits (err %d)", err);
	} else {
		LOG_DBG("Read RAS feature bits: 0x%x", feature_bits);
		ras_feature_bits = feature_bits;
	}

	k_sem_give(&sem_ras_features);
}

static void scan_filter_match(struct bt_scan_device_info *device_info,
			      struct bt_scan_filter_match *filter_match, bool connectable)
{
	char addr[BT_ADDR_LE_STR_LEN];

	bt_addr_le_to_str(device_info->recv_info->addr, addr, sizeof(addr));

	LOG_DBG("Filters matched. Address: %s connectable: %d", addr, connectable);
}

static void scan_connecting_error(struct bt_scan_device_info *device_info)
{
	int err;

	LOG_DBG("Connecting failed, restarting scanning");

	err = bt_scan_start(BT_SCAN_TYPE_SCAN_PASSIVE);
	if (err) {
		LOG_ERR("Failed to restart scanning (err %i)", err);
		return;
	}
}

static void scan_connecting(struct bt_scan_device_info *device_info, struct bt_conn *conn)
{
	LOG_DBG("Connecting");
}

BT_SCAN_CB_INIT(scan_cb, scan_filter_match, NULL, scan_connecting_error, scan_connecting);

static int scan_init(void)
{
	int err;

	struct bt_scan_init_param param = {
		.scan_param = NULL, .conn_param = BT_LE_CONN_PARAM_DEFAULT, .connect_if_match = 1};

	bt_scan_init(&param);
	bt_scan_cb_register(&scan_cb);

	err = bt_scan_filter_add(BT_SCAN_FILTER_TYPE_UUID, BT_UUID_RANGING_SERVICE);
	if (err) {
		LOG_ERR("Scanning filters cannot be set (err %d)", err);
		return err;
	}

	err = bt_scan_filter_enable(BT_SCAN_UUID_FILTER, false);
	if (err) {
		LOG_ERR("Filters cannot be turned on (err %d)", err);
		return err;
	}

	return 0;
}

BT_CONN_CB_DEFINE(conn_cb) = {
	.connected = connected_cb,
	.disconnected = disconnected_cb,
	.le_param_req = le_param_req,
	.security_changed = security_changed,
	.le_cs_read_remote_capabilities_complete = remote_capabilities_cb,
	.le_cs_config_complete = config_create_cb,
	.le_cs_security_enable_complete = security_enable_cb,
	.le_cs_procedure_enable_complete = procedure_enable_cb,
	.le_cs_subevent_data_available = subevent_result_cb,
};

int main(void)
{
    int err;
    bool cs_initialized = false;

    LOG_DBG("Starting Channel Sounding Initiator Sample");

    dk_leds_init();

    err = bt_enable(NULL);
    if (err) {
        LOG_ERR("Bluetooth init failed (err %d)", err);
        return 0;
    }

    err = scan_init();
    if (err) {
        LOG_ERR("Scan init failed (err %d)", err);
        return 0;
    }

    while (true) {
        /* ------------- CONNECT + ONE-TIME CS INIT PER CONNECTION ------------- */
        if (!connection) {
            cs_initialized = false;

            /* Start scanning until we connect to the reflector */
            err = bt_scan_start(BT_SCAN_TYPE_SCAN_PASSIVE);
            if (err && err != -EALREADY) {
                LOG_ERR("Scanning failed to start (err %i)", err);
                return 0;
            }

            /* Wait for connected_cb to fire */
            k_sem_take(&sem_connected, K_FOREVER);
            rtt_step_count = 0;
            latest_distance_valid = false;

            /* --- 1) Security (pair/encrypt) --- */
            err = bt_conn_set_security(connection, BT_SECURITY_L2);
            if (err) {
                LOG_ERR("Failed to encrypt connection (err %d)", err);
                goto disconnect_and_retry;
            }

            k_sem_take(&sem_security, K_FOREVER);
            if (security_status != 0) {
                LOG_ERR("Security procedure failed (%d), disconnecting", security_status);
                goto disconnect_and_retry;
            }

            /* --- 2) MTU exchange --- */
            static struct bt_gatt_exchange_params mtu_exchange_params = {
                .func = mtu_exchange_cb
            };

            err = bt_gatt_exchange_mtu(connection, &mtu_exchange_params);
            if (err) {
                LOG_ERR("MTU exchange start failed (err %d)", err);
                goto disconnect_and_retry;
            }
            k_sem_take(&sem_mtu_exchange_done, K_FOREVER);

            /* --- 3) Service discovery (RAS) --- */
            err = bt_gatt_dm_start(connection, BT_UUID_RANGING_SERVICE, &discovery_cb, NULL);
            if (err) {
                LOG_ERR("Discovery failed (err %d)", err);
                goto disconnect_and_retry;
            }
            k_sem_take(&sem_discovery_done, K_FOREVER);

            /* --- 4) Default CS settings --- */
            const struct bt_le_cs_set_default_settings_param default_settings = {
                .enable_initiator_role = true,
                .enable_reflector_role = false,
                .cs_sync_antenna_selection = BT_LE_CS_ANTENNA_SELECTION_OPT_REPETITIVE,
                .max_tx_power = BT_HCI_OP_LE_CS_MAX_MAX_TX_POWER,
            };

            err = bt_le_cs_set_default_settings(connection, &default_settings);
            if (err) {
                LOG_ERR("Failed to configure default CS settings (err %d)", err);
                goto disconnect_and_retry;
            }

            /* --- 5) Read RAS features + subscribe --- */
            err = bt_ras_rreq_read_features(connection, ras_features_read_cb);
            if (err) {
                LOG_ERR("Could not get RAS features from peer (err %d)", err);
                goto disconnect_and_retry;
            }
            k_sem_take(&sem_ras_features, K_FOREVER);

            const bool realtime_rd = (ras_feature_bits & RAS_FEAT_REALTIME_RD) != 0;

            if (realtime_rd) {
                err = bt_ras_rreq_realtime_rd_subscribe(connection,
                                                        &latest_peer_steps,
                                                        ranging_data_cb);
                if (err) {
                    LOG_ERR("RAS RREQ Real-time ranging data subscribe failed (err %d)", err);
                    goto disconnect_and_retry;
                }
            } else {
                err = bt_ras_rreq_rd_overwritten_subscribe(connection,
                                                           ranging_data_overwritten_cb);
                if (err) {
                    LOG_ERR("RAS RREQ ranging data overwritten subscribe failed (err %d)", err);
                    goto disconnect_and_retry;
                }

                err = bt_ras_rreq_rd_ready_subscribe(connection, ranging_data_ready_cb);
                if (err) {
                    LOG_ERR("RAS RREQ ranging data ready subscribe failed (err %d)", err);
                    goto disconnect_and_retry;
                }

                err = bt_ras_rreq_on_demand_rd_subscribe(connection);
                if (err) {
                    LOG_ERR("RAS RREQ On-demand ranging data subscribe failed (err %d)", err);
                    goto disconnect_and_retry;
                }

                err = bt_ras_rreq_cp_subscribe(connection);
                if (err) {
                    LOG_ERR("RAS RREQ CP subscribe failed (err %d)", err);
                    goto disconnect_and_retry;
                }
            }

            /* --- 6) CS capabilities --- */
            err = bt_le_cs_read_remote_supported_capabilities(connection);
            if (err) {
                LOG_ERR("Failed to exchange CS capabilities (err %d)", err);
                goto disconnect_and_retry;
            }
            k_sem_take(&sem_remote_capabilities_obtained, K_FOREVER);

            /* --- 7) Create CS config --- */
            struct bt_le_cs_create_config_params config_params = {
                .id = CS_CONFIG_ID,
                .main_mode_type = BT_CONN_LE_CS_MAIN_MODE_1,
                .sub_mode_type = BT_CONN_LE_CS_SUB_MODE_UNUSED,
                .min_main_mode_steps = 1,
                .max_main_mode_steps = 1,
                .main_mode_repetition = 0,
                .mode_0_steps = NUM_MODE_0_STEPS,
                .role = BT_CONN_LE_CS_ROLE_INITIATOR,
                .rtt_type = BT_CONN_LE_CS_RTT_TYPE_AA_ONLY,
                .cs_sync_phy = BT_CONN_LE_CS_SYNC_1M_PHY,
                .channel_map_repetition = 1,
                .channel_selection_type = BT_CONN_LE_CS_CHSEL_TYPE_3B,
                .ch3c_shape = BT_CONN_LE_CS_CH3C_SHAPE_HAT,
                .ch3c_jump = 1,
            };

            bt_le_cs_set_valid_chmap_bits(config_params.channel_map);

            err = bt_le_cs_create_config(connection, &config_params,
                                         BT_LE_CS_CREATE_CONFIG_CONTEXT_LOCAL_AND_REMOTE);
            if (err) {
                LOG_ERR("Failed to create CS config (err %d)", err);
                goto disconnect_and_retry;
            }
            k_sem_take(&sem_config_created, K_FOREVER);

            /* --- 8) Enable CS security --- */
            err = bt_le_cs_security_enable(connection);
            if (err) {
                LOG_ERR("Failed to start CS Security (err %d)", err);
                goto disconnect_and_retry;
            }
            k_sem_take(&sem_cs_security_enabled, K_FOREVER);

            /* --- 9) Set procedure parameters (once per connection) --- */
            const struct bt_le_cs_set_procedure_parameters_param procedure_params = {
                .config_id = CS_CONFIG_ID,
                .max_procedure_len = 200,
                .min_procedure_interval = realtime_rd ? 5 : 10,
                .max_procedure_interval = realtime_rd ? 5 : 10,
                .max_procedure_count = 1,
                .min_subevent_len = 30000,
                .max_subevent_len = 30000,
                .tone_antenna_config_selection = BT_LE_CS_TONE_ANTENNA_CONFIGURATION_A1_B1,
                .phy = BT_LE_CS_PROCEDURE_PHY_1M,
                .tx_power_delta = 0x80,
                .preferred_peer_antenna = BT_LE_CS_PROCEDURE_PREFERRED_PEER_ANTENNA_1,
                .snr_control_initiator = BT_LE_CS_SNR_CONTROL_NOT_USED,
                .snr_control_reflector = BT_LE_CS_SNR_CONTROL_NOT_USED,
            };

            err = bt_le_cs_set_procedure_parameters(connection, &procedure_params);
            if (err) {
                LOG_ERR("Failed to set procedure parameters (err %d)", err);
                goto disconnect_and_retry;
            }

            cs_initialized = true;
        } /* end: if (!connection) */

        if (!cs_initialized) {
            /* Should only happen if init failed but we didn't disconnect for some reason */
            goto disconnect_and_retry;
        }

        /* ----------------- ONE RTT CYCLE ON EXISTING CONNECTION ----------------- */

        /* Reset per-cycle state */
        rtt_step_count = 0;
        latest_distance_valid = false;
        net_buf_simple_reset(&latest_local_steps);
        net_buf_simple_reset(&latest_peer_steps);
        most_recent_local_ranging_counter = PROCEDURE_COUNTER_NONE;
        dropped_ranging_counter = PROCEDURE_COUNTER_NONE;

        struct bt_le_cs_procedure_enable_param params = {
            .config_id = CS_CONFIG_ID,
            .enable = 1,
        };

        err = bt_le_cs_procedure_enable(connection, &params);
        if (err) {
            LOG_ERR("Failed to enable CS procedures (err %d)", err);
            goto disconnect_and_retry;
        }

        /* Wait until callbacks say the cycle is done */
        if (k_sem_take(&sem_cycle_done, K_SECONDS(2))) {
            LOG_WRN("Timeout waiting for CS cycle, disconnecting");
            goto disconnect_and_retry;
        }

        if (latest_distance_valid) {
            static uint32_t cycle_idx;
            cycle_idx++;

            for (uint8_t ap = 0; ap < latest_n_ap; ap++) {
                // LOG_INF("CS_CYCLE %u AP %u RTT=%f STEPS=%u",
                //         (unsigned int)cycle_idx,
                //         ap,
                //         (double)latest_distance_estimates[ap].rtt,
                //         rtt_step_count);
				LOG_INF("%u, %f",
					(unsigned int)cycle_idx,
					(double)latest_distance_estimates[ap].rtt
				);
            }
            latest_distance_valid = false;
        }

        /* Wait 5 seconds before the next RTT burst */
        k_sleep(K_SECONDS(3));
        continue;

disconnect_and_retry:
        if (connection) {
            err = bt_conn_disconnect(connection, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
            if (err) {
                LOG_ERR("bt_conn_disconnect failed (err %d)", err);
            }
        }

        /* Wait until disconnected_cb runs and clears connection */
        k_sem_take(&sem_disconnected, K_FOREVER);

        /* Small pause to avoid hammering the tag */
        k_sleep(K_MSEC(500));
    }

    return 0;
}

