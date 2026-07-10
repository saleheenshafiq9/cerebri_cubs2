/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "command_ingress.h"

#include <math.h>
#include <stdbool.h>
#include <stdatomic.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <flatcc/flatcc_builder.h>
#include <synapse/control_reader.h>
#include <synapse/transfer_builder.h>
#include <synapse/transfer_reader.h>
#include <synapse/transfer_verifier.h>
#include <zenoh-pico.h>

LOG_MODULE_REGISTER(cubs2_command_ingress, LOG_LEVEL_INF);

#define LOCAL_POSITION_COMMAND_KEY "synapse/v1/topic/local_position_command"
#define RADIO_CONTROL_KEY "synapse/v1/topic/radio_control"
#define PARAM_SET_KEY "synapse/v1/cmd/param_set"

#define VELOCITY_ONLY_MASK                                                                      \
	(synapse_topic_LocalPositionCommandMask_IgnorePositionX |                                \
	 synapse_topic_LocalPositionCommandMask_IgnorePositionY |                                \
	 synapse_topic_LocalPositionCommandMask_IgnorePositionZ |                                \
	 synapse_topic_LocalPositionCommandMask_IgnoreAccelerationX |                            \
	 synapse_topic_LocalPositionCommandMask_IgnoreAccelerationY |                            \
	 synapse_topic_LocalPositionCommandMask_IgnoreAccelerationZ |                            \
	 synapse_topic_LocalPositionCommandMask_IgnoreYaw |                                      \
	 synapse_topic_LocalPositionCommandMask_IgnoreYawRate)

#define SPEED_MIN_M_S 1.0F
#define SPEED_MAX_M_S 4.0F
#define PARAM_NAME_MAX_LEN 40U

struct command_state {
	struct csyn_manual_control virtual_manual;
	int64_t virtual_manual_stamp_ms;
	bool virtual_manual_valid;
	unsigned int radio_generation;
	bool speed_valid;
	double speed_m_s;
	unsigned int speed_generation;
	bool heading_kp_valid;
	double heading_kp;
	bool heading_ki_valid;
	double heading_ki;
	bool heading_kd_valid;
	double heading_kd;
	unsigned int gain_generation;
};

struct staged_radio_command {
	atomic_uint generation;
	atomic_uint throttle;
	atomic_uint roll;
	atomic_uint pitch;
	atomic_uint yaw;
	atomic_uint stabilization;
};

enum staged_gain_name {
	STAGED_GAIN_NONE = 0,
	STAGED_GAIN_KP,
	STAGED_GAIN_KI,
	STAGED_GAIN_KD,
};

struct staged_gain_command {
	atomic_uint generation;
	atomic_uint name;
	atomic_uint value_bits;
};

static struct command_state g_command_state;
static struct staged_radio_command g_staged_radio;
static struct staged_gain_command g_staged_gain;
static atomic_uint g_staged_speed_generation;
static atomic_uint g_staged_speed_bits;
static atomic_uint g_param_reply_generation;
static atomic_int g_param_reply_result;
static K_THREAD_STACK_DEFINE(g_command_ingress_stack, CONFIG_CUBS2_COMMAND_INGRESS_STACK_SIZE);
static struct k_thread g_command_ingress_thread;
static bool g_command_ingress_started;
static bool g_virtual_manual_active;

static uint32_t float_to_bits(float value)
{
	uint32_t bits;

	memcpy(&bits, &value, sizeof(bits));
	return bits;
}

static float float_from_bits(uint32_t bits)
{
	float value;

	memcpy(&value, &bits, sizeof(value));
	return value;
}

static bool velocity_command_valid(const synapse_topic_LocalPositionCommandData_t *command)
{
	const synapse_types_Vec3f_t *velocity = &command->velocity_enu_m_s;

	return command->type_mask == VELOCITY_ONLY_MASK &&
	       command->coordinate_frame == synapse_types_LocalFrame_LocalEnu &&
	       isfinite(velocity->x) && isfinite(velocity->y) && isfinite(velocity->z) &&
	       velocity->x >= SPEED_MIN_M_S && velocity->x <= SPEED_MAX_M_S &&
	       velocity->y == 0.0F && velocity->z == 0.0F;
}

static bool radio_channel_valid(uint16_t channel)
{
	return channel >= 900U && channel <= 2100U;
}

static bool radio_command_valid(const synapse_topic_RadioControlData_t *command)
{
	return command->channel_count >= 5U && command->channel_count <= 18U &&
	       command->link_quality_pct > 0U && command->link_quality_pct <= 100U &&
	       radio_channel_valid(command->chan0_raw_us) &&
	       radio_channel_valid(command->chan1_raw_us) &&
	       radio_channel_valid(command->chan2_raw_us) &&
	       radio_channel_valid(command->chan3_raw_us) &&
	       radio_channel_valid(command->chan4_raw_us);
}

static void radio_control_handler(z_loaned_sample_t *sample, void *arg)
{
	synapse_topic_RadioControlData_t command;
	z_bytes_reader_t reader;
	size_t payload_len = z_bytes_len(z_sample_payload(sample));

	ARG_UNUSED(arg);

	if (payload_len != sizeof(command)) {
		return;
	}

	reader = z_bytes_get_reader(z_sample_payload(sample));
	if (z_bytes_reader_read(&reader, (uint8_t *)&command, sizeof(command)) != sizeof(command)) {
		return;
	}

	if (!radio_command_valid(&command)) {
		return;
	}

	/*
	 * Zenoh-pico invokes data callbacks from its native transport context. Do
	 * not call Zephyr kernel or logging APIs here: native_sim treats that as a
	 * hardware-model thread. Stage atomics and let the CUBS2 control thread
	 * timestamp, log, and apply the receiver frame.
	 */
	(void)atomic_fetch_add_explicit(&g_staged_radio.generation, 1U, memory_order_acquire);
	atomic_store_explicit(&g_staged_radio.throttle, command.chan0_raw_us,
			      memory_order_relaxed);
	atomic_store_explicit(&g_staged_radio.roll, command.chan1_raw_us, memory_order_relaxed);
	atomic_store_explicit(&g_staged_radio.pitch, command.chan2_raw_us, memory_order_relaxed);
	atomic_store_explicit(&g_staged_radio.yaw, command.chan3_raw_us, memory_order_relaxed);
	atomic_store_explicit(&g_staged_radio.stabilization, command.chan4_raw_us,
			      memory_order_relaxed);
	(void)atomic_fetch_add_explicit(&g_staged_radio.generation, 1U, memory_order_release);
}

static void local_position_handler(z_loaned_sample_t *sample, void *arg)
{
	synapse_topic_LocalPositionCommandData_t command;
	z_bytes_reader_t reader;
	size_t payload_len = z_bytes_len(z_sample_payload(sample));

	ARG_UNUSED(arg);

	if (payload_len != sizeof(command)) {
		return;
	}

	reader = z_bytes_get_reader(z_sample_payload(sample));
	if (z_bytes_reader_read(&reader, (uint8_t *)&command, sizeof(command)) != sizeof(command)) {
		return;
	}

	if (!velocity_command_valid(&command)) {
		return;
	}

	(void)atomic_fetch_add_explicit(&g_staged_speed_generation, 1U, memory_order_acquire);
	atomic_store_explicit(&g_staged_speed_bits, float_to_bits(command.velocity_enu_m_s.x),
			      memory_order_relaxed);
	(void)atomic_fetch_add_explicit(&g_staged_speed_generation, 1U, memory_order_release);
}

static bool copy_param_name(flatbuffers_string_t source, char *destination, size_t capacity)
{
	size_t length;

	if (source == NULL || destination == NULL || capacity == 0U) {
		return false;
	}

	length = flatbuffers_string_len(source);
	if (length == 0U || length >= capacity) {
		return false;
	}

	memcpy(destination, source, length);
	destination[length] = '\0';
	return true;
}

static bool update_parameter(const char *name, double requested)
{
	double minimum;
	double maximum;
	enum staged_gain_name staged_name;
	float staged_value;

	if (strcmp(name, "attitude.headingPid.kp") == 0) {
		minimum = 0.0;
		maximum = 5.0;
		staged_name = STAGED_GAIN_KP;
	} else if (strcmp(name, "attitude.headingPid.ki") == 0) {
		minimum = 0.0;
		maximum = 1.0;
		staged_name = STAGED_GAIN_KI;
	} else if (strcmp(name, "attitude.headingPid.kd") == 0) {
		minimum = 0.0;
		maximum = 2.0;
		staged_name = STAGED_GAIN_KD;
	} else {
		return false;
	}

	if (!isfinite(requested) || requested < minimum || requested > maximum) {
		return false;
	}

	staged_value = (float)requested;
	(void)atomic_fetch_add_explicit(&g_staged_gain.generation, 1U, memory_order_acquire);
	atomic_store_explicit(&g_staged_gain.name, (unsigned int)staged_name, memory_order_relaxed);
	atomic_store_explicit(&g_staged_gain.value_bits, float_to_bits(staged_value),
			      memory_order_relaxed);
	(void)atomic_fetch_add_explicit(&g_staged_gain.generation, 1U, memory_order_release);
	return true;
}

static int reply_parameter(z_loaned_query_t *query,
			   synapse_types_CommandResultCode_enum_t result, int32_t result_detail)
{
	flatcc_builder_t builder;
	void *buffer = NULL;
	size_t buffer_size = 0U;
	z_owned_bytes_t payload;
	int rc = -ENOMEM;

	z_internal_null(&payload);
	if (flatcc_builder_init(&builder) != 0) {
		rc = -ENOMEM;
		goto record_result;
	}

	/* The generated convenience creator tries to add every table field and
	 * rejects a null optional ParamValue reference. Build the result-only table
	 * explicitly so the optional echo is genuinely omitted. */
	if (synapse_cmd_ParamSetReply_start_as_root(&builder) != 0 ||
	    synapse_cmd_ParamSetReply_result_detail_add(&builder, result_detail) != 0 ||
	    synapse_cmd_ParamSetReply_result_add(&builder, result) != 0 ||
	    synapse_cmd_ParamSetReply_end_as_root(&builder) == 0) {
		goto out;
	}

	buffer = flatcc_builder_finalize_buffer(&builder, &buffer_size);
	if (buffer == NULL || buffer_size == 0U) {
		goto out;
	}

	rc = z_bytes_copy_from_buf(&payload, buffer, buffer_size);
	if (rc < 0) {
		goto out;
	}

	rc = z_query_reply(query, z_query_keyexpr(query), z_move(payload), NULL);

out:
	if (buffer != NULL) {
		flatcc_builder_free(buffer);
	}
	flatcc_builder_clear(&builder);

record_result:
	atomic_store_explicit(&g_param_reply_result, rc, memory_order_relaxed);
	(void)atomic_fetch_add_explicit(&g_param_reply_generation, 1U, memory_order_release);
	return rc;
}

static void param_set_handler(z_loaned_query_t *query, void *arg)
{
	uint8_t request_buffer[CONFIG_CUBS2_COMMAND_INGRESS_PARAM_MAX_SIZE];
	z_bytes_reader_t reader;
	synapse_cmd_ParamSetRequest_table_t request;
	synapse_cmd_ParamValue_table_t value;
	flatbuffers_string_t flatbuffer_name;
	char name[PARAM_NAME_MAX_LEN] = {0};
	double requested = 0.0;
	size_t payload_len = z_bytes_len(z_query_payload(query));
	synapse_types_CommandResultCode_enum_t result = synapse_types_CommandResultCode_Denied;
	int32_t result_detail = -1;

	ARG_UNUSED(arg);

	if (payload_len == 0U || payload_len > sizeof(request_buffer)) {
		(void)reply_parameter(query, result, result_detail);
		return;
	}

	reader = z_bytes_get_reader(z_query_payload(query));
	if (z_bytes_reader_read(&reader, request_buffer, payload_len) != payload_len ||
	    synapse_cmd_ParamSetRequest_verify_as_root(request_buffer, payload_len) != 0) {
		(void)reply_parameter(query, result, result_detail);
		return;
	}

	request = synapse_cmd_ParamSetRequest_as_root(request_buffer);
	value = synapse_cmd_ParamSetRequest_value(request);
	if (value == NULL || synapse_cmd_ParamValue_kind(value) != synapse_cmd_ParamKind_Float) {
		(void)reply_parameter(query, result, result_detail);
		return;
	}

	flatbuffer_name = synapse_cmd_ParamValue_name(value);
	if (!copy_param_name(flatbuffer_name, name, sizeof(name))) {
		(void)reply_parameter(query, result, result_detail);
		return;
	}

	requested = synapse_cmd_ParamValue_float_value(value);
	if (update_parameter(name, requested)) {
		result = synapse_types_CommandResultCode_Accepted;
		result_detail = 0;
	} else {
		result_detail = -2;
	}

	(void)reply_parameter(query, result, result_detail);
}

static int command_session_config(z_owned_config_t *config)
{
	bool is_client = strcmp(CONFIG_CSYN_ZENOH_MODE, "client") == 0;
	uint8_t locator_key = is_client ? Z_CONFIG_CONNECT_KEY : Z_CONFIG_LISTEN_KEY;
	int rc;

	z_internal_null(config);
	rc = z_config_default(config);
	if (rc < 0) {
		return rc;
	}

	rc = zp_config_insert(z_loan_mut(*config), Z_CONFIG_MODE_KEY, CONFIG_CSYN_ZENOH_MODE);
	if (rc < 0) {
		return rc;
	}

	if (CONFIG_CSYN_ZENOH_LOCATOR[0] != '\0') {
		rc = zp_config_insert(z_loan_mut(*config), locator_key, CONFIG_CSYN_ZENOH_LOCATOR);
	}

	return rc;
}

static int declare_command_endpoints(const z_loaned_session_t *session)
{
	z_owned_closure_sample_t subscriber_callback;
	z_owned_closure_sample_t radio_callback;
	z_owned_closure_query_t queryable_callback;
	z_view_keyexpr_t velocity_key;
	z_view_keyexpr_t radio_key;
	z_view_keyexpr_t parameter_key;
	int rc;

	z_internal_null(&subscriber_callback);
	z_internal_null(&radio_callback);
	z_internal_null(&queryable_callback);

	rc = z_view_keyexpr_from_str(&velocity_key, LOCAL_POSITION_COMMAND_KEY);
	if (rc < 0) {
		return rc;
	}
	z_closure(&subscriber_callback, local_position_handler, NULL, NULL);
	rc = z_declare_background_subscriber(session, z_loan(velocity_key),
					     z_move(subscriber_callback), NULL);
	if (rc < 0) {
		return rc;
	}

	rc = z_view_keyexpr_from_str(&radio_key, RADIO_CONTROL_KEY);
	if (rc < 0) {
		return rc;
	}
	z_closure(&radio_callback, radio_control_handler, NULL, NULL);
	rc = z_declare_background_subscriber(session, z_loan(radio_key), z_move(radio_callback),
					     NULL);
	if (rc < 0) {
		return rc;
	}

	rc = z_view_keyexpr_from_str(&parameter_key, PARAM_SET_KEY);
	if (rc < 0) {
		return rc;
	}
	z_closure(&queryable_callback, param_set_handler, NULL, NULL);
	return z_declare_background_queryable(session, z_loan(parameter_key),
					      z_move(queryable_callback), NULL);
}

static void command_ingress_thread(void *arg0, void *arg1, void *arg2)
{
	ARG_UNUSED(arg0);
	ARG_UNUSED(arg1);
	ARG_UNUSED(arg2);

	while (true) {
		z_owned_config_t config;
		z_owned_session_t session;
		int rc;

		z_internal_null(&config);
		z_internal_null(&session);

		rc = command_session_config(&config);
		if (rc >= 0) {
			rc = z_open(&session, z_move(config), NULL);
		}
		if (rc >= 0) {
			rc = declare_command_endpoints(z_loan(session));
		}
		if (rc < 0) {
			LOG_WRN("command ingress connection failed: %d", rc);
			z_drop(z_move(session));
			k_sleep(K_MSEC(CONFIG_CSYN_ZENOH_RETRY_MS));
			continue;
		}

		LOG_INF("command ingress connected to %s", CONFIG_CSYN_ZENOH_LOCATOR);
		while (!z_session_is_closed(z_loan(session))) {
			k_sleep(K_MSEC(100));
		}

		z_drop(z_move(session));
		k_sleep(K_MSEC(CONFIG_CSYN_ZENOH_RETRY_MS));
	}
}

void cubs2_command_ingress_start(void)
{
	if (g_command_ingress_started) {
		return;
	}
	g_command_ingress_started = true;

	k_thread_create(&g_command_ingress_thread, g_command_ingress_stack,
			K_THREAD_STACK_SIZEOF(g_command_ingress_stack), command_ingress_thread, NULL,
			NULL, NULL, CONFIG_CUBS2_COMMAND_INGRESS_THREAD_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&g_command_ingress_thread, "cubs2_cmd");
}

void cubs2_command_ingress_apply(FixedWingOuterLoopState *model)
{
	static unsigned int logged_reply_generation;
	unsigned int generation;
	unsigned int confirmed_generation;
	unsigned int gain_name;
	uint32_t value_bits;
	double value;

	if (model == NULL) {
		return;
	}

	generation = atomic_load_explicit(&g_param_reply_generation, memory_order_acquire);
	if (generation != logged_reply_generation) {
		int reply_result =
			atomic_load_explicit(&g_param_reply_result, memory_order_relaxed);

		if (reply_result < 0) {
			LOG_WRN("ParamSet reply failed: %d", reply_result);
		}
		logged_reply_generation = generation;
	}

	generation = atomic_load_explicit(&g_staged_speed_generation, memory_order_acquire);
	if (generation != g_command_state.speed_generation && (generation & 1U) == 0U) {
		value_bits = atomic_load_explicit(&g_staged_speed_bits, memory_order_relaxed);
		confirmed_generation =
			atomic_load_explicit(&g_staged_speed_generation, memory_order_acquire);
		if (confirmed_generation == generation) {
			g_command_state.speed_m_s = (double)float_from_bits(value_bits);
			g_command_state.speed_valid = true;
			g_command_state.speed_generation = confirmed_generation;
			LOG_INF("applied commanded speed %.3f m/s", g_command_state.speed_m_s);
		}
	}

	generation = atomic_load_explicit(&g_staged_gain.generation, memory_order_acquire);
	if (generation != g_command_state.gain_generation && (generation & 1U) == 0U) {
		gain_name = atomic_load_explicit(&g_staged_gain.name, memory_order_relaxed);
		value_bits = atomic_load_explicit(&g_staged_gain.value_bits, memory_order_relaxed);
		confirmed_generation =
			atomic_load_explicit(&g_staged_gain.generation, memory_order_acquire);
		if (confirmed_generation == generation) {
			value = (double)float_from_bits(value_bits);
			switch (gain_name) {
			case STAGED_GAIN_KP:
				g_command_state.heading_kp = value;
				g_command_state.heading_kp_valid = true;
				LOG_INF("applied attitude.headingPid.kp=%.6f", value);
				break;
			case STAGED_GAIN_KI:
				g_command_state.heading_ki = value;
				g_command_state.heading_ki_valid = true;
				LOG_INF("applied attitude.headingPid.ki=%.6f", value);
				break;
			case STAGED_GAIN_KD:
				g_command_state.heading_kd = value;
				g_command_state.heading_kd_valid = true;
				LOG_INF("applied attitude.headingPid.kd=%.6f", value);
				break;
			default:
				break;
			}
			g_command_state.gain_generation = confirmed_generation;
		}
	}

	if (g_command_state.speed_valid) {
		model->route_cruiseSpeed = g_command_state.speed_m_s;
	}
	if (g_command_state.heading_kp_valid) {
		model->attitude_headingPid_kp = g_command_state.heading_kp;
	}
	if (g_command_state.heading_ki_valid) {
		model->attitude_headingPid_ki = g_command_state.heading_ki;
	}
	if (g_command_state.heading_kd_valid) {
		model->attitude_headingPid_kd = g_command_state.heading_kd;
	}
}

void cubs2_command_ingress_select_manual(const struct csyn_manual_control *physical,
					 struct csyn_manual_control *selected)
{
	unsigned int generation;
	unsigned int confirmed_generation;
	unsigned int throttle;
	unsigned int roll;
	unsigned int pitch;
	unsigned int yaw;
	unsigned int stabilization;
	int64_t age_ms;
	bool virtual_active;

	if (physical == NULL || selected == NULL) {
		return;
	}

	generation = atomic_load_explicit(&g_staged_radio.generation, memory_order_acquire);
	if (generation != g_command_state.radio_generation && (generation & 1U) == 0U) {
		throttle = atomic_load_explicit(&g_staged_radio.throttle, memory_order_relaxed);
		roll = atomic_load_explicit(&g_staged_radio.roll, memory_order_relaxed);
		pitch = atomic_load_explicit(&g_staged_radio.pitch, memory_order_relaxed);
		yaw = atomic_load_explicit(&g_staged_radio.yaw, memory_order_relaxed);
		stabilization =
			atomic_load_explicit(&g_staged_radio.stabilization, memory_order_relaxed);
		confirmed_generation =
			atomic_load_explicit(&g_staged_radio.generation, memory_order_acquire);

		if (confirmed_generation == generation) {
			/* Electrode receiver order is throttle, roll, pitch, yaw, stabilization. */
			g_command_state.virtual_manual = (struct csyn_manual_control){
				.rc = {
					.ch0 = (int32_t)roll,
					.ch1 = (int32_t)pitch,
					.ch2 = (int32_t)throttle,
					.ch3 = (int32_t)yaw,
					.ch4 = (int32_t)stabilization,
					.ch5 = 1000,
					.ch6 = 1000,
				},
				.valid = true,
				.stamp_ms = k_uptime_get(),
			};
			g_command_state.virtual_manual_stamp_ms =
				g_command_state.virtual_manual.stamp_ms;
			g_command_state.virtual_manual_valid = true;
			g_command_state.radio_generation = confirmed_generation;
			LOG_INF("applied virtual receiver frame throttle=%u roll=%u pitch=%u yaw=%u "
				"stab=%u",
				throttle, roll, pitch, yaw, stabilization);
		}
	}

	*selected = *physical;
	age_ms = k_uptime_get() - g_command_state.virtual_manual_stamp_ms;
	virtual_active = g_command_state.virtual_manual_valid && age_ms >= 0 &&
			 age_ms <= CONFIG_CUBS2_COMMAND_INGRESS_RADIO_TIMEOUT_MS;
	if (virtual_active) {
		*selected = g_command_state.virtual_manual;
	}

	if (virtual_active != g_virtual_manual_active) {
		LOG_INF("virtual receiver override %s", virtual_active ? "active" : "expired");
		g_virtual_manual_active = virtual_active;
	}
}
