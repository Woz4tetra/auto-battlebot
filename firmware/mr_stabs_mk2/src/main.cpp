#include <Adafruit_NeoPixel.h>
#include <Arduino.h>
#include <ArduinoOTA.h>
#include <WiFi.h>
#include <Wire.h>
#include <crash_report.h>
#include <crsf_bridge.h>
#include <diagnostics_server.h>
#include <drive_gate.h>
#include <esc.h>
#include <esc_config.h>
#include <esp_attr.h>
#include <esp_random.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <espnow_link.h>
#include <i2c_bus.h>
#include <link_codec.h>
#include <motor_guard.h>
#include <tuning_store.h>
#include <updown_sensor.h>
#include <usb_bridge.h>
#include <vbat_sensor.h>
#include <wifi_manager.h>
#include <yaw_control.h>

const char *WIFI_SSID = "MR-STABS";
const char *WIFI_PASSWORD = "havocbots";
const char *HOSTNAME = "mr-stabs";
wifi_manager::WifiManager wifi;

crsf_bridge::CrsfBridge *crsf;
crsf_bridge::radio_data_t *radio_data;

#define LEFT_ESC_PIN ((gpio_num_t)A3)
#define RIGHT_ESC_PIN ((gpio_num_t)A2)

esc::Esc *left_esc;
esc::Esc *right_esc;

esc_config::EscConfig esc_tuning;

updown_sensor::UpdownSensor *accel;
vbat_sensor::VbatSensor vbat_sensor_ina238;

motor_guard::MotorGuard guard{motor_guard::Config()};
const uint32_t GUARD_PERIOD_US = 10000;
uint32_t last_guard_us = 0;
uint32_t last_guard_reads = 0;
float last_left_scaled_duty = 0.0f;
float last_right_scaled_duty = 0.0f;

struct guard_rtc_t {
    uint32_t magic;
    float rise_c[motor_guard::NUM_MOTORS];
};
const uint32_t GUARD_RTC_MAGIC = 0x4D475244;
RTC_NOINIT_ATTR guard_rtc_t guard_rtc;
DiagnosticsServer diag_server;

i2c_bus::scan_t bus_scan = {};
uint32_t last_status_ms = 0;
void request_status_refresh() { last_status_ms = 0; }
const uint32_t SENSOR_PANEL_REFRESH_MS = 1000;
const size_t USB_BRIDGE_RX_BUFFER_BYTES = 4096;
bool last_espnow_driving = false;
crash_report::report_t boot_reset_report = {};

const int NUM_PIXELS = 1;
Adafruit_NeoPixel pixels(NUM_PIXELS, PIN_NEOPIXEL, NEO_GRB + NEO_KHZ800);
int rainbow_tick = 0, led_intensity = 20;
uint32_t last_led_ms = 0;

bool is_loading_firmware = false;
bool prev_button_state = false;
uint32_t prev_loop_us = 0;

yaw_control::YawController *yaw_controller;
float steer_differential_pct = 0.0f;
bool yaw_loop_active = false;
bool was_upside_down = false;
const float TURN_DEADBAND_PERCENT = yaw_control::Config{}.turn_threshold;
const uint32_t HEADING_STALE_US = 100000;
uint32_t last_heading_sample_us = 0;

TuningStore tuning_store;

espnow_link::EspNowLink espnow;

const bool ESPNOW_ENABLED = true;

const bool ESPNOW_COMMAND_SUBSTITUTION = true;

void set_builtin_led(int value) {
    pixels.fill(pixels.Color(value, 0, 0));
    pixels.show();
}

void pulse_led() {
    for (int count = 0; count < 255; count += 5) {
        set_builtin_led(count);
        delay(1);
    }
    for (int count = 255; count > 0; count -= 5) {
        set_builtin_led(count);
        delay(1);
    }
    set_builtin_led(0);
}

void cycle_rainbow_led(int tick, int brightness) {
    for (int i = 0; i < NUM_PIXELS; i++) {
        pixels.setPixelColor(
            i, pixels.ColorHSV(tick * 65536 / 255 + i * 65536 / NUM_PIXELS, 255, 255));
    }
    pixels.setBrightness(brightness);
    pixels.show();
}

void breathe_blue_led(uint32_t now_ms) {
    const float phase = (now_ms % 3000) / 3000.0f;
    const uint8_t level = (uint8_t)(10 + 150 * (0.5f - 0.5f * cosf(2.0f * PI * phase)));
    pixels.setBrightness(255);
    pixels.fill(pixels.Color(0, 0, level));
    pixels.show();
}

void set_led_intensity(float percent) {
    led_intensity = (int)(2.35 * min(100.0f, max(-100.0f, percent))) + 20;
}

void apply_tuning(bool armed) {
    tuning::Settings t;
    if (tuning_store.take_change(t)) {
        left_esc->stop_threshold = t.left_deadzone;
        right_esc->stop_threshold = t.right_deadzone;
        yaw_controller->set_config(t.yaw);
    }
    tuning_store.save(armed);
}

void stop_escs() {
    esc::Esc::stop_pair(*left_esc, *right_esc);
    last_left_scaled_duty = 0.0f;
    last_right_scaled_duty = 0.0f;
    set_led_intensity(0);
}

void fill_imu(const diag_data_t &diag, auto_battlebot_msg_link_Imu &imu) {
    imu.accel_x = diag.accel_x;
    imu.accel_y = diag.accel_y;
    imu.accel_z = diag.accel_z;
    imu.orientation_x = diag.orientation_x;
    imu.orientation_y = diag.orientation_y;
    imu.orientation_z = diag.orientation_z;
    const updown_sensor::vector3_t *linear_accel = accel->get_linear_accel_mps2_chip();
    imu.linear_accel_x = linear_accel->x;
    imu.linear_accel_y = linear_accel->y;
    imu.linear_accel_z = linear_accel->z;
    const updown_sensor::vector3_t *gyro = accel->get_gyro_rad_s_chip();
    imu.gyro_x = gyro->x * RAD_TO_DEG;
    imu.gyro_y = gyro->y * RAD_TO_DEG;
    const uint8_t calib_stat = accel->get_status().calibration;
    imu.imu_calib_sys = (calib_stat >> 6) & 0x03;
    imu.imu_calib_gyro = (calib_stat >> 4) & 0x03;
    imu.imu_calib_accel = (calib_stat >> 2) & 0x03;
    imu.imu_calib_mag = calib_stat & 0x03;
}

void fill_guard(const diag_data_t &diag, auto_battlebot_msg_link_MotorGuard &out) {
    out.motor_rise_left = diag.motor_rise_left_c;
    out.motor_rise_right = diag.motor_rise_right_c;
    out.motor_speed_left = diag.motor_speed_left_rad_s;
    out.motor_speed_right = diag.motor_speed_right_rad_s;
    out.motor_amps_left = diag.motor_amps_est_left;
    out.motor_amps_right = diag.motor_amps_est_right;
    out.guard_scale = diag.guard_scale;
    out.guard_gain = diag.guard_shunt_gain;
    out.guard_state = static_cast<uint8_t>(diag.guard_state);
    out.guard_sensors = static_cast<uint8_t>(diag.guard_sensors);
    out.stall_flags = diag.stall_flags;
    out.erpm_crc_errors = diag.erpm_crc_errors;
}

void publish_diag(diag_data_t &diag, bool autonomy_enabled, bool espnow_active, uint32_t now_ms) {
    diag.motor_rise_left_c = guard.rise_c(0);
    diag.motor_rise_right_c = guard.rise_c(1);
    diag.motor_speed_left_rad_s = guard.motor_shaft_speed_signed_rad_s(0);
    diag.motor_speed_right_rad_s = guard.motor_shaft_speed_signed_rad_s(1);
    diag.motor_amps_est_left = guard.amps_estimate(0);
    diag.motor_amps_est_right = guard.amps_estimate(1);
    diag.guard_scale = guard.scale();
    diag.guard_shunt_gain = guard.shunt_gain();
    diag.guard_state = guard.state();
    diag.guard_sensors = guard.sensors();
    diag.stall_flags =
        (guard.stalled(0) ? STALL_FLAG_LEFT : 0) | (guard.stalled(1) ? STALL_FLAG_RIGHT : 0);
    diag.erpm_crc_errors = (uint16_t)min<uint32_t>(
        left_esc->reply_decode_errors() + right_esc->reply_decode_errors(), UINT16_MAX);
    diag_server.update(&diag);
    last_espnow_driving = espnow_active;
    if (!ESPNOW_ENABLED) return;
    auto_battlebot_msg_link_Telemetry telemetry = auto_battlebot_msg_link_Telemetry_init_zero;
    telemetry.timestamp_ms = diag.timestamp_ms;
    telemetry.loop_us = diag.loop_us;
    telemetry.a_percent = diag.a_percent;
    telemetry.b_percent = diag.b_percent;
    telemetry.left_cmd = diag.left_cmd;
    telemetry.right_cmd = diag.right_cmd;
    telemetry.yaw_rate = diag.yaw_rate_cw_dps;
    link_codec::set_if_finite(diag.yaw_rate_cmd_cw_dps, telemetry.has_yaw_rate_cmd,
                              telemetry.yaw_rate_cmd);
    telemetry.pid_setpoint = diag.pid_setpoint;
    telemetry.pid_output = diag.pid_output;
    link_codec::set_if_finite(diag.pack_volts, telemetry.has_vbat, telemetry.vbat);
    link_codec::set_if_finite(diag.pack_amps_discharge, telemetry.has_ibat, telemetry.ibat);
    telemetry.armed = diag.armed;
    telemetry.radio_connected = diag.radio_connected;
    telemetry.autonomy_enabled = autonomy_enabled;
    telemetry.button_state = diag.button_state;
    telemetry.flip_switch = diag.flip_switch;
    telemetry.is_upside_down = diag.is_upside_down;
    fill_imu(diag, telemetry.imu);
    telemetry.has_imu = true;
    fill_guard(diag, telemetry.guard);
    telemetry.has_guard = true;
    telemetry.espnow.espnow_active = espnow_active;
    espnow.send_telemetry(telemetry, now_ms);
}

void publish_sensor_status(bool armed) {
    if (!diag_server.page_open()) return;
    if (diag_server.scan_requested() && !armed) {
        i2c_bus::scan(&Wire1, &bus_scan, armed);
        diag_server.clear_scan_request();
        request_status_refresh();
    }
    uint32_t now = millis();
    if (last_status_ms != 0 && now - last_status_ms < SENSOR_PANEL_REFRESH_MS) return;
    last_status_ms = now;

    accel->refresh_details();
    sensor_status_t status = {};
    status.imu = accel->get_status();
    status.ina = vbat_sensor_ina238.get_status();
    status.scan = bus_scan;
    status.lines = i2c_bus::read_lines(SDA1, SCL1);
    status.sda_pin = SDA1;
    status.scl_pin = SCL1;
    status.snapshot_taken_ms = millis();
    status.yaw_rate = accel->get_yaw_rate_cw_dps();
    status.heading_rate = accel->get_heading_rate_cw_dps();
    status.gyro_sign_suspect = accel->gyro_sign_suspect();
    if (ESPNOW_ENABLED) espnow.fill_status(status.espnow, status.snapshot_taken_ms);
    status.espnow.enabled = ESPNOW_ENABLED;
    status.espnow.command_substitution = ESPNOW_COMMAND_SUBSTITUTION;
    status.espnow.driving = last_espnow_driving;
    status.boot = boot_reset_report;
    diag_server.set_status(status);
}

void setup_ota() {
    ArduinoOTA.setHostname(HOSTNAME);
    ArduinoOTA
        .onStart([]() {
            is_loading_firmware = true;
            stop_escs();
            disableLoopWDT();
        })
        .onEnd([]() {})
        .onProgress([](unsigned int progress, unsigned int total) {})
        .onError([](ota_error_t error) { enableLoopWDT(); });

    ArduinoOTA.begin();
}

void update_motor_guard(uint32_t now_us) {
    const uint32_t reads = vbat_sensor_ina238.get_status().reads;
    const bool fresh = reads != last_guard_reads;
    if (!fresh && now_us - last_guard_us < GUARD_PERIOD_US) return;
    const float dt_s = (now_us - last_guard_us) / 1000000.0f;
    last_guard_us = now_us;
    last_guard_reads = reads;
    const float volts = fresh ? vbat_sensor_ina238.get_pack_volts() : NAN;
    const float amps = fresh ? vbat_sensor_ina238.get_pack_amps_discharge() : NAN;
    const float left_erpm = left_esc->erpm_valid() ? (float)left_esc->erpm() : -1.0f;
    const float right_erpm = right_esc->erpm_valid() ? (float)right_esc->erpm() : -1.0f;
    const bool was_tripped = guard.tripped();
    guard.update(dt_s, volts, amps, last_left_scaled_duty, last_right_scaled_duty, left_erpm,
                 right_erpm);
    guard_rtc.rise_c[0] = guard.rise_c(0);
    guard_rtc.rise_c[1] = guard.rise_c(1);
    if (guard.tripped() && !was_tripped) {
        Serial.printf("motor guard: TRIPPED at %.1f / %.1f C, drive cut until disarm\n",
                      guard.rise_c(0), guard.rise_c(1));
    }
}

void reset_steering(float sensed_angle_z) {
    yaw_controller->reset(sensed_angle_z);
    steer_differential_pct = 0.0f;
    yaw_loop_active = false;
}

void update_steering(crsf_bridge::radio_data_t *radio_data, float sensed_angle_z,
                     bool auto_steer_enabled, bool is_upside_down, uint32_t now_us) {
    float a_percent = radio_data->a_percent;
    float b_percent = radio_data->b_percent;
    float tail_first_throttle = drive_gate::tail_first_throttle(a_percent, is_upside_down);

    uint32_t sample_us = accel->get_sample_us();
    bool fresh_heading = sample_us != 0 && sample_us != last_heading_sample_us;
    float heading_dt =
        yaw_control::heading_dt_s(sample_us, last_heading_sample_us, HEADING_STALE_US);
    if (fresh_heading) last_heading_sample_us = sample_us;
    bool heading_stale = sample_us == 0 || now_us - sample_us > HEADING_STALE_US;

    bool yaw_usable = auto_steer_enabled && !heading_stale && !accel->gyro_sign_suspect();
    if (!yaw_usable) {
        steer_differential_pct = fabs(b_percent) > TURN_DEADBAND_PERCENT ? b_percent : 0.0f;
        yaw_loop_active = false;
    } else {
        if (!yaw_loop_active || is_upside_down != was_upside_down) {
            yaw_controller->reset(sensed_angle_z);
            yaw_loop_active = true;
        }
        if (fresh_heading) {
            steer_differential_pct =
                yaw_controller->update(b_percent, tail_first_throttle, sensed_angle_z,
                                       accel->get_yaw_rate_cw_dps(), heading_dt);
        }
    }
    was_upside_down = is_upside_down;
}

esp_timer_handle_t setup_frames_timer = nullptr;

void send_setup_frames(void *) { esc::Esc::stop_pair(*left_esc, *right_esc); }

void start_setup_frames() {
    esp_timer_create_args_t args = {};
    args.callback = send_setup_frames;
    args.name = "esc_setup";
    esp_timer_create(&args, &setup_frames_timer);
    esp_timer_start_periodic(setup_frames_timer, 5000);
}

void stop_setup_frames() {
    esp_timer_stop(setup_frames_timer);
    delay(10);
    esp_timer_delete(setup_frames_timer);
    setup_frames_timer = nullptr;
}

void setup() {
    Serial.setRxBufferSize(USB_BRIDGE_RX_BUFFER_BYTES);
    Serial.setTxBufferSize(4096);
    Serial.begin(115200);
    crash_report::read(boot_reset_report);
    crash_report::print(boot_reset_report);

#if defined(NEOPIXEL_POWER)
    pinMode(NEOPIXEL_POWER, OUTPUT);
    digitalWrite(NEOPIXEL_POWER, HIGH);
#endif

    left_esc = new esc::Esc(LEFT_ESC_PIN, RMT_CHANNEL_3, RMT_CHANNEL_4);
    right_esc = new esc::Esc(RIGHT_ESC_PIN, RMT_CHANNEL_2, RMT_CHANNEL_5);
    tuning_store.begin();
    left_esc->begin();
    right_esc->begin();
    esc_tuning.begin(right_esc, left_esc, RIGHT_ESC_PIN, LEFT_ESC_PIN);
    start_setup_frames();
    const uint32_t esc_start_ms = millis();

    pixels.begin();
    pixels.setBrightness(20);

    for (int count = 0; count < 2; count++) pulse_led();

    Wire1.begin();
    i2c_bus::scan(&Wire1, &bus_scan, false);
    accel = new updown_sensor::UpdownSensor();
    if (!accel->begin()) {
        for (int count = 0; count < 10; count++) pulse_led();
    }
    vbat_sensor_ina238.begin(&Wire1);
    set_builtin_led(255);

    radio_data = (crsf_bridge::radio_data_t *)malloc(sizeof(crsf_bridge::radio_data_t));
    crsf = new crsf_bridge::CrsfBridge();
    crsf->begin();

    yaw_controller = new yaw_control::YawController(tuning_store.get().yaw);

    if (esp_reset_reason() != ESP_RST_POWERON && guard_rtc.magic == GUARD_RTC_MAGIC) {
        guard.restore(guard_rtc.rise_c[0], guard_rtc.rise_c[1]);
        Serial.printf("motor guard: resumed at %.1f / %.1f C\n", guard.rise_c(0), guard.rise_c(1));
    }
    guard_rtc.magic = GUARD_RTC_MAGIC;
    guard_rtc.rise_c[0] = guard.rise_c(0);
    guard_rtc.rise_c[1] = guard.rise_c(1);

    wifi.begin(HOSTNAME, WIFI_SSID, WIFI_PASSWORD, espnow_protocol::CHANNEL_OVERRIDE,
               ESPNOW_ENABLED);
    setup_ota();
    diag_server.begin(&wifi, &tuning_store, &esc_tuning);
    usb_bridge::begin();
    if (ESPNOW_ENABLED) espnow.begin(WIFI_IF_AP, espnow_protocol::CHANNEL_OVERRIDE, &tuning_store);

    while (millis() - esc_start_ms < esc_config::ESC_WAKE_MS) delay(5);
    stop_setup_frames();

    enableLoopWDT();

    prev_loop_us = micros();
    last_guard_us = prev_loop_us;
}

void loop() {
    uint32_t now_us = micros();
    uint32_t loop_us = now_us - prev_loop_us;
    prev_loop_us = now_us;

    if (drive_gate::run_ota_handler(esc_tuning.owns_escs())) ArduinoOTA.handle();
    if (is_loading_firmware) {
        return;
    }

    bool radio_ok = crsf->update(radio_data);
    uint32_t now_ms = millis();

    vbat_sensor_ina238.update();
    float vbat = vbat_sensor_ina238.get_pack_volts();
    float ibat = vbat_sensor_ina238.get_pack_amps_discharge();
    update_motor_guard(micros());

    if (ESPNOW_ENABLED) {
        espnow.update(now_ms, drive_gate::espnow_arm_input(radio_ok, radio_data->armed,
                                                           esc_tuning.owns_escs()));
        if (espnow.ota_in_progress()) {
            stop_escs();
            return;
        }
    }
    pair_request_t pair_request;
    if (diag_server.take_erase_dump_request() &&
        drive_gate::erase_dump_allowed(radio_ok, radio_data->armed)) {
        if (crash_report::erase_dump()) {
            boot_reset_report.has_dump = false;
            request_status_refresh();
        }
    }
    apply_tuning(radio_ok && radio_data->armed);
    if (ESPNOW_ENABLED && diag_server.take_pair_request(pair_request)) {
        const bool armed = radio_ok && radio_data->armed;
        if (pair_request.op == PairOp::PAIR) {
            espnow.pair(pair_request.mac, armed);
        } else {
            espnow.unpair(pair_request.mac, armed);
        }
        request_status_refresh();
    }
    esc_tuning.update(now_ms, radio_ok && radio_data->armed, last_espnow_driving,
                      radio_ok && radio_data->button_state);

    bool sensed_upside_down = accel->get_is_upside_down(false);
    updown_sensor::vector3_t *orientation = accel->get_orientation();
    crsf_bridge::telemetry_data_t telemetry = {
        .pack_volts = vbat,
        .pack_amps = ibat,
        .heading_deg = orientation->x,
        .roll_deg = orientation->y,
        .pitch_deg = orientation->z,
    };
    crsf->send_telemetry(&telemetry);
    publish_sensor_status(radio_ok && radio_data->armed);

    if (now_ms - last_led_ms >= 20) {
        last_led_ms = now_ms;
        if (esc_tuning.owns_escs()) {
            breathe_blue_led(now_ms);
        } else {
            cycle_rainbow_led(rainbow_tick, led_intensity);
            rainbow_tick = (rainbow_tick + 1) % 255;
        }
    }

    const drive_gate::LoopMode mode =
        drive_gate::loop_mode(radio_ok, radio_data->armed, esc_tuning.owns_escs());
    if (mode == drive_gate::LoopMode::RADIO_LOST) {
        stop_escs();
        reset_steering(accel->get_orientation()->x);

        updown_sensor::vector3_t *av = accel->get();
        updown_sensor::vector3_t *ori = accel->get_orientation();
        diag_data_t diag = {
            .timestamp_ms = millis(),
            .radio_connected = false,
            .armed = false,
            .a_percent = 0,
            .b_percent = 0,
            .button_state = false,
            .flip_switch = 0,
            .left_cmd = 0,
            .right_cmd = 0,
            .accel_x = av ? av->x : 0,
            .accel_y = av ? av->y : 0,
            .accel_z = av ? av->z : 0,
            .is_upside_down = false,
            .loop_us = loop_us,
            .wifi_clients = wifi.station_count(),
            .orientation_x = ori ? ori->x : 0,
            .orientation_y = ori ? ori->y : 0,
            .orientation_z = ori ? ori->z : 0,
            .pid_setpoint = yaw_controller->setpoint(),
            .pid_output = steer_differential_pct,
            .pack_volts = vbat,
            .pack_amps_discharge = ibat,
            .yaw_rate_cw_dps = accel->get_yaw_rate_cw_dps(),
            .yaw_rate_cmd_cw_dps = yaw_loop_active ? yaw_controller->rate_command() : NAN,
        };
        publish_diag(diag, radio_data->autonomy_enabled, false, now_ms);
        return;
    }

    if (mode == drive_gate::LoopMode::STOPPED) {
        if (drive_gate::clear_guard_trip(mode, radio_data->armed)) guard.clear_trip();
        stop_escs();
        reset_steering(accel->get_orientation()->x);

        updown_sensor::vector3_t *av = accel->get();
        updown_sensor::vector3_t *ori = accel->get_orientation();
        diag_data_t diag = {
            .timestamp_ms = millis(),
            .radio_connected = true,
            .armed = radio_data->armed,
            .a_percent = radio_data->a_percent,
            .b_percent = radio_data->b_percent,
            .button_state = radio_data->button_state,
            .flip_switch = (uint8_t)radio_data->flip_switch_state,
            .left_cmd = 0,
            .right_cmd = 0,
            .accel_x = av ? av->x : 0,
            .accel_y = av ? av->y : 0,
            .accel_z = av ? av->z : 0,
            .is_upside_down = false,
            .loop_us = loop_us,
            .wifi_clients = wifi.station_count(),
            .orientation_x = ori ? ori->x : 0,
            .orientation_y = ori ? ori->y : 0,
            .orientation_z = ori ? ori->z : 0,
            .pid_setpoint = yaw_controller->setpoint(),
            .pid_output = steer_differential_pct,
            .pack_volts = vbat,
            .pack_amps_discharge = ibat,
            .yaw_rate_cw_dps = accel->get_yaw_rate_cw_dps(),
            .yaw_rate_cmd_cw_dps = yaw_loop_active ? yaw_controller->rate_command() : NAN,
        };
        publish_diag(diag, radio_data->autonomy_enabled, false, now_ms);
        return;
    }

    bool espnow_active = false;
    if (drive_gate::substitution_active(ESPNOW_ENABLED, ESPNOW_COMMAND_SUBSTITUTION,
                                        radio_data->autonomy_enabled, espnow.fresh(now_ms))) {
        const espnow_protocol::DriveCommand &cmd = espnow.latest();
        radio_data->a_percent = -100.0f * cmd.channel_a;
        radio_data->b_percent = 100.0f * cmd.channel_b;
        espnow_active = true;
    }

    set_led_intensity((abs(radio_data->a_percent) + abs(radio_data->b_percent)) / 2.0);

    const drive_gate::Orientation facing = drive_gate::resolve_orientation(
        static_cast<drive_gate::FlipSwitch>(radio_data->flip_switch_state), sensed_upside_down);
    const bool is_upside_down = facing.upside_down;
    const bool auto_steer_enabled = facing.auto_steer;

    radio_data->a_percent = drive_gate::flipped_throttle(radio_data->a_percent, is_upside_down);

    float sensed_angle_z = orientation->x;

    update_steering(radio_data, sensed_angle_z, auto_steer_enabled, is_upside_down, micros());
    const drive_gate::Pair command =
        drive_gate::guarded_pair(radio_data->a_percent, steer_differential_pct, guard);
    const float left_command = command.left;
    const float right_command = command.right;
    esc::Esc::write_pair(*left_esc, left_command, *right_esc, right_command);
    last_left_scaled_duty = left_esc->duty(left_command);
    last_right_scaled_duty = right_esc->duty(right_command);

    updown_sensor::vector3_t *av = accel->get();
    diag_data_t diag = {
        .timestamp_ms = millis(),
        .radio_connected = true,
        .armed = true,
        .a_percent = radio_data->a_percent,
        .b_percent = radio_data->b_percent,
        .button_state = radio_data->button_state,
        .flip_switch = (uint8_t)radio_data->flip_switch_state,
        .left_cmd = left_command,
        .right_cmd = right_command,
        .accel_x = av ? av->x : 0,
        .accel_y = av ? av->y : 0,
        .accel_z = av ? av->z : 0,
        .is_upside_down = is_upside_down,
        .loop_us = loop_us,
        .wifi_clients = wifi.station_count(),
        .orientation_x = orientation ? orientation->x : 0,
        .orientation_y = orientation ? orientation->y : 0,
        .orientation_z = orientation ? orientation->z : 0,
        .pid_setpoint = yaw_controller->setpoint(),
        .pid_output = steer_differential_pct,
        .pack_volts = vbat,
        .pack_amps_discharge = ibat,
        .yaw_rate_cw_dps = accel->get_yaw_rate_cw_dps(),
        .yaw_rate_cmd_cw_dps = yaw_loop_active ? yaw_controller->rate_command() : NAN,
    };
    publish_diag(diag, radio_data->autonomy_enabled, espnow_active, now_ms);
}
