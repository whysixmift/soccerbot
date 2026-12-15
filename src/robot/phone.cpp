#ifdef TARGET_ROBOT
#include <Arduino.h>
#include <WiFi.h>
#if __has_include("robot/wifi_local.h")
#include "robot/wifi_local.h"
#else
#include "robot/wifi_local.example.h"
#endif
#include <Bluepad32.h>
#include <esp_http_server.h>
#include "robot/config_robot.h"
#include "robot/phone.h"
#include "robot/phone_page.h"

namespace Phone {
namespace {
// HTTP runs in its own task. Only the Arduino loop may write motor outputs.
portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
struct Link {
    uint32_t generation = 1, stamp = 0;
    int left = 0, right = 0;
    float yaw = 0;
    const char* imuStatus = "startup";
    uint32_t lastWeb = 0;
    bool valid = false, blocked = true, estop = false;
    char action = 0;
    int power = 0;
} link;
bool moving = false;
bool online = false;

void cancel() {
    link.action = 0;
    ++link.generation;
}

esp_err_t page(httpd_req_t* r) {
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    httpd_resp_set_hdr(r, "X-Frame-Options", "DENY");
    httpd_resp_set_type(r, "text/html; charset=utf-8");
    return httpd_resp_send(r, PHONE_PAGE, sizeof(PHONE_PAGE)-1);
}

// HTTP task only. A second tab can observe and stop, never evict a live driver.
uint32_t lastOwnerFrame = 0;
int owner = -1;
void releaseSocket(void* context) {
    int fd = (int)(intptr_t)context;
    if (fd != owner) return;
    owner = -1;
    portENTER_CRITICAL(&lock);
    if (link.action != 'X') cancel();
    portEXIT_CRITICAL(&lock);
}

esp_err_t control(httpd_req_t* r) {
    const int fd = httpd_req_to_sockfd(r);
    if (r->method == HTTP_GET) {
        char origin[64];
        if (httpd_req_get_hdr_value_str(r,"Origin",origin,sizeof(origin)) != ESP_OK ||
            strcmp(origin,"http://192.168.4.1") != 0) return ESP_FAIL;
        r->sess_ctx = (void*)(intptr_t)fd;
        r->free_ctx = releaseSocket;
        Serial.println("[WebSocket] Connected");
        return ESP_OK;
    }
    char buf[80] = {}, action, extra;
    unsigned gen, tick, speed, seq;
    httpd_ws_frame_t frame = {};
    frame.payload = reinterpret_cast<uint8_t*>(buf);
    if (httpd_ws_recv_frame(r,&frame,sizeof(buf)-1) != ESP_OK ||
        frame.type != HTTPD_WS_TYPE_TEXT || !frame.len ||
        sscanf(buf,"%c %u %u %u %u%c",&action,&gen,&tick,&speed,&seq,&extra) != 5 ||
        !strchr("?FBLRSXC",action)) return ESP_FAIL;

    const uint32_t now = millis();
    portENTER_CRITICAL(&lock);
    if (owner != fd && (owner == -1 || now - lastOwnerFrame >= 2000)) {
        owner = fd;
        if (link.action != 'X') cancel();
    }
    const bool observer = fd != owner;
    if (!observer) lastOwnerFrame = now;
    link.lastWeb = now;
    if (action == 'X') {
        cancel();
        link.action = 'X';
    } else if (link.action != 'X' && ((!observer && gen == link.generation) || action == 'S')) {
        if (action == 'S') {
            cancel();
        } else if (now - tick < CONTROLLER_TIMEOUT_MS) {
            if (action == 'C' && link.estop && !link.blocked) link.action = 'C';
            if (strchr("FBLR",action) && speed >= 10 && speed <= 65 &&
                !link.blocked && !link.estop) {
                link.action = action;
                link.power = speed * 10;
                link.stamp = tick;
            }
        }
    }
    Link snapshot = link;
    portEXIT_CRITICAL(&lock);

    char out[220], yaw[24] = "null";
    if (snapshot.valid) snprintf(yaw,sizeof(yaw),"%.1f",snapshot.yaw);
    snprintf(out,sizeof(out),
        "{\"seq\":%u,\"id\":%d,\"gen\":%u,\"tick\":%u,\"state\":\"%s\",\"l\":%d,\"r\":%d,\"yaw\":%s,\"imu\":\"%s\"}",
        seq, ROBOT_ID, snapshot.generation, now,
        snapshot.estop || snapshot.action=='X' ? "stop" : observer ? "other" : snapshot.blocked ? "busy" : "ready",
        snapshot.left, snapshot.right, yaw, snapshot.imuStatus);
    httpd_ws_frame_t reply = {};
    reply.type = HTTPD_WS_TYPE_TEXT;
    reply.payload = reinterpret_cast<uint8_t*>(out);
    reply.len = strlen(out);
    return httpd_ws_send_frame(r,&reply);
}
}

void begin() {
    const char* name = ROBOT_ID == 1 ? "SoccerBot-01" : "SoccerBot-02";
    const char* key = ROBOT_ID == 1 ? BOT1_WIFI_KEY : BOT2_WIFI_KEY;
    if (strlen(key) < 8 || strlen(key) > 63) {
        Serial.println("[WiFi] Set an 8-63 character key in include/robot/wifi_local.h");
        return;
    }
    if (!WiFi.mode(WIFI_AP) || !WiFi.softAP(name, key, ROBOT_ID == 1 ? 1 : 11, false, 1)) {
        Serial.println("[WiFi] AP failed");
        return;
    }
    httpd_handle_t server = nullptr;
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.lru_purge_enable = true;
    cfg.max_open_sockets = 6;
    cfg.stack_size = 5120;
    cfg.recv_wait_timeout = 3;
    cfg.send_wait_timeout = 3;
    httpd_uri_t home = {}, api = {};
    home.uri = "/";
    home.method = HTTP_GET;
    home.handler = page;
    api.uri = "/drive";
    api.method = HTTP_GET;
    api.is_websocket = true;
    api.handler = control;
    link.generation = esp_random();
    if (httpd_start(&server,&cfg) != ESP_OK ||
        httpd_register_uri_handler(server,&home) != ESP_OK ||
        httpd_register_uri_handler(server,&api) != ESP_OK) {
        Serial.println("[WiFi] HTTP failed");
        if (server) httpd_stop(server);
        return;
    }
    online = true;
    Serial.printf("[WiFi] WebSocket %s http://%s/\n",name,WiFi.softAPIP().toString().c_str());
}

bool driving() { return moving; }

void update(MotorController& motor, FailsafeManager& safety, const ImuSensor& imu, bool gamepad) {
    if (!online) return;
    const bool busy = gamepad || motor.isMotorTestRunning();
    const bool stopped = safety.getState() == STATE_EMERGENCY_STOP;
    const uint32_t now = millis();
    portENTER_CRITICAL(&lock);
    link.left = motor.getCh1Speed();
    link.right = motor.getCh2Speed();
    link.valid = imu.isAvailable() && imu.getData().valid;
    link.yaw = imu.getData().yaw;
    link.imuStatus = imu.isAvailable() ? (link.valid ? "ok" : "read") : imu.error();
    if (link.action != 'X' && (link.blocked != busy || link.estop != stopped ||
        (link.action && link.action != 'C' && now-link.stamp >= CONTROLLER_TIMEOUT_MS))) cancel();
    link.blocked = busy;
    link.estop = stopped;
    Link cmd = link;
    if (cmd.action == 'X' || cmd.action == 'C') cancel();
    portEXIT_CRITICAL(&lock);

    // Pause gamepad discovery during phone use. Keep paired gamepads connected.
    static bool paused = false;
    const bool usingPhone = !gamepad && cmd.lastWeb && uint32_t(millis()-cmd.lastWeb) < 5000;
    if (paused != usingPhone) {
        paused = usingPhone;
        BP32.enableNewBluetoothConnections(!paused);
    }
    if (cmd.action == 'X' || (moving && gamepad)) {
        motor.stopMotorTest();
        motor.stopAll();
        safety.triggerEmergencyStop();
        moving = false;
    } else if (moving && (!cmd.action || busy || stopped)) {
        motor.stopAll();
        moving = false;
        if (!stopped) safety.onControllerDisconnected();
    } else if (cmd.action == 'C' && stopped && !busy) {
        safety.clearEmergencyStop();
    } else if (!busy && !stopped && cmd.action && strchr("FBLR",cmd.action)) {
        if (!moving) motor.stopAll();
        moving = true;
        RobotCommand packet{};
        safety.onValidPacketReceived(packet, cmd.stamp);
        const int p = cmd.power;
        motor.setSpeeds(cmd.action=='F'||cmd.action=='R' ? p : -p,
                        cmd.action=='F'||cmd.action=='L' ? p : -p);
    }
}
}
#endif
