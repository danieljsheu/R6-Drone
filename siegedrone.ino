/*
 * SiegeDrone — ESP32-CAM (AI-Thinker) FPV Rover
 * ------------------------------------------------
 * Camera:  OV3660 on AI-Thinker pin mapping, MJPEG stream over HTTP
 * Motors:  2x N20 6V gear motors via DRV8833 dual H-bridge
 *          Motor A (left)  -> IN1 = GPIO13, IN2 = GPIO15
 *          Motor B (right) -> IN3 = GPIO14, IN4 = GPIO2
 * UI:      Single web page served by the ESP32 with the live stream
 *          and Forward/Backward/Left/Right/Stop buttons. Button presses
 *          travel over a WebSocket (port 81) for low-latency control.
 *
 * NOTE: GPIO13/14/15 are normally wired to the ESP32-CAM's SD card slot,
 * and GPIO2 doubles as the onboard status LED / SD_DATA0. This sketch
 * does NOT use the SD card, so all four pins are free to reuse as motor
 * control outputs. GPIO12 was avoided entirely — it's a boot strapping
 * pin (sets flash voltage) and driving it during boot can prevent the
 * board from starting correctly.
 */

#include "WiFi.h"
#include "esp_camera.h"
#include "WebServer.h"
#include "sensor.h"
#include "SHA1Builder.h"  // WebSocket handshake hash (ships with the ESP32 core)
#include "base64.h"       // WebSocket handshake encoding (ships with the ESP32 core)

// ===================== WiFi credentials =====================
// Edit these two lines for your network.
const char *WIFI_SSID = "sheu";
const char *WIFI_PASSWORD = "danielsheu2008";

// ===================== Camera pin map (AI-Thinker) =====================
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// ===================== Motor driver pins (DRV8833) =====================
// Left motor (Motor A)
#define MOTOR_A_IN1  13
#define MOTOR_A_IN2  15
// Right motor (Motor B)
#define MOTOR_B_IN3  14
#define MOTOR_B_IN4  2

// PWM (LEDC) configuration. Core 3.x's ledcAttach()/ledcWrite() operate
// directly on the GPIO pin — the driver manages LEDC channels internally,
// so no channel numbers need to be tracked here.
// 20 kHz, not 1 kHz: an N20 motor's winding reacts in a fraction of a
// millisecond, so at 1 kHz the current climbs to the full 9V stall level
// during every pulse, and wires heat with those peaks, not the average.
// At 20 kHz the pulses are shorter than the winding can react to, the
// current stays close to its average, and the motors no longer whine.
// The DRV8833 handles this frequency fine.
#define PWM_FREQ_HZ     20000
#define PWM_RESOLUTION      8   // 8-bit -> duty range 0-255

// Motor speed
// -----------
// No limits: duty 255 = 100% = the full VM supply (9V from the boost)
// straight to the motors. That's above the N20s' 6V rating, so they'll
// run faster and hotter than designed, and a stall with both motors
// pulls the most current the supply can give. The DRV8833's own
// overcurrent protection (about 2A per motor) is the only safeguard
// left. Lower MOTOR_SPEED (0-255) if you want them slower.
#define MOTOR_SPEED  255   // 8-bit max = fully on, used for all moves

// Speed ramping
// -------------
// A motor at rest has no back-EMF, so slamming it straight to full
// power draws a big current spike (the same as a stall) until it spins
// up. Instead, speed changes gradually toward the target: starting
// ramps up from 0, stopping ramps back down to 0, and reversing ramps
// down through 0 and back up the other way. This keeps the inrush
// current and the jolt on the gears down.
// RAMP_TIME_MS = time to go from stopped to full speed (or full to
// stopped). Longer = gentler but less responsive.
#define RAMP_TIME_MS  150

// ===================== Web servers =====================
// Two separate servers so long-lived MJPEG streaming (port 80) can never
// block motor control (port 81). handleStream() below loops forever
// writing JPEG frames to its client for as long as the browser keeps the
// connection open, which would starve a single shared server.
//
// Beyond separate servers, the two workloads run as separate FreeRTOS
// tasks pinned to separate cores (see cameraStreamTask()/controlTask()
// and the xTaskCreatePinnedToCore() calls in setup()):
//   Core 0 -> camera capture + MJPEG streaming (streamServer)
//   Core 1 -> motor control WebSocket (controlServer)
// This way heavy camera/JPEG/network work for the stream can never
// steal CPU time from the tiny, latency-sensitive control messages.
//
// Why a WebSocket for control instead of plain HTTP requests?
// The WebServer library closes the connection after every response, so
// each button press used to cost a brand new TCP connection (a 3-way
// handshake, the request, the response, then teardown). Over WiFi any
// one of those packets can get delayed, which shows up as lag spikes.
// A WebSocket is opened once when the page loads and then stays open:
// a button press becomes a single tiny packet on an existing connection.
WebServer streamServer(80);
WiFiServer controlServer(81);   // raw TCP server; WebSocket handled below
TaskHandle_t streamTaskHandle = NULL;
TaskHandle_t controlTaskHandle = NULL;

// ---------------------------------------------------------------
// Camera setup, with OV3660-specific tweaks applied after init.
// ---------------------------------------------------------------
bool initCamera() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;

  // VGA + quality 15 keeps each frame's capture/encode work light, which
  // matters now that camera capture and JPEG streaming are isolated on
  // their own core (see cameraStreamTask()) — the smaller the per-frame
  // workload, the higher the sustainable frame rate on that core alone.
  config.frame_size = FRAMESIZE_VGA;   // 640x480
  config.jpeg_quality = 15;            // lower number = higher quality, more processing
  // Two frame buffers need PSRAM; fall back to one if it's not present
  // (the AI-Thinker board has 4MB PSRAM, so this should normally be 2).
  config.fb_count = psramFound() ? 2 : 1;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x\n", err);
    return false;
  }

  sensor_t *s = esp_camera_sensor_get();
  if (s == nullptr) {
    Serial.println("Failed to get camera sensor handle");
    return false;
  }

  // The OV3660 reports a different PID than the OV2640 the example
  // sketches usually target; apply OV3660-specific defaults here.
  if (s->id.PID == OV3660_PID) {
    s->set_vflip(s, 1);         // OV3660 is mounted flipped vs. OV2640
    s->set_brightness(s, 1);    // slight brightness lift, OV3660 runs darker
    s->set_saturation(s, -2);   // tame default OV3660 color saturation
  }

  // Reasonable defaults, apply regardless of sensor
  s->set_framesize(s, config.frame_size);

  return true;
}

// ---------------------------------------------------------------
// Motor control
// ---------------------------------------------------------------
void motorsSetup() {
  // ledcAttach() replaces ledcSetup()+ledcAttachPin() in core 3.x: it
  // configures the PWM frequency/resolution and binds it to the pin
  // in one call, picking a free LEDC channel internally.
  ledcAttach(MOTOR_A_IN1, PWM_FREQ_HZ, PWM_RESOLUTION);
  ledcAttach(MOTOR_A_IN2, PWM_FREQ_HZ, PWM_RESOLUTION);
  ledcAttach(MOTOR_B_IN3, PWM_FREQ_HZ, PWM_RESOLUTION);
  ledcAttach(MOTOR_B_IN4, PWM_FREQ_HZ, PWM_RESOLUTION);

  // Start with everything stopped
  ledcWrite(MOTOR_A_IN1, 0);
  ledcWrite(MOTOR_A_IN2, 0);
  ledcWrite(MOTOR_B_IN3, 0);
  ledcWrite(MOTOR_B_IN4, 0);
}

// Each motor is driven by one "forward" pin and one "reverse" pin on the
// DRV8833. Spinning forward = PWM on the forward pin, 0 on the other, and
// vice versa for reverse. Both pins at 0 = coast/stop.
// In core 3.x, ledcWrite() takes the GPIO pin number directly (not a
// channel number as in core 2.x).
void leftMotor(int forwardDuty, int reverseDuty) {
  ledcWrite(MOTOR_A_IN1, forwardDuty);
  ledcWrite(MOTOR_A_IN2, reverseDuty);
}

void rightMotor(int forwardDuty, int reverseDuty) {
  ledcWrite(MOTOR_B_IN3, forwardDuty);
  ledcWrite(MOTOR_B_IN4, reverseDuty);
}

// --- Ramping ---
// Each motor's speed is a signed number: +255 = full forward, -255 =
// full reverse, 0 = stopped. The move functions below only set a
// *target*; updateMotors() (called about every millisecond from
// controlTask) moves the actual speed a small step toward that target
// each time. Nothing ever waits or blocks, so new commands are still
// handled instantly, mid-ramp.
int leftTarget = 0, rightTarget = 0;      // where each motor should end up
float leftSpeed = 0, rightSpeed = 0;      // where each motor is right now
int leftWritten = 0, rightWritten = 0;    // last value sent to the pins
uint32_t lastRampMs = 0;

// Turn a signed speed into the two pin duties for one motor.
void applyLeft(int speed) {
  if (speed >= 0) leftMotor(speed, 0);
  else            leftMotor(0, -speed);
}

void applyRight(int speed) {
  if (speed >= 0) rightMotor(speed, 0);
  else            rightMotor(0, -speed);
}

// Move `current` toward `target` by at most `maxStep`.
float stepToward(float current, int target, float maxStep) {
  if (current < target) return min(current + maxStep, (float)target);
  if (current > target) return max(current - maxStep, (float)target);
  return current;
}

void updateMotors() {
  uint32_t now = millis();
  uint32_t dt = now - lastRampMs;
  lastRampMs = now;

  // Step size depends on the time actually elapsed, so the ramp takes
  // RAMP_TIME_MS no matter how often this runs.
  float maxStep = (float)MOTOR_SPEED * dt / RAMP_TIME_MS;
  leftSpeed = stepToward(leftSpeed, leftTarget, maxStep);
  rightSpeed = stepToward(rightSpeed, rightTarget, maxStep);

  // Only touch the pins when the value actually changes.
  int l = (int)leftSpeed, r = (int)rightSpeed;
  if (l != leftWritten)  { applyLeft(l);  leftWritten = l; }
  if (r != rightWritten) { applyRight(r); rightWritten = r; }
}

// --- Moves: set targets, updateMotors() does the rest ---
void stopMotors() {
  leftTarget = 0;
  rightTarget = 0;
}

void moveForward() {
  leftTarget = MOTOR_SPEED;
  rightTarget = MOTOR_SPEED;
}

void moveBackward() {
  leftTarget = -MOTOR_SPEED;
  rightTarget = -MOTOR_SPEED;
}

// Spin turn (tank style): the wheels drive in opposite directions, so
// the rover rotates on the spot around its center.
void turnLeft() {
  leftTarget = -MOTOR_SPEED;
  rightTarget = MOTOR_SPEED;
}

void turnRight() {
  leftTarget = MOTOR_SPEED;
  rightTarget = -MOTOR_SPEED;
}

// ---------------------------------------------------------------
// MJPEG streaming handler
// ---------------------------------------------------------------
// WebServer.h has no built-in multipart streaming support, so the raw
// client socket is used directly: write the multipart boundary and a
// JPEG frame in a loop until the browser disconnects.
static const char *STREAM_BOUNDARY = "\r\n--frame\r\n";
static const char *STREAM_PART_HEADER =
    "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

// Capping the stream's frame rate matters for more than just bandwidth:
// this loop's back-to-back client.write() calls keep the WiFi/TCP-IP
// stack (shared by both servers, regardless of which core polls which
// WebServer) constantly busy. An uncapped loop can crowd out the tiny
// control-server packets even though they're logically on a separate
// port/task, which is what produced the sluggish button response. A
// short per-frame delay gives the stack idle gaps to service control
// requests promptly.
#define STREAM_FRAME_INTERVAL_MS  66  // ~15 fps cap

void handleStream() {
  WiFiClient client = streamServer.client();
  client.setNoDelay(true);  // send each frame immediately, don't wait to coalesce packets

  String response = "HTTP/1.1 200 OK\r\n";
  response += "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n\r\n";
  client.print(response);

  uint32_t lastFrameMs = millis();

  while (client.connected()) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      Serial.println("Camera capture failed");
      break;
    }

    client.print(STREAM_BOUNDARY);
    char partHeader[64];
    snprintf(partHeader, sizeof(partHeader), STREAM_PART_HEADER, fb->len);
    client.print(partHeader);
    client.write(fb->buf, fb->len);

    esp_camera_fb_return(fb);

    if (!client.connected()) {
      break;
    }

    uint32_t elapsedMs = millis() - lastFrameMs;
    if (elapsedMs < STREAM_FRAME_INTERVAL_MS) {
      vTaskDelay(pdMS_TO_TICKS(STREAM_FRAME_INTERVAL_MS - elapsedMs));
    }
    lastFrameMs = millis();
  }
}

// Pinned to Core 0. Serves the index page and, when a client connects to
// /stream, blocks inside handleStream() capturing and writing frames for
// as long as that connection stays open. Isolating this on its own core
// means that blocking never delays the motor control task on Core 1.
void cameraStreamTask(void *parameter) {
  for (;;) {
    streamServer.handleClient();
    vTaskDelay(1 / portTICK_PERIOD_MS);
  }
}

// ---------------------------------------------------------------
// Web UI — single page with video feed + control buttons
// ---------------------------------------------------------------
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no">
  <title>SiegeDrone</title>
  <style>
    * { box-sizing: border-box; -webkit-tap-highlight-color: transparent; }
    body {
      margin: 0;
      background: #111318;
      color: #eee;
      font-family: -apple-system, Helvetica, Arial, sans-serif;
      display: flex;
      flex-direction: column;
      align-items: center;
      padding: 12px;
    }
    #stream {
      width: 100%;
      max-width: 480px;
      border-radius: 10px;
      border: 2px solid #2a2f3a;
      background: #000;
    }
    .pad {
      display: grid;
      grid-template-columns: 80px 80px 80px;
      grid-template-rows: 70px 70px 70px;
      gap: 10px;
      margin-top: 20px;
    }
    button {
      font-size: 1.8rem;
      color: #eee;
      background: #1d212b;
      border: 2px solid #333a48;
      border-radius: 12px;
      touch-action: manipulation;
      user-select: none;
    }
    button:active, button.active {
      background: #3a6ea5;
      border-color: #5b9bd5;
    }
    #btn-up    { grid-column: 2; grid-row: 1; }
    #btn-left  { grid-column: 1; grid-row: 2; }
    #btn-stop  { grid-column: 2; grid-row: 2; background: #4a1d1d; border-color: #8a3a3a; font-size: 1rem; }
    #btn-right { grid-column: 3; grid-row: 2; }
    #btn-down  { grid-column: 2; grid-row: 3; }
  </style>
</head>
<body>
  <img id="stream" src="/stream">

  <div class="pad">
    <button id="btn-up">&#8593;</button>
    <button id="btn-left">&#8592;</button>
    <button id="btn-stop">STOP</button>
    <button id="btn-right">&#8594;</button>
    <button id="btn-down">&#8595;</button>
  </div>

  <script>
    // Motor control lives on a separate server (port 81) from the video
    // stream (port 80), so commands never queue up behind the long-lived
    // MJPEG connection. Same IP, same page, different port.
    //
    // The WebSocket is opened once and kept open. Each command is a
    // single letter:  f = forward, b = backward, l = left, r = right,
    // s = stop, p = "still here" heartbeat (doesn't touch the motors).
    const WS_URL = 'ws://' + location.hostname + ':81/';
    let ws = null;

    function connect() {
      ws = new WebSocket(WS_URL);
      // If the connection drops (WiFi blip, ESP32 reset), retry after 1s.
      // The ESP32 stops the motors on its own when the connection drops.
      ws.onclose = () => setTimeout(connect, 1000);
    }
    connect();

    function send(cmd) {
      if (ws && ws.readyState === WebSocket.OPEN) ws.send(cmd);
    }

    // Heartbeat: tells the ESP32 the page is still alive. If it hears
    // nothing for 600ms (page closed, phone locked, WiFi lost) it stops
    // the motors so the rover can't run away. The heartbeat only resets
    // that timer; it never re-sends a motor command, so a held button is
    // still exactly one command on press and one stop on release.
    setInterval(() => send('p'), 200);

    // Send the command as soon as a press starts, so response feels
    // instant on both mouse (mousedown) and touch (touchstart) devices.
    // Releasing the button (mouseup/touchend/mouseleave) always sends a
    // stop so the rover never keeps moving if a finger/cursor slips off.
    function bind(id, cmd) {
      const el = document.getElementById(id);
      const press = (e) => { e.preventDefault(); el.classList.add('active'); send(cmd); };
      const release = (e) => { e.preventDefault(); el.classList.remove('active'); send('s'); };

      el.addEventListener('mousedown', press);
      el.addEventListener('touchstart', press, { passive: false });
      el.addEventListener('mouseup', release);
      el.addEventListener('mouseleave', release);
      el.addEventListener('touchend', release);
      el.addEventListener('touchcancel', release);
    }

    bind('btn-up', 'f');
    bind('btn-down', 'b');
    bind('btn-left', 'l');
    bind('btn-right', 'r');

    document.getElementById('btn-stop').addEventListener('click', () => send('s'));
  </script>
</body>
</html>
)rawliteral";

void handleRoot() {
  streamServer.send_P(200, "text/html", INDEX_HTML);
}

// ---------------------------------------------------------------
// WebSocket motor control (port 81)
// ---------------------------------------------------------------
// A minimal WebSocket server written by hand (RFC 6455), so no extra
// library needs installing. It only does what this page needs: one
// client at a time, short text messages.
//
// How a WebSocket works, briefly:
//  1. Handshake: the browser connects with a normal HTTP request that
//     says "Upgrade: websocket" and includes a random Sec-WebSocket-Key.
//     The server proves it understands WebSockets by replying with
//     base64(SHA1(key + a fixed magic string)). After that the same TCP
//     connection stays open for messages in both directions.
//  2. Frames: every message is wrapped in a small header:
//       byte 0: FIN flag + opcode (1 = text, 8 = close, 9 = ping, 10 = pong)
//       byte 1: MASK flag + payload length (0-125; 126/127 = longer)
//       next 4 bytes: masking key (browser->server frames are always masked)
//       then the payload, each byte XORed with maskKey[i % 4]
//     Server->browser frames are sent unmasked.

static const char *WS_MAGIC = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";  // fixed by the RFC

// Safety watchdog: the page sends a heartbeat every 200ms. If nothing at
// all arrives for this long, assume the page is gone and stop the motors.
#define WS_TIMEOUT_MS  600

WiFiClient wsClient;           // the currently connected browser
bool wsActive = false;         // true while wsClient is a live WebSocket
uint32_t wsLastMessageMs = 0;  // when we last heard anything from it

// Reply to the browser's upgrade request. Returns false if the request
// isn't a valid WebSocket handshake (e.g. someone opened :81 in a tab).
bool wsHandshake(WiFiClient &client) {
  client.setTimeout(1000);  // don't let a half-sent request hang this task for long
  String key;

  // Read the HTTP request headers line by line until the blank line
  // that ends them, picking out the Sec-WebSocket-Key header.
  while (true) {
    String line = client.readStringUntil('\n');
    if (line.length() == 0) {
      return false;  // timed out or connection closed mid-request
    }
    line.trim();     // strips the trailing '\r'
    if (line.length() == 0) {
      break;         // blank line = end of headers
    }
    String lower = line;
    lower.toLowerCase();  // header names are case-insensitive
    if (lower.startsWith("sec-websocket-key:")) {
      key = line.substring(18);
      key.trim();
    }
  }

  if (key.length() == 0) {
    Serial.println("WebSocket: request on port 81 without Sec-WebSocket-Key, rejected");
    return false;
  }

  // accept = base64(SHA1(key + magic))
  SHA1Builder sha;
  sha.begin();
  sha.add(key + WS_MAGIC);
  sha.calculate();
  uint8_t hash[20];
  sha.getBytes(hash);
  String accept = base64::encode(hash, sizeof(hash));

  client.print("HTTP/1.1 101 Switching Protocols\r\n"
               "Upgrade: websocket\r\n"
               "Connection: Upgrade\r\n"
               "Sec-WebSocket-Accept: " + accept + "\r\n\r\n");
  return true;
}

// Send a small unmasked frame to the browser (used for pong and close).
void wsSendFrame(uint8_t opcode, const uint8_t *payload, uint8_t len) {
  uint8_t header[2] = { (uint8_t)(0x80 | opcode), len };  // FIN + opcode, length
  wsClient.write(header, 2);
  if (len > 0) {
    wsClient.write(payload, len);
  }
}

// Close the connection and, most importantly, stop the motors so the
// rover never keeps driving with nobody in control.
void wsDisconnect(const char *reason) {
  stopMotors();
  wsClient.stop();
  wsActive = false;
  Serial.printf("WebSocket: %s, motors stopped\n", reason);
}

// Run one motor command letter sent by the page.
void handleCommand(char cmd) {
  switch (cmd) {
    case 'f': moveForward();  break;
    case 'b': moveBackward(); break;
    case 'l': turnLeft();     break;
    case 'r': turnRight();    break;
    case 's': stopMotors();   break;
    case 'p': break;  // heartbeat: only resets the watchdog timer
    default:
      Serial.printf("WebSocket: unknown command '%c'\n", cmd);
      break;
  }
}

// Read and handle one incoming frame, if one has arrived. Non-blocking
// when nothing is waiting; once a frame has started arriving, the rest
// of it (a few bytes) is read with a short timeout.
void wsPoll() {
  if (wsClient.available() < 2) {
    return;  // no complete frame header yet
  }

  uint8_t header[2];
  wsClient.readBytes(header, 2);
  uint8_t opcode = header[0] & 0x0F;
  bool masked = header[1] & 0x80;
  uint8_t len = header[1] & 0x7F;

  // This page only ever sends single letters, and control frames are
  // limited to 125 bytes by the RFC, so anything longer isn't ours.
  if (len > 125) {
    wsDisconnect("oversized frame");
    return;
  }

  uint8_t mask[4] = { 0, 0, 0, 0 };
  uint8_t payload[125];
  if ((masked && wsClient.readBytes(mask, 4) != 4) ||
      wsClient.readBytes(payload, len) != len) {
    wsDisconnect("incomplete frame");
    return;
  }
  for (uint8_t i = 0; i < len; i++) {
    payload[i] ^= mask[i % 4];  // undo the browser's masking
  }

  wsLastMessageMs = millis();  // any frame at all proves the page is alive

  switch (opcode) {
    case 0x1:  // text message: our motor command
      if (len > 0) {
        handleCommand((char)payload[0]);
      }
      break;
    case 0x8:  // browser is closing the connection
      wsSendFrame(0x8, nullptr, 0);
      wsDisconnect("closed by browser");
      break;
    case 0x9:  // ping -> must answer with a pong carrying the same payload
      wsSendFrame(0xA, payload, len);
      break;
    default:   // pong / binary / continuation: not used by this page
      break;
  }
}

// Pinned to Core 1. Handles only the tiny, latency-sensitive motor
// control messages, so button presses stay responsive no matter how
// busy Core 0 is with camera capture / JPEG streaming.
void controlTask(void *parameter) {
  for (;;) {
    // New connection? (e.g. page opened or reloaded)
    WiFiClient incoming = controlServer.accept();
    if (incoming) {
      if (wsHandshake(incoming)) {
        // Only one driver at a time: the newest page takes over.
        if (wsActive) {
          wsDisconnect("replaced by a new connection");
        }
        wsClient = incoming;
        wsClient.setNoDelay(true);   // send replies immediately
        wsClient.setTimeout(200);    // max wait for the rest of a started frame
        wsActive = true;
        wsLastMessageMs = millis();
        Serial.printf("WebSocket: connected from %s\n", wsClient.remoteIP().toString().c_str());
      } else {
        incoming.stop();
      }
    }

    if (wsActive) {
      if (!wsClient.connected()) {
        wsDisconnect("connection lost");
      } else {
        wsPoll();
        if (wsActive && millis() - wsLastMessageMs > WS_TIMEOUT_MS) {
          wsDisconnect("no heartbeat for 600ms");
        }
      }
    }

    updateMotors();  // advance the speed ramps one small step

    vTaskDelay(1 / portTICK_PERIOD_MS);
  }
}

// ---------------------------------------------------------------
// Setup / loop
// ---------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(true);
  Serial.println();

  motorsSetup();
  stopMotors();

  Serial.printf("Motor speed: duty %d/255\n", MOTOR_SPEED);

  if (!initCamera()) {
    Serial.println("FATAL: camera initialization failed. Halting.");
    while (true) {
      delay(1000);
    }
  }
  Serial.println("Camera initialized OK");

  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();

  // ESP32 WiFi power-save (modem sleep) periodically dozes the radio
  // between AP beacons to save power, which delays incoming packets —
  // including button-press requests — by tens to hundreds of ms. Not
  // needed here since the rover is battery-powered but not power-tight,
  // and responsiveness matters more than a small power saving.
  WiFi.setSleep(false);

  Serial.print("Connected! Page + stream ready at: http://");
  Serial.println(WiFi.localIP());
  streamServer.on("/", HTTP_GET, handleRoot);
  streamServer.on("/stream", HTTP_GET, handleStream);
  streamServer.begin();
  Serial.println("Stream server started on port 80");

  controlServer.begin();
  controlServer.setNoDelay(true);
  Serial.println("Control WebSocket server started on port 81");

  // Camera capture + MJPEG streaming on Core 0, motor control on Core 1 —
  // each on its own dedicated task/core so neither can starve the other.
  // Priority 1 is enough for both; they're not competing against
  // anything else of consequence on their respective cores.
  xTaskCreatePinnedToCore(cameraStreamTask, "cameraStream", 16384, NULL, 1, &streamTaskHandle, 0);
  xTaskCreatePinnedToCore(controlTask, "controlTask", 4096, NULL, 1, &controlTaskHandle, 1);
}

void loop() {
  // All work happens in cameraStreamTask (Core 0) and controlTask
  // (Core 1); nothing needs to run on Arduino's default loop task.
  vTaskDelay(pdMS_TO_TICKS(1000));
}
